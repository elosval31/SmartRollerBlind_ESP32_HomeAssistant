#include "network.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "blind_config.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "lwip/ip4_addr.h"

#define NETWORK_RECOVERY_DELAY_US (60LL * 1000000LL)
#define NETWORK_RECOVERY_RETRY_US (5LL * 1000000LL)
#define NETWORK_AP_SSID_PREFIX "SmartBlind-"
#define NETWORK_AP_SSID_SIZE 24
#define NETWORK_AP_CHANNEL 1
#define NETWORK_AP_MAX_CONNECTIONS 4

static const char *TAG = "network";
static const uint32_t s_reconnect_delays_ms[] = {1000, 2000, 4000, 8000, 16000, 30000};

static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_operation_lock;
static esp_timer_handle_t s_reconnect_timer;
static esp_timer_handle_t s_recovery_timer;
static esp_netif_t *s_station_netif;
static esp_netif_t *s_ap_netif;
static bool s_initialized;
static bool s_has_credentials;
static bool s_station_connected;
static bool s_setup_ap_active;
static esp_ip4_addr_t s_station_ip;
static size_t s_reconnect_level;
static uint32_t s_operation_generation;
static char s_setup_ssid[NETWORK_AP_SSID_SIZE];

static bool network_is_initialized(void)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool initialized = s_initialized;
    portEXIT_CRITICAL(&s_state_lock);
    return initialized;
}

bool network_station_connected(void)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool connected = s_station_connected;
    portEXIT_CRITICAL(&s_state_lock);
    return connected;
}

bool network_setup_ap_active(void)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool active = s_setup_ap_active;
    portEXIT_CRITICAL(&s_state_lock);
    return active;
}

static void set_station_state(bool connected, const esp_ip4_addr_t *ip)
{
    portENTER_CRITICAL(&s_state_lock);
    s_station_connected = connected;
    if (connected && ip != NULL) {
        s_station_ip = *ip;
    } else {
        s_station_ip.addr = 0;
    }
    portEXIT_CRITICAL(&s_state_lock);
}

static void set_setup_ap_state(bool active)
{
    portENTER_CRITICAL(&s_state_lock);
    s_setup_ap_active = active;
    portEXIT_CRITICAL(&s_state_lock);
}

static void set_initialized(bool initialized)
{
    portENTER_CRITICAL(&s_state_lock);
    s_initialized = initialized;
    portEXIT_CRITICAL(&s_state_lock);
}

static uint32_t get_operation_generation(void)
{
    portENTER_CRITICAL(&s_state_lock);
    const uint32_t generation = s_operation_generation;
    portEXIT_CRITICAL(&s_state_lock);
    return generation;
}

static void advance_operation_generation(void)
{
    portENTER_CRITICAL(&s_state_lock);
    ++s_operation_generation;
    portEXIT_CRITICAL(&s_state_lock);
}

static esp_err_t bounded_string_length(const char *value, size_t capacity, size_t *length)
{
    if (value == NULL || length == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const char *terminator = memchr(value, '\0', capacity);
    if (terminator == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *length = (size_t)(terminator - value);
    return ESP_OK;
}

static bool is_hex_psk(const char *password, size_t length)
{
    if (length != 64) {
        return false;
    }
    for (size_t index = 0; index < length; ++index) {
        const char digit = password[index];
        if (!((digit >= '0' && digit <= '9') || (digit >= 'a' && digit <= 'f') ||
              (digit >= 'A' && digit <= 'F'))) {
            return false;
        }
    }
    return true;
}

static esp_err_t make_station_config(const blind_config_t *config, wifi_config_t *station_config,
                                     bool *has_credentials)
{
    if (config == NULL || station_config == NULL || has_credentials == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t ssid_length;
    size_t password_length;
    esp_err_t err = bounded_string_length(config->wifi_ssid, sizeof(config->wifi_ssid),
                                          &ssid_length);
    if (err != ESP_OK) {
        return err;
    }
    err = bounded_string_length(config->wifi_password, sizeof(config->wifi_password),
                                &password_length);
    if (err != ESP_OK) {
        return err;
    }

    if (ssid_length == 0) {
        if (password_length != 0) {
            return ESP_ERR_INVALID_ARG;
        }
        memset(station_config, 0, sizeof(*station_config));
        *has_credentials = false;
        return ESP_OK;
    }

    if (ssid_length > sizeof(station_config->sta.ssid) ||
        (password_length != 0 && password_length < 8) ||
        (password_length > 63 && !is_hex_psk(config->wifi_password, password_length))) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(station_config, 0, sizeof(*station_config));
    memcpy(station_config->sta.ssid, config->wifi_ssid, ssid_length);
    memcpy(station_config->sta.password, config->wifi_password, password_length);
    station_config->sta.threshold.authmode = password_length == 0 ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    station_config->sta.pmf_cfg.capable = true;
    station_config->sta.pmf_cfg.required = false;
    *has_credentials = true;
    return ESP_OK;
}

static esp_err_t configure_setup_ap_locked(void)
{
    wifi_config_t ap_config = {0};
    const size_t ssid_length = strlen(s_setup_ssid);
    memcpy(ap_config.ap.ssid, s_setup_ssid, ssid_length);
    ap_config.ap.ssid_len = ssid_length;
    ap_config.ap.channel = NETWORK_AP_CHANNEL;
    ap_config.ap.max_connection = NETWORK_AP_MAX_CONNECTIONS;
    ap_config.ap.authmode = WIFI_AUTH_OPEN;
    ap_config.ap.pmf_cfg.capable = true;
    ap_config.ap.pmf_cfg.required = false;
    return esp_wifi_set_config(WIFI_IF_AP, &ap_config);
}

static esp_err_t set_setup_ap_enabled_locked(bool enabled)
{
    wifi_mode_t mode;
    esp_err_t err = esp_wifi_get_mode(&mode);
    if (err != ESP_OK) {
        return err;
    }

    if (enabled) {
        const wifi_mode_t desired_mode = s_has_credentials ? WIFI_MODE_APSTA : WIFI_MODE_AP;
        if (mode != desired_mode) {
            err = esp_wifi_set_mode(desired_mode);
            if (err != ESP_OK) {
                return err;
            }
        }
        err = configure_setup_ap_locked();
        if (err == ESP_OK) {
            set_setup_ap_state(true);
        }
        return err;
    }

    if (!s_has_credentials) {
        return ESP_OK;
    }
    if (mode != WIFI_MODE_STA) {
        err = esp_wifi_set_mode(WIFI_MODE_STA);
        if (err != ESP_OK) {
            return err;
        }
    }
    set_setup_ap_state(false);
    return ESP_OK;
}

static esp_err_t start_recovery_timer_locked(void)
{
    if (!s_has_credentials || network_setup_ap_active() ||
        esp_timer_is_active(s_recovery_timer)) {
        return ESP_OK;
    }
    return esp_timer_start_once(s_recovery_timer, NETWORK_RECOVERY_DELAY_US);
}

static void schedule_reconnect_locked(void)
{
    if (!s_has_credentials) {
        return;
    }

    const size_t level = s_reconnect_level;
    if (s_reconnect_level < (sizeof(s_reconnect_delays_ms) / sizeof(s_reconnect_delays_ms[0])) - 1) {
        ++s_reconnect_level;
    }

    (void)esp_timer_stop(s_reconnect_timer);
    const esp_err_t err = esp_timer_start_once(
        s_reconnect_timer, (uint64_t)s_reconnect_delays_ms[level] * 1000ULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Could not schedule station reconnect: %s", esp_err_to_name(err));
    }
}

static esp_err_t connect_station_locked(void)
{
    const esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Station connect request failed: %s", esp_err_to_name(err));
        schedule_reconnect_locked();
    }
    return err;
}

static void schedule_recovery_retry_locked(void)
{
    (void)esp_timer_stop(s_recovery_timer);
    const esp_err_t err = esp_timer_start_once(s_recovery_timer, NETWORK_RECOVERY_RETRY_US);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Could not reschedule setup AP recovery: %s", esp_err_to_name(err));
    }
}

static void ensure_setup_ap_locked(void)
{
    const esp_err_t err = set_setup_ap_enabled_locked(true);
    if (err == ESP_OK) {
        return;
    }
    ESP_LOGW(TAG, "Setup AP fallback failed: %s", esp_err_to_name(err));
    schedule_recovery_retry_locked();
}

static void ensure_recovery_path_locked(void)
{
    if (s_has_credentials && !esp_timer_is_active(s_reconnect_timer)) {
        schedule_reconnect_locked();
    }
    ensure_setup_ap_locked();
}

static void reconnect_timer_callback(void *argument)
{
    const uint32_t generation = (uint32_t)(uintptr_t)argument;
    xSemaphoreTake(s_operation_lock, portMAX_DELAY);
    if (generation == get_operation_generation() && network_is_initialized() &&
        s_has_credentials && !network_station_connected()) {
        (void)connect_station_locked();
    }
    xSemaphoreGive(s_operation_lock);
}

static void recovery_timer_callback(void *argument)
{
    const uint32_t generation = (uint32_t)(uintptr_t)argument;
    xSemaphoreTake(s_operation_lock, portMAX_DELAY);
    if (generation == get_operation_generation() && network_is_initialized() &&
        !network_station_connected()) {
        const esp_err_t err = set_setup_ap_enabled_locked(true);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Setup AP recovery is active");
        } else {
            ESP_LOGW(TAG, "Could not enable setup AP recovery: %s", esp_err_to_name(err));
            schedule_recovery_retry_locked();
        }
    }
    xSemaphoreGive(s_operation_lock);
}

static esp_err_t create_network_timers(uint32_t generation,
                                       esp_timer_handle_t *reconnect_timer,
                                       esp_timer_handle_t *recovery_timer)
{
    const esp_timer_create_args_t reconnect_timer_args = {
        .callback = &reconnect_timer_callback,
        .arg = (void *)(uintptr_t)generation,
        .name = "network_reconnect",
    };
    esp_err_t err = esp_timer_create(&reconnect_timer_args, reconnect_timer);
    if (err != ESP_OK) {
        return err;
    }

    const esp_timer_create_args_t recovery_timer_args = {
        .callback = &recovery_timer_callback,
        .arg = (void *)(uintptr_t)generation,
        .name = "network_recovery",
    };
    err = esp_timer_create(&recovery_timer_args, recovery_timer);
    if (err != ESP_OK) {
        (void)esp_timer_delete(*reconnect_timer);
        *reconnect_timer = NULL;
    }
    return err;
}

static void wifi_event_handler(void *argument, esp_event_base_t event_base, int32_t event_id,
                               void *event_data)
{
    (void)argument;
    (void)event_base;

    if (event_id == WIFI_EVENT_AP_START) {
        set_setup_ap_state(true);
        return;
    }
    if (event_id == WIFI_EVENT_AP_STOP) {
        set_setup_ap_state(false);
        return;
    }
    if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *event = event_data;
        set_station_state(false, NULL);
        ESP_LOGW(TAG, "Station disconnected (reason=%u)", event->reason);
        xSemaphoreTake(s_operation_lock, portMAX_DELAY);
        if (s_has_credentials) {
            esp_err_t err = start_recovery_timer_locked();
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Could not schedule recovery AP: %s", esp_err_to_name(err));
                ensure_setup_ap_locked();
            }
            schedule_reconnect_locked();
        }
        xSemaphoreGive(s_operation_lock);
        return;
    }
    if (event_id == WIFI_EVENT_STA_START) {
        xSemaphoreTake(s_operation_lock, portMAX_DELAY);
        if (s_has_credentials) {
            const esp_err_t err = start_recovery_timer_locked();
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Could not schedule recovery AP: %s", esp_err_to_name(err));
                ensure_setup_ap_locked();
            }
            (void)connect_station_locked();
        }
        xSemaphoreGive(s_operation_lock);
    }
}

static void ip_event_handler(void *argument, esp_event_base_t event_base, int32_t event_id,
                             void *event_data)
{
    (void)argument;
    (void)event_base;

    if (event_id == IP_EVENT_STA_LOST_IP) {
        set_station_state(false, NULL);
        xSemaphoreTake(s_operation_lock, portMAX_DELAY);
        if (s_has_credentials) {
            const esp_err_t err = start_recovery_timer_locked();
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Could not schedule recovery AP: %s", esp_err_to_name(err));
                ensure_setup_ap_locked();
            }
        }
        xSemaphoreGive(s_operation_lock);
        return;
    }
    if (event_id != IP_EVENT_STA_GOT_IP) {
        return;
    }

    const ip_event_got_ip_t *event = event_data;
    set_station_state(true, &event->ip_info.ip);
    xSemaphoreTake(s_operation_lock, portMAX_DELAY);
    (void)esp_timer_stop(s_reconnect_timer);
    (void)esp_timer_stop(s_recovery_timer);
    s_reconnect_level = 0;
    if (network_setup_ap_active()) {
        const esp_err_t err = set_setup_ap_enabled_locked(false);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Could not disable recovery setup AP: %s", esp_err_to_name(err));
        }
    }
    xSemaphoreGive(s_operation_lock);
    ESP_LOGI(TAG, "Station IPv4 address acquired");
}

static void apply_node_hostname(const char *node_id)
{
    if (node_id[0] == '\0') {
        return;
    }
    const esp_err_t err = esp_netif_set_hostname(s_station_netif, node_id);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Could not apply node hostname: %s", esp_err_to_name(err));
    }
}

esp_err_t network_get_station_ip(char *out, size_t out_size)
{
    if (out == NULL || out_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    out[0] = '\0';

    portENTER_CRITICAL(&s_state_lock);
    const bool connected = s_station_connected;
    const esp_ip4_addr_t ip = s_station_ip;
    portEXIT_CRITICAL(&s_state_lock);

    if (!connected) {
        return ESP_ERR_INVALID_STATE;
    }

    const int length = snprintf(out, out_size, IPSTR, IP2STR(&ip));
    if (length < 0) {
        out[0] = '\0';
        return ESP_FAIL;
    }
    if ((size_t)length >= out_size) {
        out[0] = '\0';
        return ESP_ERR_INVALID_SIZE;
    }
    return ESP_OK;
}

esp_err_t network_init(void)
{
    if (network_is_initialized()) {
        return ESP_OK;
    }
    if (s_operation_lock != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_operation_lock = xSemaphoreCreateMutex();
    if (s_operation_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    bool wifi_initialized = false;
    bool wifi_started = false;
    bool wifi_handler_registered = false;
    bool ip_handler_registered = false;
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) {
        goto fail;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        goto fail;
    }

    s_station_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();
    if (s_station_netif == NULL || s_ap_netif == NULL) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    uint8_t mac[6];
    err = esp_read_mac(mac, ESP_MAC_WIFI_STA);
    if (err != ESP_OK) {
        goto fail;
    }
    const int ssid_length = snprintf(s_setup_ssid, sizeof(s_setup_ssid),
                                     NETWORK_AP_SSID_PREFIX "%02x%02x%02x%02x%02x%02x",
                                     mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    if (ssid_length < 0 || (size_t)ssid_length >= sizeof(s_setup_ssid)) {
        err = ESP_FAIL;
        goto fail;
    }

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init_config);
    if (err != ESP_OK) {
        goto fail;
    }
    wifi_initialized = true;

    err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               &wifi_event_handler, NULL, NULL);
    if (err != ESP_OK) {
        goto fail;
    }
    wifi_handler_registered = true;
    err = esp_event_handler_instance_register(IP_EVENT, ESP_EVENT_ANY_ID,
                                               &ip_event_handler, NULL, NULL);
    if (err != ESP_OK) {
        goto fail;
    }
    ip_handler_registered = true;

    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) {
        goto fail;
    }

    err = create_network_timers(get_operation_generation(),
                                &s_reconnect_timer, &s_recovery_timer);
    if (err != ESP_OK) {
        goto fail;
    }

    blind_config_t config;
    err = blind_config_copy(&config);
    if (err != ESP_OK) {
        goto fail;
    }
    wifi_config_t station_config;
    err = make_station_config(&config, &station_config, &s_has_credentials);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Saved station credentials are invalid; setup AP will be used");
        s_has_credentials = false;
    }
    apply_node_hostname(config.node_id);

    if (s_has_credentials) {
        err = esp_wifi_set_mode(WIFI_MODE_STA);
        if (err == ESP_OK) {
            err = esp_wifi_set_config(WIFI_IF_STA, &station_config);
        }
    } else {
        err = set_setup_ap_enabled_locked(true);
    }
    if (err != ESP_OK) {
        goto fail;
    }

    s_reconnect_level = 0;
    set_station_state(false, NULL);
    if (s_has_credentials) {
        err = start_recovery_timer_locked();
        if (err != ESP_OK) {
            goto fail;
        }
    }

    set_initialized(true);
    err = esp_wifi_start();
    if (err != ESP_OK) {
        goto fail;
    }
    wifi_started = true;
    ESP_LOGI(TAG, "Network initialized in %s mode", s_has_credentials ? "station" : "setup AP");
    return ESP_OK;

fail:
    if (s_recovery_timer != NULL) {
        (void)esp_timer_stop(s_recovery_timer);
        (void)esp_timer_delete(s_recovery_timer);
        s_recovery_timer = NULL;
    }
    if (s_reconnect_timer != NULL) {
        (void)esp_timer_stop(s_reconnect_timer);
        (void)esp_timer_delete(s_reconnect_timer);
        s_reconnect_timer = NULL;
    }
    if (ip_handler_registered) {
        (void)esp_event_handler_unregister(IP_EVENT, ESP_EVENT_ANY_ID, &ip_event_handler);
    }
    if (wifi_handler_registered) {
        (void)esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler);
    }
    if (wifi_started) {
        (void)esp_wifi_stop();
    }
    if (wifi_initialized) {
        (void)esp_wifi_deinit();
    }
    set_station_state(false, NULL);
    set_setup_ap_state(false);
    set_initialized(false);
    return err;
}

esp_err_t network_apply_config(void)
{
    if (!network_is_initialized()) {
        return ESP_ERR_INVALID_STATE;
    }

    blind_config_t config;
    esp_err_t err = blind_config_copy(&config);
    if (err != ESP_OK) {
        return err;
    }
    wifi_config_t station_config;
    bool has_credentials;
    err = make_station_config(&config, &station_config, &has_credentials);
    if (err != ESP_OK) {
        return err;
    }

    size_t node_id_length;
    err = bounded_string_length(config.node_id, sizeof(config.node_id), &node_id_length);
    if (err != ESP_OK) {
        return err;
    }
    char node_id[sizeof(config.node_id)];
    memcpy(node_id, config.node_id, node_id_length + 1);

    xSemaphoreTake(s_operation_lock, portMAX_DELAY);
    if (!network_is_initialized()) {
        err = ESP_ERR_INVALID_STATE;
        goto out;
    }

    esp_timer_handle_t next_reconnect_timer;
    esp_timer_handle_t next_recovery_timer;
    err = create_network_timers(get_operation_generation() + 1,
                                &next_reconnect_timer, &next_recovery_timer);
    if (err != ESP_OK) {
        goto out;
    }

    esp_timer_handle_t previous_reconnect_timer = s_reconnect_timer;
    esp_timer_handle_t previous_recovery_timer = s_recovery_timer;
    s_reconnect_timer = next_reconnect_timer;
    s_recovery_timer = next_recovery_timer;
    advance_operation_generation();
    (void)esp_timer_stop(previous_reconnect_timer);
    (void)esp_timer_delete(previous_reconnect_timer);
    (void)esp_timer_stop(previous_recovery_timer);
    (void)esp_timer_delete(previous_recovery_timer);
    (void)esp_timer_stop(s_reconnect_timer);
    (void)esp_timer_stop(s_recovery_timer);
    s_reconnect_level = 0;
    set_station_state(false, NULL);
    (void)esp_wifi_disconnect();
    s_has_credentials = has_credentials;
    apply_node_hostname(node_id);

    if (s_has_credentials) {
        err = set_setup_ap_enabled_locked(false);
        if (err != ESP_OK) {
            goto recover;
        }
        err = esp_wifi_set_config(WIFI_IF_STA, &station_config);
        if (err != ESP_OK) {
            goto recover;
        }
        err = start_recovery_timer_locked();
        if (err != ESP_OK) {
            goto recover;
        }
        err = connect_station_locked();
        if (err != ESP_OK) {
            goto recover;
        }
    } else {
        err = set_setup_ap_enabled_locked(true);
        if (err != ESP_OK) {
            goto recover;
        }
    }
    goto out;

recover:
    ensure_recovery_path_locked();

out:
    xSemaphoreGive(s_operation_lock);
    return err;
}
