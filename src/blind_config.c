#include "blind_config.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "rom/sha.h"

#define BLIND_CONFIG_NVS_NAMESPACE "blind_config"
#define BLIND_CONFIG_NVS_SETTINGS_KEY "settings"
#define BLIND_CONFIG_NVS_POSITION_KEY "position"
#define BLIND_ADMIN_PASSWORD_MAX_BYTES 64
#define BLIND_ADMIN_PASSWORD_MIN_CHARACTERS 8
#define BLIND_SHA256_BYTES 32
#define BLIND_SHA256_HEX_LENGTH 64
#define BLIND_POSITION_SCHEMA_VERSION 2

typedef struct {
    uint32_t schema_version;
    blind_config_t config;
} blind_config_record_t;

typedef struct {
    uint32_t schema_version;
    blind_position_state_t state;
} blind_position_record_t;

typedef struct {
    uint8_t position;
    bool was_moving;
} blind_legacy_position_state_t;

typedef struct {
    uint32_t schema_version;
    blind_legacy_position_state_t state;
} blind_legacy_position_record_t;

static blind_config_t s_config;
static bool s_initialized;
static portMUX_TYPE s_config_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_write_lock;

static esp_err_t validate_utf8_string(const char *value, size_t capacity, size_t *length_out)
{
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const char *terminator = memchr(value, '\0', capacity);
    if (terminator == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const size_t length = (size_t)(terminator - value);
    const unsigned char *bytes = (const unsigned char *)value;
    size_t index = 0;

    while (index < length) {
        const unsigned char first = bytes[index];
        size_t sequence_length;
        uint32_t codepoint;
        uint32_t minimum;

        if (first <= 0x7f) {
            ++index;
            continue;
        }
        if (first >= 0xc2 && first <= 0xdf) {
            sequence_length = 2;
            codepoint = first & 0x1f;
            minimum = 0x80;
        } else if (first >= 0xe0 && first <= 0xef) {
            sequence_length = 3;
            codepoint = first & 0x0f;
            minimum = 0x800;
        } else if (first >= 0xf0 && first <= 0xf4) {
            sequence_length = 4;
            codepoint = first & 0x07;
            minimum = 0x10000;
        } else {
            return ESP_ERR_INVALID_ARG;
        }

        if (length - index < sequence_length) {
            return ESP_ERR_INVALID_ARG;
        }
        for (size_t offset = 1; offset < sequence_length; ++offset) {
            const unsigned char continuation = bytes[index + offset];
            if ((continuation & 0xc0) != 0x80) {
                return ESP_ERR_INVALID_ARG;
            }
            codepoint = (codepoint << 6) | (continuation & 0x3f);
        }
        if (codepoint < minimum || codepoint > 0x10ffff ||
            (codepoint >= 0xd800 && codepoint <= 0xdfff)) {
            return ESP_ERR_INVALID_ARG;
        }
        index += sequence_length;
    }

    if (length_out != NULL) {
        *length_out = length;
    }
    return ESP_OK;
}

static size_t utf8_character_count(const char *value, size_t length)
{
    size_t count = 0;
    for (size_t index = 0; index < length; ++index) {
        if (((unsigned char)value[index] & 0xc0) != 0x80) {
            ++count;
        }
    }
    return count;
}

static esp_err_t validate_config(const blind_config_t *config)
{
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

#define VALIDATE_UTF8_FIELD(field)                                                   \
    do {                                                                             \
        esp_err_t field_err = validate_utf8_string(config->field,                    \
                                                   sizeof(config->field), NULL);      \
        if (field_err != ESP_OK) {                                                   \
            return field_err;                                                        \
        }                                                                            \
    } while (0)

    VALIDATE_UTF8_FIELD(wifi_ssid);
    VALIDATE_UTF8_FIELD(wifi_password);
    VALIDATE_UTF8_FIELD(mqtt_uri);
    VALIDATE_UTF8_FIELD(mqtt_username);
    VALIDATE_UTF8_FIELD(mqtt_password);
    VALIDATE_UTF8_FIELD(device_name);
    VALIDATE_UTF8_FIELD(node_id);
    VALIDATE_UTF8_FIELD(discovery_prefix);

#undef VALIDATE_UTF8_FIELD

    size_t hash_length;
    esp_err_t err = validate_utf8_string(config->admin_password_sha256,
                                         sizeof(config->admin_password_sha256),
                                         &hash_length);
    if (err != ESP_OK) {
        return err;
    }
    if (hash_length != 0) {
        if (hash_length != BLIND_SHA256_HEX_LENGTH) {
            return ESP_ERR_INVALID_ARG;
        }
        for (size_t index = 0; index < hash_length; ++index) {
            const char digit = config->admin_password_sha256[index];
            if (!((digit >= '0' && digit <= '9') || (digit >= 'a' && digit <= 'f'))) {
                return ESP_ERR_INVALID_ARG;
            }
        }
    }

    if ((config->open_travel_ms == 0) != (config->close_travel_ms == 0)) {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

static void copy_config(blind_config_t *destination, const blind_config_t *source)
{
    memset(destination, 0, sizeof(*destination));
    strcpy(destination->wifi_ssid, source->wifi_ssid);
    strcpy(destination->wifi_password, source->wifi_password);
    strcpy(destination->mqtt_uri, source->mqtt_uri);
    strcpy(destination->mqtt_username, source->mqtt_username);
    strcpy(destination->mqtt_password, source->mqtt_password);
    strcpy(destination->device_name, source->device_name);
    strcpy(destination->node_id, source->node_id);
    strcpy(destination->discovery_prefix, source->discovery_prefix);
    strcpy(destination->admin_password_sha256, source->admin_password_sha256);
    destination->open_travel_ms = source->open_travel_ms;
    destination->close_travel_ms = source->close_travel_ms;
    destination->motor_reversed = source->motor_reversed;
    destination->buttons_reversed = source->buttons_reversed;
    destination->discovery_enabled = source->discovery_enabled;
}

static esp_err_t write_config(nvs_handle_t handle, const blind_config_t *config)
{
    blind_config_record_t record = {0};
    record.schema_version = BLIND_CONFIG_SCHEMA_VERSION;
    copy_config(&record.config, config);

    esp_err_t err = nvs_set_blob(handle, BLIND_CONFIG_NVS_SETTINGS_KEY,
                                 &record, sizeof(record));
    if (err != ESP_OK) {
        return err;
    }
    return nvs_commit(handle);
}

static esp_err_t save_config(const blind_config_t *config)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(BLIND_CONFIG_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    err = write_config(handle, config);
    nvs_close(handle);
    return err;
}

static esp_err_t hash_password(const char *password, size_t length, char output[65])
{
    SHA_CTX context;
    uint8_t digest[BLIND_SHA256_BYTES];
    static const char hex_digits[] = "0123456789abcdef";

    ets_sha_enable();
    ets_status_t status = ets_sha_init(&context, SHA2_256);
    if (status == ETS_OK) {
        ets_sha_update(&context, (const unsigned char *)password, (uint32_t)length, false);
        status = ets_sha_finish(&context, digest);
    }
    ets_sha_disable();
    memset(&context, 0, sizeof(context));

    if (status != ETS_OK) {
        memset(digest, 0, sizeof(digest));
        return ESP_FAIL;
    }

    for (size_t index = 0; index < sizeof(digest); ++index) {
        output[index * 2] = hex_digits[digest[index] >> 4];
        output[index * 2 + 1] = hex_digits[digest[index] & 0x0f];
    }
    output[BLIND_SHA256_HEX_LENGTH] = '\0';
    memset(digest, 0, sizeof(digest));
    return ESP_OK;
}

esp_err_t blind_config_init(void)
{
    s_initialized = false;
    if (s_write_lock == NULL) {
        s_write_lock = xSemaphoreCreateMutex();
        if (s_write_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    blind_config_t defaults = {0};
    strcpy(defaults.device_name, "Smart Blind");
    strcpy(defaults.discovery_prefix, "homeassistant");
    defaults.discovery_enabled = true;

    uint8_t mac[6];
    esp_err_t err = esp_read_mac(mac, ESP_MAC_WIFI_STA);
    if (err != ESP_OK) {
        return err;
    }
    int node_id_length = snprintf(defaults.node_id, sizeof(defaults.node_id),
                                  "smart-blind-%02x%02x%02x%02x%02x%02x",
                                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    if (node_id_length < 0 || (size_t)node_id_length >= sizeof(defaults.node_id)) {
        return ESP_FAIL;
    }

    nvs_handle_t handle;
    err = nvs_open(BLIND_CONFIG_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    blind_config_record_t record = {0};
    size_t record_size = sizeof(record);
    err = nvs_get_blob(handle, BLIND_CONFIG_NVS_SETTINGS_KEY, &record, &record_size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = write_config(handle, &defaults);
        if (err == ESP_OK) {
            copy_config(&s_config, &defaults);
        }
    } else if (err == ESP_OK) {
        if (record_size != sizeof(record)) {
            err = ESP_ERR_INVALID_SIZE;
        } else if (record.schema_version != BLIND_CONFIG_SCHEMA_VERSION) {
            err = ESP_ERR_INVALID_VERSION;
        } else {
            err = validate_config(&record.config);
            if (err == ESP_OK) {
                copy_config(&s_config, &record.config);
            }
        }
    }

    nvs_close(handle);
    if (err != ESP_OK) {
        return err;
    }

    s_initialized = true;
    return ESP_OK;
}

const blind_config_t *blind_config_get(void)
{
    return &s_config;
}

esp_err_t blind_config_copy(blind_config_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_config_lock);
    if (!s_initialized) {
        portEXIT_CRITICAL(&s_config_lock);
        return ESP_ERR_INVALID_STATE;
    }
    copy_config(out, &s_config);
    portEXIT_CRITICAL(&s_config_lock);
    return ESP_OK;
}

static esp_err_t update_config_unlocked(const blind_config_t *next)
{
    esp_err_t err = validate_config(next);
    if (err != ESP_OK) {
        return err;
    }

    blind_config_t candidate;
    copy_config(&candidate, next);
    err = save_config(&candidate);
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_config_lock);
        copy_config(&s_config, &candidate);
        portEXIT_CRITICAL(&s_config_lock);
    }
    memset(&candidate, 0, sizeof(candidate));
    return err;
}

esp_err_t blind_config_update(const blind_config_t *next)
{
    if (next == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || s_write_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_write_lock, portMAX_DELAY);
    const esp_err_t err = s_initialized ? update_config_unlocked(next) : ESP_ERR_INVALID_STATE;
    xSemaphoreGive(s_write_lock);
    return err;
}

esp_err_t blind_config_modify(blind_config_modifier_t modifier, void *context)
{
    if (modifier == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || s_write_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_write_lock, portMAX_DELAY);
    blind_config_t candidate;
    esp_err_t err = blind_config_copy(&candidate);
    if (err == ESP_OK) {
        err = modifier(&candidate, context);
    }
    if (err == ESP_OK) {
        err = update_config_unlocked(&candidate);
    }
    memset(&candidate, 0, sizeof(candidate));
    xSemaphoreGive(s_write_lock);
    return err;
}

esp_err_t blind_config_set_admin_password(const char *password)
{
    if (password == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t password_length;
    esp_err_t err = validate_utf8_string(password, BLIND_ADMIN_PASSWORD_MAX_BYTES + 1,
                                         &password_length);
    if (err != ESP_OK ||
        utf8_character_count(password, password_length) < BLIND_ADMIN_PASSWORD_MIN_CHARACTERS) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || s_write_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_write_lock, portMAX_DELAY);
    blind_config_t candidate;
    err = blind_config_copy(&candidate);
    if (err == ESP_OK) {
        err = hash_password(password, password_length, candidate.admin_password_sha256);
    }
    if (err == ESP_OK) {
        err = update_config_unlocked(&candidate);
    }
    memset(&candidate, 0, sizeof(candidate));
    xSemaphoreGive(s_write_lock);
    return err;
}

esp_err_t blind_config_provision(const blind_config_t *next, const char *password)
{
    if (next == NULL || password == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t password_length;
    esp_err_t err = validate_utf8_string(password, BLIND_ADMIN_PASSWORD_MAX_BYTES + 1,
                                         &password_length);
    if (err != ESP_OK ||
        utf8_character_count(password, password_length) < BLIND_ADMIN_PASSWORD_MIN_CHARACTERS) {
        return ESP_ERR_INVALID_ARG;
    }
    err = validate_config(next);
    if (err != ESP_OK) {
        return err;
    }
    if (!s_initialized || s_write_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_write_lock, portMAX_DELAY);
    blind_config_t current;
    blind_config_t candidate;
    err = blind_config_copy(&current);
    if (err == ESP_OK && current.admin_password_sha256[0] != '\0') {
        err = ESP_ERR_INVALID_STATE;
    }
    if (err == ESP_OK) {
        copy_config(&candidate, next);
        candidate.admin_password_sha256[0] = '\0';
        err = hash_password(password, password_length, candidate.admin_password_sha256);
    }
    if (err == ESP_OK) {
        err = update_config_unlocked(&candidate);
    }
    memset(&current, 0, sizeof(current));
    memset(&candidate, 0, sizeof(candidate));
    xSemaphoreGive(s_write_lock);
    return err;
}

esp_err_t blind_config_verify_admin_password(const char *password)
{
    if (password == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t password_length;
    esp_err_t err = validate_utf8_string(password, BLIND_ADMIN_PASSWORD_MAX_BYTES + 1,
                                         &password_length);
    if (err != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }
    blind_config_t config;
    err = blind_config_copy(&config);
    if (err != ESP_OK) {
        return err;
    }
    if (config.admin_password_sha256[0] == '\0') {
        return ESP_ERR_INVALID_STATE;
    }

    char candidate_hash[65];
    err = hash_password(password, password_length, candidate_hash);
    if (err != ESP_OK) {
        return err;
    }

    unsigned char difference = 0;
    for (size_t index = 0; index < BLIND_SHA256_HEX_LENGTH; ++index) {
        difference |= (unsigned char)(candidate_hash[index] ^
                                      config.admin_password_sha256[index]);
    }
    memset(candidate_hash, 0, sizeof(candidate_hash));
    return difference == 0 ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t blind_config_save_calibration(uint32_t open_travel_ms, uint32_t close_travel_ms)
{
    if (open_travel_ms == 0 || close_travel_ms == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || s_write_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_write_lock, portMAX_DELAY);
    blind_config_t candidate;
    esp_err_t err = blind_config_copy(&candidate);
    if (err == ESP_OK) {
        candidate.open_travel_ms = open_travel_ms;
        candidate.close_travel_ms = close_travel_ms;
        err = update_config_unlocked(&candidate);
    }
    memset(&candidate, 0, sizeof(candidate));
    xSemaphoreGive(s_write_lock);
    return err;
}

esp_err_t blind_config_load_position(blind_position_state_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(BLIND_CONFIG_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    union {
        blind_position_record_t current;
        blind_legacy_position_record_t legacy;
    } record = {0};
    size_t record_size = sizeof(record);
    err = nvs_get_blob(handle, BLIND_CONFIG_NVS_POSITION_KEY, &record, &record_size);
    if (err != ESP_OK) {
        nvs_close(handle);
        return err;
    }

    if (record_size == sizeof(record.current) &&
        record.current.schema_version == BLIND_POSITION_SCHEMA_VERSION) {
        if (record.current.state.position > 100) {
            nvs_close(handle);
            return ESP_ERR_INVALID_ARG;
        }
        *out = record.current.state;
        out->verified = out->verified && !out->was_moving;
        nvs_close(handle);
        return ESP_OK;
    }

    if (record_size != sizeof(record.legacy)) {
        nvs_close(handle);
        return ESP_ERR_INVALID_SIZE;
    }
    if (record.legacy.schema_version != BLIND_CONFIG_SCHEMA_VERSION) {
        nvs_close(handle);
        return ESP_ERR_INVALID_VERSION;
    }
    if (record.legacy.state.position > 100) {
        nvs_close(handle);
        return ESP_ERR_INVALID_ARG;
    }

    out->position = record.legacy.state.position;
    out->was_moving = record.legacy.state.was_moving;
    out->verified = false;
    memset(&record, 0, sizeof(record));
    record.current.schema_version = BLIND_POSITION_SCHEMA_VERSION;
    record.current.state = *out;
    err = nvs_set_blob(handle, BLIND_CONFIG_NVS_POSITION_KEY,
                       &record.current, sizeof(record.current));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

esp_err_t blind_config_save_position(const blind_position_state_t *state)
{
    if (state == NULL || state->position > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(BLIND_CONFIG_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    blind_position_record_t record = {0};
    record.schema_version = BLIND_POSITION_SCHEMA_VERSION;
    record.state = *state;
    err = nvs_set_blob(handle, BLIND_CONFIG_NVS_POSITION_KEY, &record, sizeof(record));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}
