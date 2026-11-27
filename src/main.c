#include "blind_config.h"
#include "blind_controller.h"
#include "buttons.h"
#include "ha_mqtt.h"
#include "motor.h"
#include "network.h"
#include "ota_update.h"
#include "web_server.h"

#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

static const char *TAG = "app";

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(blind_config_init());

    err = motor_init();
    if (err != ESP_OK) {
        motor_stop();
        ESP_ERROR_CHECK(err);
    }
    err = blind_controller_init();
    if (err != ESP_OK) {
        motor_stop();
        ESP_ERROR_CHECK(err);
    }
    err = buttons_init();
    if (err != ESP_OK) {
        motor_stop();
        ESP_ERROR_CHECK(err);
    }
    ESP_ERROR_CHECK(ota_confirm_running_app());

    err = network_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Network initialization failed: %s; local controls remain available",
                 esp_err_to_name(err));
    }

    blind_config_t config;
    if (blind_config_copy(&config) == ESP_OK) {
        ESP_LOGI(TAG, "schema=%d device=%s node=%s", BLIND_CONFIG_SCHEMA_VERSION,
                 config.device_name, config.node_id);
    }

    err = ha_mqtt_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MQTT initialization failed: %s; local controls remain available",
                 esp_err_to_name(err));
    }

    err = web_server_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Web server initialization failed: %s; local controls remain available",
                 esp_err_to_name(err));
    }
}
