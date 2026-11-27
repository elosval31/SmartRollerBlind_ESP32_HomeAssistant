#ifndef BLIND_CONFIG_H
#define BLIND_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLIND_CONFIG_SCHEMA_VERSION 1

typedef struct {
    char wifi_ssid[33];
    char wifi_password[65];
    char mqtt_uri[128];
    char mqtt_username[33];
    char mqtt_password[65];
    char device_name[32];
    char node_id[32];
    char discovery_prefix[32];
    char admin_password_sha256[65];
    uint32_t open_travel_ms;
    uint32_t close_travel_ms;
    bool motor_reversed;
    bool buttons_reversed;
    bool discovery_enabled;
} blind_config_t;

typedef struct {
    uint8_t position;
    bool was_moving;
    bool verified;
} blind_position_state_t;

typedef esp_err_t (*blind_config_modifier_t)(blind_config_t *config, void *context);

esp_err_t blind_config_init(void);
const blind_config_t *blind_config_get(void);
esp_err_t blind_config_copy(blind_config_t *out);
esp_err_t blind_config_update(const blind_config_t *next);
esp_err_t blind_config_modify(blind_config_modifier_t modifier, void *context);
esp_err_t blind_config_set_admin_password(const char *password);
esp_err_t blind_config_provision(const blind_config_t *next, const char *password);
esp_err_t blind_config_verify_admin_password(const char *password);
esp_err_t blind_config_save_calibration(uint32_t open_travel_ms, uint32_t close_travel_ms);
esp_err_t blind_config_load_position(blind_position_state_t *out);
esp_err_t blind_config_save_position(const blind_position_state_t *state);

#ifdef __cplusplus
}
#endif

#endif
