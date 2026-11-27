#ifndef HA_MQTT_H
#define HA_MQTT_H

#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HA_MQTT_STATE_UNAVAILABLE,
    HA_MQTT_STATE_NOT_CONFIGURED,
    HA_MQTT_STATE_WAITING_FOR_WIFI,
    HA_MQTT_STATE_CONNECTING,
    HA_MQTT_STATE_CONNECTED,
    HA_MQTT_STATE_ERROR,
    HA_MQTT_STATE_INVALID_CONFIG
} ha_mqtt_state_t;

typedef struct {
    ha_mqtt_state_t state;
    bool configured;
} ha_mqtt_status_t;

esp_err_t ha_mqtt_init(void);
esp_err_t ha_mqtt_apply_config(void);
void ha_mqtt_get_status(ha_mqtt_status_t *out);

#ifdef __cplusplus
}
#endif

#endif
