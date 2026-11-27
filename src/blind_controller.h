#ifndef BLIND_CONTROLLER_H
#define BLIND_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BLIND_STATE_IDLE,
    BLIND_STATE_OPENING,
    BLIND_STATE_CLOSING,
    BLIND_STATE_CALIBRATING,
    BLIND_STATE_ERROR
} blind_state_t;

typedef enum {
    CALIBRATION_NONE,
    CALIBRATION_READY_OPEN,
    CALIBRATION_OPENING,
    CALIBRATION_READY_CLOSE,
    CALIBRATION_CLOSING
} blind_calibration_stage_t;

typedef enum {
    BLIND_CMD_OPEN,
    BLIND_CMD_CLOSE,
    BLIND_CMD_STOP,
    BLIND_CMD_SET_POSITION,
    BLIND_CMD_TOGGLE_CALIBRATION,
    BLIND_CMD_CANCEL_CALIBRATION,
    BLIND_CMD_CONFIG_CHANGED
} blind_command_type_t;

typedef struct {
    blind_state_t state;
    blind_calibration_stage_t calibration_stage;
    uint8_t position;
    bool calibrated;
    bool position_verified;
    bool ota_locked;
    char last_error[48];
} blind_snapshot_t;

esp_err_t blind_controller_init(void);
esp_err_t blind_controller_post(blind_command_type_t type, uint8_t position);
esp_err_t blind_controller_lock_ota(void);
esp_err_t blind_controller_unlock_ota(void);
void blind_controller_get_snapshot(blind_snapshot_t *out);

#ifdef __cplusplus
}
#endif

#endif
