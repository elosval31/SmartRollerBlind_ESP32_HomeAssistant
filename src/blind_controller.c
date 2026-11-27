#include "blind_controller.h"

#include <stdio.h>
#include <string.h>

#include "blind_config.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "motor.h"
#include "nvs.h"

#define BLIND_CONTROLLER_QUEUE_LENGTH 16
#define BLIND_CONTROLLER_OTA_QUEUE_LENGTH 4
#define BLIND_CONTROLLER_STACK_SIZE 4096
#define BLIND_CONTROLLER_PRIORITY 5
#define BLIND_CONTROLLER_TICK_MS 20
#define BLIND_MANUAL_TIMEOUT_US 120000000LL
#define BLIND_CALIBRATION_TIMEOUT_US 120000000LL
#define BLIND_TIMEOUT_MARGIN_US 2000000LL

typedef struct {
    blind_command_type_t type;
    uint8_t position;
} blind_command_t;

typedef enum {
    OTA_CONTROL_LOCK,
    OTA_CONTROL_UNLOCK
} ota_control_type_t;

typedef struct {
    ota_control_type_t type;
    SemaphoreHandle_t completion;
    esp_err_t *result;
} ota_control_t;

static const char *TAG = "blind_controller";

static QueueHandle_t s_command_queue;
static QueueHandle_t s_ota_control_queue;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_init_signal;
static TaskHandle_t s_controller_task;
static volatile esp_err_t s_init_result;
static blind_snapshot_t s_snapshot;

static bool s_movement_active;
static bool s_timed_movement;
static motor_motion_t s_motion;
static uint8_t s_start_position;
static uint8_t s_target_position;
static uint32_t s_travel_ms;
static int64_t s_started_us;
static uint64_t s_planned_duration_us;
static uint64_t s_maximum_duration_us;
static uint32_t s_calibration_open_ms;
static bool s_ota_lock;

static void refresh_configuration(void);

static void set_ota_lock(bool locked)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ota_lock = locked;
    s_snapshot.ota_locked = locked;
    xSemaphoreGive(s_lock);
}

static blind_snapshot_t snapshot_copy(void)
{
    blind_snapshot_t copy;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    copy = s_snapshot;
    xSemaphoreGive(s_lock);
    return copy;
}

static void set_error(const char *message)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.state = BLIND_STATE_ERROR;
    s_snapshot.calibration_stage = CALIBRATION_NONE;
    snprintf(s_snapshot.last_error, sizeof(s_snapshot.last_error), "%s", message);
    xSemaphoreGive(s_lock);
}

static esp_err_t persist_position(bool was_moving)
{
    const blind_snapshot_t snapshot = snapshot_copy();
    const blind_position_state_t position_state = {
        .position = snapshot.position,
        .was_moving = was_moving,
        .verified = snapshot.position_verified,
    };
    const esp_err_t err = blind_config_save_position(&position_state);
    if (err != ESP_OK) {
        set_error("Position save failed");
    }
    return err;
}

static void update_position_estimate(int64_t now_us)
{
    if (!s_movement_active || !s_timed_movement || s_travel_ms == 0) {
        return;
    }

    int64_t elapsed_us = now_us - s_started_us;
    if (elapsed_us < 0) {
        elapsed_us = 0;
    }
    const uint64_t full_travel_us = (uint64_t)s_travel_ms * 1000ULL;
    const uint32_t change = (uint32_t)((uint64_t)elapsed_us * 100ULL / full_travel_us);
    int position;
    if (s_motion == MOTOR_OPEN) {
        position = (int)s_start_position + (int)change;
        if (position > 100) {
            position = 100;
        }
    } else {
        position = (int)s_start_position - (int)change;
        if (position < 0) {
            position = 0;
        }
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.position = (uint8_t)position;
    xSemaphoreGive(s_lock);
}

static esp_err_t stop_and_persist(void)
{
    const int64_t now_us = esp_timer_get_time();
    const bool interrupted_movement = s_movement_active;
    motor_stop();
    update_position_estimate(now_us);
    s_movement_active = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (interrupted_movement) {
        s_snapshot.position_verified = false;
    }
    s_snapshot.state = BLIND_STATE_IDLE;
    s_snapshot.calibration_stage = CALIBRATION_NONE;
    s_snapshot.last_error[0] = '\0';
    xSemaphoreGive(s_lock);
    return persist_position(false);
}

static esp_err_t finish_movement(void)
{
    motor_stop();
    s_movement_active = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.position = s_target_position;
    s_snapshot.state = BLIND_STATE_IDLE;
    s_snapshot.calibration_stage = CALIBRATION_NONE;
    if (s_target_position == 0 || s_target_position == 100) {
        s_snapshot.position_verified = true;
    }
    s_snapshot.last_error[0] = '\0';
    xSemaphoreGive(s_lock);
    return persist_position(false);
}

static void timeout_movement(void)
{
    const bool was_timed = s_timed_movement;
    motor_stop();
    s_movement_active = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.position_verified = false;
    xSemaphoreGive(s_lock);
    set_error(was_timed ? "Movement timed out" : "Manual move timed out");
}

static void update_movement(void)
{
    if (!s_movement_active) {
        return;
    }

    const int64_t now_us = esp_timer_get_time();
    const uint64_t elapsed_us = (uint64_t)(now_us - s_started_us);
    if (elapsed_us > s_maximum_duration_us) {
        timeout_movement();
    } else if (s_timed_movement && elapsed_us >= s_planned_duration_us) {
        finish_movement();
    } else {
        update_position_estimate(now_us);
    }
}

static esp_err_t start_movement(blind_command_type_t type, uint8_t requested_position)
{
    refresh_configuration();
    blind_snapshot_t snapshot = snapshot_copy();
    if (snapshot.state == BLIND_STATE_CALIBRATING) {
        return ESP_OK;
    }

    if (!snapshot.calibrated && type == BLIND_CMD_SET_POSITION) {
        motor_stop();
        set_error("Blind is not calibrated");
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t target;
    motor_motion_t motion;
    if (type == BLIND_CMD_OPEN) {
        target = 100;
        motion = MOTOR_OPEN;
    } else if (type == BLIND_CMD_CLOSE) {
        target = 0;
        motion = MOTOR_CLOSE;
    } else {
        target = requested_position;
        if (target > snapshot.position) {
            motion = MOTOR_OPEN;
        } else if (target < snapshot.position) {
            motion = MOTOR_CLOSE;
        } else {
            motion = target == 100 ? MOTOR_OPEN : MOTOR_CLOSE;
        }
    }

    if (snapshot.calibrated && target == snapshot.position &&
        (snapshot.position_verified || (target != 0 && target != 100))) {
        return stop_and_persist();
    }

    blind_config_t config;
    esp_err_t config_err = blind_config_copy(&config);
    if (config_err != ESP_OK) {
        motor_stop();
        s_movement_active = false;
        set_error("Configuration unavailable");
        return config_err;
    }
    const bool timed = snapshot.calibrated;
    const uint32_t travel_ms = timed
                                   ? (motion == MOTOR_OPEN ? config.open_travel_ms
                                                           : config.close_travel_ms)
                                   : 0;
    memset(&config, 0, sizeof(config));
    uint64_t planned_duration_us = 0;
    if (timed) {
        const uint32_t distance = target > snapshot.position
                                      ? (uint32_t)(target - snapshot.position)
                                      : (uint32_t)(snapshot.position - target);
        if (distance == 0) {
            planned_duration_us = (uint64_t)travel_ms * 1000ULL;
        } else {
            planned_duration_us = (uint64_t)travel_ms * distance * 10ULL;
        }
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.position_verified = false;
    xSemaphoreGive(s_lock);
    if (persist_position(true) != ESP_OK) {
        motor_stop();
        s_movement_active = false;
        return ESP_FAIL;
    }

    s_timed_movement = timed;
    s_motion = motion;
    s_start_position = snapshot.position;
    s_target_position = target;
    s_travel_ms = travel_ms;
    s_planned_duration_us = planned_duration_us;
    s_maximum_duration_us = timed
                                ? planned_duration_us + planned_duration_us / 4ULL +
                                      BLIND_TIMEOUT_MARGIN_US
                                : BLIND_MANUAL_TIMEOUT_US;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.state = motion == MOTOR_OPEN ? BLIND_STATE_OPENING : BLIND_STATE_CLOSING;
    s_snapshot.calibration_stage = CALIBRATION_NONE;
    s_snapshot.last_error[0] = '\0';
    xSemaphoreGive(s_lock);

    const esp_err_t motor_err = motor_move(motion, s_maximum_duration_us);
    if (motor_err != ESP_OK) {
        s_movement_active = false;
        set_error("Motor start failed");
        return motor_err;
    }
    s_started_us = esp_timer_get_time();
    s_movement_active = true;
    return ESP_OK;
}

static esp_err_t start_calibration_motion(motor_motion_t motion)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.position_verified = false;
    xSemaphoreGive(s_lock);
    if (persist_position(true) != ESP_OK) {
        motor_stop();
        s_movement_active = false;
        return ESP_FAIL;
    }

    const blind_snapshot_t snapshot = snapshot_copy();
    s_timed_movement = false;
    s_motion = motion;
    s_start_position = snapshot.position;
    s_target_position = motion == MOTOR_OPEN ? 100 : 0;
    s_travel_ms = 0;
    s_planned_duration_us = 0;
    s_maximum_duration_us = BLIND_CALIBRATION_TIMEOUT_US;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.state = BLIND_STATE_CALIBRATING;
    s_snapshot.calibration_stage = motion == MOTOR_OPEN ? CALIBRATION_OPENING
                                                        : CALIBRATION_CLOSING;
    s_snapshot.position_verified = false;
    s_snapshot.last_error[0] = '\0';
    xSemaphoreGive(s_lock);

    const esp_err_t motor_err = motor_move(motion, s_maximum_duration_us);
    if (motor_err != ESP_OK) {
        s_movement_active = false;
        set_error("Motor start failed");
        return motor_err;
    }
    s_started_us = esp_timer_get_time();
    s_movement_active = true;
    return ESP_OK;
}

static void finish_calibration_opening(void)
{
    const int64_t now_us = esp_timer_get_time();
    motor_stop();
    s_movement_active = false;

    int64_t elapsed_us = now_us - s_started_us;
    if (elapsed_us < 0) {
        elapsed_us = 0;
    }
    s_calibration_open_ms = (uint32_t)(elapsed_us / 1000LL);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.position = 100;
    s_snapshot.position_verified = true;
    s_snapshot.state = BLIND_STATE_CALIBRATING;
    s_snapshot.calibration_stage = CALIBRATION_READY_CLOSE;
    s_snapshot.last_error[0] = '\0';
    xSemaphoreGive(s_lock);

    if (persist_position(false) == ESP_OK) {
        s_started_us = esp_timer_get_time();
    }
}

static void finish_calibration_closing(void)
{
    const int64_t now_us = esp_timer_get_time();
    motor_stop();
    s_movement_active = false;

    int64_t elapsed_us = now_us - s_started_us;
    if (elapsed_us < 0) {
        elapsed_us = 0;
    }
    const uint32_t close_ms = (uint32_t)(elapsed_us / 1000LL);
    if (s_calibration_open_ms == 0 || close_ms == 0) {
        stop_and_persist();
        set_error("Invalid calibration duration");
        return;
    }

    const blind_position_state_t closed_position = {
        .position = 0,
        .was_moving = false,
        .verified = true,
    };
    esp_err_t err = blind_config_save_position(&closed_position);
    if (err != ESP_OK) {
        set_error("Position save failed");
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.position = 0;
    s_snapshot.position_verified = true;
    xSemaphoreGive(s_lock);

    err = blind_config_save_calibration(s_calibration_open_ms, close_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Calibration save failed: %s", esp_err_to_name(err));
        set_error("Calibration save failed");
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.state = BLIND_STATE_IDLE;
    s_snapshot.calibration_stage = CALIBRATION_NONE;
    s_snapshot.position = 0;
    s_snapshot.calibrated = true;
    s_snapshot.position_verified = true;
    s_snapshot.last_error[0] = '\0';
    xSemaphoreGive(s_lock);
    s_calibration_open_ms = 0;
}

static void handle_calibration_command(blind_command_type_t type)
{
    const blind_snapshot_t snapshot = snapshot_copy();
    switch (snapshot.calibration_stage) {
    case CALIBRATION_READY_OPEN:
        if (type == BLIND_CMD_OPEN) {
            start_calibration_motion(MOTOR_OPEN);
        }
        break;
    case CALIBRATION_OPENING:
        if (type == BLIND_CMD_OPEN) {
            finish_calibration_opening();
        }
        break;
    case CALIBRATION_READY_CLOSE:
        if (type == BLIND_CMD_CLOSE) {
            start_calibration_motion(MOTOR_CLOSE);
        }
        break;
    case CALIBRATION_CLOSING:
        if (type == BLIND_CMD_CLOSE) {
            finish_calibration_closing();
        }
        break;
    default:
        break;
    }
}

static void update_calibration_timeout(void)
{
    const blind_snapshot_t snapshot = snapshot_copy();
    if (snapshot.state != BLIND_STATE_CALIBRATING || s_movement_active) {
        return;
    }

    const int64_t elapsed_us = esp_timer_get_time() - s_started_us;
    if (elapsed_us > BLIND_CALIBRATION_TIMEOUT_US) {
        stop_and_persist();
        set_error("Calibration timed out");
    }
}

static void refresh_configuration(void)
{
    blind_config_t config;
    const esp_err_t err = blind_config_copy(&config);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.calibrated = err == ESP_OK && config.open_travel_ms != 0 &&
                            config.close_travel_ms != 0;
    xSemaphoreGive(s_lock);
    if (err == ESP_OK) {
        memset(&config, 0, sizeof(config));
    }
}

static void handle_command(blind_command_type_t type, uint8_t position)
{
    refresh_configuration();
    if (s_ota_lock && type != BLIND_CMD_STOP && type != BLIND_CMD_CONFIG_CHANGED &&
        type != BLIND_CMD_CANCEL_CALIBRATION) {
        return;
    }

    switch (type) {
    case BLIND_CMD_STOP:
        stop_and_persist();
        break;
    case BLIND_CMD_CONFIG_CHANGED:
        stop_and_persist();
        break;
    case BLIND_CMD_TOGGLE_CALIBRATION:
        if (snapshot_copy().state == BLIND_STATE_CALIBRATING) {
            stop_and_persist();
        } else if (stop_and_persist() == ESP_OK) {
            s_calibration_open_ms = 0;
            s_started_us = esp_timer_get_time();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.state = BLIND_STATE_CALIBRATING;
            s_snapshot.calibration_stage = CALIBRATION_READY_OPEN;
            xSemaphoreGive(s_lock);
        }
        break;
    case BLIND_CMD_CANCEL_CALIBRATION:
        stop_and_persist();
        break;
    case BLIND_CMD_OPEN:
    case BLIND_CMD_CLOSE:
        if (snapshot_copy().state == BLIND_STATE_CALIBRATING) {
            handle_calibration_command(type);
        } else {
            start_movement(type, position);
        }
        break;
    case BLIND_CMD_SET_POSITION:
        start_movement(type, position);
        break;
    default:
        break;
    }
}

static void handle_ota_control(ota_control_t *control)
{
    if (control->type == OTA_CONTROL_LOCK) {
        if (s_ota_lock) {
            *control->result = ESP_ERR_INVALID_STATE;
        } else {
            set_ota_lock(true);
            blind_command_t pending;
            while (xQueueReceive(s_command_queue, &pending, 0) == pdPASS) {
                handle_command(pending.type, pending.position);
            }
            *control->result = stop_and_persist();
            if (*control->result != ESP_OK) {
                set_ota_lock(false);
            }
        }
    } else {
        *control->result = s_ota_lock ? ESP_OK : ESP_ERR_INVALID_STATE;
        if (s_ota_lock) {
            set_ota_lock(false);
        }
    }
    xSemaphoreGive(control->completion);
}

static void controller_task(void *argument)
{
    (void)argument;
    const esp_err_t watchdog_err = esp_task_wdt_add(NULL);
    if (watchdog_err != ESP_OK) {
        motor_stop();
        s_init_result = watchdog_err;
        xSemaphoreGive(s_init_signal);
        vTaskDelete(NULL);
    }

    s_init_result = ESP_OK;
    xSemaphoreGive(s_init_signal);

    for (;;) {
        const esp_err_t reset_err = esp_task_wdt_reset();
        if (reset_err != ESP_OK) {
            motor_stop();
            ESP_LOGE(TAG, "Task watchdog reset failed: %s", esp_err_to_name(reset_err));
            ESP_ERROR_CHECK(reset_err);
        }

        ota_control_t control;
        while (xQueueReceive(s_ota_control_queue, &control, 0) == pdPASS) {
            handle_ota_control(&control);
        }

        blind_command_t command;
        if (xQueueReceive(s_command_queue, &command, pdMS_TO_TICKS(BLIND_CONTROLLER_TICK_MS)) ==
            pdPASS) {
            if (command.type == BLIND_CMD_OPEN || command.type == BLIND_CMD_CLOSE ||
                command.type == BLIND_CMD_SET_POSITION) {
                update_movement();
            }
            handle_command(command.type, command.position);
        }
        update_movement();
        update_calibration_timeout();
    }
}

esp_err_t blind_controller_init(void)
{
    if (s_command_queue != NULL || s_ota_control_queue != NULL || s_controller_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.state = BLIND_STATE_IDLE;
    s_snapshot.calibration_stage = CALIBRATION_NONE;
    s_snapshot.position_verified = false;
    s_movement_active = false;
    s_ota_lock = false;

    const blind_config_t *config = blind_config_get();
    s_snapshot.calibrated = config->open_travel_ms != 0 && config->close_travel_ms != 0;

    blind_position_state_t position_state;
    esp_err_t err = blind_config_load_position(&position_state);
    if (err == ESP_OK) {
        s_snapshot.position = position_state.position;
        s_snapshot.position_verified = position_state.verified && !position_state.was_moving;
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        motor_stop();
        return err;
    }

    s_lock = xSemaphoreCreateMutex();
    s_command_queue = xQueueCreate(BLIND_CONTROLLER_QUEUE_LENGTH, sizeof(blind_command_t));
    s_ota_control_queue = xQueueCreate(BLIND_CONTROLLER_OTA_QUEUE_LENGTH, sizeof(ota_control_t));
    s_init_signal = xSemaphoreCreateBinary();
    if (s_lock == NULL || s_command_queue == NULL || s_ota_control_queue == NULL ||
        s_init_signal == NULL) {
        motor_stop();
        if (s_init_signal != NULL) {
            vSemaphoreDelete(s_init_signal);
            s_init_signal = NULL;
        }
        if (s_ota_control_queue != NULL) {
            vQueueDelete(s_ota_control_queue);
            s_ota_control_queue = NULL;
        }
        if (s_command_queue != NULL) {
            vQueueDelete(s_command_queue);
            s_command_queue = NULL;
        }
        if (s_lock != NULL) {
            vSemaphoreDelete(s_lock);
            s_lock = NULL;
        }
        return ESP_ERR_NO_MEM;
    }

    s_init_result = ESP_FAIL;
    const BaseType_t task_created = xTaskCreate(controller_task, "blind_controller",
                                                BLIND_CONTROLLER_STACK_SIZE, NULL,
                                                BLIND_CONTROLLER_PRIORITY, &s_controller_task);
    if (task_created != pdPASS) {
        motor_stop();
        vSemaphoreDelete(s_init_signal);
        s_init_signal = NULL;
        vQueueDelete(s_ota_control_queue);
        s_ota_control_queue = NULL;
        vQueueDelete(s_command_queue);
        s_command_queue = NULL;
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return ESP_ERR_NO_MEM;
    }

    xSemaphoreTake(s_init_signal, portMAX_DELAY);
    vSemaphoreDelete(s_init_signal);
    s_init_signal = NULL;
    if (s_init_result != ESP_OK) {
        s_controller_task = NULL;
        vQueueDelete(s_ota_control_queue);
        s_ota_control_queue = NULL;
        vQueueDelete(s_command_queue);
        s_command_queue = NULL;
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return s_init_result;
    }

    return ESP_OK;
}

esp_err_t blind_controller_post(blind_command_type_t type, uint8_t position)
{
    if (type < BLIND_CMD_OPEN || type > BLIND_CMD_CONFIG_CHANGED) {
        return ESP_ERR_INVALID_ARG;
    }
    if (type == BLIND_CMD_SET_POSITION && position > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_command_queue == NULL || s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const blind_command_t command = {
        .type = type,
        .position = position,
    };

    refresh_configuration();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_ota_lock && type != BLIND_CMD_STOP && type != BLIND_CMD_CONFIG_CHANGED &&
        type != BLIND_CMD_CANCEL_CALIBRATION) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    if (type == BLIND_CMD_SET_POSITION && !s_snapshot.calibrated) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }

    if (type == BLIND_CMD_STOP || type == BLIND_CMD_CONFIG_CHANGED ||
        type == BLIND_CMD_TOGGLE_CALIBRATION || type == BLIND_CMD_CANCEL_CALIBRATION) {
        xQueueReset(s_command_queue);
    }
    const BaseType_t posted = xQueueSend(s_command_queue, &command, 0);
    xSemaphoreGive(s_lock);
    return posted == pdPASS ? ESP_OK : ESP_ERR_TIMEOUT;
}

static esp_err_t post_ota_control(ota_control_type_t type)
{
    if (s_ota_control_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t result = ESP_FAIL;
    ota_control_t control = {
        .type = type,
        .completion = xSemaphoreCreateBinary(),
        .result = &result,
    };
    if (control.completion == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xQueueSend(s_ota_control_queue, &control, pdMS_TO_TICKS(1000)) != pdPASS) {
        vSemaphoreDelete(control.completion);
        return ESP_ERR_TIMEOUT;
    }

    xSemaphoreTake(control.completion, portMAX_DELAY);
    vSemaphoreDelete(control.completion);
    return result;
}

esp_err_t blind_controller_lock_ota(void)
{
    return post_ota_control(OTA_CONTROL_LOCK);
}

esp_err_t blind_controller_unlock_ota(void)
{
    return post_ota_control(OTA_CONTROL_UNLOCK);
}

void blind_controller_get_snapshot(blind_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_lock == NULL) {
        memset(out, 0, sizeof(*out));
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_snapshot;
    xSemaphoreGive(s_lock);
}
