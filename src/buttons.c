#include "buttons.h"

#include <stdbool.h>
#include <stdint.h>

#include "blind_config.h"
#include "blind_controller.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define BUTTON_SAMPLE_MS 10
#define BUTTON_DEBOUNCE_SAMPLES 3
#define BUTTON_HOLD_US 5000000LL
#define BUTTONS_STACK_SIZE 4096
#define BUTTONS_PRIORITY 6
#define BUTTON_COUNT 2

typedef enum {
    BUTTON_OPEN,
    BUTTON_CLOSE,
} button_index_t;

typedef struct {
    gpio_num_t gpio;
    bool raw_down;
    bool stable_down;
    uint8_t debounce_samples;
    bool press_pending;
} button_state_t;

static const char *TAG = "buttons";

static button_state_t s_buttons[BUTTON_COUNT] = {
    [BUTTON_OPEN] = {.gpio = GPIO_NUM_0},
    [BUTTON_CLOSE] = {.gpio = GPIO_NUM_1},
};
static TaskHandle_t s_buttons_task;
static bool s_chord_active;
static bool s_hold_emitted;
static int64_t s_hold_started_us;

static void post_command(blind_command_type_t type)
{
    const esp_err_t err = blind_controller_post(type, 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Command %d not accepted: %s", type, esp_err_to_name(err));
    }
}

static bool update_debounce(button_state_t *button)
{
    const bool raw_down = gpio_get_level(button->gpio) == 0;
    if (raw_down != button->raw_down) {
        button->raw_down = raw_down;
        button->debounce_samples = 1;
    } else if (button->stable_down != raw_down &&
               button->debounce_samples < BUTTON_DEBOUNCE_SAMPLES) {
        ++button->debounce_samples;
    }

    if (button->stable_down == raw_down ||
        button->debounce_samples < BUTTON_DEBOUNCE_SAMPLES) {
        return false;
    }

    button->stable_down = raw_down;
    return true;
}

static void post_short_press(button_index_t physical_button)
{
    button_index_t logical_button = physical_button;
    if (blind_config_get()->buttons_reversed) {
        logical_button = physical_button == BUTTON_OPEN ? BUTTON_CLOSE : BUTTON_OPEN;
    }

    blind_snapshot_t snapshot;
    blind_controller_get_snapshot(&snapshot);
    if (snapshot.state == BLIND_STATE_OPENING || snapshot.state == BLIND_STATE_CLOSING) {
        post_command(BLIND_CMD_STOP);
    } else {
        post_command(logical_button == BUTTON_OPEN ? BLIND_CMD_OPEN : BLIND_CMD_CLOSE);
    }
}

static void handle_button_edge(button_index_t index)
{
    button_state_t *button = &s_buttons[index];
    if (button->stable_down) {
        blind_snapshot_t snapshot;
        blind_controller_get_snapshot(&snapshot);
        if (snapshot.state == BLIND_STATE_OPENING || snapshot.state == BLIND_STATE_CLOSING) {
            post_command(BLIND_CMD_STOP);
            button->press_pending = false;
        } else {
            button->press_pending = true;
        }
    } else {
        if (!s_chord_active && button->press_pending) {
            post_short_press(index);
        }
        button->press_pending = false;
    }
}

static void update_simultaneous_hold(int64_t now_us)
{
    const bool both_down = s_buttons[BUTTON_OPEN].stable_down &&
                           s_buttons[BUTTON_CLOSE].stable_down;
    if (both_down) {
        if (!s_chord_active) {
            s_chord_active = true;
            s_hold_emitted = false;
            s_hold_started_us = now_us;
            s_buttons[BUTTON_OPEN].press_pending = false;
            s_buttons[BUTTON_CLOSE].press_pending = false;
        }
        if (!s_hold_emitted && now_us - s_hold_started_us >= BUTTON_HOLD_US) {
            post_command(BLIND_CMD_TOGGLE_CALIBRATION);
            s_hold_emitted = true;
        }
        return;
    }

    if (s_chord_active) {
        s_buttons[BUTTON_OPEN].press_pending = false;
        s_buttons[BUTTON_CLOSE].press_pending = false;
        if (!s_buttons[BUTTON_OPEN].stable_down && !s_buttons[BUTTON_CLOSE].stable_down) {
            s_chord_active = false;
            s_hold_emitted = false;
        }
    }
}

static void buttons_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        for (int index = 0; index < BUTTON_COUNT; ++index) {
            if (update_debounce(&s_buttons[index])) {
                handle_button_edge((button_index_t)index);
            }
        }
        update_simultaneous_hold(esp_timer_get_time());
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BUTTON_SAMPLE_MS));
    }
}

esp_err_t buttons_init(void)
{
    if (s_buttons_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const gpio_config_t input_config = {
        .pin_bit_mask = (1ULL << GPIO_NUM_0) | (1ULL << GPIO_NUM_1),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const esp_err_t err = gpio_config(&input_config);
    if (err != ESP_OK) {
        return err;
    }

    for (int index = 0; index < BUTTON_COUNT; ++index) {
        s_buttons[index].raw_down = false;
        s_buttons[index].stable_down = false;
        s_buttons[index].debounce_samples = 0;
        s_buttons[index].press_pending = false;
    }
    s_chord_active = false;
    s_hold_emitted = false;
    s_hold_started_us = 0;

    const BaseType_t created = xTaskCreate(buttons_task, "buttons", BUTTONS_STACK_SIZE, NULL,
                                           BUTTONS_PRIORITY, &s_buttons_task);
    return created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
