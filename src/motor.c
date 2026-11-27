#include "motor.h"

#include <stdint.h>

#include "blind_config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MOTOR_AIN1_GPIO GPIO_NUM_3
#define MOTOR_AIN2_GPIO GPIO_NUM_4
#define MOTOR_PWMA_GPIO GPIO_NUM_5
#define MOTOR_STBY_GPIO GPIO_NUM_6
#define MOTOR_LEDC_TIMER LEDC_TIMER_0
#define MOTOR_LEDC_CHANNEL LEDC_CHANNEL_0
#define MOTOR_LEDC_RESOLUTION LEDC_TIMER_8_BIT
#define MOTOR_LEDC_FREQUENCY_HZ 20000
#define MOTOR_LEDC_DUTY ((1U << 8) - 1U)
#define MOTOR_SHORT_BRAKE_MS 10
#define MOTOR_DIRECTION_DEAD_TIME_US 150000

static bool s_initialized;
static motor_motion_t s_motion = MOTOR_STOP;
static motor_motion_t s_last_output_motion = MOTOR_STOP;
static int64_t s_brake_started_us;
static esp_timer_handle_t s_deadline_timer;
static int64_t s_deadline_us;
static bool s_deadline_armed;
static portMUX_TYPE s_motor_lock = portMUX_INITIALIZER_UNLOCKED;

static motor_motion_t output_motion(motor_motion_t motion)
{
    if (motion != MOTOR_STOP && blind_config_get()->motor_reversed) {
        return motion == MOTOR_OPEN ? MOTOR_CLOSE : MOTOR_OPEN;
    }
    return motion;
}

static void set_standby(void)
{
    gpio_set_level(MOTOR_STBY_GPIO, 0);
}

static void short_brake(void)
{
    gpio_set_level(MOTOR_AIN1_GPIO, 1);
    gpio_set_level(MOTOR_AIN2_GPIO, 1);
    gpio_set_level(MOTOR_STBY_GPIO, 1);
}

static void drive_output(motor_motion_t motion)
{
    if (motion == MOTOR_OPEN) {
        gpio_set_level(MOTOR_AIN1_GPIO, 1);
        gpio_set_level(MOTOR_AIN2_GPIO, 0);
    } else {
        gpio_set_level(MOTOR_AIN1_GPIO, 0);
        gpio_set_level(MOTOR_AIN2_GPIO, 1);
    }
    gpio_set_level(MOTOR_STBY_GPIO, 1);
}

static void wait_for_direction_dead_time(void)
{
    for (;;) {
        const int64_t elapsed_us = esp_timer_get_time() - s_brake_started_us;
        if (elapsed_us >= MOTOR_DIRECTION_DEAD_TIME_US) {
            return;
        }

        const int64_t remaining_us = MOTOR_DIRECTION_DEAD_TIME_US - elapsed_us;
        const TickType_t delay_ticks = (TickType_t)(
            ((uint64_t)remaining_us * configTICK_RATE_HZ + 999999ULL) / 1000000ULL);
        vTaskDelay(delay_ticks > 0 ? delay_ticks : 1);
    }
}

static void emergency_stop(void)
{
    set_standby();
    gpio_set_level(MOTOR_AIN1_GPIO, 0);
    gpio_set_level(MOTOR_AIN2_GPIO, 0);
    gpio_set_level(MOTOR_PWMA_GPIO, 0);
    s_motion = MOTOR_STOP;
    s_last_output_motion = MOTOR_STOP;
}

static void deadline_callback(void *argument)
{
    (void)argument;
    portENTER_CRITICAL(&s_motor_lock);
    if (s_deadline_armed && esp_timer_get_time() >= s_deadline_us) {
        s_deadline_armed = false;
        emergency_stop();
    }
    portEXIT_CRITICAL(&s_motor_lock);
}

static void disarm_deadline(void)
{
    portENTER_CRITICAL(&s_motor_lock);
    s_deadline_armed = false;
    if (s_deadline_timer != NULL) {
        (void)esp_timer_stop(s_deadline_timer);
    }
    portEXIT_CRITICAL(&s_motor_lock);
}

esp_err_t motor_init(void)
{
    s_initialized = false;
    s_motion = MOTOR_STOP;
    s_last_output_motion = MOTOR_STOP;
    s_brake_started_us = 0;
    s_deadline_armed = false;
    s_deadline_us = 0;

    const gpio_config_t output_config = {
        .pin_bit_mask = (1ULL << MOTOR_AIN1_GPIO) | (1ULL << MOTOR_AIN2_GPIO) |
                        (1ULL << MOTOR_STBY_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&output_config);
    if (err != ESP_OK) {
        emergency_stop();
        return err;
    }
    emergency_stop();

    const ledc_timer_config_t timer_config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = MOTOR_LEDC_RESOLUTION,
        .timer_num = MOTOR_LEDC_TIMER,
        .freq_hz = MOTOR_LEDC_FREQUENCY_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
        .deconfigure = false,
    };
    err = ledc_timer_config(&timer_config);
    if (err != ESP_OK) {
        emergency_stop();
        return err;
    }

    const ledc_channel_config_t channel_config = {
        .gpio_num = MOTOR_PWMA_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = MOTOR_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = MOTOR_LEDC_TIMER,
        .duty = MOTOR_LEDC_DUTY,
        .hpoint = 0,
    };
    err = ledc_channel_config(&channel_config);
    if (err != ESP_OK) {
        emergency_stop();
        return err;
    }

    const esp_timer_create_args_t deadline_config = {
        .callback = deadline_callback,
        .name = "motor_cutoff",
    };
    err = esp_timer_create(&deadline_config, &s_deadline_timer);
    if (err != ESP_OK) {
        emergency_stop();
        return err;
    }

    s_initialized = true;
    return ESP_OK;
}

void motor_stop(void)
{
    if (!s_initialized) {
        return;
    }

    disarm_deadline();

    portENTER_CRITICAL(&s_motor_lock);
    const bool already_stopped = s_motion == MOTOR_STOP;
    portEXIT_CRITICAL(&s_motor_lock);
    if (already_stopped) {
        set_standby();
        return;
    }

    s_brake_started_us = esp_timer_get_time();
    short_brake();
    vTaskDelay(pdMS_TO_TICKS(MOTOR_SHORT_BRAKE_MS));
    set_standby();
    s_motion = MOTOR_STOP;
}

esp_err_t motor_move(motor_motion_t motion, uint64_t maximum_duration_us)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (motion == MOTOR_STOP || maximum_duration_us == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    disarm_deadline();
    const motor_motion_t requested_output = output_motion(motion);
    if (s_last_output_motion != MOTOR_STOP && requested_output != s_last_output_motion) {
        if (s_motion != MOTOR_STOP) {
            s_brake_started_us = esp_timer_get_time();
            short_brake();
        }
        wait_for_direction_dead_time();
    }

    const int64_t now_us = esp_timer_get_time();
    if (maximum_duration_us > (uint64_t)(INT64_MAX - now_us)) {
        portENTER_CRITICAL(&s_motor_lock);
        emergency_stop();
        portEXIT_CRITICAL(&s_motor_lock);
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_motor_lock);
    s_deadline_us = now_us + (int64_t)maximum_duration_us;
    s_deadline_armed = true;
    const esp_err_t err = esp_timer_start_once(s_deadline_timer, maximum_duration_us);
    if (err == ESP_OK) {
        drive_output(requested_output);
        s_last_output_motion = requested_output;
        s_motion = motion;
    } else {
        s_deadline_armed = false;
        emergency_stop();
    }
    portEXIT_CRITICAL(&s_motor_lock);
    return err;
}
