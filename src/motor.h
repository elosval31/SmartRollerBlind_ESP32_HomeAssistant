#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { MOTOR_STOP, MOTOR_OPEN, MOTOR_CLOSE } motor_motion_t;

esp_err_t motor_init(void);
void motor_stop(void);
esp_err_t motor_move(motor_motion_t motion, uint64_t maximum_duration_us);

#ifdef __cplusplus
}
#endif

#endif
