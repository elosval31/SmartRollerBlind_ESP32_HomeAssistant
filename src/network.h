#ifndef NETWORK_H
#define NETWORK_H

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t network_init(void);
bool network_station_connected(void);
bool network_setup_ap_active(void);
esp_err_t network_get_station_ip(char *out, size_t out_size);
esp_err_t network_apply_config(void);

#ifdef __cplusplus
}
#endif

#endif
