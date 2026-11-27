#ifndef OTA_UPDATE_H
#define OTA_UPDATE_H

#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t ota_confirm_running_app(void);
esp_err_t ota_update_handle_upload(httpd_req_t *req);

#ifdef __cplusplus
}
#endif

#endif
