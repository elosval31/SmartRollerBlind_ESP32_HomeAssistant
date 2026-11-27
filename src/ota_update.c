#include "ota_update.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "blind_controller.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define OTA_RECEIVE_BUFFER_SIZE 4096
#define OTA_MAX_RECV_TIMEOUTS 3
#define OTA_REBOOT_DELAY_MS 1000
#define OTA_WORKER_STACK_SIZE 12288
#define OTA_WORKER_PRIORITY (tskIDLE_PRIORITY + 4)

static const char *TAG = "ota_update";
static portMUX_TYPE s_worker_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_worker_active;

static esp_err_t send_json(httpd_req_t *req, const char *status, const char *body)
{
    (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    (void)httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    (void)httpd_resp_set_hdr(req, "Referrer-Policy", "no-referrer");
    (void)httpd_resp_set_status(req, status);
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t send_error(httpd_req_t *req, const char *status, const char *message)
{
    char body[192];
    const int length = snprintf(body, sizeof(body), "{\"error\":\"%s\"}", message);
    if (length < 0 || (size_t)length >= sizeof(body)) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Could not create OTA response");
    }
    return send_json(req, status, body);
}

esp_err_t ota_confirm_running_app(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    esp_ota_img_states_t state;
    esp_err_t err = esp_ota_get_state_partition(running, &state);
    if (err == ESP_ERR_NOT_FOUND) {
        ESP_LOGW(TAG, "Running partition has no OTA state record");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    if (state != ESP_OTA_IMG_PENDING_VERIFY) {
        return ESP_OK;
    }

    err = esp_ota_mark_app_valid_cancel_rollback();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Running application confirmed; rollback cancelled");
    }
    return err;
}

static esp_err_t process_upload(httpd_req_t *req, bool *reboot)
{
    if (req == NULL || reboot == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *reboot = false;
    if (req->content_len == 0) {
        return send_error(req, "400 Bad Request", "A nonempty firmware image is required");
    }

    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (running == NULL || target == NULL || running == target) {
        return send_error(req, "500 Internal Server Error", "No inactive OTA slot is available");
    }
    if (req->content_len > target->size) {
        return send_error(req, "413 Content Too Large", "Firmware exceeds the inactive OTA slot");
    }

    esp_err_t err = blind_controller_lock_ota();
    if (err != ESP_OK) {
        return send_error(req, err == ESP_ERR_INVALID_STATE ? "409 Conflict" :
                          "503 Service Unavailable", "Controller cannot enter OTA mode");
    }

    bool lock_held = true;
    bool ota_active = false;
    esp_ota_handle_t handle = 0;
    const char *response_status = "500 Internal Server Error";
    const char *response_message = "Firmware update failed";

    err = esp_ota_begin(target, req->content_len, &handle);
    ota_active = handle != 0;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Could not begin OTA: %s", esp_err_to_name(err));
        response_status = err == ESP_ERR_OTA_ROLLBACK_INVALID_STATE ? "409 Conflict" :
                          "500 Internal Server Error";
        response_message = err == ESP_ERR_OTA_ROLLBACK_INVALID_STATE ?
                           "Running firmware is not confirmed" : "Could not start firmware update";
        goto fail;
    }

    char buffer[OTA_RECEIVE_BUFFER_SIZE];
    size_t remaining = req->content_len;
    size_t received_total = 0;
    unsigned int timeout_count = 0;
    while (remaining > 0) {
        const size_t requested = remaining < sizeof(buffer) ? remaining : sizeof(buffer);
        const ssize_t received = httpd_req_recv(req, buffer, requested);
        if (received == HTTPD_SOCK_ERR_TIMEOUT) {
            if (++timeout_count > OTA_MAX_RECV_TIMEOUTS) {
                response_status = "408 Request Timeout";
                response_message = "Firmware upload timed out";
                goto fail;
            }
            continue;
        }
        if (received <= 0) {
            response_status = "400 Bad Request";
            response_message = "Firmware upload was interrupted";
            goto fail;
        }
        timeout_count = 0;

        err = esp_ota_write(handle, buffer, (size_t)received);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "OTA write failed: %s", esp_err_to_name(err));
            response_status = err == ESP_ERR_OTA_VALIDATE_FAILED ? "400 Bad Request" :
                              "500 Internal Server Error";
            response_message = err == ESP_ERR_OTA_VALIDATE_FAILED ?
                               "Firmware image is invalid" : "Could not write firmware to flash";
            goto fail;
        }
        received_total += (size_t)received;
        remaining -= (size_t)received;
    }

    if (received_total == 0 || received_total != req->content_len) {
        response_status = "400 Bad Request";
        response_message = "Firmware upload is incomplete";
        goto fail;
    }

    err = esp_ota_end(handle);
    ota_active = false;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OTA validation failed: %s", esp_err_to_name(err));
        response_status = err == ESP_ERR_OTA_VALIDATE_FAILED || err == ESP_ERR_INVALID_ARG ?
                          "400 Bad Request" : "500 Internal Server Error";
        response_message = err == ESP_ERR_OTA_VALIDATE_FAILED || err == ESP_ERR_INVALID_ARG ?
                           "Firmware image is invalid or incomplete" :
                           "Firmware validation failed";
        goto fail;
    }

    err = esp_ota_set_boot_partition(target);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not select OTA boot partition: %s", esp_err_to_name(err));
        response_message = "Could not select the updated firmware";
        goto fail;
    }

    ESP_LOGI(TAG, "Firmware update validated for slot %s (%lu bytes)", target->label,
             (unsigned long)received_total);
    err = send_json(req, "200 OK", "{\"ok\":true,\"rebooting\":true}");
    if (err != ESP_OK) {
        (void)blind_controller_unlock_ota();
        return err;
    }

    lock_held = false;
    *reboot = true;
    return ESP_OK;

fail:
    if (ota_active) {
        err = esp_ota_abort(handle);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "OTA abort failed: %s", esp_err_to_name(err));
        }
    }
    if (lock_held) {
        err = blind_controller_unlock_ota();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Could not release OTA motion lock: %s", esp_err_to_name(err));
        }
    }
    return send_error(req, response_status, response_message);
}


static bool claim_worker(void)
{
    taskENTER_CRITICAL(&s_worker_mux);
    const bool claimed = !s_worker_active;
    if (claimed) {
        s_worker_active = true;
    }
    taskEXIT_CRITICAL(&s_worker_mux);
    return claimed;
}

static void release_worker(void)
{
    taskENTER_CRITICAL(&s_worker_mux);
    s_worker_active = false;
    taskEXIT_CRITICAL(&s_worker_mux);
}

static void complete_async_request(httpd_req_t *req)
{
    const esp_err_t err = httpd_req_async_handler_complete(req);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not complete async OTA request: %s", esp_err_to_name(err));
    }
}

static void ota_upload_worker(void *argument)
{
    httpd_req_t *req = argument;
    bool reboot = false;
    const esp_err_t err = process_upload(req, &reboot);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Async OTA request failed: %s", esp_err_to_name(err));
    }
    complete_async_request(req);

    if (reboot) {
        vTaskDelay(pdMS_TO_TICKS(OTA_REBOOT_DELAY_MS));
        esp_restart();
    }

    release_worker();
    vTaskDelete(NULL);
}

esp_err_t ota_update_handle_upload(httpd_req_t *req)
{
    if (req == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!claim_worker()) {
        return send_error(req, "409 Conflict", "Another OTA upload is already active");
    }

    httpd_req_t *async_req = NULL;
    esp_err_t err = httpd_req_async_handler_begin(req, &async_req);
    if (err != ESP_OK) {
        release_worker();
        return send_error(req, "503 Service Unavailable", "Could not start asynchronous OTA upload");
    }

    const BaseType_t created = xTaskCreate(ota_upload_worker, "ota_upload", OTA_WORKER_STACK_SIZE,
                                           async_req, OTA_WORKER_PRIORITY, NULL);
    if (created != pdPASS) {
        (void)send_error(async_req, "503 Service Unavailable", "Could not start OTA worker");
        complete_async_request(async_req);
        release_worker();
        return ESP_OK;
    }

    return ESP_OK;
}
