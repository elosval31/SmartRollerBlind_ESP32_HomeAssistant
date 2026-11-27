#include "ha_mqtt.h"

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "blind_config.h"
#include "blind_controller.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "mqtt_client.h"
#include "network.h"

#define HA_MQTT_TASK_STACK_SIZE 8192
#define HA_MQTT_TASK_PRIORITY 4
#define HA_MQTT_TICK_MS 50
#define HA_MQTT_POSITION_INTERVAL_US 250000LL
#define HA_MQTT_SESSION_RETRY_US 1000000LL
#define HA_MQTT_CLIENT_RETRY_US 5000000LL
#define HA_MQTT_CLEANUP_TIMEOUT_US 2000000LL
#define HA_MQTT_CLEANUP_ACK_TIMEOUT_US 5000000LL
#define HA_MQTT_CLEANUP_ENQUEUE_RETRY_US 1000000LL
#define HA_MQTT_CLEANUP_MESSAGE_COUNT 4
#define HA_MQTT_CLEANUP_ALL_MESSAGES 0x0fU
#define HA_MQTT_NOTIFY_CONFIGURE (1U << 0)
#define HA_MQTT_NOTIFY_CONNECTED (1U << 1)
#define HA_MQTT_SWITCH_QUEUE_LENGTH 8
#define HA_MQTT_ACK_QUEUE_LENGTH 64
#define HA_MQTT_TOPIC_SIZE 128
#define HA_MQTT_JSON_SIZE 2048

static const char *TAG = "ha_mqtt";

typedef struct {
    char availability[HA_MQTT_TOPIC_SIZE];
    char cover_discovery[HA_MQTT_TOPIC_SIZE];
    char motor_discovery[HA_MQTT_TOPIC_SIZE];
    char buttons_discovery[HA_MQTT_TOPIC_SIZE];
    char cover_command[HA_MQTT_TOPIC_SIZE];
    char position_command[HA_MQTT_TOPIC_SIZE];
    char cover_state[HA_MQTT_TOPIC_SIZE];
    char cover_position[HA_MQTT_TOPIC_SIZE];
    char motor_command[HA_MQTT_TOPIC_SIZE];
    char motor_state[HA_MQTT_TOPIC_SIZE];
    char buttons_command[HA_MQTT_TOPIC_SIZE];
    char buttons_state[HA_MQTT_TOPIC_SIZE];
} ha_mqtt_topics_t;

typedef struct ha_retired_discovery {
    struct ha_retired_discovery *next;
    char broker_uri[sizeof(((blind_config_t *)0)->mqtt_uri)];
    char availability[HA_MQTT_TOPIC_SIZE];
    char cover[HA_MQTT_TOPIC_SIZE];
    char motor[HA_MQTT_TOPIC_SIZE];
    char buttons[HA_MQTT_TOPIC_SIZE];
    esp_mqtt_client_handle_t client;
    int message_ids[HA_MQTT_CLEANUP_MESSAGE_COUNT];
    uint8_t enqueued_mask;
    uint8_t acknowledged_mask;
    bool inflight;
    bool active;
    int64_t retry_at_us;
} ha_retired_discovery_t;

typedef struct {
    esp_mqtt_client_handle_t client;
    int message_id;
    bool acknowledged;
} ha_mqtt_ack_event_t;

typedef enum {
    HA_SWITCH_MOTOR_REVERSED,
    HA_SWITCH_BUTTONS_REVERSED
} ha_switch_t;

typedef struct {
    ha_switch_t switch_id;
    bool enabled;
} ha_switch_work_t;

typedef struct {
    char *data;
    size_t length;
    size_t capacity;
    bool failed;
} ha_json_writer_t;

static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_task;
static QueueHandle_t s_switch_queue;
static QueueHandle_t s_ack_queue;
static esp_mqtt_client_handle_t s_client;
static bool s_connected;
static blind_config_t s_config;
static ha_mqtt_topics_t s_topics;
static ha_retired_discovery_t *s_retired_discovery;
static ha_mqtt_status_t s_status;

static void notify_task(uint32_t bits)
{
    if (s_task != NULL) {
        (void)xTaskNotify(s_task, bits, eSetBits);
    }
}

static void set_state(ha_mqtt_state_t state)
{
    portENTER_CRITICAL(&s_state_lock);
    s_status.state = state;
    portEXIT_CRITICAL(&s_state_lock);
}

static bool is_current_client(esp_mqtt_client_handle_t client)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool current = client != NULL && client == s_client;
    portEXIT_CRITICAL(&s_state_lock);
    return current;
}

static bool client_connected(esp_mqtt_client_handle_t client)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool connected = client != NULL && client == s_client && s_connected;
    portEXIT_CRITICAL(&s_state_lock);
    return connected;
}

static bool topic_matches(const esp_mqtt_event_t *event, const char *topic)
{
    const size_t length = strlen(topic);
    return event->topic_len >= 0 && (size_t)event->topic_len == length &&
           memcmp(event->topic, topic, length) == 0;
}

static bool payload_equals(const esp_mqtt_event_t *event, const char *payload)
{
    const size_t length = strlen(payload);
    return event->data_len >= 0 && (size_t)event->data_len == length &&
           memcmp(event->data, payload, length) == 0;
}

static bool parse_position(const esp_mqtt_event_t *event, uint8_t *position)
{
    if (event->data_len <= 0 || event->data_len > 3) {
        return false;
    }
    unsigned int value = 0;
    for (int index = 0; index < event->data_len; ++index) {
        const char digit = event->data[index];
        if (digit < '0' || digit > '9') {
            return false;
        }
        value = value * 10U + (unsigned int)(digit - '0');
    }
    if (value > 100) {
        return false;
    }
    *position = (uint8_t)value;
    return true;
}

static void queue_switch(ha_switch_t switch_id, bool enabled)
{
    const ha_switch_work_t work = {
        .switch_id = switch_id,
        .enabled = enabled,
    };
    if (s_switch_queue == NULL || xQueueSend(s_switch_queue, &work, 0) != pdPASS) {
        ESP_LOGW(TAG, "Switch command queue is full");
    }
}

static void handle_cover_data(const esp_mqtt_event_t *event)
{
    if (event->current_data_offset != 0 || event->data_len != event->total_data_len) {
        ESP_LOGW(TAG, "Fragmented MQTT commands are rejected");
        return;
    }

    esp_err_t err = ESP_ERR_INVALID_ARG;
    if (topic_matches(event, s_topics.cover_command)) {
        if (payload_equals(event, "OPEN")) {
            err = blind_controller_post(BLIND_CMD_OPEN, 0);
        } else if (payload_equals(event, "CLOSE")) {
            err = blind_controller_post(BLIND_CMD_CLOSE, 0);
        } else if (payload_equals(event, "STOP")) {
            err = blind_controller_post(BLIND_CMD_STOP, 0);
        }
    } else if (topic_matches(event, s_topics.position_command)) {
        uint8_t position;
        if (parse_position(event, &position)) {
            err = blind_controller_post(BLIND_CMD_SET_POSITION, position);
        }
    } else if (topic_matches(event, s_topics.motor_command)) {
        if (payload_equals(event, "ON")) {
            queue_switch(HA_SWITCH_MOTOR_REVERSED, true);
            return;
        }
        if (payload_equals(event, "OFF")) {
            queue_switch(HA_SWITCH_MOTOR_REVERSED, false);
            return;
        }
    } else if (topic_matches(event, s_topics.buttons_command)) {
        if (payload_equals(event, "ON")) {
            queue_switch(HA_SWITCH_BUTTONS_REVERSED, true);
            return;
        }
        if (payload_equals(event, "OFF")) {
            queue_switch(HA_SWITCH_BUTTONS_REVERSED, false);
            return;
        }
    }

    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "Controller rejected an uncalibrated, locked, or unavailable command");
    } else if (err == ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "Controller command queue is full");
    } else if (err != ESP_OK && err != ESP_ERR_INVALID_ARG) {
        ESP_LOGW(TAG, "Controller command failed: %s", esp_err_to_name(err));
    }
}

static void forward_ack_event(const esp_mqtt_event_t *event, bool acknowledged)
{
    const ha_mqtt_ack_event_t acknowledgement = {
        .client = event->client,
        .message_id = event->msg_id,
        .acknowledged = acknowledged,
    };
    if (s_ack_queue == NULL || xQueueSend(s_ack_queue, &acknowledgement, 0) != pdPASS) {
        ESP_LOGW(TAG, "MQTT acknowledgment queue is full; cleanup will be retried");
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t event_base, int32_t event_id,
                               void *event_data)
{
    (void)handler_args;
    (void)event_base;
    esp_mqtt_event_t *event = event_data;
    if (event == NULL || !is_current_client(event->client)) {
        return;
    }

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        portENTER_CRITICAL(&s_state_lock);
        if (event->client == s_client) {
            s_connected = true;
            s_status.state = HA_MQTT_STATE_CONNECTED;
        }
        portEXIT_CRITICAL(&s_state_lock);
        ESP_LOGI(TAG, "Broker connected");
        notify_task(HA_MQTT_NOTIFY_CONNECTED);
        break;
    case MQTT_EVENT_DISCONNECTED:
        portENTER_CRITICAL(&s_state_lock);
        if (event->client == s_client) {
            s_connected = false;
            s_status.state = HA_MQTT_STATE_CONNECTING;
        }
        portEXIT_CRITICAL(&s_state_lock);
        ESP_LOGW(TAG, "Broker disconnected");
        break;
    case MQTT_EVENT_BEFORE_CONNECT:
        set_state(HA_MQTT_STATE_CONNECTING);
        break;
    case MQTT_EVENT_ERROR:
        portENTER_CRITICAL(&s_state_lock);
        if (event->client == s_client) {
            s_connected = false;
            s_status.state = HA_MQTT_STATE_ERROR;
        }
        portEXIT_CRITICAL(&s_state_lock);
        ESP_LOGW(TAG, "Broker connection error");
        break;
    case MQTT_EVENT_PUBLISHED:
        forward_ack_event(event, true);
        break;
    case MQTT_EVENT_DELETED:
        forward_ack_event(event, false);
        break;
    case MQTT_EVENT_DATA:
        if (client_connected(event->client)) {
            handle_cover_data(event);
        }
        break;
    default:
        break;
    }
}

static bool valid_topic_component(const char *value)
{
    if (value[0] == '\0') {
        return false;
    }
    for (const unsigned char *cursor = (const unsigned char *)value; *cursor != '\0'; ++cursor) {
        if (*cursor <= 0x20 || *cursor == '/' || *cursor == '+' || *cursor == '#') {
            return false;
        }
    }
    return true;
}

static bool format_topic(char *output, size_t capacity, const char *format, const char *first,
                         const char *second, const char *third)
{
    const int length = snprintf(output, capacity, format, first, second, third);
    return length >= 0 && (size_t)length < capacity;
}

static bool build_topics(const blind_config_t *config, ha_mqtt_topics_t *topics)
{
    if (!valid_topic_component(config->node_id) || !valid_topic_component(config->discovery_prefix)) {
        return false;
    }

    memset(topics, 0, sizeof(*topics));
    const char *node = config->node_id;
    const char *prefix = config->discovery_prefix;
    return format_topic(topics->availability, sizeof(topics->availability), "%s/availability", node,
                        NULL, NULL) &&
           format_topic(topics->cover_discovery, sizeof(topics->cover_discovery),
                        "%s/cover/%s/config", prefix, node, NULL) &&
           format_topic(topics->motor_discovery, sizeof(topics->motor_discovery),
                        "%s/switch/%s/motor_reverse/config", prefix, node, NULL) &&
           format_topic(topics->buttons_discovery, sizeof(topics->buttons_discovery),
                        "%s/switch/%s/button_swap/config", prefix, node, NULL) &&
           format_topic(topics->cover_command, sizeof(topics->cover_command), "%s/cover/command",
                        node, NULL, NULL) &&
           format_topic(topics->position_command, sizeof(topics->position_command),
                        "%s/cover/set_position", node, NULL, NULL) &&
           format_topic(topics->cover_state, sizeof(topics->cover_state), "%s/cover/state", node,
                        NULL, NULL) &&
           format_topic(topics->cover_position, sizeof(topics->cover_position), "%s/cover/position",
                        node, NULL, NULL) &&
           format_topic(topics->motor_command, sizeof(topics->motor_command),
                        "%s/switch/motor_reverse/command", node, NULL, NULL) &&
           format_topic(topics->motor_state, sizeof(topics->motor_state),
                        "%s/switch/motor_reverse/state", node, NULL, NULL) &&
           format_topic(topics->buttons_command, sizeof(topics->buttons_command),
                        "%s/switch/button_swap/command", node, NULL, NULL) &&
           format_topic(topics->buttons_state, sizeof(topics->buttons_state),
                        "%s/switch/button_swap/state", node, NULL, NULL);
}

static void writer_printf(ha_json_writer_t *writer, const char *format, ...)
{
    if (writer->failed) {
        return;
    }
    va_list arguments;
    va_start(arguments, format);
    const int written = vsnprintf(writer->data + writer->length, writer->capacity - writer->length,
                                  format, arguments);
    va_end(arguments);
    if (written < 0 || (size_t)written >= writer->capacity - writer->length) {
        writer->failed = true;
        return;
    }
    writer->length += (size_t)written;
}

static void writer_string(ha_json_writer_t *writer, const char *value)
{
    writer_printf(writer, "\"");
    for (const unsigned char *cursor = (const unsigned char *)value; *cursor != '\0'; ++cursor) {
        switch (*cursor) {
        case '\"':
            writer_printf(writer, "\\\"");
            break;
        case '\\':
            writer_printf(writer, "\\\\");
            break;
        case '\b':
            writer_printf(writer, "\\b");
            break;
        case '\f':
            writer_printf(writer, "\\f");
            break;
        case '\n':
            writer_printf(writer, "\\n");
            break;
        case '\r':
            writer_printf(writer, "\\r");
            break;
        case '\t':
            writer_printf(writer, "\\t");
            break;
        default:
            if (*cursor < 0x20) {
                writer_printf(writer, "\\u%04x", (unsigned int)*cursor);
            } else {
                writer_printf(writer, "%c", *cursor);
            }
            break;
        }
    }
    writer_printf(writer, "\"");
}

static void writer_device(ha_json_writer_t *writer, const blind_config_t *config)
{
    const esp_app_desc_t *application = esp_app_get_description();
    writer_printf(writer, ",\"device\":{\"name\":");
    writer_string(writer, config->device_name[0] == '\0' ? "Smart Blind" : config->device_name);
    writer_printf(writer, ",\"identifiers\":[");
    writer_string(writer, config->node_id);
    writer_printf(writer, "],\"model\":\"ESP32-C3 Smart Roller Blind\",\"sw_version\":");
    writer_string(writer, application == NULL ? "unknown" : application->version);
    writer_printf(writer, "}");
}

static void writer_unique_id(ha_json_writer_t *writer, const blind_config_t *config,
                             const char *suffix)
{
    char unique_id[80];
    const int length = snprintf(unique_id, sizeof(unique_id), "%s_%s", config->node_id, suffix);
    if (length < 0 || (size_t)length >= sizeof(unique_id)) {
        writer->failed = true;
        return;
    }
    writer_string(writer, unique_id);
}

static bool publish_payload(esp_mqtt_client_handle_t client, const char *topic, const char *payload,
                            int length, int qos, int retain)
{
    return esp_mqtt_client_enqueue(client, topic, payload, length, qos, retain, true) >= 0;
}

static bool publish_cover_discovery(esp_mqtt_client_handle_t client, const blind_config_t *config,
                                    const ha_mqtt_topics_t *topics)
{
    char payload[HA_MQTT_JSON_SIZE] = {0};
    ha_json_writer_t writer = {.data = payload, .capacity = sizeof(payload)};
    writer_printf(&writer, "{\"name\":\"Roller Blind\",\"unique_id\":");
    writer_unique_id(&writer, config, "cover");
    writer_printf(&writer, ",\"command_topic\":");
    writer_string(&writer, topics->cover_command);
    writer_printf(&writer, ",\"set_position_topic\":");
    writer_string(&writer, topics->position_command);
    writer_printf(&writer, ",\"state_topic\":");
    writer_string(&writer, topics->cover_state);
    writer_printf(&writer, ",\"position_topic\":");
    writer_string(&writer, topics->cover_position);
    writer_printf(&writer, ",\"availability_topic\":");
    writer_string(&writer, topics->availability);
    writer_printf(&writer,
                  ",\"payload_open\":\"OPEN\",\"payload_close\":\"CLOSE\",\"payload_stop\":\"STOP\","
                  "\"state_opening\":\"opening\",\"state_closing\":\"closing\",\"state_open\":\"open\","
                  "\"state_closed\":\"closed\",\"state_stopped\":\"stopped\",\"position_open\":100,"
                  "\"position_closed\":0,\"payload_available\":\"online\","
                  "\"payload_not_available\":\"offline\"");
    writer_device(&writer, config);
    writer_printf(&writer, "}");
    return !writer.failed && publish_payload(client, topics->cover_discovery, payload,
                                             (int)writer.length, 1, 1);
}

static bool publish_switch_discovery(esp_mqtt_client_handle_t client, const blind_config_t *config,
                                     const ha_mqtt_topics_t *topics, ha_switch_t switch_id)
{
    const bool motor = switch_id == HA_SWITCH_MOTOR_REVERSED;
    const char *name = motor ? "Motor reverse" : "Button swap";
    const char *suffix = motor ? "motor_reverse" : "button_swap";
    const char *discovery = motor ? topics->motor_discovery : topics->buttons_discovery;
    const char *command = motor ? topics->motor_command : topics->buttons_command;
    const char *state = motor ? topics->motor_state : topics->buttons_state;

    char payload[HA_MQTT_JSON_SIZE] = {0};
    ha_json_writer_t writer = {.data = payload, .capacity = sizeof(payload)};
    writer_printf(&writer, "{\"name\":");
    writer_string(&writer, name);
    writer_printf(&writer, ",\"unique_id\":");
    writer_unique_id(&writer, config, suffix);
    writer_printf(&writer, ",\"command_topic\":");
    writer_string(&writer, command);
    writer_printf(&writer, ",\"state_topic\":");
    writer_string(&writer, state);
    writer_printf(&writer, ",\"availability_topic\":");
    writer_string(&writer, topics->availability);
    writer_printf(&writer,
                  ",\"payload_on\":\"ON\",\"payload_off\":\"OFF\",\"state_on\":\"ON\","
                  "\"state_off\":\"OFF\",\"payload_available\":\"online\","
                  "\"payload_not_available\":\"offline\",\"entity_category\":\"config\"");
    writer_device(&writer, config);
    writer_printf(&writer, "}");
    return !writer.failed && publish_payload(client, discovery, payload, (int)writer.length, 1, 1);
}

static bool clear_discovery_values(esp_mqtt_client_handle_t client, const char *cover,
                                   const char *motor, const char *buttons)
{
    bool ok = publish_payload(client, cover, NULL, 0, 1, 1);
    if (!publish_payload(client, motor, NULL, 0, 1, 1)) {
        ok = false;
    }
    if (!publish_payload(client, buttons, NULL, 0, 1, 1)) {
        ok = false;
    }
    return ok;
}

static bool clear_discovery(esp_mqtt_client_handle_t client, const ha_mqtt_topics_t *topics)
{
    return clear_discovery_values(client, topics->cover_discovery, topics->motor_discovery,
                                  topics->buttons_discovery);
}

static void reset_retired_attempt(ha_retired_discovery_t *retired)
{
    retired->client = NULL;
    retired->enqueued_mask = 0;
    retired->acknowledged_mask = 0;
    retired->inflight = false;
    retired->retry_at_us = 0;
    for (size_t index = 0; index < HA_MQTT_CLEANUP_MESSAGE_COUNT; ++index) {
        retired->message_ids[index] = -1;
    }
}

static void suspend_active_retired(const blind_config_t *config, const ha_mqtt_topics_t *topics)
{
    for (ha_retired_discovery_t *retired = s_retired_discovery; retired != NULL;
         retired = retired->next) {
        if (strcmp(retired->broker_uri, config->mqtt_uri) == 0 &&
            strcmp(retired->cover, topics->cover_discovery) == 0) {
            reset_retired_attempt(retired);
            retired->active = true;
        }
    }
}

static bool queue_retired_cleanup(esp_mqtt_client_handle_t client, const blind_config_t *config,
                                  int64_t now_us)
{
    bool complete = true;
    for (ha_retired_discovery_t *retired = s_retired_discovery; retired != NULL;
         retired = retired->next) {
        if (strcmp(retired->broker_uri, config->mqtt_uri) != 0) {
            continue;
        }
        if (retired->active) {
            continue;
        }
        if (retired->inflight) {
            if (retired->enqueued_mask != HA_MQTT_CLEANUP_ALL_MESSAGES &&
                now_us >= retired->retry_at_us) {
                reset_retired_attempt(retired);
            } else {
                if (retired->enqueued_mask != HA_MQTT_CLEANUP_ALL_MESSAGES) {
                    complete = false;
                }
                continue;
            }
        }
        if (now_us < retired->retry_at_us) {
            complete = false;
            continue;
        }

        reset_retired_attempt(retired);
        const char *const topics[HA_MQTT_CLEANUP_MESSAGE_COUNT] = {
            retired->cover, retired->motor, retired->buttons, retired->availability
        };
        const char *const payloads[HA_MQTT_CLEANUP_MESSAGE_COUNT] = {
            NULL, NULL, NULL, "offline"
        };
        for (size_t index = 0; index < HA_MQTT_CLEANUP_MESSAGE_COUNT; ++index) {
            const int message_id = esp_mqtt_client_enqueue(client, topics[index], payloads[index],
                                                           0, 1, 1, true);
            if (message_id > 0) {
                retired->message_ids[index] = message_id;
                retired->enqueued_mask |= (uint8_t)(1U << index);
            }
        }
        retired->inflight = retired->enqueued_mask != 0;
        retired->client = retired->inflight ? client : NULL;
        retired->retry_at_us = now_us +
                               (retired->enqueued_mask == HA_MQTT_CLEANUP_ALL_MESSAGES
                                    ? HA_MQTT_CLEANUP_ACK_TIMEOUT_US
                                    : HA_MQTT_CLEANUP_ENQUEUE_RETRY_US);
        if (retired->enqueued_mask != HA_MQTT_CLEANUP_ALL_MESSAGES) {
            complete = false;
        }
    }
    return complete;
}

static void process_retired_ack_events(void)
{
    ha_mqtt_ack_event_t event;
    while (s_ack_queue != NULL && xQueueReceive(s_ack_queue, &event, 0) == pdPASS) {
        for (ha_retired_discovery_t *retired = s_retired_discovery; retired != NULL;
             retired = retired->next) {
            if (retired->active || !retired->inflight || retired->client != event.client) {
                continue;
            }
            for (size_t index = 0; index < HA_MQTT_CLEANUP_MESSAGE_COUNT; ++index) {
                const uint8_t bit = (uint8_t)(1U << index);
                if ((retired->enqueued_mask & bit) == 0 ||
                    retired->message_ids[index] != event.message_id) {
                    continue;
                }
                if (event.acknowledged) {
                    retired->acknowledged_mask |= bit;
                } else {
                    reset_retired_attempt(retired);
                }
                break;
            }
        }
    }
}

static void free_acknowledged_retired(void)
{
    ha_retired_discovery_t **link = &s_retired_discovery;
    while (*link != NULL) {
        ha_retired_discovery_t *retired = *link;
        if (retired->active || !retired->inflight ||
            retired->enqueued_mask != HA_MQTT_CLEANUP_ALL_MESSAGES ||
            retired->acknowledged_mask != HA_MQTT_CLEANUP_ALL_MESSAGES) {
            link = &retired->next;
            continue;
        }
        *link = retired->next;
        memset(retired, 0, sizeof(*retired));
        free(retired);
    }
}

static bool retired_cleanup_needs_retry(esp_mqtt_client_handle_t client,
                                        const blind_config_t *config, int64_t now_us)
{
    const bool outbox_empty = esp_mqtt_client_get_outbox_size(client) == 0;
    bool needs_retry = false;
    for (ha_retired_discovery_t *retired = s_retired_discovery; retired != NULL;
         retired = retired->next) {
        if (strcmp(retired->broker_uri, config->mqtt_uri) != 0 || retired->active) {
            continue;
        }
        if (!retired->inflight) {
            needs_retry = true;
            continue;
        }
        if (retired->enqueued_mask != HA_MQTT_CLEANUP_ALL_MESSAGES) {
            needs_retry = true;
        }
        if (outbox_empty || now_us >= retired->retry_at_us) {
            reset_retired_attempt(retired);
            needs_retry = true;
        }
    }
    return needs_retry;
}

static bool retired_cleanup_complete(const blind_config_t *config)
{
    for (const ha_retired_discovery_t *retired = s_retired_discovery; retired != NULL;
         retired = retired->next) {
        if (strcmp(retired->broker_uri, config->mqtt_uri) == 0) {
            return false;
        }
    }
    return true;
}

static void reset_retired_client(esp_mqtt_client_handle_t client)
{
    for (ha_retired_discovery_t *retired = s_retired_discovery; retired != NULL;
         retired = retired->next) {
        if (retired->client == client) {
            reset_retired_attempt(retired);
        }
    }
}

static void drain_retired_ack_events(void)
{
    ha_mqtt_ack_event_t event;
    while (s_ack_queue != NULL && xQueueReceive(s_ack_queue, &event, 0) == pdPASS) {
    }
}

static esp_err_t reserve_retired_discovery(const ha_mqtt_topics_t *topics,
                                           const blind_config_t *config,
                                           ha_retired_discovery_t **reservation)
{
    *reservation = NULL;
    if (topics->cover_discovery[0] == '\0') {
        return ESP_OK;
    }
    for (ha_retired_discovery_t *retired = s_retired_discovery; retired != NULL;
         retired = retired->next) {
        if (strcmp(retired->broker_uri, config->mqtt_uri) == 0 &&
            strcmp(retired->cover, topics->cover_discovery) == 0) {
            reset_retired_attempt(retired);
            retired->active = false;
            return ESP_OK;
        }
    }

    ha_retired_discovery_t *retired = calloc(1, sizeof(*retired));
    if (retired == NULL) {
        return ESP_ERR_NO_MEM;
    }
    snprintf(retired->broker_uri, sizeof(retired->broker_uri), "%s", config->mqtt_uri);
    snprintf(retired->availability, sizeof(retired->availability), "%s", topics->availability);
    snprintf(retired->cover, sizeof(retired->cover), "%s", topics->cover_discovery);
    snprintf(retired->motor, sizeof(retired->motor), "%s", topics->motor_discovery);
    snprintf(retired->buttons, sizeof(retired->buttons), "%s", topics->buttons_discovery);
    *reservation = retired;
    return ESP_OK;
}

static void keep_retired_discovery(ha_retired_discovery_t *reservation)
{
    if (reservation == NULL) {
        return;
    }
    reservation->next = s_retired_discovery;
    s_retired_discovery = reservation;
}

static void discard_retired_reservation(ha_retired_discovery_t *reservation)
{
    if (reservation != NULL) {
        memset(reservation, 0, sizeof(*reservation));
        free(reservation);
    }
}

static bool publish_availability(esp_mqtt_client_handle_t client, const ha_mqtt_topics_t *topics,
                                 const char *state)
{
    return publish_payload(client, topics->availability, state, 0, 1, 1);
}

static const char *cover_state(const blind_snapshot_t *snapshot)
{
    switch (snapshot->state) {
    case BLIND_STATE_OPENING:
        return "opening";
    case BLIND_STATE_CLOSING:
        return "closing";
    case BLIND_STATE_IDLE:
        if (snapshot->position == 0) {
            return "closed";
        }
        if (snapshot->position == 100) {
            return "open";
        }
        return "stopped";
    default:
        return "stopped";
    }
}

static bool publish_cover_state(esp_mqtt_client_handle_t client, const ha_mqtt_topics_t *topics,
                                const blind_snapshot_t *snapshot)
{
    char position[4];
    const int length = snprintf(position, sizeof(position), "%u", (unsigned int)snapshot->position);
    if (length < 0 || (size_t)length >= sizeof(position)) {
        return false;
    }
    bool ok = publish_payload(client, topics->cover_state, cover_state(snapshot), 0, 0, 1);
    if (!publish_payload(client, topics->cover_position, position, length, 0, 1)) {
        ok = false;
    }
    return ok;
}

static bool publish_switch_states(esp_mqtt_client_handle_t client, const ha_mqtt_topics_t *topics,
                                  const blind_config_t *config)
{
    bool ok = publish_payload(client, topics->motor_state, config->motor_reversed ? "ON" : "OFF",
                              0, 0, 1);
    if (!publish_payload(client, topics->buttons_state, config->buttons_reversed ? "ON" : "OFF",
                         0, 0, 1)) {
        ok = false;
    }
    return ok;
}

static bool subscribe_topic(esp_mqtt_client_handle_t client, const char *topic)
{
    return esp_mqtt_client_subscribe(client, topic, 1) >= 0;
}

static bool establish_session(esp_mqtt_client_handle_t client, const blind_config_t *config,
                              const ha_mqtt_topics_t *topics)
{
    bool ok = subscribe_topic(client, topics->cover_command);
    if (!subscribe_topic(client, topics->position_command)) {
        ok = false;
    }
    if (!subscribe_topic(client, topics->motor_command)) {
        ok = false;
    }
    if (!subscribe_topic(client, topics->buttons_command)) {
        ok = false;
    }

    if (!queue_retired_cleanup(client, config, esp_timer_get_time())) {
        ok = false;
    }
    if (config->discovery_enabled) {
        if (!publish_cover_discovery(client, config, topics)) {
            ok = false;
        }
        if (!publish_switch_discovery(client, config, topics, HA_SWITCH_MOTOR_REVERSED)) {
            ok = false;
        }
        if (!publish_switch_discovery(client, config, topics, HA_SWITCH_BUTTONS_REVERSED)) {
            ok = false;
        }
    } else if (!clear_discovery(client, topics)) {
        ok = false;
    }
    if (!publish_availability(client, topics, "online")) {
        ok = false;
    }
    return ok;
}

static void detach_client(void)
{
    portENTER_CRITICAL(&s_state_lock);
    s_client = NULL;
    s_connected = false;
    portEXIT_CRITICAL(&s_state_lock);
}

static bool destroy_client(bool clean_discovery)
{
    portENTER_CRITICAL(&s_state_lock);
    esp_mqtt_client_handle_t client = s_client;
    const bool connected = client != NULL && s_connected;
    portEXIT_CRITICAL(&s_state_lock);
    if (client == NULL) {
        return !clean_discovery || retired_cleanup_complete(&s_config);
    }

    bool cleaned = !clean_discovery;
    if (clean_discovery && connected) {
        const int64_t deadline = esp_timer_get_time() + HA_MQTT_CLEANUP_TIMEOUT_US;
        for (;;) {
            process_retired_ack_events();
            free_acknowledged_retired();
            if (retired_cleanup_complete(&s_config)) {
                cleaned = true;
                break;
            }
            const int64_t now = esp_timer_get_time();
            if (now >= deadline) {
                break;
            }
            (void)queue_retired_cleanup(client, &s_config, now);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        cleaned = retired_cleanup_complete(&s_config);
        if (!cleaned) {
            ESP_LOGW(TAG, "Retained cleanup was not fully acknowledged before disconnect");
        }
    }

    reset_retired_client(client);
    detach_client();
    const esp_err_t stop_err = esp_mqtt_client_stop(client);
    const esp_err_t destroy_err = esp_mqtt_client_destroy(client);
    drain_retired_ack_events();
    if (stop_err != ESP_OK) {
        ESP_LOGW(TAG, "Broker client stop failed: %s", esp_err_to_name(stop_err));
    }
    if (destroy_err != ESP_OK) {
        ESP_LOGW(TAG, "Broker client destroy failed: %s", esp_err_to_name(destroy_err));
    }
    return cleaned;
}

static esp_err_t start_client(void)
{
    if (!build_topics(&s_config, &s_topics)) {
        set_state(HA_MQTT_STATE_INVALID_CONFIG);
        return ESP_ERR_INVALID_ARG;
    }
    suspend_active_retired(&s_config, &s_topics);

    const esp_mqtt_client_config_t configuration = {
        .broker.address.uri = s_config.mqtt_uri,
        .credentials.client_id = s_config.node_id,
        .credentials.username = s_config.mqtt_username[0] == '\0' ? NULL : s_config.mqtt_username,
        .credentials.authentication.password =
            s_config.mqtt_password[0] == '\0' ? NULL : s_config.mqtt_password,
        .session.last_will.topic = s_topics.availability,
        .session.last_will.msg = "offline",
        .session.last_will.msg_len = 0,
        .session.last_will.qos = 1,
        .session.last_will.retain = 1,
        .session.disable_clean_session = false,
        .session.keepalive = 30,
        .network.reconnect_timeout_ms = 5000,
        .network.timeout_ms = 5000,
        .buffer.size = 2048,
        .buffer.out_size = 2048,
    };

    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&configuration);
    if (client == NULL) {
        set_state(HA_MQTT_STATE_ERROR);
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_state_lock);
        s_client = client;
        s_connected = false;
        s_status.state = HA_MQTT_STATE_CONNECTING;
        portEXIT_CRITICAL(&s_state_lock);
        err = esp_mqtt_client_start(client);
        if (err != ESP_OK) {
            detach_client();
        }
    }
    if (err != ESP_OK) {
        (void)esp_mqtt_client_destroy(client);
        set_state(HA_MQTT_STATE_ERROR);
        return err;
    }
    return ESP_OK;
}

static esp_err_t apply_switch_change(blind_config_t *config, void *context)
{
    const ha_switch_work_t *work = context;
    if (work->switch_id == HA_SWITCH_MOTOR_REVERSED) {
        config->motor_reversed = work->enabled;
    } else {
        config->buttons_reversed = work->enabled;
    }
    return ESP_OK;
}

static void process_switch_work(void)
{
    ha_switch_work_t work;
    while (s_switch_queue != NULL && xQueueReceive(s_switch_queue, &work, 0) == pdPASS) {
        esp_err_t err = blind_config_modify(apply_switch_change, &work);
        if (err == ESP_OK) {
            err = blind_controller_post(BLIND_CMD_CONFIG_CHANGED, 0);
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Switch configuration failed: %s", esp_err_to_name(err));
        }
    }
}

static esp_err_t apply_configuration(void)
{
    blind_config_t next;
    esp_err_t err = blind_config_copy(&next);
    if (err != ESP_OK) {
        set_state(HA_MQTT_STATE_ERROR);
        return err;
    }

    ha_retired_discovery_t *reservation = NULL;
    err = reserve_retired_discovery(&s_topics, &s_config, &reservation);
    if (err != ESP_OK) {
        memset(&next, 0, sizeof(next));
        set_state(HA_MQTT_STATE_ERROR);
        ESP_LOGE(TAG, "Cannot preserve discovery cleanup state; keeping previous MQTT client");
        return err;
    }

    const bool cleanup_needed = s_topics.cover_discovery[0] != '\0';
    if (cleanup_needed) {
        keep_retired_discovery(reservation);
        reservation = NULL;
    }
    discard_retired_reservation(reservation);
    (void)destroy_client(true);
    memset(&s_config, 0, sizeof(s_config));
    s_config = next;
    memset(&next, 0, sizeof(next));
    memset(&s_topics, 0, sizeof(s_topics));

    portENTER_CRITICAL(&s_state_lock);
    s_status.configured = s_config.mqtt_uri[0] != '\0';
    s_status.state = !s_status.configured ? HA_MQTT_STATE_NOT_CONFIGURED
                                         : HA_MQTT_STATE_WAITING_FOR_WIFI;
    portEXIT_CRITICAL(&s_state_lock);
    return ESP_OK;
}

static void mqtt_task(void *argument)
{
    (void)argument;
    bool session_ready = false;
    bool force_report = true;
    bool switch_states_valid = false;
    bool reported_motor_reversed = false;
    bool reported_buttons_reversed = false;
    int reported_state = -1;
    int reported_stage = -1;
    int reported_position = -1;
    int64_t next_client_attempt = 0;
    int64_t next_session_attempt = 0;
    int64_t last_position_report = 0;

    for (;;) {
        uint32_t notification = 0;
        (void)xTaskNotifyWait(0, UINT32_MAX, &notification, pdMS_TO_TICKS(HA_MQTT_TICK_MS));
        if ((notification & HA_MQTT_NOTIFY_CONFIGURE) != 0) {
            if (apply_configuration() != ESP_OK) {
                continue;
            }
            session_ready = false;
            force_report = true;
            switch_states_valid = false;
            reported_state = -1;
            reported_stage = -1;
            reported_position = -1;
            next_client_attempt = 0;
            next_session_attempt = 0;
        }

        process_switch_work();
        const int64_t now = esp_timer_get_time();
        const bool station_connected = network_station_connected();

        portENTER_CRITICAL(&s_state_lock);
        esp_mqtt_client_handle_t client = s_client;
        const bool configured = s_status.configured;
        portEXIT_CRITICAL(&s_state_lock);

        if (!configured || !station_connected) {
            if (client != NULL) {
                destroy_client(false);
                client = NULL;
            }
            session_ready = false;
            force_report = true;
            switch_states_valid = false;
            set_state(configured ? HA_MQTT_STATE_WAITING_FOR_WIFI : HA_MQTT_STATE_NOT_CONFIGURED);
            continue;
        }

        if (client == NULL) {
            if (now < next_client_attempt) {
                continue;
            }
            next_client_attempt = now + HA_MQTT_CLIENT_RETRY_US;
            (void)start_client();
            session_ready = false;
            force_report = true;
            switch_states_valid = false;
            continue;
        }

        if ((notification & HA_MQTT_NOTIFY_CONNECTED) != 0) {
            session_ready = false;
            force_report = true;
            switch_states_valid = false;
            reported_state = -1;
            reported_stage = -1;
            reported_position = -1;
            next_session_attempt = 0;
        }
        if (!client_connected(client)) {
            reset_retired_client(client);
            session_ready = false;
            continue;
        }

        process_retired_ack_events();
        free_acknowledged_retired();
        if (retired_cleanup_needs_retry(client, &s_config, now)) {
            session_ready = false;
        }
        if (!session_ready) {
            if (now < next_session_attempt) {
                continue;
            }
            session_ready = establish_session(client, &s_config, &s_topics);
            process_retired_ack_events();
            free_acknowledged_retired();
            next_session_attempt = now + HA_MQTT_SESSION_RETRY_US;
            if (!session_ready) {
                ESP_LOGW(TAG, "Broker session setup is incomplete; retrying");
                continue;
            }
            force_report = true;
            switch_states_valid = false;
        }

        blind_config_t latest;
        if (blind_config_copy(&latest) == ESP_OK) {
            const bool switches_changed = !switch_states_valid ||
                                          latest.motor_reversed != reported_motor_reversed ||
                                          latest.buttons_reversed != reported_buttons_reversed;
            if (switches_changed) {
                if (publish_switch_states(client, &s_topics, &latest)) {
                    reported_motor_reversed = latest.motor_reversed;
                    reported_buttons_reversed = latest.buttons_reversed;
                    switch_states_valid = true;
                }
            }
            memset(&latest, 0, sizeof(latest));
        }

        blind_snapshot_t snapshot;
        blind_controller_get_snapshot(&snapshot);
        const bool moving = snapshot.state == BLIND_STATE_OPENING ||
                            snapshot.state == BLIND_STATE_CLOSING ||
                            (snapshot.state == BLIND_STATE_CALIBRATING &&
                             (snapshot.calibration_stage == CALIBRATION_OPENING ||
                              snapshot.calibration_stage == CALIBRATION_CLOSING));
        const bool position_changed = snapshot.position != reported_position;
        const bool state_changed = force_report || snapshot.state != reported_state ||
                                   snapshot.calibration_stage != reported_stage ||
                                   (!moving && position_changed);
        const bool position_due = moving && position_changed &&
                                  now - last_position_report >= HA_MQTT_POSITION_INTERVAL_US;
        if (state_changed || position_due) {
            if (publish_cover_state(client, &s_topics, &snapshot)) {
                reported_state = snapshot.state;
                reported_stage = snapshot.calibration_stage;
                reported_position = snapshot.position;
                last_position_report = now;
                force_report = false;
            }
        }
    }
}

esp_err_t ha_mqtt_init(void)
{
    if (s_task != NULL || s_switch_queue != NULL || s_ack_queue != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_log_level_set("mqtt_client", ESP_LOG_NONE);
    esp_err_t err = blind_config_copy(&s_config);
    if (err != ESP_OK) {
        return err;
    }
    s_status.configured = s_config.mqtt_uri[0] != '\0';
    s_status.state = s_status.configured ? HA_MQTT_STATE_WAITING_FOR_WIFI
                                         : HA_MQTT_STATE_NOT_CONFIGURED;

    s_switch_queue = xQueueCreate(HA_MQTT_SWITCH_QUEUE_LENGTH, sizeof(ha_switch_work_t));
    if (s_switch_queue == NULL) {
        memset(&s_config, 0, sizeof(s_config));
        return ESP_ERR_NO_MEM;
    }
    s_ack_queue = xQueueCreate(HA_MQTT_ACK_QUEUE_LENGTH, sizeof(ha_mqtt_ack_event_t));
    if (s_ack_queue == NULL) {
        vQueueDelete(s_switch_queue);
        s_switch_queue = NULL;
        memset(&s_config, 0, sizeof(s_config));
        return ESP_ERR_NO_MEM;
    }
    const BaseType_t created = xTaskCreate(mqtt_task, "ha_mqtt", HA_MQTT_TASK_STACK_SIZE, NULL,
                                           HA_MQTT_TASK_PRIORITY, &s_task);
    if (created != pdPASS) {
        vQueueDelete(s_ack_queue);
        s_ack_queue = NULL;
        vQueueDelete(s_switch_queue);
        s_switch_queue = NULL;
        memset(&s_config, 0, sizeof(s_config));
        s_status.state = HA_MQTT_STATE_UNAVAILABLE;
        s_status.configured = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t ha_mqtt_apply_config(void)
{
    if (s_task == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return xTaskNotify(s_task, HA_MQTT_NOTIFY_CONFIGURE, eSetBits) == pdPASS ? ESP_OK : ESP_FAIL;
}

void ha_mqtt_get_status(ha_mqtt_status_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_state_lock);
    *out = s_status;
    portEXIT_CRITICAL(&s_state_lock);
}
