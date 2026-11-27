#include "web_server.h"

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "blind_config.h"
#include "blind_controller.h"
#include "esp_app_desc.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "ha_mqtt.h"
#include "mbedtls/base64.h"
#include "network.h"
#include "ota_update.h"
#include "web_assets.h"

#define WEB_CONFIG_BODY_MAX 2048
#define WEB_COMMAND_BODY_MAX 256
#define WEB_AUTH_HEADER_SIZE 192
#define WEB_CONTENT_TYPE_SIZE 64
#define WEB_MAX_RECV_TIMEOUTS 3
#define WEB_JSON_MAX_FIELDS 16

static const char *TAG = "web_server";
static httpd_handle_t s_server;

typedef struct {
    void (*get)(web_asset_t *asset);
    const char *content_type;
} web_asset_route_t;

typedef enum {
    WEB_JSON_STRING,
    WEB_JSON_NUMBER,
    WEB_JSON_BOOL,
    WEB_JSON_NULL
} web_json_type_t;

typedef struct {
    char *key;
    web_json_type_t type;
    union {
        char *string;
        double number;
        bool boolean;
    } value;
} web_json_field_t;

typedef struct {
    char *body;
    size_t body_length;
    web_json_field_t fields[WEB_JSON_MAX_FIELDS];
    size_t count;
} web_json_t;

typedef struct {
    char *cursor;
    web_json_t *document;
} web_json_parser_t;

typedef struct {
    char *data;
    size_t length;
    size_t capacity;
    bool failed;
} web_writer_t;

static void set_common_headers(httpd_req_t *req)
{
    (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    (void)httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    (void)httpd_resp_set_hdr(req, "Referrer-Policy", "no-referrer");
    (void)httpd_resp_set_hdr(req, "Content-Security-Policy",
                             "default-src 'self'; script-src 'self'; style-src 'self'; "
                             "connect-src 'self'; img-src 'self' data:; object-src 'none'; "
                             "base-uri 'none'; frame-ancestors 'none'; form-action 'self'");
}

static void writer_printf(web_writer_t *writer, const char *format, ...)
{
    if (writer->failed) {
        return;
    }
    va_list arguments;
    va_start(arguments, format);
    const int written = vsnprintf(writer->data + writer->length,
                                  writer->capacity - writer->length, format, arguments);
    va_end(arguments);
    if (written < 0 || (size_t)written >= writer->capacity - writer->length) {
        writer->failed = true;
        return;
    }
    writer->length += (size_t)written;
}

static void writer_string(web_writer_t *writer, const char *value)
{
    if (writer->failed) {
        return;
    }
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

static esp_err_t send_json_body(httpd_req_t *req, const char *status, const char *body,
                                size_t length)
{
    set_common_headers(req);
    (void)httpd_resp_set_status(req, status);
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, (ssize_t)length);
}

static esp_err_t send_error(httpd_req_t *req, const char *status, const char *message)
{
    char body[384] = {0};
    web_writer_t writer = {.data = body, .capacity = sizeof(body)};
    writer_printf(&writer, "{\"error\":");
    writer_string(&writer, message);
    writer_printf(&writer, "}");
    if (writer.failed) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Could not create JSON response");
    }
    return send_json_body(req, status, body, writer.length);
}

static esp_err_t send_ok(httpd_req_t *req)
{
    static const char body[] = "{\"ok\":true}";
    return send_json_body(req, "200 OK", body, sizeof(body) - 1);
}

static bool authorize(httpd_req_t *req, bool allow_setup)
{
    blind_config_t config;
    if (blind_config_copy(&config) != ESP_OK) {
        (void)send_error(req, "500 Internal Server Error", "Configuration unavailable");
        return false;
    }
    if (config.admin_password_sha256[0] == '\0') {
        memset(&config, 0, sizeof(config));
        if (allow_setup) {
            return true;
        }
        (void)send_error(req, "403 Forbidden", "Initial setup is required");
        return false;
    }

    bool authorized = false;
    char header[WEB_AUTH_HEADER_SIZE] = {0};
    unsigned char decoded[71] = {0};
    const size_t header_length = httpd_req_get_hdr_value_len(req, "Authorization");
    if (header_length == 0 || header_length >= sizeof(header)) {
        goto out;
    }
    if (httpd_req_get_hdr_value_str(req, "Authorization", header, sizeof(header)) != ESP_OK ||
        strncasecmp(header, "Basic ", 6) != 0) {
        goto out;
    }

    const char *encoded = header + 6;
    size_t decoded_length = 0;
    if (mbedtls_base64_decode(decoded, sizeof(decoded) - 1, &decoded_length,
                              (const unsigned char *)encoded, strlen(encoded)) != 0 ||
        decoded_length == 0 || decoded_length >= sizeof(decoded)) {
        goto out;
    }
    decoded[decoded_length] = '\0';
    if (memchr(decoded, '\0', decoded_length) != NULL) {
        goto out;
    }

    char *separator = memchr(decoded, ':', decoded_length);
    if (separator == NULL || (size_t)(separator - (char *)decoded) != 5 ||
        memcmp(decoded, "admin", 5) != 0) {
        goto out;
    }
    *separator = '\0';
    authorized = blind_config_verify_admin_password(separator + 1) == ESP_OK;

out:
    memset(&config, 0, sizeof(config));
    memset(header, 0, sizeof(header));
    memset(decoded, 0, sizeof(decoded));
    if (!authorized) {
        set_common_headers(req);
        (void)httpd_resp_set_hdr(req, "WWW-Authenticate",
                                 "Basic realm=\"Smart Blind\", charset=\"UTF-8\"");
        (void)httpd_resp_set_status(req, "401 Unauthorized");
        (void)httpd_resp_set_type(req, "text/plain");
        (void)httpd_resp_sendstr(req, "Authentication required");
    }
    return authorized;
}

static bool has_json_content_type(httpd_req_t *req)
{
    char content_type[WEB_CONTENT_TYPE_SIZE] = {0};
    const size_t length = httpd_req_get_hdr_value_len(req, "Content-Type");
    if (length == 0 || length >= sizeof(content_type) ||
        httpd_req_get_hdr_value_str(req, "Content-Type", content_type,
                                    sizeof(content_type)) != ESP_OK) {
        return false;
    }

    const char *end = strchr(content_type, ';');
    if (end == NULL) {
        end = content_type + strlen(content_type);
    }
    while (end > content_type && end[-1] == ' ') {
        --end;
    }
    return (size_t)(end - content_type) == 16 &&
           strncasecmp(content_type, "application/json", 16) == 0;
}

static void json_skip_space(web_json_parser_t *parser)
{
    while (*parser->cursor == ' ' || *parser->cursor == '\t' || *parser->cursor == '\r' ||
           *parser->cursor == '\n') {
        ++parser->cursor;
    }
}

static int json_hex_digit(char digit)
{
    if (digit >= '0' && digit <= '9') {
        return digit - '0';
    }
    if (digit >= 'a' && digit <= 'f') {
        return digit - 'a' + 10;
    }
    if (digit >= 'A' && digit <= 'F') {
        return digit - 'A' + 10;
    }
    return -1;
}

static bool json_hex_quad(const char *input, uint32_t *value)
{
    *value = 0;
    for (size_t index = 0; index < 4; ++index) {
        const int digit = json_hex_digit(input[index]);
        if (digit < 0) {
            return false;
        }
        *value = (*value << 4) | (uint32_t)digit;
    }
    return true;
}

static bool json_parse_string(web_json_parser_t *parser, char **result)
{
    if (*parser->cursor != '\"') {
        return false;
    }
    const char *read = parser->cursor + 1;
    char *write = parser->cursor + 1;
    *result = write;

    while (*read != '\0') {
        const unsigned char byte = (unsigned char)*read;
        if (byte == '\"') {
            *write = '\0';
            parser->cursor = (char *)read + 1;
            return true;
        }
        if (byte < 0x20) {
            return false;
        }
        if (byte != '\\') {
            *write++ = *read++;
            continue;
        }

        ++read;
        const char escape = *read++;
        switch (escape) {
        case '\"':
        case '\\':
        case '/':
            *write++ = escape;
            break;
        case 'b':
            *write++ = '\b';
            break;
        case 'f':
            *write++ = '\f';
            break;
        case 'n':
            *write++ = '\n';
            break;
        case 'r':
            *write++ = '\r';
            break;
        case 't':
            *write++ = '\t';
            break;
        case 'u': {
            uint32_t codepoint;
            if (strlen(read) < 4 || !json_hex_quad(read, &codepoint)) {
                return false;
            }
            read += 4;
            if (codepoint >= 0xd800 && codepoint <= 0xdbff) {
                uint32_t low;
                if (strlen(read) < 6 || read[0] != '\\' || read[1] != 'u' ||
                    !json_hex_quad(read + 2, &low) || low < 0xdc00 || low > 0xdfff) {
                    return false;
                }
                read += 6;
                codepoint = 0x10000 + ((codepoint - 0xd800) << 10) + (low - 0xdc00);
            } else if (codepoint >= 0xdc00 && codepoint <= 0xdfff) {
                return false;
            }
            if (codepoint == 0) {
                return false;
            }
            if (codepoint <= 0x7f) {
                *write++ = (char)codepoint;
            } else if (codepoint <= 0x7ff) {
                *write++ = (char)(0xc0 | (codepoint >> 6));
                *write++ = (char)(0x80 | (codepoint & 0x3f));
            } else if (codepoint <= 0xffff) {
                *write++ = (char)(0xe0 | (codepoint >> 12));
                *write++ = (char)(0x80 | ((codepoint >> 6) & 0x3f));
                *write++ = (char)(0x80 | (codepoint & 0x3f));
            } else {
                *write++ = (char)(0xf0 | (codepoint >> 18));
                *write++ = (char)(0x80 | ((codepoint >> 12) & 0x3f));
                *write++ = (char)(0x80 | ((codepoint >> 6) & 0x3f));
                *write++ = (char)(0x80 | (codepoint & 0x3f));
            }
            break;
        }
        default:
            return false;
        }
    }
    return false;
}

static bool json_parse_number(web_json_parser_t *parser, double *result)
{
    char *start = parser->cursor;
    char *scan = start;
    if (*scan == '-') {
        ++scan;
    }
    if (*scan == '0') {
        ++scan;
        if (*scan >= '0' && *scan <= '9') {
            return false;
        }
    } else {
        if (*scan < '1' || *scan > '9') {
            return false;
        }
        do {
            ++scan;
        } while (*scan >= '0' && *scan <= '9');
    }
    if (*scan == '.') {
        ++scan;
        if (*scan < '0' || *scan > '9') {
            return false;
        }
        do {
            ++scan;
        } while (*scan >= '0' && *scan <= '9');
    }
    if (*scan == 'e' || *scan == 'E') {
        ++scan;
        if (*scan == '+' || *scan == '-') {
            ++scan;
        }
        if (*scan < '0' || *scan > '9') {
            return false;
        }
        do {
            ++scan;
        } while (*scan >= '0' && *scan <= '9');
    }

    char *end = NULL;
    *result = strtod(start, &end);
    if (end != scan) {
        return false;
    }
    parser->cursor = scan;
    return true;
}

static bool json_parse_document(web_json_t *document)
{
    web_json_parser_t parser = {.cursor = document->body, .document = document};
    json_skip_space(&parser);
    if (*parser.cursor != '{') {
        return false;
    }
    ++parser.cursor;
    json_skip_space(&parser);
    if (*parser.cursor == '}') {
        ++parser.cursor;
    } else {
        for (;;) {
            if (document->count >= WEB_JSON_MAX_FIELDS) {
                return false;
            }
            web_json_field_t *field = &document->fields[document->count];
            if (!json_parse_string(&parser, &field->key)) {
                return false;
            }
            json_skip_space(&parser);
            if (*parser.cursor != ':') {
                return false;
            }
            ++parser.cursor;
            json_skip_space(&parser);

            if (*parser.cursor == '\"') {
                field->type = WEB_JSON_STRING;
                if (!json_parse_string(&parser, &field->value.string)) {
                    return false;
                }
            } else if (strncmp(parser.cursor, "true", 4) == 0) {
                field->type = WEB_JSON_BOOL;
                field->value.boolean = true;
                parser.cursor += 4;
            } else if (strncmp(parser.cursor, "false", 5) == 0) {
                field->type = WEB_JSON_BOOL;
                field->value.boolean = false;
                parser.cursor += 5;
            } else if (strncmp(parser.cursor, "null", 4) == 0) {
                field->type = WEB_JSON_NULL;
                parser.cursor += 4;
            } else {
                field->type = WEB_JSON_NUMBER;
                if (!json_parse_number(&parser, &field->value.number)) {
                    return false;
                }
            }
            ++document->count;
            json_skip_space(&parser);
            if (*parser.cursor == '}') {
                ++parser.cursor;
                break;
            }
            if (*parser.cursor != ',') {
                return false;
            }
            ++parser.cursor;
            json_skip_space(&parser);
        }
    }
    json_skip_space(&parser);
    return *parser.cursor == '\0';
}

static void json_dispose(web_json_t *document)
{
    if (document->body != NULL) {
        memset(document->body, 0, document->body_length);
        free(document->body);
        document->body = NULL;
    }
    document->count = 0;
}

static bool read_json_object(httpd_req_t *req, size_t maximum_length, web_json_t *document)
{
    memset(document, 0, sizeof(*document));
    if (!has_json_content_type(req)) {
        (void)send_error(req, "415 Unsupported Media Type", "Expected application/json");
        return false;
    }
    if (req->content_len == 0) {
        (void)send_error(req, "400 Bad Request", "Request body is required");
        return false;
    }
    if (req->content_len > maximum_length) {
        (void)send_error(req, "413 Content Too Large", "Request body exceeds the allowed size");
        return false;
    }

    document->body_length = req->content_len;
    document->body = malloc(document->body_length + 1);
    if (document->body == NULL) {
        (void)send_error(req, "500 Internal Server Error", "Out of memory");
        return false;
    }

    size_t received_total = 0;
    unsigned int timeout_count = 0;
    while (received_total < document->body_length) {
        const ssize_t received = httpd_req_recv(req, document->body + received_total,
                                                document->body_length - received_total);
        if (received == HTTPD_SOCK_ERR_TIMEOUT) {
            if (++timeout_count > WEB_MAX_RECV_TIMEOUTS) {
                json_dispose(document);
                (void)send_error(req, "408 Request Timeout", "Incomplete request body");
                return false;
            }
            continue;
        }
        if (received <= 0) {
            json_dispose(document);
            (void)send_error(req, "400 Bad Request", "Could not read request body");
            return false;
        }
        received_total += (size_t)received;
    }
    document->body[document->body_length] = '\0';
    if (memchr(document->body, '\0', document->body_length) != NULL) {
        json_dispose(document);
        (void)send_error(req, "400 Bad Request", "Request body contains a NUL byte");
        return false;
    }
    if (!json_parse_document(document)) {
        json_dispose(document);
        (void)send_error(req, "400 Bad Request", "Expected one flat, valid JSON object");
        return false;
    }
    return true;
}

static const web_json_field_t *json_get(const web_json_t *document, const char *name)
{
    for (size_t index = 0; index < document->count; ++index) {
        if (strcmp(document->fields[index].key, name) == 0) {
            return &document->fields[index];
        }
    }
    return NULL;
}

static bool validate_fields(const web_json_t *document, const char *const *allowed,
                            size_t allowed_count)
{
    for (size_t index = 0; index < document->count; ++index) {
        for (size_t previous = 0; previous < index; ++previous) {
            if (strcmp(document->fields[previous].key, document->fields[index].key) == 0) {
                return false;
            }
        }
        bool found = false;
        for (size_t allowed_index = 0; allowed_index < allowed_count; ++allowed_index) {
            if (strcmp(document->fields[index].key, allowed[allowed_index]) == 0) {
                found = true;
                break;
            }
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

static esp_err_t copy_string_field(const web_json_t *document, const char *name, char *destination,
                                   size_t capacity, bool *present)
{
    const web_json_field_t *field = json_get(document, name);
    if (field == NULL) {
        if (present != NULL) {
            *present = false;
        }
        return ESP_OK;
    }
    if (field->type != WEB_JSON_STRING) {
        return ESP_ERR_INVALID_ARG;
    }
    const size_t length = strnlen(field->value.string, capacity);
    if (length >= capacity) {
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(destination, field->value.string, length + 1);
    if (present != NULL) {
        *present = true;
    }
    return ESP_OK;
}

static esp_err_t copy_bool_field(const web_json_t *document, const char *name, bool *destination)
{
    const web_json_field_t *field = json_get(document, name);
    if (field == NULL) {
        return ESP_OK;
    }
    if (field->type != WEB_JSON_BOOL) {
        return ESP_ERR_INVALID_ARG;
    }
    *destination = field->value.boolean;
    return ESP_OK;
}

static esp_err_t copy_u32_field(const web_json_t *document, const char *name, uint32_t *destination)
{
    const web_json_field_t *field = json_get(document, name);
    if (field == NULL) {
        return ESP_OK;
    }
    if (field->type != WEB_JSON_NUMBER || !isfinite(field->value.number) ||
        field->value.number < 0 || field->value.number > (double)UINT32_MAX ||
        floor(field->value.number) != field->value.number) {
        return ESP_ERR_INVALID_ARG;
    }
    *destination = (uint32_t)field->value.number;
    return ESP_OK;
}

static bool valid_admin_password(const char *password)
{
    if (password == NULL) {
        return false;
    }
    const size_t length = strnlen(password, 65);
    if (length == 0 || length > 64) {
        return false;
    }

    const unsigned char *bytes = (const unsigned char *)password;
    size_t index = 0;
    size_t characters = 0;
    while (index < length) {
        const unsigned char first = bytes[index];
        size_t sequence_length;
        uint32_t codepoint;
        uint32_t minimum;
        if (first <= 0x7f) {
            sequence_length = 1;
            codepoint = first;
            minimum = 0;
        } else if (first >= 0xc2 && first <= 0xdf) {
            sequence_length = 2;
            codepoint = first & 0x1f;
            minimum = 0x80;
        } else if (first >= 0xe0 && first <= 0xef) {
            sequence_length = 3;
            codepoint = first & 0x0f;
            minimum = 0x800;
        } else if (first >= 0xf0 && first <= 0xf4) {
            sequence_length = 4;
            codepoint = first & 0x07;
            minimum = 0x10000;
        } else {
            return false;
        }
        if (length - index < sequence_length) {
            return false;
        }
        for (size_t offset = 1; offset < sequence_length; ++offset) {
            const unsigned char continuation = bytes[index + offset];
            if ((continuation & 0xc0) != 0x80) {
                return false;
            }
            codepoint = (codepoint << 6) | (continuation & 0x3f);
        }
        if (codepoint < minimum || codepoint > 0x10ffff ||
            (codepoint >= 0xd800 && codepoint <= 0xdfff)) {
            return false;
        }
        index += sequence_length;
        ++characters;
    }
    return characters >= 8;
}

static bool is_hex_psk(const char *password)
{
    if (strlen(password) != 64) {
        return false;
    }
    for (size_t index = 0; index < 64; ++index) {
        const char digit = password[index];
        if (!((digit >= '0' && digit <= '9') || (digit >= 'a' && digit <= 'f') ||
              (digit >= 'A' && digit <= 'F'))) {
            return false;
        }
    }
    return true;
}

static bool valid_wifi_config(const blind_config_t *config)
{
    const size_t ssid_length = strlen(config->wifi_ssid);
    const size_t password_length = strlen(config->wifi_password);
    if (ssid_length == 0) {
        return password_length == 0;
    }
    return password_length == 0 ||
           (password_length >= 8 && (password_length <= 63 || is_hex_psk(config->wifi_password)));
}

typedef struct {
    const web_json_t *document;
    bool network_fields;
    bool mqtt_fields;
} web_config_update_t;

static esp_err_t apply_setup_config(blind_config_t *config, void *context)
{
    const web_json_t *document = context;
    esp_err_t err = copy_string_field(document, "wifi_ssid", config->wifi_ssid,
                                      sizeof(config->wifi_ssid), NULL);
    if (err == ESP_OK) {
        err = copy_string_field(document, "wifi_password", config->wifi_password,
                                sizeof(config->wifi_password), NULL);
    }
    if (err == ESP_OK && !valid_wifi_config(config)) {
        err = ESP_ERR_INVALID_ARG;
    }
    return err;
}

static esp_err_t apply_web_config(blind_config_t *config, void *context)
{
    web_config_update_t *update = context;
    const web_json_t *document = update->document;
    bool present = false;
    esp_err_t err = copy_string_field(document, "wifi_ssid", config->wifi_ssid,
                                      sizeof(config->wifi_ssid), &present);
    update->network_fields |= present;
    if (err == ESP_OK) {
        err = copy_string_field(document, "wifi_password", config->wifi_password,
                                sizeof(config->wifi_password), &present);
        update->network_fields |= present;
    }
    if (err == ESP_OK) {
        err = copy_string_field(document, "mqtt_uri", config->mqtt_uri,
                                sizeof(config->mqtt_uri), &present);
        update->mqtt_fields |= present;
    }
    if (err == ESP_OK) {
        err = copy_string_field(document, "mqtt_username", config->mqtt_username,
                                sizeof(config->mqtt_username), &present);
        update->mqtt_fields |= present;
    }
    if (err == ESP_OK) {
        err = copy_string_field(document, "mqtt_password", config->mqtt_password,
                                sizeof(config->mqtt_password), &present);
        update->mqtt_fields |= present;
    }
    if (err == ESP_OK) {
        err = copy_string_field(document, "device_name", config->device_name,
                                sizeof(config->device_name), &present);
        update->mqtt_fields |= present;
    }
    if (err == ESP_OK) {
        err = copy_string_field(document, "node_id", config->node_id,
                                sizeof(config->node_id), &present);
        update->network_fields |= present;
        update->mqtt_fields |= present;
    }
    if (err == ESP_OK) {
        err = copy_string_field(document, "discovery_prefix", config->discovery_prefix,
                                sizeof(config->discovery_prefix), &present);
        update->mqtt_fields |= present;
    }
    if (err == ESP_OK) {
        err = copy_bool_field(document, "motor_reversed", &config->motor_reversed);
    }
    if (err == ESP_OK) {
        err = copy_bool_field(document, "buttons_reversed", &config->buttons_reversed);
    }
    if (err == ESP_OK) {
        update->mqtt_fields |= json_get(document, "discovery_enabled") != NULL;
        err = copy_bool_field(document, "discovery_enabled", &config->discovery_enabled);
    }
    if (err == ESP_OK) {
        err = copy_u32_field(document, "open_travel_ms", &config->open_travel_ms);
    }
    if (err == ESP_OK) {
        err = copy_u32_field(document, "close_travel_ms", &config->close_travel_ms);
    }
    if (err == ESP_OK && !valid_wifi_config(config)) {
        err = ESP_ERR_INVALID_ARG;
    }
    return err;
}

static void sanitize_mqtt_uri(const char *input, char *output, size_t output_size)
{
    const bool protocol_relative = strncmp(input, "//", 2) == 0;
    const char *scheme = protocol_relative ? NULL : strstr(input, "://");
    const char *authority = scheme != NULL ? scheme + 3 :
                            protocol_relative ? input + 2 : input;
    const char *authority_end = strpbrk(authority, "/?#");
    if (authority_end == NULL) {
        authority_end = input + strlen(input);
    }

    const char *last_at = NULL;
    for (const char *cursor = authority; cursor < authority_end; ++cursor) {
        if (*cursor == '@') {
            last_at = cursor;
        }
    }
    if (last_at == NULL) {
        snprintf(output, output_size, "%s", input);
        return;
    }

    const size_t prefix_length = scheme != NULL ? (size_t)(authority - input) :
                                 protocol_relative ? 2 : 0;
    const int written = snprintf(output, output_size, "%.*s%s", (int)prefix_length, input,
                                 last_at + 1);
    if (written < 0 || (size_t)written >= output_size) {
        output[0] = '\0';
    }
}

static const char *calibration_stage_name(blind_calibration_stage_t stage)
{
    switch (stage) {
    case CALIBRATION_NONE:
        return "none";
    case CALIBRATION_READY_OPEN:
        return "ready_open";
    case CALIBRATION_OPENING:
        return "opening";
    case CALIBRATION_READY_CLOSE:
        return "ready_close";
    case CALIBRATION_CLOSING:
        return "closing";
    default:
        return "unknown";
    }
}

static const char *mqtt_state_name(ha_mqtt_state_t state)
{
    switch (state) {
    case HA_MQTT_STATE_NOT_CONFIGURED:
        return "not_configured";
    case HA_MQTT_STATE_WAITING_FOR_WIFI:
        return "waiting_for_wifi";
    case HA_MQTT_STATE_CONNECTING:
        return "connecting";
    case HA_MQTT_STATE_CONNECTED:
        return "connected";
    case HA_MQTT_STATE_ERROR:
        return "error";
    case HA_MQTT_STATE_INVALID_CONFIG:
        return "invalid_config";
    default:
        return "unavailable";
    }
}

static esp_err_t handle_asset(httpd_req_t *req)
{
    if (!authorize(req, true)) {
        return ESP_OK;
    }
    const web_asset_route_t *route = req->user_ctx;
    web_asset_t asset;
    route->get(&asset);
    set_common_headers(req);
    (void)httpd_resp_set_type(req, route->content_type);
    return httpd_resp_send(req, (const char *)asset.data, (ssize_t)asset.length);
}

static esp_err_t handle_status(httpd_req_t *req)
{
    if (!authorize(req, true)) {
        return ESP_OK;
    }

    blind_config_t config;
    if (blind_config_copy(&config) != ESP_OK) {
        return send_error(req, "500 Internal Server Error", "Configuration unavailable");
    }
    blind_snapshot_t snapshot;
    blind_controller_get_snapshot(&snapshot);
    char station_ip[16] = {0};
    if (network_get_station_ip(station_ip, sizeof(station_ip)) != ESP_OK) {
        station_ip[0] = '\0';
    }
    char mqtt_uri[sizeof(config.mqtt_uri)];
    sanitize_mqtt_uri(config.mqtt_uri, mqtt_uri, sizeof(mqtt_uri));
    ha_mqtt_status_t mqtt_status;
    ha_mqtt_get_status(&mqtt_status);
    const esp_app_desc_t *application = esp_app_get_description();

    char body[4096] = {0};
    web_writer_t writer = {.data = body, .capacity = sizeof(body)};
    writer_printf(&writer, "{\"setup_required\":%s,\"config\":{",
                  config.admin_password_sha256[0] == '\0' ? "true" : "false");
    writer_printf(&writer, "\"wifi_ssid\":");
    writer_string(&writer, config.wifi_ssid);
    writer_printf(&writer, ",\"mqtt_uri\":");
    writer_string(&writer, mqtt_uri);
    writer_printf(&writer, ",\"mqtt_username\":");
    writer_string(&writer, config.mqtt_username);
    writer_printf(&writer, ",\"device_name\":");
    writer_string(&writer, config.device_name);
    writer_printf(&writer, ",\"node_id\":");
    writer_string(&writer, config.node_id);
    writer_printf(&writer, ",\"discovery_prefix\":");
    writer_string(&writer, config.discovery_prefix);
    writer_printf(&writer,
                  ",\"open_travel_ms\":%lu,\"close_travel_ms\":%lu,"
                  "\"motor_reversed\":%s,\"buttons_reversed\":%s,\"discovery_enabled\":%s},",
                  (unsigned long)config.open_travel_ms, (unsigned long)config.close_travel_ms,
                  config.motor_reversed ? "true" : "false",
                  config.buttons_reversed ? "true" : "false",
                  config.discovery_enabled ? "true" : "false");

    writer_printf(&writer, "\"network\":{\"station_connected\":%s,\"setup_ap_active\":%s,"
                           "\"station_ip\":",
                  network_station_connected() ? "true" : "false",
                  network_setup_ap_active() ? "true" : "false");
    writer_string(&writer, station_ip);
    writer_printf(&writer, ",\"mqtt\":{\"configured\":%s,\"state\":",
                  mqtt_status.configured ? "true" : "false");
    writer_string(&writer, mqtt_state_name(mqtt_status.state));
    writer_printf(&writer, "}},");

    writer_printf(&writer, "\"blind\":{\"state\":%d,\"calibration_stage\":",
                  (int)snapshot.state);
    writer_string(&writer, calibration_stage_name(snapshot.calibration_stage));
    writer_printf(&writer, ",\"position\":%u,\"calibrated\":%s,\"position_verified\":%s,"
                           "\"ota_locked\":%s,\"last_error\":",
                  (unsigned int)snapshot.position, snapshot.calibrated ? "true" : "false",
                  snapshot.position_verified ? "true" : "false",
                  snapshot.ota_locked ? "true" : "false");
    writer_string(&writer, snapshot.last_error);

    writer_printf(&writer, "},\"firmware\":{\"version\":");
    writer_string(&writer, application == NULL ? "unknown" : application->version);
    writer_printf(&writer, ",\"uptime_seconds\":%lld}}",
                  (long long)(esp_timer_get_time() / 1000000LL));

    memset(&config, 0, sizeof(config));
    if (writer.failed) {
        return send_error(req, "500 Internal Server Error", "Status response is too large");
    }
    return send_json_body(req, "200 OK", body, writer.length);
}

static esp_err_t command_error(httpd_req_t *req, esp_err_t err)
{
    if (err == ESP_ERR_INVALID_STATE) {
        blind_snapshot_t snapshot;
        blind_controller_get_snapshot(&snapshot);
        if (snapshot.ota_locked) {
            return send_error(req, "409 Conflict", "OTA update in progress; only Stop is available");
        }
        return send_error(req, "409 Conflict", "Controller is not calibrated or ready");
    }
    if (err == ESP_ERR_TIMEOUT) {
        return send_error(req, "503 Service Unavailable", "Controller queue is full");
    }
    return send_error(req, "500 Internal Server Error", "Controller rejected the command");
}

static esp_err_t handle_command(httpd_req_t *req)
{
    if (!authorize(req, false)) {
        return ESP_OK;
    }
    web_json_t document;
    if (!read_json_object(req, WEB_COMMAND_BODY_MAX, &document)) {
        return ESP_OK;
    }
    static const char *const allowed[] = {"action", "position"};
    const web_json_field_t *action_field = json_get(&document, "action");
    const web_json_field_t *position_field = json_get(&document, "position");
    if (!validate_fields(&document, allowed, 2) || action_field == NULL ||
        action_field->type != WEB_JSON_STRING) {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Invalid command fields");
    }

    blind_command_type_t command;
    const char *action = action_field->value.string;
    if (strcmp(action, "open") == 0) {
        command = BLIND_CMD_OPEN;
    } else if (strcmp(action, "close") == 0) {
        command = BLIND_CMD_CLOSE;
    } else if (strcmp(action, "stop") == 0) {
        command = BLIND_CMD_STOP;
    } else if (strcmp(action, "set_position") == 0) {
        command = BLIND_CMD_SET_POSITION;
    } else {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Unknown command action");
    }

    uint8_t position = 0;
    if (command == BLIND_CMD_SET_POSITION) {
        if (position_field == NULL || position_field->type != WEB_JSON_NUMBER ||
            !isfinite(position_field->value.number) || position_field->value.number < 0 ||
            position_field->value.number > 100 ||
            floor(position_field->value.number) != position_field->value.number) {
            json_dispose(&document);
            return send_error(req, "400 Bad Request", "Position must be an integer from 0 to 100");
        }
        position = (uint8_t)position_field->value.number;
    } else if (position_field != NULL) {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Position is only valid for set_position");
    }
    json_dispose(&document);

    const esp_err_t err = blind_controller_post(command, position);
    return err == ESP_OK ? send_ok(req) : command_error(req, err);
}

static esp_err_t handle_calibration(httpd_req_t *req)
{
    if (!authorize(req, false)) {
        return ESP_OK;
    }
    web_json_t document;
    if (!read_json_object(req, WEB_COMMAND_BODY_MAX, &document)) {
        return ESP_OK;
    }
    static const char *const allowed[] = {"action"};
    const web_json_field_t *action_field = json_get(&document, "action");
    if (!validate_fields(&document, allowed, 1) || action_field == NULL ||
        action_field->type != WEB_JSON_STRING) {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Invalid calibration fields");
    }

    blind_command_type_t command;
    if (strcmp(action_field->value.string, "start") == 0) {
        command = BLIND_CMD_TOGGLE_CALIBRATION;
    } else if (strcmp(action_field->value.string, "cancel") == 0) {
        command = BLIND_CMD_CANCEL_CALIBRATION;
    } else {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Unknown calibration action");
    }
    json_dispose(&document);

    const esp_err_t err = blind_controller_post(command, 0);
    return err == ESP_OK ? send_ok(req) : command_error(req, err);
}

static esp_err_t handle_setup(httpd_req_t *req)
{
    if (!authorize(req, true)) {
        return ESP_OK;
    }
    blind_config_t config;
    if (blind_config_copy(&config) != ESP_OK) {
        return send_error(req, "500 Internal Server Error", "Configuration unavailable");
    }
    if (config.admin_password_sha256[0] != '\0') {
        memset(&config, 0, sizeof(config));
        return send_error(req, "409 Conflict", "Setup has already been completed");
    }

    web_json_t document;
    if (!read_json_object(req, WEB_CONFIG_BODY_MAX, &document)) {
        memset(&config, 0, sizeof(config));
        return ESP_OK;
    }
    static const char *const allowed[] = {"password", "wifi_ssid", "wifi_password"};
    const web_json_field_t *password = json_get(&document, "password");
    if (!validate_fields(&document, allowed, 3) || password == NULL ||
        password->type != WEB_JSON_STRING || json_get(&document, "wifi_ssid") == NULL ||
        !valid_admin_password(password->value.string)) {
        json_dispose(&document);
        memset(&config, 0, sizeof(config));
        return send_error(req, "400 Bad Request", "Invalid administrator or Wi-Fi settings");
    }

    esp_err_t first_error = apply_setup_config(&config, &document);
    if (first_error == ESP_OK) {
        first_error = blind_config_provision(&config, password->value.string);
    }
    if (first_error == ESP_ERR_INVALID_ARG) {
        json_dispose(&document);
        memset(&config, 0, sizeof(config));
        return send_error(req, "400 Bad Request", "Invalid administrator or Wi-Fi settings");
    }
    if (first_error == ESP_ERR_INVALID_STATE) {
        json_dispose(&document);
        memset(&config, 0, sizeof(config));
        return send_error(req, "409 Conflict", "Setup has already been completed");
    }
    const bool provisioned = first_error == ESP_OK;
    if (provisioned) {
        const esp_err_t controller_error = blind_controller_post(BLIND_CMD_CONFIG_CHANGED, 0);
        const esp_err_t network_error = network_apply_config();
        if (controller_error != ESP_OK) {
            first_error = controller_error;
        }
        if (first_error == ESP_OK && network_error != ESP_OK) {
            first_error = network_error;
        }
    }

    json_dispose(&document);
    memset(&config, 0, sizeof(config));
    if (first_error != ESP_OK) {
        return send_error(req, "500 Internal Server Error",
                          provisioned ? "Setup was saved; sign in and verify network activation"
                                      : "Setup was not saved; retry initial setup");
    }
    return send_ok(req);
}

static esp_err_t handle_config(httpd_req_t *req)
{
    if (!authorize(req, false)) {
        return ESP_OK;
    }
    web_json_t document;
    if (!read_json_object(req, WEB_CONFIG_BODY_MAX, &document)) {
        return ESP_OK;
    }
    static const char *const allowed[] = {
        "wifi_ssid", "wifi_password", "mqtt_uri", "mqtt_username", "mqtt_password",
        "device_name", "node_id", "discovery_prefix", "admin_password", "open_travel_ms",
        "close_travel_ms", "motor_reversed", "buttons_reversed", "discovery_enabled"
    };
    if (!validate_fields(&document, allowed, sizeof(allowed) / sizeof(allowed[0])) ||
        document.count == 0) {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Invalid or empty configuration");
    }

    web_config_update_t update = {.document = &document};
    esp_err_t err = ESP_OK;
    const web_json_field_t *admin_password = json_get(&document, "admin_password");
    if (admin_password != NULL &&
        (admin_password->type != WEB_JSON_STRING ||
         !valid_admin_password(admin_password->value.string))) {
        err = ESP_ERR_INVALID_ARG;
    }
    if (err != ESP_OK) {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Invalid configuration field or value");
    }

    err = blind_config_modify(apply_web_config, &update);
    if (err == ESP_ERR_INVALID_ARG) {
        json_dispose(&document);
        return send_error(req, "400 Bad Request", "Invalid configuration field or value");
    }
    if (err == ESP_OK) {
        const esp_err_t controller_error = blind_controller_post(BLIND_CMD_CONFIG_CHANGED, 0);
        esp_err_t mqtt_error = ESP_OK;
        if (update.mqtt_fields) {
            mqtt_error = ha_mqtt_apply_config();
        }
        esp_err_t network_error = ESP_OK;
        if (update.network_fields) {
            network_error = network_apply_config();
        }
        esp_err_t password_error = ESP_OK;
        if (admin_password != NULL) {
            password_error = blind_config_set_admin_password(admin_password->value.string);
        }
        if (controller_error != ESP_OK) {
            err = controller_error;
        }
        if (err == ESP_OK && network_error != ESP_OK) {
            err = network_error;
        }
        if (err == ESP_OK && mqtt_error != ESP_OK) {
            err = mqtt_error;
        }
        if (err == ESP_OK && password_error != ESP_OK) {
            err = password_error;
        }
    }

    json_dispose(&document);
    if (err != ESP_OK) {
        return send_error(req, "500 Internal Server Error",
                          "Configuration was not fully applied; reload and verify settings");
    }
    return send_ok(req);
}

static esp_err_t handle_ota(httpd_req_t *req)
{
    if (!authorize(req, false)) {
        return ESP_OK;
    }
    return ota_update_handle_upload(req);
}

esp_err_t web_server_start(void)
{
    if (s_server != NULL) {
        return ESP_OK;
    }

    static const web_asset_route_t index_route = {
        .get = web_asset_index_html,
        .content_type = "text/html; charset=utf-8",
    };
    static const web_asset_route_t javascript_route = {
        .get = web_asset_app_js,
        .content_type = "text/javascript; charset=utf-8",
    };
    static const web_asset_route_t stylesheet_route = {
        .get = web_asset_style_css,
        .content_type = "text/css; charset=utf-8",
    };
    static const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = handle_asset, .user_ctx = (void *)&index_route},
        {.uri = "/index.html", .method = HTTP_GET, .handler = handle_asset, .user_ctx = (void *)&index_route},
        {.uri = "/app.js", .method = HTTP_GET, .handler = handle_asset, .user_ctx = (void *)&javascript_route},
        {.uri = "/style.css", .method = HTTP_GET, .handler = handle_asset, .user_ctx = (void *)&stylesheet_route},
        {.uri = "/api/status", .method = HTTP_GET, .handler = handle_status},
        {.uri = "/api/setup", .method = HTTP_POST, .handler = handle_setup},
        {.uri = "/api/command", .method = HTTP_POST, .handler = handle_command},
        {.uri = "/api/calibration", .method = HTTP_POST, .handler = handle_calibration},
        {.uri = "/api/config", .method = HTTP_POST, .handler = handle_config},
        {.uri = "/api/ota", .method = HTTP_POST, .handler = handle_ota},
    };

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 12288;
    config.max_uri_handlers = sizeof(routes) / sizeof(routes[0]);
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 5;
    config.send_wait_timeout = 5;

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        s_server = NULL;
        return err;
    }
    for (size_t index = 0; index < sizeof(routes) / sizeof(routes[0]); ++index) {
        err = httpd_register_uri_handler(s_server, &routes[index]);
        if (err != ESP_OK) {
            (void)httpd_stop(s_server);
            s_server = NULL;
            return err;
        }
    }
    ESP_LOGI(TAG, "Authenticated management server started");
    return ESP_OK;
}
