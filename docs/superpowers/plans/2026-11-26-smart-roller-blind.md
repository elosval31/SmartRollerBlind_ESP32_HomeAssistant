# Smart Roller Blind Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build ESP32-C3 firmware for one timed-position roller blind with physical-button calibration, standalone web management, OTA, and automatic Home Assistant MQTT cover discovery.

**Architecture:** A single blind-controller task owns all motion and calibration decisions; buttons, HTTP, and MQTT submit commands to it rather than touching motor GPIOs. NVS stores settings, travel times, and stable position state. The firmware is delivered in three working milestones: standalone motor/button control, web management with OTA, then MQTT/Home Assistant integration.

**Tech Stack:** C17, PlatformIO, ESP-IDF for ESP32-C3, FreeRTOS, NVS, ESP HTTP Server, esp_ota_ops, MQTT over TCP, embedded HTML/CSS/vanilla JavaScript.

**Spec:** `docs/superpowers/specs/2026-11-26-smart-roller-blind-design.md`

## Global Constraints

- Preserve the existing `esp32-c3-devkitm-1` PlatformIO environment and ESP-IDF framework.
- Use ESP-IDF-supplied components plus the pinned official `espressif/mqtt` 1.1.0 component required by ESP-IDF 6.1; no other package-manager dependencies or hosted web assets.
- `0%` is fully closed and `100%` is fully open; intermediate positions are estimates.
- Default GPIOs: Open button 0, Close button 1, AIN1 3, AIN2 4, PWMA 5, STBY 6; buttons are active-low with internal pull-ups.
- Physical motor control must remain independent of Wi-Fi, MQTT, HTTP, and Home Assistant.
- Every movement source, including calibration, must pass through `blind_controller`; only `motor` may touch TB6612 GPIOs.
- Either physical button stops normal movement; Stop takes priority over queued targets; direction changes include motor dead time.
- No encoder, limit-switch, current-sensing, or obstruction-detection claims. Uncalibrated movement is manual and bounded by a safety timeout.
- Do not expose Wi-Fi, MQTT, or administrator secrets in HTTP responses or logs.
- Home Assistant owns groups and sun automations; firmware exposes ordinary cover commands only.
- The project has no automated test suite. Do not add test files or test scaffolding unless the user separately requests them; use the exact build and bench/HTTP checks below.
- The current directory is not a Git repository. Do not initialize Git or create commits unless the user explicitly asks.

## Review Focus

- A Stop press arriving while HTTP or MQTT is blocked must still stop motion promptly; Task 3 and Task 7 include physical Stop checks under network load.
- An uncalibrated position target must be rejected without motion; Task 2 checks the returned error and unchanged position.
- Power loss during motion must restore the position as unverified, not as a known endpoint; Task 3 includes a mid-move reset check.
- Configuration responses and logs must not serialize saved passwords; Task 5 includes unauthenticated, authenticated, and response-body checks.
- A corrupt or interrupted OTA upload must leave the current application bootable; Task 6 includes interrupted-upload and rollback checks.
- Wi-Fi/MQTT reconnection must never create a movement command; Task 7 checks that the blind remains stopped across reconnects.

---

### Task 1: Persistent Configuration and Shared Data Types

**Files:**
- Create: `src/blind_config.h`
- Create: `src/blind_config.c`
- Modify: `src/main.c`

**Interfaces:**
- Consumes: ESP-IDF `nvs_flash`, `nvs`, `esp_mac`, and `esp_err` APIs.
- Produces:

```c
#define BLIND_CONFIG_SCHEMA_VERSION 1

typedef struct {
    char wifi_ssid[33];
    char wifi_password[65];
    char mqtt_uri[128];
    char mqtt_username[33];
    char mqtt_password[65];
    char device_name[32];
    char node_id[32];
    char discovery_prefix[32];
    char admin_password_sha256[65];
    uint32_t open_travel_ms;
    uint32_t close_travel_ms;
    bool motor_reversed;
    bool buttons_reversed;
    bool discovery_enabled;
} blind_config_t;

typedef struct {
    uint8_t position;
    bool was_moving;
} blind_position_state_t;

esp_err_t blind_config_init(void);
const blind_config_t *blind_config_get(void);
esp_err_t blind_config_copy(blind_config_t *out);
esp_err_t blind_config_update(const blind_config_t *next);
typedef esp_err_t (*blind_config_modifier_t)(blind_config_t *config, void *context);
esp_err_t blind_config_modify(blind_config_modifier_t modifier, void *context);
esp_err_t blind_config_set_admin_password(const char *password);
esp_err_t blind_config_verify_admin_password(const char *password);
esp_err_t blind_config_save_calibration(uint32_t open_travel_ms, uint32_t close_travel_ms);
esp_err_t blind_config_load_position(blind_position_state_t *out);
esp_err_t blind_config_save_position(const blind_position_state_t *state);
```

- [ ] **Step 1: Define the versioned configuration and position records**

Implement the interfaces above. Defaults are empty network credentials, device name `Smart Blind`, node ID `smart-blind-` plus the six lowercase MAC bytes, discovery prefix `homeassistant`, discovery enabled, both reversal flags false, both travel durations zero, and no administrator password. Store settings and position in separate NVS records under schema version 1. The node ID remains stable when the display name changes.

- [ ] **Step 2: Add validation and atomic replacement**

Reject unterminated or over-length strings, invalid UTF-8 field lengths, and empty/short administrator passwords. Accept two zero durations as uncalibrated, but reject exactly one zero duration or any zero duration submitted as a completed calibration. `blind_config_update` validates the whole record before replacing the saved record. Hash administrator passwords with ESP-IDF SHA-256; verification returns `ESP_OK`, `ESP_ERR_INVALID_ARG`, or `ESP_ERR_INVALID_STATE` when no password is configured. Never log secret fields.

- [ ] **Step 3: Initialize configuration from `app_main`**

Initialize NVS, handling a full or version-changed NVS partition with the ESP-IDF erase/retry path, then call `blind_config_init`. Log only schema version, device name, and node ID.

- [ ] **Step 4: Build and inspect startup**

Run: `pio run`
Expected: `SUCCESS` with no new compiler warnings. Flash over USB and confirm that the same nonsecret node ID survives a reset.

### Task 2: Motor Driver and Timed Blind Controller

**Files:**
- Create: `src/motor.h`
- Create: `src/motor.c`
- Create: `src/blind_controller.h`
- Create: `src/blind_controller.c`
- Modify: `src/main.c`
- Modify: `src/blind_config.c`

**Interfaces:**
- Consumes: `blind_config_get`, `blind_config_load_position`, and `blind_config_save_position` from Task 1.
- Produces:

```c
typedef enum { MOTOR_STOP, MOTOR_OPEN, MOTOR_CLOSE } motor_motion_t;
esp_err_t motor_init(void);
void motor_set(motor_motion_t motion);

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
    char last_error[48];
} blind_snapshot_t;

esp_err_t blind_controller_init(void);
esp_err_t blind_controller_post(blind_command_type_t type, uint8_t position);
void blind_controller_get_snapshot(blind_snapshot_t *out);
```

- [ ] **Step 1: Implement the TB6612 driver**

Initialize AIN1, AIN2, PWMA, and STBY plus LEDC PWM; the button module owns its two GPIOs separately. `motor_set` applies `motor_reversed` at the driver boundary, enforces a 150 ms direction-change dead time, uses short braking for Stop, and then enters standby. `MOTOR_STOP` is idempotent and safe before calibration.

- [ ] **Step 2: Implement the single-controller command queue and normal movement**

Create one FreeRTOS controller task and a snapshot protected against concurrent readers. Open/Close/Stop and 0-100 targets update motion solely through this task. Before calibration, Open/Close runs manually until Stop or a 120-second cutoff and Set Position returns `ESP_ERR_INVALID_STATE` without calling `motor_set` with motion.

- [ ] **Step 3: Add calibrated timing and endpoint correction**

Use `esp_timer_get_time` for elapsed time and independent open/close durations. Clamp estimates to 0-100, snap completed travel to the exact endpoint, and publish snapshots without writing NVS per tick. A calibrated command may run for the selected duration plus 25% and 2 seconds; exceeding that bound stops the motor, sets `last_error`, and requires a new command.

- [ ] **Step 4: Persist stable position and interrupted-motion state**

At the start of a movement save `{position, true}` once. At controlled Stop or an endpoint save `{position, false}`. On boot, `was_moving=true` restores the numeric estimate with `position_verified=false`; reaching either endpoint makes it verified. Do not erase travel calibration for an unverified position.

- [ ] **Step 5: Handle live configuration changes safely**

`BLIND_CMD_CONFIG_CHANGED` stops movement and refreshes reversal/calibration settings. Changing a reversal option therefore cannot leave the motor running with stale direction state.

- [ ] **Step 6: Add controller-failure motor protection**

Register the controller with the ESP-IDF task watchdog without registering network clients as prerequisites for motion. An unrecoverable controller fault or initialization failure must call `motor_set(MOTOR_STOP)` before reset/error propagation; network failures remain nonfatal and must not trigger this path.

- [ ] **Step 7: Build and verify command validation**

Run: `pio run`
Expected: `SUCCESS`. Before buttons are attached, inspect the uncalibrated Set Position path with a debugger or temporary serial invocation only if needed; any temporary invocation must be removed before the task ends. Confirm rejection and no motor motion.

### Task 3: Physical Buttons and Complete Button-Only Calibration

**Files:**
- Create: `src/buttons.h`
- Create: `src/buttons.c`
- Modify: `src/main.c`
- Modify: `src/blind_controller.c`

**Interfaces:**
- Consumes: `blind_controller_post`, `blind_controller_get_snapshot`, and `blind_config_get`.
- Produces: `esp_err_t buttons_init(void);` which starts nonblocking input sampling and posts controller commands; no other module reads button GPIOs.

- [ ] **Step 1: Implement debounced two-button input**

Sample every 10 ms with 30 ms debounce. Apply `buttons_reversed` before posting Open/Close. Generate a distinct simultaneous-hold event only after both buttons remain down for 5000 ms, and do not also emit short-press commands for that hold.

- [ ] **Step 2: Implement normal button semantics**

In normal movement, either Open or Close posts Stop. While stopped, Open/Close posts the corresponding full or uncalibrated manual movement. A simultaneous hold posts `BLIND_CMD_TOGGLE_CALIBRATION`.

- [ ] **Step 3: Implement the calibration state machine**

Entry stops motion and sets `CALIBRATION_READY_OPEN`. Open starts timing; the next Open stops and records opening duration, then sets `CALIBRATION_READY_CLOSE`. Close starts timing; the next Close stops, validates both nonzero durations, stores them together through `blind_config_save_calibration`, and returns to Idle at verified 0%. `BLIND_CMD_CANCEL_CALIBRATION`, another five-second hold, or timeout stops motion and preserves the previous pair.

- [ ] **Step 4: Build and verify normal physical control**

Run: `pio run`, then flash and use the real buttons and motor.
Expected: short presses start/stop correctly, either button stops movement, a 120-second uncalibrated run stops without hanging, and an uncalibrated position target still causes no motion.

- [ ] **Step 5: Verify calibration and persistence without a computer UI**

Calibrate from fully closed using only the buttons. Confirm separate timings, full open/close, partial Stop, endpoint correction, cancellation preserving old values, and travel times surviving reset.

- [ ] **Step 6: Verify interrupted position and Stop independence**

Reset power during a partial move; the restored position must be unverified until an endpoint is reached. While repeatedly reconnecting USB serial or generating other nonmotor work, confirm a physical Stop still stops promptly.

### Task 4: Wi-Fi Station and Recovery Access Point

**Files:**
- Create: `src/network.h`
- Create: `src/network.c`
- Modify: `src/main.c`

**Interfaces:**
- Consumes: Wi-Fi fields and `node_id` from `blind_config_get`.
- Produces:

```c
esp_err_t network_init(void);
bool network_station_connected(void);
bool network_setup_ap_active(void);
esp_err_t network_get_station_ip(char *out, size_t out_size);
esp_err_t network_apply_config(void);
```

- [ ] **Step 1: Implement nonblocking station and reconnect behavior**

Initialize ESP-IDF Wi-Fi and event handling after controller/button startup. Saved credentials start station mode; reconnect uses bounded backoff and never posts blind commands or blocks the controller.

- [ ] **Step 2: Implement setup AP fallback**

With no credentials, start an open setup AP named `SmartBlind-` plus the MAC suffix. If saved station service remains disconnected for 60 seconds, enable the same recovery AP while station retries continue. `network_apply_config` validates and applies new credentials without resetting calibration or requesting motion.

- [ ] **Step 3: Build and verify networking alongside motor control**

Run: `pio run`
Expected: `SUCCESS`. Join a phone/computer to the first-boot AP and confirm it remains responsive while physical Open/Close/Stop operates. Station association and reconnection are verified through the setup UI in Task 5; no network event may start motion.

### Task 5: Authenticated Full-Management Web Application

**Files:**
- Create: `src/web/index.html`
- Create: `src/web/app.js`
- Create: `src/web/style.css`
- Create: `src/web_assets.h`
- Create: `src/web_assets.c`
- Create: `src/web_server.h`
- Create: `src/web_server.c`
- Modify: `src/CMakeLists.txt`
- Modify: `src/main.c`

**Interfaces:**
- Consumes: controller, configuration, and network interfaces from Tasks 1-4.
- Produces: `esp_err_t web_server_start(void);` and these LAN HTTP routes:

```text
GET  /                     embedded management application
GET  /api/status           sanitized config, network state, and blind_snapshot_t
POST /api/setup            one-time administrator/Wi-Fi setup while no password exists
POST /api/command          {"action":"open|close|stop|set_position", "position":0..100}
POST /api/calibration      {"action":"start|cancel"}
POST /api/config           writable settings; password fields are write-only
```

- [ ] **Step 1: Replace source globbing with explicit sources and embedded assets**

List C sources in `src/CMakeLists.txt` and embed the three files under `src/web`. Use generated binary symbols only through `web_assets.c`; the page must make no CDN or internet requests.

- [ ] **Step 2: Build the single-page management interface**

Provide Open, Close, Stop, a 0-100 slider, position verified/estimated text, controller/calibration state, last error, Wi-Fi/MQTT state, version/uptime, all configuration fields, both reversal toggles, calibration Start/Cancel and instructions, and the later OTA upload control. Disable position targeting when uncalibrated. Show the no-feedback safety limitation in the calibration/help text.

- [ ] **Step 3: Implement JSON/form endpoints through the controller**

Use bounded request bodies and strict field/range validation. Commands call `blind_controller_post`; configuration changes call `blind_config_update` followed by `BLIND_CMD_CONFIG_CHANGED`, and network changes call `network_apply_config`. Status never includes Wi-Fi, MQTT, or administrator password/hash fields. Calibration Open/Close uses the same command route and stage rules as physical buttons.

- [ ] **Step 4: Add one consistent administrator boundary**

While no administrator password exists, allow `/api/setup` and the setup page; setup sets a password of at least 8 characters. Once set, require HTTP Basic authentication for the page and every API, including status, commands, settings, and calibration. Reject setup after a password exists. Do not log Authorization headers or passwords.

- [ ] **Step 5: Build and exercise the real browser flows**

Run: `pio run`, flash, and open the device address in a browser.
Expected: first-boot setup succeeds; after setup, unauthenticated `curl http://$BLIND_IP/api/status` returns 401, authenticated status returns 200, and neither response nor serial logs contain any saved password. Browser Open/Close/Stop, partial target, calibration, reversal toggles, and Wi-Fi/MQTT settings all work without Home Assistant.

- [ ] **Step 6: Verify network failure does not affect local control**

Run an invalid or slow configuration request while the blind moves and confirm physical Stop remains prompt. Confirm that applying reversal settings first stops motion and that a reload never duplicates HTTP handlers or motor tasks.

### Task 6: Browser OTA with Validation and Rollback

**Files:**
- Create: `src/ota_update.h`
- Create: `src/ota_update.c`
- Create: `partitions.csv`
- Modify: `src/blind_controller.h`
- Modify: `src/blind_controller.c`
- Modify: `src/web_server.c`
- Modify: `src/web/app.js`
- Modify: `src/web/index.html`
- Modify: `src/main.c`
- Modify: `sdkconfig.esp32-c3-devkitm-1`

**Interfaces:**
- Consumes: authenticated HTTP upload and ESP-IDF OTA/partition APIs.
- Produces: `esp_err_t ota_confirm_running_app(void);` for `app_main`, plus `POST /api/ota` accepting one raw firmware image in the request body.

- [ ] **Step 1: Enable the standard two-OTA partition layout and rollback**

Select the custom `partitions.csv` two-OTA layout for the confirmed 4 MB flash: retain NVS at 0x9000/0x6000 and PHY at 0xf000/0x1000, place OTA data at 0x10000/0x2000, and give each app slot 0x180000 bytes starting at 0x20000 and 0x1A0000. Enable application rollback and set configured flash size to 4 MB. `app_main` calls `ota_confirm_running_app` only after NVS, motor, controller, and buttons initialize successfully; network availability is not a validity condition.

- [ ] **Step 2: Implement authenticated streamed upload**

Stop motion before writing. Stream the request body to the inactive OTA slot with `esp_ota_begin`, `esp_ota_write`, and `esp_ota_end`; require a nonempty complete valid image, reject malformed/truncated uploads, erase no NVS data, and reboot only after the client receives a success response.

- [ ] **Step 3: Add the browser upload control**

Require explicit file selection and confirmation, show upload progress/result, and warn that power must remain connected. Send the raw file to `/api/ota` using the same administrator authentication.

- [ ] **Step 4: Build and verify failure recovery**

Run: `pio run`
Expected: `SUCCESS` and each application image fits its OTA slot. Upload a corrupt file and interrupt a valid upload; both must fail without rebooting into a broken application. Upload the valid `.pio/build/esp32-c3-devkitm-1/firmware.bin`, confirm version/settings/calibration retention, then verify rollback using an unconfirmed test image and restore the confirmed build afterward.

### Task 7: Home Assistant MQTT Discovery and Control

**Files:**
- Create: `src/ha_mqtt.h`
- Create: `src/ha_mqtt.c`
- Create: `src/idf_component.yml`
- Create: `dependencies.lock`
- Modify: `src/main.c`
- Modify: `src/web_server.c`
- Modify: `src/CMakeLists.txt`
- Modify: `src/web/index.html`
- Modify: `src/web/app.js`

**Interfaces:**
- Consumes: configuration, network state, `blind_controller_post`, and `blind_controller_get_snapshot`.
- Produces: `esp_err_t ha_mqtt_init(void);` and `esp_err_t ha_mqtt_apply_config(void);`; MQTT callbacks validate and enqueue commands but never drive the motor directly.

- [ ] **Step 1: Implement broker lifecycle and availability**

Connect only when station Wi-Fi and `mqtt_uri` are available. Use stable client/node IDs, clean reconnects, a last will of `offline`, and birth/availability `online`. Reconnection publishes discovery and current state but never posts motion.

- [ ] **Step 2: Publish cover and reversal discovery**

Under `<discovery_prefix>/cover/<node_id>/config`, advertise a cover with command topic `<node_id>/cover/command`, position command topic `<node_id>/cover/set_position`, state topic `<node_id>/cover/state`, position state topic `<node_id>/cover/position`, and availability topic `<node_id>/availability`. Use payloads `OPEN`, `CLOSE`, `STOP`, `opening`, `closing`, `open`, `closed`, and `stopped`. Add motor-reverse and button-swap MQTT switch discovery using the same configuration update path as the web UI. Include standard device name, identifiers, model, and firmware version. When `discovery_enabled` is false, clear the retained discovery records with empty retained payloads and do not republish them until re-enabled.

- [ ] **Step 3: Handle commands and state reporting**

Validate numeric positions 0-100, reject uncalibrated targets, and enqueue Open/Close/Stop. Publish position at 250 ms intervals while moving and immediately after a stop/state transition, without NVS writes per report. Publish reversal switch state after configuration changes and retain discovery/state as appropriate; availability remains last-will controlled.

- [ ] **Step 4: Build and verify with the real MQTT broker and Home Assistant**

Run: `pio run`, configure the test broker, and restart the device.
Expected: `SUCCESS`; HA automatically creates one position-capable cover and two reversal switches. Verify Open/Close/Stop, slider targets, opening/closing state, endpoint values, availability after power loss, and both toggles. Confirm physical Stop works while MQTT requests are arriving and that broker/Wi-Fi reconnection causes no motion.

- [ ] **Step 5: Verify HA-owned grouping and sun following**

In Home Assistant, create a group containing at least two blind covers and a sun-elevation automation that sends ordinary `cover.set_position` commands. Verify group position control and sun-triggered targets without adding any group or solar mode to firmware.

### Task 8: End-to-End Regression and Deliverable Check

**Files:**
- Modify only files implicated by a regression discovered in Tasks 1-7; no new documentation, test, or scaffolding files.

**Interfaces:**
- Consumes: all prior interfaces and the approved design.
- Produces: the complete buildable firmware and a verified list of any hardware checks that still require the user's equipment.

- [ ] **Step 1: Run the standard clean build**

Run: `pio run -t clean && pio run`
Expected: final `SUCCESS`, no unresolved warnings introduced by the implementation, and both OTA slots large enough for the image.

- [ ] **Step 2: Repeat the complete physical safety sequence**

Check motor/button reversal, debounce, either-button Stop, direction-change dead time, uncalibrated manual movement, two-way calibration, cancellation, partial positions, endpoints, timeout, and reset during motion. No network operation may bypass Stop or create motion.

- [ ] **Step 3: Repeat standalone and HA workflows**

Check first-boot AP, authenticated full web management, Wi-Fi/MQTT loss and recovery, browser OTA success/failure, discovery/availability, position commands, reversal switches, an HA group, and a sun automation.

- [ ] **Step 4: Inspect the final project for unintended artifacts**

List project changes and remove only logs, temporary serial invocations, test images, or build byproducts created by implementation that are not part of the deliverable. Do not remove pre-existing files. Report any hardware-dependent check that could not be executed rather than claiming it passed.
