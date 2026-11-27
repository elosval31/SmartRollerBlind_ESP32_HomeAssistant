# Smart Roller Blind Firmware Design

## Intent

Build reusable firmware for an ESP32-C3 SuperMini driving one JGY-370 12V worm-gear roller-blind motor through a TB6612FNG driver. Each blind is independently safe and useful from its physical buttons and embedded web interface, with automatic Home Assistant cover discovery when Wi-Fi and MQTT are available. Multiple blinds, including a bay-window group and sun-following behavior, are coordinated by Home Assistant rather than by direct device-to-device communication.

## Goals

- Expose one Home Assistant cover per blind with Open, Close, Stop, state, and 0-100% position control.
- Provide dedicated physical Open and Close buttons; either button stops an in-progress movement.
- Support complete two-direction travel-time calibration using only the two buttons.
- Provide persistent motor-direction and button-swap settings so reversed wiring needs no soldering changes.
- Provide an embedded web UI for control, setup, calibration, diagnostics, reversal settings, and firmware upload.
- Support initial Wi-Fi setup and recovery through a temporary device access point.
- Support OTA firmware updates after the initial USB flash, using validated dual-partition updates and rollback protection.
- Keep physical motor control working during Wi-Fi, MQTT, Home Assistant, or browser outages.
- Let Home Assistant coordinate groups and sun-based automations using standard cover entities.

## Non-goals and anti-goals

- No encoder, current sensing, limit switches, obstruction detection, or manual-movement detection with the listed hardware.
- No claim that intermediate positions are measured; they are estimates derived from elapsed travel time.
- No direct ESP32-to-ESP32 grouping, leader election, sun calculations, or solar schedules in firmware.
- No cloud dependency, externally hosted web assets, or requirement for Home Assistant during local operation.
- No support for multiple motors per ESP32 in the initial version.
- No internet exposure of the management or OTA interface.
- Failure includes movement that ignores a physical Stop press because networking is busy, loss of calibration after reboot, or an interrupted OTA making the device unbootable.

## Hardware and constraints

- ESP32-C3 SuperMini, TB6612FNG, JGY-370 12V 40RPM motor, Mini-360 5V buck converter, 12V 1A-or-greater supply, and two tactile buttons.
- The Mini-360 supplies 5V to the ESP32 SuperMini's 5V input. ESP32 logic and TB6612 VCC/STBY use 3.3V; TB6612 VM uses 12V. All grounds are common.
- Buttons are active-low and connect between their GPIO and ground, using internal pull-ups. No external button pull-ups are required.
- Proposed default wiring, subject to the user's actual build: Open button GPIO0, Close button GPIO1, TB6612 AIN1 GPIO3, AIN2 GPIO4, PWMA GPIO5, and STBY GPIO6. Pin assignments are compile-time configuration; motor and button reversal are runtime settings.
- TB6612 direction changes include a short all-off/dead-time interval. Stopping uses short braking followed by driver standby; a worm gear should also resist back-driving.
- Motor output is fixed-speed in the initial version. PWM still controls enable/disable and leaves room for a future duty setting, but soft start and variable-speed positioning are not required.
- With no feedback, the firmware cannot detect a jam, slipping, a detached blind, or movement while power is off. These limitations must be visible in documentation and the web UI.

## Approaches considered

### Custom ESP-IDF firmware with MQTT discovery — selected

Keep the current PlatformIO ESP-IDF C project. Implement the motor state machine, buttons, configuration, web UI, MQTT discovery, and OTA directly. This best supports the exact calibration and management workflow and avoids external web dependencies. It requires an MQTT broker, normally Mosquitto in Home Assistant, and more firmware implementation than ESPHome.

### ESPHome with custom components

ESPHome would provide native Home Assistant API integration and existing OTA/network infrastructure. The full custom calibration workflow and management UI would still need custom C++ components, and the existing C ESP-IDF project would change substantially. Not selected.

### Custom implementation of Home Assistant's native API

This would avoid MQTT but require maintaining a second network protocol alongside the web interface without improving the requested behavior. Not selected.

## Runtime architecture

A single motor-command arbiter owns all movement requests. Physical buttons, web requests, and MQTT commands only submit requests; none directly manipulate motor GPIOs. This prevents conflicting commands and ensures physical Stop remains independent of network state.

The firmware is divided into these responsibilities:

- **Motor driver:** TB6612 initialization, direction, braking, standby, dead time, and a hard maximum-runtime cutoff.
- **Blind controller:** movement state, target positions, endpoint handling, estimated position, calibration, and persistence.
- **Button input:** interrupt or polling-based sampling, debounce, short press, simultaneous five-second hold, and calibration input.
- **Configuration:** validated settings and NVS persistence for Wi-Fi, MQTT, device identity, web credentials, reversal options, and travel durations.
- **Network manager:** nonblocking Wi-Fi station operation, setup access point, reconnections, and MQTT availability.
- **Home Assistant adapter:** MQTT discovery, commands, state/position reports, availability, and reversal switches.
- **Web application:** embedded static assets plus authenticated JSON/form endpoints and OTA upload.
- **OTA manager:** image validation, partition selection, boot confirmation, and rollback behavior.

FreeRTOS task priorities, queue depths, exact module boundaries, and HTTP route names are builder decisions. Network callbacks must not block the motor-control path. Watchdog and error handling must return the motor to a stopped state on unrecoverable controller faults.

## Normal movement and position model

`0%` means fully closed and `100%` means fully open. Calibration stores independent full-travel durations for both directions. During movement, position is estimated from monotonic elapsed time and the active direction's calibrated duration, clamped to 0-100%. Reaching a calibrated endpoint snaps the estimate to exactly 0 or 100, eliminating accumulated error at each full traversal.

Normal button behavior:

- Open while stopped starts full opening; Close while stopped starts full closing.
- Either button while moving stops immediately. A later button press starts a new movement.
- Both buttons held for five seconds enters or cancels calibration, but only when this cannot be confused with a normal Stop press.
- Motor reversal swaps the logical direction at the driver. Button reversal swaps Open and Close semantics. Changing either option while moving first stops the motor.

Web, MQTT, and Home Assistant commands pass through the same controller. A new target may reverse direction only after the configured dead time. Stop always wins over a queued target. Position reports are published at a modest periodic rate while moving and after every stop, without writing NVS on every update.

Calibration, reversal settings, and the last stable estimated position persist across reboots. Position is written on controlled stops, not on every timer tick. The device records whether shutdown occurred during movement; after an interrupted movement, it reports the restored position as an unverified estimate until an endpoint is reached. Calibration itself is never discarded because position is uncertain.

Before calibration, directional button and web commands provide manual movement that requires another press or Stop to end; position-target commands are rejected. An uncalibrated safety timeout stops the motor. After calibration, full-travel commands use the measured durations, and the maximum continuous runtime is the applicable duration plus a bounded margin. Reaching a timeout without an endpoint stops the motor and exposes an error instead of running indefinitely.

## Button-only calibration

Calibration measures both directions separately and never silently replaces valid previous values:

1. Before entering calibration, use normal manual movement to position the blind fully closed.
2. Hold both buttons for five seconds to enter calibration. Entry stops all motion.
3. Press Open to begin opening. Press Open again at fully open to stop and record opening duration.
4. Press Close to begin closing. Press Close again at fully closed to stop and record closing duration.
5. Valid nonzero durations are saved together and the blind returns to normal operation at known 0% position.
6. Hold both buttons for five seconds at any calibration stage to cancel, stop the motor, and retain the previous calibration.

A safety timeout also stops the motor and leaves calibration unfinished. The web UI may show the current calibration stage and offer the same workflow, but a browser or computer is not required. Button feedback uses movement stages and, if confirmed on the selected board, the onboard status LED; no external display is assumed.

## Wi-Fi and local web management

Physical buttons and motor control start before and independently of networking. On first boot without valid Wi-Fi credentials, the device starts a uniquely named setup access point. If configured Wi-Fi remains unreachable for a bounded period, setup AP mode is re-enabled while station retries continue. Restoring Wi-Fi does not interrupt motor operation.

The web UI is embedded in firmware and works without internet access. It provides:

- Open, Close, Stop, and a 0-100% position slider with estimated/unverified status.
- Controller state, calibration stage, last error, Wi-Fi/MQTT status, firmware version, and uptime.
- Wi-Fi and MQTT connection settings, device name, and Home Assistant discovery enable/disable.
- Motor-reverse and button-swap toggles.
- Calibration start/cancel and measured travel durations.
- Authenticated firmware-image upload and reboot after a successful update.

The first-boot setup AP is for initial configuration. Once configured, management, settings, calibration, and OTA routes require an administrator password set during setup; basic local HTTP authentication is sufficient for this LAN-only design. Basic status and manual control use the same authentication boundary so the whole web application has one consistent access rule. The device is not intended for port forwarding or direct internet exposure. Secrets are not returned by status APIs or written to logs.

## Home Assistant and MQTT

Each device has a stable node identity derived from its configured name plus unique hardware identity. MQTT topics and discovery IDs remain stable across reboots. Discovery follows Home Assistant's MQTT cover conventions and includes:

- One cover with Open, Close, Stop, opening/closing/open/closed state, current position, and target-position command.
- Motor-reverse and button-swap switch entities, if MQTT configuration is enabled.
- Diagnostic state as needed without flooding MQTT with high-frequency position updates.
- Birth/availability handling and a broker last-will message so HA shows the blind unavailable after an unclean disconnect.

Commands are validated against calibration and current controller state. MQTT and web changes to reversal settings use the same validation and persistence path as physical operation. Home Assistant groups cover entities for bay-window control. Sun following is a Home Assistant automation using sun elevation and any user-selected conditions; it sends ordinary position commands and has no special firmware mode.

If MQTT or HA is unavailable, buttons and the web UI continue to work. If Wi-Fi is unavailable, buttons continue to work. Network reconnects never trigger movement.

## OTA and recovery

The initial flash over USB creates an OTA-capable partition layout with two application slots. Later updates use authenticated browser upload from the management UI. The update is written to the inactive slot and accepted only after ESP-IDF image validation and complete upload verification. A failed upload leaves the current firmware untouched.

After reboot into new firmware, the application must complete its startup self-check and mark the image valid. An image that repeatedly resets before confirmation rolls back to the previous slot. Updating firmware does not erase NVS configuration or calibration. Configuration records include a schema version so later firmware can migrate or reject incompatible settings deliberately.

## Verification

The deliverable must build with the project's standard `pio run` command. Bench and on-blind verification then covers:

1. Driver direction, braking, both reversal settings, button debounce, and Stop during every movement state.
2. Button-only calibration, cancellation without data loss, persistence across reboot, and independent directional timing.
3. Full and partial movement, position targets, endpoint correction, reversal while moving, uncalibrated behavior, and maximum-runtime cutoff.
4. Standalone web control with Wi-Fi available and HA/MQTT unavailable.
5. First-boot AP setup, Wi-Fi loss/recovery, authentication, and absence of secrets in responses/logs.
6. MQTT discovery, cover state and position commands, reversal entities, availability after disconnect, and HA group/sun automation through ordinary cover commands.
7. Successful OTA, rejected corrupt/incomplete upload, configuration retention, and rollback after unconfirmed boot.

Hardware-dependent checks require the user's actual blind and cannot be proven by compilation alone.

## Calls made for this design

The following are design defaults chosen for the user to review, not explicit user requirements: 0% closed and 100% open; either button stops motion; calibration starts from fully closed; fixed-speed motor output; proposed GPIO assignments; manual movement before calibration; position persistence with an unverified flag after interrupted movement; LAN-only authenticated management; MQTT reversal switches in addition to web toggles; and browser-upload OTA rather than URL-based or automatic updates.

## Left to the builder

Implementation details that do not change the requested behavior include concrete C module/file names, FreeRTOS task structure, MQTT topic spelling within the stated stability requirements, HTTP route spelling, embedded page layout, NVS key names, debounce and network timing constants within reasonable bounds, the exact travel timeout margins, partition-table file details, and board-status-LED support after verifying the SuperMini variant.
