(() => {
  "use strict";

  const byId = (id) => document.getElementById(id);
  const setupView = byId("setup-view");
  const managerView = byId("manager-view");
  const setupForm = byId("setup-form");
  const configForm = byId("config-form");
  const positionForm = byId("position-form");
  const calibrationForm = byId("calibration-form");
  const otaForm = byId("ota-form");
  const otaFile = byId("ota-file");
  const otaSubmit = byId("ota-submit");
  const otaProgress = byId("ota-progress");
  const otaProgressGroup = byId("ota-progress-group");
  const positionSlider = byId("position-slider");
  const notice = byId("notice");
  const errorBox = byId("error");
  let configDirty = false;
  let configLoaded = false;
  let loadedMqttUri = "";
  let targetDirty = false;
  let refreshing = false;
  let otaUploading = false;

  const stateNames = ["Idle", "Opening", "Closing", "Calibrating", "Error"];
  const mqttStateNames = {
    unavailable: "Unavailable",
    not_configured: "Not configured",
    waiting_for_wifi: "Waiting for Wi-Fi",
    connecting: "Connecting",
    connected: "Connected",
    error: "Connection error",
    invalid_config: "Invalid MQTT or identity settings"
  };
  const stageNames = {
    none: "Not calibrating",
    ready_open: "Ready: press Open to begin",
    opening: "Opening: press Open at the open endpoint",
    ready_close: "Ready: press Close to begin",
    closing: "Closing: press Close at the closed endpoint"
  };

  function setText(id, value) {
    byId(id).textContent = value;
  }

  function showNotice(message) {
    errorBox.hidden = true;
    errorBox.textContent = "";
    notice.textContent = message;
  }

  function showError(message) {
    notice.textContent = "";
    errorBox.textContent = message;
    errorBox.hidden = false;
  }

  async function api(path, options = {}) {
    const request = { ...options, headers: { Accept: "application/json", ...(options.headers || {}) } };
    if (request.json !== undefined) {
      request.headers["Content-Type"] = "application/json";
      request.body = JSON.stringify(request.json);
      request.method = "POST";
      delete request.json;
    }
    const response = await fetch(path, request);
    const text = await response.text();
    let result = {};
    if (text) {
      try {
        result = JSON.parse(text);
      } catch {
        result = {};
      }
    }
    if (!response.ok) {
      if (response.status === 401) {
        throw new Error("Authentication required. Sign in as admin; your browser may request credentials again.");
      }
      throw new Error(result.error || `Request failed (${response.status}).`);
    }
    return result;
  }

  function formatDuration(milliseconds) {
    return milliseconds > 0 ? `${milliseconds} ms (${(milliseconds / 1000).toFixed(2)} s)` : "Not measured";
  }

  function formatUptime(totalSeconds) {
    const seconds = Math.floor(totalSeconds);
    const days = Math.floor(seconds / 86400);
    const hours = Math.floor((seconds % 86400) / 3600);
    const minutes = Math.floor((seconds % 3600) / 60);
    const remainder = seconds % 60;
    return `${days}d ${hours}h ${minutes}m ${remainder}s`;
  }

  function populateConfig(config) {
    loadedMqttUri = config.mqtt_uri || "";
    const values = {
      "device-name": config.device_name,
      "node-id": config.node_id,
      "discovery-prefix": config.discovery_prefix,
      "wifi-ssid": config.wifi_ssid,
      "mqtt-uri": config.mqtt_uri,
      "mqtt-username": config.mqtt_username
    };
    for (const [id, value] of Object.entries(values)) {
      byId(id).value = value || "";
    }
    byId("discovery-enabled").checked = Boolean(config.discovery_enabled);
    byId("motor-reversed").checked = Boolean(config.motor_reversed);
    byId("buttons-reversed").checked = Boolean(config.buttons_reversed);
    for (const id of ["wifi-password", "mqtt-password", "admin-password"]) {
      byId(id).value = "";
    }
    for (const id of ["clear-wifi-password", "clear-mqtt-password"]) {
      byId(id).checked = false;
      byId(id).dispatchEvent(new Event("change"));
    }
    setText("open-travel", formatDuration(config.open_travel_ms));
    setText("close-travel", formatDuration(config.close_travel_ms));
    configDirty = false;
    configLoaded = true;
  }

  function render(status) {
    const blind = status.blind;
    const network = status.network;
    setupView.hidden = !status.setup_required;
    managerView.hidden = status.setup_required;

    setText("position-value", `${blind.position}%`);
    setText("position-confidence", `${blind.position_verified ? "Verified endpoint" : "Estimated / unverified"} · ${blind.calibrated ? "Calibrated" : "Uncalibrated"}`);
    setText("controller-state", stateNames[blind.state] || blind.state);
    setText("calibration-state", stageNames[blind.calibration_stage] || blind.calibration_stage);
    setText("calibration-stage-detail", stageNames[blind.calibration_stage] || blind.calibration_stage);
    setText("last-error", blind.last_error || "None");
    setText("wifi-state", network.station_connected ? "Connected" : "Disconnected");
    setText("ap-state", network.setup_ap_active ? "Active" : "Inactive");
    setText("station-ip", network.station_ip || "Not assigned");
    setText("mqtt-state", mqttStateNames[network.mqtt.state] || network.mqtt.state);
    setText("mqtt-configured", network.mqtt.configured ? "Configured" : "Not configured");
    setText("firmware-version", status.firmware.version);
    setText("uptime", formatUptime(status.firmware.uptime_seconds));

    positionSlider.disabled = !blind.calibrated || Boolean(blind.ota_locked);
    byId("position-submit").disabled = !blind.calibrated || Boolean(blind.ota_locked);
    byId("open-button").disabled = Boolean(blind.ota_locked);
    byId("close-button").disabled = Boolean(blind.ota_locked);
    calibrationForm.querySelector('button[type="submit"]').disabled = Boolean(blind.ota_locked);
    if (!targetDirty) {
      positionSlider.value = String(blind.position);
      byId("position-output").value = `${blind.position}%`;
    }
    if (!configDirty || !configLoaded) {
      populateConfig(status.config);
    }
  }

  async function refresh() {
    if (refreshing) {
      return;
    }
    refreshing = true;
    try {
      const status = await api("/api/status");
      render(status);
      setText("connection-badge", "Online");
    } catch (error) {
      setText("connection-badge", "Unavailable");
      if (!configLoaded) {
        showError(error.message);
      }
    } finally {
      refreshing = false;
    }
  }

  async function submitForm(form, payload, successMessage) {
    const submit = form.querySelector('button[type="submit"]');
    if (submit) {
      submit.disabled = true;
    }
    try {
      await api(form.action, { json: payload });
      showNotice(successMessage);
      await refresh();
      return true;
    } catch (error) {
      showError(error.message);
      return false;
    } finally {
      if (submit) {
        submit.disabled = false;
      }
    }
  }

  async function command(action, position) {
    const payload = { action };
    if (action === "set_position") {
      payload.position = position;
    }
    try {
      await api("/api/command", { json: payload });
      showNotice(action === "stop" ? "Stop requested." : "Command accepted by the controller.");
      await refresh();
      return true;
    } catch (error) {
      showError(error.message);
      return false;
    }
  }

  setupForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    const password = byId("setup-password");
    const confirmation = byId("setup-password-confirm");
    confirmation.setCustomValidity(password.value === confirmation.value ? "" : "Passwords do not match.");
    if (!setupForm.reportValidity()) {
      return;
    }
    const saved = await submitForm(setupForm, {
      password: password.value,
      wifi_ssid: byId("setup-ssid").value,
      wifi_password: byId("setup-wifi-password").value
    }, "Setup saved. Reconnect if Wi-Fi changed, then reload and sign in as admin.");
    if (saved) {
      password.value = "";
      confirmation.value = "";
      byId("setup-wifi-password").value = "";
    }
  });

  byId("setup-password-confirm").addEventListener("input", () => {
    byId("setup-password-confirm").setCustomValidity("");
  });

  for (const [buttonId, action] of [["open-button", "open"], ["close-button", "close"], ["stop-button", "stop"]]) {
    byId(buttonId).addEventListener("click", () => command(action));
  }

  positionSlider.addEventListener("input", () => {
    targetDirty = true;
    byId("position-output").value = `${positionSlider.value}%`;
  });

  positionForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    if (positionSlider.disabled) {
      showError("Calibrate the blind before using position targeting.");
      return;
    }
    if (await command("set_position", Number(positionSlider.value))) {
      targetDirty = false;
    }
  });

  calibrationForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    await submitForm(calibrationForm, { action: "start" }, "Calibration started. Follow the stage instructions and supervise movement.");
  });

  byId("calibration-cancel").addEventListener("click", async () => {
    try {
      await api("/api/calibration", { json: { action: "cancel" } });
      showNotice("Calibration cancelled; Stop was routed through the controller.");
      await refresh();
    } catch (error) {
      showError(error.message);
    }
  });

  configForm.addEventListener("input", () => {
    configDirty = true;
  });

  for (const [checkboxId, passwordId] of [["clear-wifi-password", "wifi-password"], ["clear-mqtt-password", "mqtt-password"]]) {
    byId(checkboxId).addEventListener("change", () => {
      const clear = byId(checkboxId).checked;
      const password = byId(passwordId);
      password.disabled = clear;
      if (clear) {
        password.value = "";
      }
    });
  }

  configForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    if (!configForm.reportValidity()) {
      return;
    }
    const payload = {
      device_name: byId("device-name").value,
      node_id: byId("node-id").value,
      discovery_prefix: byId("discovery-prefix").value,
      discovery_enabled: byId("discovery-enabled").checked,
      motor_reversed: byId("motor-reversed").checked,
      buttons_reversed: byId("buttons-reversed").checked,
      wifi_ssid: byId("wifi-ssid").value,
      mqtt_username: byId("mqtt-username").value
    };
    if (byId("mqtt-uri").value !== loadedMqttUri) {
      payload.mqtt_uri = byId("mqtt-uri").value;
    }
    for (const [passwordId, clearId, key] of [["wifi-password", "clear-wifi-password", "wifi_password"], ["mqtt-password", "clear-mqtt-password", "mqtt_password"]]) {
      if (byId(clearId).checked) {
        payload[key] = "";
      } else if (byId(passwordId).value !== "") {
        payload[key] = byId(passwordId).value;
      }
    }
    if (byId("admin-password").value !== "") {
      payload.admin_password = byId("admin-password").value;
    }
    const saved = await submitForm(configForm, payload, "Settings saved. Motion was stopped; reconnect if the network changed.");
    if (saved) {
      configDirty = false;
      await refresh();
    }
  });

  function uploadFirmware(file) {
    return new Promise((resolve, reject) => {
      const request = new XMLHttpRequest();
      request.open("POST", otaForm.action);
      request.setRequestHeader("Accept", "application/json");
      request.setRequestHeader("Content-Type", "application/octet-stream");
      request.upload.addEventListener("progress", (event) => {
        if (!event.lengthComputable || event.total === 0) {
          return;
        }
        const percent = Math.min(100, Math.round((event.loaded / event.total) * 100));
        otaProgress.value = percent;
        setText("ota-status", `Uploading firmware: ${percent}%. Keep power connected.`);
      });
      request.addEventListener("load", () => {
        let result = {};
        if (request.responseText) {
          try {
            result = JSON.parse(request.responseText);
          } catch {
            result = {};
          }
        }
        if (request.status >= 200 && request.status < 300) {
          resolve();
          return;
        }
        if (request.status === 401) {
          reject(new Error("Authentication required. Sign in as admin; your browser may request credentials again."));
          return;
        }
        reject(new Error(result.error || `Firmware upload failed (${request.status}).`));
      });
      request.addEventListener("error", () => {
        reject(new Error("Upload connection failed or the controller rebooted. Reload to verify the running firmware."));
      });
      request.addEventListener("abort", () => {
        reject(new Error("Firmware upload was cancelled. Reload to verify the controller state."));
      });
      request.send(file);
    });
  }

  otaFile.addEventListener("change", () => {
    const file = otaFile.files[0];
    otaProgress.value = 0;
    otaProgressGroup.hidden = true;
    setText("ota-status", file ? `${file.name} selected (${file.size} bytes).` : "No firmware selected.");
  });

  otaForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    if (otaUploading || !otaForm.reportValidity()) {
      return;
    }
    const file = otaFile.files[0];
    if (!file || file.size === 0) {
      showError("Select a nonempty firmware image.");
      return;
    }
    if (!window.confirm(`Upload ${file.name} and reboot the controller? Keep power connected throughout the update.`)) {
      return;
    }

    otaUploading = true;
    let succeeded = false;
    otaFile.disabled = true;
    otaSubmit.disabled = true;
    otaProgress.value = 0;
    otaProgressGroup.hidden = false;
    setText("ota-status", "Preparing controller and stopping motion. Keep power connected.");
    try {
      await uploadFirmware(file);
      succeeded = true;
      otaProgress.value = 100;
      setText("ota-status", "Firmware validated. The controller is rebooting; keep power connected.");
      showNotice("Firmware accepted. Wait for the controller to reboot, then reload this page.");
    } catch (error) {
      setText("ota-status", "Upload did not complete. Reload to verify the controller state before retrying.");
      showError(error.message);
    } finally {
      otaUploading = false;
      if (!succeeded) {
        otaFile.disabled = false;
        otaSubmit.disabled = false;
      }
    }
  });

  document.addEventListener("visibilitychange", () => {
    if (!document.hidden) {
      refresh();
    }
  });

  refresh();
  window.setInterval(refresh, 2000);
})();
