/* ============================================================
   ESP-12E 4WD IoT Rover — Live MQTT WebSocket Dashboard
   ============================================================ */
(() => {
  "use strict";

  const STORAGE_KEY = "esp12e_rover_config_v1";
  const THEME_KEY = "esp12e_rover_theme";
  const DEFAULT_CONFIG = {
    brokerUrl: "wss://broker.emqx.io:8084/mqtt",
    roverId: "rover-7e4a9b2c",
    username: "",
    password: "",
    demoMode: false
  };

  const MOTOR_TABLE = {
    forward:        { fl:  1, fr:  1, rl:  1, rr:  1 },
    backward:       { fl: -1, fr: -1, rl: -1, rr: -1 },
    left:           { fl: -1, fr:  1, rl: -1, rr:  1 },
    right:          { fl:  1, fr: -1, rl:  1, rr: -1 },
    forward_left:   { fl:  0, fr:  1, rl:  0, rr:  1 },
    forward_right:  { fl:  1, fr:  0, rl:  1, rr:  0 },
    backward_left:  { fl:  0, fr: -1, rl:  0, rr: -1 },
    backward_right: { fl: -1, fr:  0, rl: -1, rr:  0 },
    strafe_left:    { fl: -1, fr:  1, rl:  1, rr: -1 },
    strafe_right:   { fl:  1, fr: -1, rl: -1, rr:  1 },
    test_fl_fwd:    { fl:  1, fr:  0, rl:  0, rr:  0 },
    test_fl_rev:    { fl: -1, fr:  0, rl:  0, rr:  0 },
    test_fr_fwd:    { fl:  0, fr:  1, rl:  0, rr:  0 },
    test_fr_rev:    { fl:  0, fr: -1, rl:  0, rr:  0 },
    test_rl_fwd:    { fl:  0, fr:  0, rl:  1, rr:  0 },
    test_rl_rev:    { fl:  0, fr:  0, rl: -1, rr:  0 },
    test_rr_fwd:    { fl:  0, fr:  0, rl:  0, rr:  1 },
    test_rr_rev:    { fl:  0, fr:  0, rl:  0, rr: -1 },
    stop:           { fl:  0, fr:  0, rl:  0, rr:  0 },
    estop:          { fl:  0, fr:  0, rl:  0, rr:  0 }
  };

  const VECTOR_MAP = {
    forward:        [160, 174, 160, 124],
    backward:       [160, 124, 160, 174],
    left:           [184, 150, 134, 150],
    right:          [134, 150, 184, 150],
    forward_left:   [178, 170, 140, 130],
    forward_right:  [142, 170, 180, 130],
    backward_left:  [178, 130, 140, 170],
    backward_right: [142, 130, 180, 170],
    strafe_left:    [186, 150, 132, 150],
    strafe_right:   [132, 150, 186, 150]
  };

  const KEY_TO_CMD = {
    w: "forward",
    arrowup: "forward",
    s: "backward",
    arrowdown: "backward",
    a: "left",
    arrowleft: "left",
    d: "right",
    arrowright: "right",
    q: "strafe_left",
    e: "strafe_right",
    " ": "stop"
  };

  // ---- Application State ----
  let config = loadConfig();
  let client = null;
  let driveMode = "hold";       // "hold" | "latch"
  let pulseDuration = 0;        // 0 = normal, >0 ms timed pulse
  let activeHoldCmd = null;
  let holdHeartbeatTimer = null;
  let seqCounter = 0;
  let txCount = 0;
  let rxCount = 0;
  let estopActive = false;
  let lastTelemetryAt = 0;
  let lastTelemetryObj = null;
  let activeFilter = "ALL";
  const pendingSeqTimes = new Map();
  const logs = [];
  const pressedKeys = new Set();

  // Demo simulator state
  let simTimer = null;
  let simBootTime = Date.now();
  let simPulseTimeout = null;
  const simState = {
    state: "stop",
    mode: "hold",
    estop: false,
    motors: { fl: 0, fr: 0, rl: 0, rr: 0 },
    invert: { fl: false, fr: false, rl: false, rr: false },
    failsafe_ms: 1500,
    telemetry_ms: 1000,
    cmd_count: 0,
    last_cmd: "boot",
    last_seq: 0
  };

  // ---- Helpers ----
  const $ = (id) => document.getElementById(id);

  function sanitizeRoverId(raw) {
    const clean = String(raw || "").trim().replace(/[^A-Za-z0-9_-]/g, "");
    return clean.length >= 3 ? clean.slice(0, 48) : DEFAULT_CONFIG.roverId;
  }

  function loadConfig() {
    let saved = {};
    try {
      saved = JSON.parse(localStorage.getItem(STORAGE_KEY) || "{}");
    } catch (_) {
      saved = {};
    }
    const urlId = new URLSearchParams(window.location.search).get("id");
    return {
      brokerUrl: saved.brokerUrl || DEFAULT_CONFIG.brokerUrl,
      roverId: sanitizeRoverId(urlId || saved.roverId || DEFAULT_CONFIG.roverId),
      username: saved.username || "",
      password: saved.password || "",
      demoMode: Boolean(saved.demoMode)
    };
  }

  function saveConfig() {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(config));
    } catch (_) { /* ignore storage errors */ }
  }

  function getTopics() {
    const base = `iot-rover/${config.roverId}`;
    return {
      base,
      cmd: `${base}/cmd`,
      config: `${base}/config`,
      telemetry: `${base}/telemetry`,
      status: `${base}/status`,
      event: `${base}/event`
    };
  }

  function fmtUptime(sec) {
    const s = Math.max(0, Math.floor(Number(sec) || 0));
    const h = Math.floor(s / 3600);
    const m = Math.floor((s % 3600) / 60);
    const rem = s % 60;
    if (h > 0) return `${h}h ${m}m ${rem}s`;
    if (m > 0) return `${m}m ${rem}s`;
    return `${rem}s`;
  }

  function fmtTime(d = new Date()) {
    return d.toLocaleTimeString("en-GB", { hour12: false });
  }

  let toastTimer = null;
  function showToast(msg) {
    const el = $("toast");
    el.textContent = msg;
    el.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { el.hidden = true; }, 2200);
  }

  function addLog(tag, message) {
    const entry = { ts: new Date(), tag, message: String(message) };
    logs.unshift(entry);
    if (logs.length > 200) logs.pop();
    renderLogs();
  }

  function renderLogs() {
    const container = $("log-list");
    container.textContent = "";
    const filtered = activeFilter === "ALL" ? logs : logs.filter((l) => l.tag === activeFilter);
    if (filtered.length === 0) {
      const empty = document.createElement("div");
      empty.className = "log-entry";
      empty.innerHTML = "";
      const ts = document.createElement("span");
      ts.className = "log-ts";
      ts.textContent = "--:--:--";
      const tag = document.createElement("span");
      tag.className = "log-tag tag-SYS";
      tag.textContent = "SYS";
      const msg = document.createElement("span");
      msg.className = "log-msg";
      msg.textContent = "No messages yet.";
      empty.append(ts, tag, msg);
      container.appendChild(empty);
      return;
    }
    const frag = document.createDocumentFragment();
    for (const item of filtered.slice(0, 80)) {
      const row = document.createElement("div");
      row.className = "log-entry";

      const ts = document.createElement("span");
      ts.className = "log-ts";
      ts.textContent = fmtTime(item.ts);

      const tag = document.createElement("span");
      tag.className = `log-tag tag-${item.tag}`;
      tag.textContent = item.tag;

      const msg = document.createElement("span");
      msg.className = "log-msg";
      msg.textContent = item.message;

      row.append(ts, tag, msg);
      frag.appendChild(row);
    }
    container.appendChild(frag);
  }

  // ---- UI Status Updates ----
  function setBrokerBadge(state, label) {
    const badge = $("broker-badge");
    badge.className = "pill";
    if (state === "online") badge.classList.add("pill-online");
    else if (state === "warn") badge.classList.add("pill-warn");
    else if (state === "offline") badge.classList.add("pill-offline");
    else badge.classList.add("pill-muted");
    $("broker-label").textContent = label;
  }

  function setRoverBadge(online, label) {
    const badge = $("rover-badge");
    badge.className = online ? "pill pill-online" : "pill pill-offline";
    $("rover-label").textContent = label;
  }

  function updateTopicLabels() {
    const t = getTopics();
    $("header-rover-id").textContent = config.roverId;
    $("topic-cmd-preview").textContent = t.cmd;
    $("topic-tel-preview").textContent = t.telemetry;
    $("dlg-topic-base").textContent = t.base;
  }

  function updateEstopUI(active) {
    estopActive = Boolean(active);
    const btn = $("estop-btn");
    $("estop-banner").hidden = !estopActive;
    if (estopActive) {
      btn.textContent = "CLEAR E-STOP";
      btn.classList.add("cleared-action");
    } else {
      btn.textContent = "E-STOP";
      btn.classList.remove("cleared-action");
    }
  }

  function updateWheelSVG(motors, stateName) {
    const pairs = [
      ["fl", "wheel-fl", "arrow-fl"],
      ["fr", "wheel-fr", "arrow-fr"],
      ["rl", "wheel-rl", "arrow-rl"],
      ["rr", "wheel-rr", "arrow-rr"]
    ];
    for (const [key, gId, arrowId] of pairs) {
      const dir = Number(motors?.[key] || 0);
      const g = $(gId);
      const a = $(arrowId);
      g.setAttribute("data-dir", String(dir));
      a.textContent = dir > 0 ? "↑" : dir < 0 ? "↓" : "·";
    }

    const vecGroup = $("vector-group");
    const vecLine = $("vector-line");
    const coords = VECTOR_MAP[stateName];
    if (coords) {
      vecGroup.setAttribute("opacity", "1");
      vecLine.setAttribute("x1", coords[0]);
      vecLine.setAttribute("y1", coords[1]);
      vecLine.setAttribute("x2", coords[2]);
      vecLine.setAttribute("y2", coords[3]);
    } else {
      vecGroup.setAttribute("opacity", "0.18");
      vecLine.setAttribute("x1", 160);
      vecLine.setAttribute("y1", 168);
      vecLine.setAttribute("x2", 160);
      vecLine.setAttribute("y2", 132);
    }
  }

  function applyTelemetry(data) {
    lastTelemetryAt = Date.now();
    lastTelemetryObj = data;
    rxCount++;

    // RTT measurement from echoed command sequence number
    if (data.last_seq && pendingSeqTimes.has(data.last_seq)) {
      const sentAt = pendingSeqTimes.get(data.last_seq);
      pendingSeqTimes.delete(data.last_seq);
      const rtt = Math.max(1, Math.round(performance.now() - sentAt));
      $("kpi-rtt").textContent = `${rtt} ms`;
    }

    setRoverBadge(Boolean(data.online), data.online ? (config.demoMode ? "Rover: Simulated" : "Rover: Online") : "Rover: Offline");

    const st = String(data.state || "stop");
    const chip = $("state-badge");
    chip.textContent = st.replace(/_/g, " ").toUpperCase();
    chip.className = "state-chip";
    if (data.estop || st === "estop") chip.classList.add("estop");
    else if (st !== "stop") chip.classList.add("moving");

    updateEstopUI(Boolean(data.estop));
    updateWheelSVG(data.motors || {}, st);

    // Highlight active direction button when latched
    document.querySelectorAll(".dir-btn[data-cmd]").forEach((btn) => {
      const isActive = btn.dataset.cmd === st && st !== "stop";
      btn.classList.toggle("active", isActive || btn.dataset.cmd === activeHoldCmd);
    });

    // Pin logic badges
    const pins = data.pins || {};
    document.querySelectorAll(".pin-cell[data-pin]").forEach((cell) => {
      const pin = cell.dataset.pin;
      const isHigh = Number(pins[pin]) === 1;
      cell.classList.toggle("high", isHigh);
      cell.querySelector(".pin-state").textContent = isHigh ? "HIGH" : "LOW";
    });

    // KPIs & System stats
    const rssi = Number(data.rssi);
    $("kpi-rssi").textContent = Number.isFinite(rssi) && rssi !== 0 ? `${rssi} dBm` : "—";
    $("kpi-uptime").textContent = fmtUptime(data.uptime_s);
    $("kpi-last-cmd").textContent = data.last_cmd || "—";

    const adc = Number(data.adc);
    if (Number.isFinite(adc)) {
      const clamped = Math.min(1023, Math.max(0, Math.round(adc)));
      $("val-adc").textContent = `${clamped} / 1023`;
      $("adc-bar").style.width = `${(clamped / 1023) * 100}%`;
    }
    $("val-ip").textContent = data.ip || "—";
    $("val-ssid").textContent = data.ssid || "—";
    $("val-heap").textContent = data.heap ? `${(data.heap / 1024).toFixed(1)} KB` : "—";
    $("val-cmds").textContent = `${data.cmd_count ?? 0} / ${txCount}`;
    $("val-failsafe").textContent = data.failsafe_ms ? `${data.failsafe_ms} ms` : "—";
    $("val-fw").textContent = data.fw ? `v${data.fw}` : "—";
    $("last-seen").textContent = `Updated ${fmtTime()}`;

    // Sync calibration inputs only when user is not actively typing inside them
    if (data.invert && document.activeElement?.closest(".switch-grid") === null) {
      $("inv-fl").checked = Boolean(data.invert.fl);
      $("inv-fr").checked = Boolean(data.invert.fr);
      $("inv-rl").checked = Boolean(data.invert.rl);
      $("inv-rr").checked = Boolean(data.invert.rr);
    }

    $("raw-json").textContent = JSON.stringify(data, null, 2);
  }

  // ---- MQTT Connection ----
  function disconnectMqtt() {
    if (client) {
      try { client.end(true); } catch (_) {}
      client = null;
    }
  }

  function connectMqtt() {
    stopSimulator();
    disconnectMqtt();
    updateTopicLabels();

    $("demo-banner").hidden = !config.demoMode;
    $("demo-toggle-btn").setAttribute("aria-pressed", String(config.demoMode));

    if (config.demoMode) {
      setBrokerBadge("warn", "Mode: Local Simulator");
      setRoverBadge(true, "Rover: Simulated");
      addLog("SYS", "Demo Simulator Mode enabled (no MQTT broker needed).");
      startSimulator();
      return;
    }

    if (typeof window.mqtt === "undefined") {
      setBrokerBadge("offline", "MQTT lib failed");
      addLog("SYS", "Could not load mqtt.js from CDN. Check internet or enable Demo Mode.");
      return;
    }

    const topics = getTopics();
    const clientId = `web-rover-${config.roverId}-${Math.random().toString(16).slice(2, 8)}`;
    setBrokerBadge("warn", "Broker: Connecting…");
    setRoverBadge(false, "Rover: Waiting…");
    addLog("SYS", `Connecting to ${config.brokerUrl} …`);

    const opts = {
      clientId,
      clean: true,
      connectTimeout: 8000,
      reconnectPeriod: 3000,
      keepalive: 30
    };
    if (config.username) opts.username = config.username;
    if (config.password) opts.password = config.password;

    try {
      client = window.mqtt.connect(config.brokerUrl, opts);
    } catch (err) {
      setBrokerBadge("offline", "Broker: Error");
      addLog("SYS", `Connection error: ${err.message}`);
      return;
    }

    client.on("connect", () => {
      setBrokerBadge("online", "Broker: Connected");
      addLog("SYS", `Connected! Subscribing to ${topics.base}/#`);
      client.subscribe([topics.telemetry, topics.status, topics.event], (err) => {
        if (err) {
          addLog("SYS", `Subscribe error: ${err.message}`);
        } else {
          sendCommand("status", { silent: true });
        }
      });
    });

    client.on("reconnect", () => {
      setBrokerBadge("warn", "Broker: Reconnecting…");
    });

    client.on("offline", () => {
      setBrokerBadge("offline", "Broker: Offline");
    });

    client.on("error", (err) => {
      setBrokerBadge("offline", "Broker: Error");
      addLog("SYS", `MQTT error: ${err.message}`);
    });

    client.on("message", (topic, payloadBuf) => {
      const text = payloadBuf.toString();
      let json = null;
      try { json = JSON.parse(text); } catch (_) { json = null; }

      if (topic === topics.telemetry && json) {
        applyTelemetry(json);
        if (rxCount % 5 === 1 || (json.state && json.state !== "stop")) {
          addLog("RX", `state=${json.state} rssi=${json.rssi}dBm adc=${json.adc} heap=${json.heap}`);
        }
      } else if (topic === topics.status && json) {
        if (json.online) {
          setRoverBadge(true, "Rover: Online");
          addLog("EVT", `Rover online (IP ${json.ip || "?"}, fw ${json.fw || "?"})`);
        } else {
          setRoverBadge(false, "Rover: Offline");
          addLog("EVT", "Rover went offline (LWT received).");
        }
      } else if (topic === topics.event && json) {
        addLog("EVT", `[${json.level || "info"}] ${json.msg || text}`);
      }
    });
  }

  // ---- Publishing Commands & Config ----
  function sendCommand(cmd, options = {}) {
    const mode = options.mode || driveMode;
    const duration = options.duration !== undefined ? options.duration : pulseDuration;
    const seq = ++seqCounter;
    const payload = { cmd, mode, seq };
    if (duration > 0) payload.duration = duration;

    pendingSeqTimes.set(seq, performance.now());
    if (pendingSeqTimes.size > 40) {
      const firstKey = pendingSeqTimes.keys().next().value;
      pendingSeqTimes.delete(firstKey);
    }
    txCount++;

    if (!options.silent) {
      addLog("TX", JSON.stringify(payload));
    }

    if (config.demoMode) {
      handleSimCommand(payload);
      return;
    }

    if (!client || !client.connected) {
      if (!options.silent) showToast("Not connected to MQTT broker");
      return;
    }
    client.publish(getTopics().cmd, JSON.stringify(payload), { qos: 0 });
  }

  function sendConfig(cfgObj) {
    addLog("TX", `CONFIG ${JSON.stringify(cfgObj)}`);
    if (config.demoMode) {
      handleSimConfig(cfgObj);
      showToast("Config applied (Demo)");
      return;
    }
    if (!client || !client.connected) {
      showToast("Not connected to MQTT broker");
      return;
    }
    client.publish(getTopics().config, JSON.stringify(cfgObj), { qos: 0 });
    showToast("Configuration sent to ESP-12E");
  }

  // ---- Hold-to-Move Heartbeat ----
  function startHoldCommand(cmd) {
    if (cmd === "stop") {
      stopHoldCommand(true);
      return;
    }
    if (pulseDuration > 0) {
      sendCommand(cmd, { duration: pulseDuration });
      return;
    }
    if (driveMode === "latch") {
      sendCommand(cmd, { mode: "latch" });
      return;
    }
    if (activeHoldCmd === cmd) return;
    activeHoldCmd = cmd;
    sendCommand(cmd, { mode: "hold" });
    clearInterval(holdHeartbeatTimer);
    // Keep sending heartbeat while held so the rover's failsafe stays happy
    holdHeartbeatTimer = setInterval(() => {
      if (activeHoldCmd) sendCommand(activeHoldCmd, { mode: "hold", silent: true });
    }, 450);
  }

  function stopHoldCommand(sendStop = true) {
    const hadHold = Boolean(activeHoldCmd);
    activeHoldCmd = null;
    clearInterval(holdHeartbeatTimer);
    holdHeartbeatTimer = null;
    document.querySelectorAll(".dir-btn.active").forEach((b) => {
      if (driveMode === "hold" || b.dataset.cmd === "stop") b.classList.remove("active");
    });
    if (sendStop && (hadHold || driveMode === "hold")) {
      sendCommand("stop", { mode: driveMode });
    }
  }

  // ---- Local Demo Simulator ----
  function buildSimPins(motors, inv) {
    const pair = (dir, inverted) => {
      const e = inverted ? -dir : dir;
      if (e > 0) return [1, 0];
      if (e < 0) return [0, 1];
      return [0, 0];
    };
    const [d8, d7] = pair(motors.fl, inv.fl);
    const [d6, d5] = pair(motors.fr, inv.fr);
    const [d3, d2] = pair(motors.rl, inv.rl);
    const [d1, d0] = pair(motors.rr, inv.rr);
    return { D8: d8, D7: d7, D6: d6, D5: d5, D3: d3, D2: d2, D1: d1, D0: d0 };
  }

  function publishSimTelemetry() {
    const uptime = Math.floor((Date.now() - simBootTime) / 1000);
    const moving = simState.state !== "stop" && simState.state !== "estop";
    const adc = Math.round(740 + Math.sin(uptime / 4) * 35 + (moving ? -28 : 0));
    applyTelemetry({
      online: true,
      id: config.roverId,
      fw: "1.0.0-sim",
      state: simState.state,
      mode: simState.mode,
      estop: simState.estop,
      motors: { ...simState.motors },
      pins: buildSimPins(simState.motors, simState.invert),
      invert: { ...simState.invert },
      rssi: -58 + Math.round(Math.sin(uptime / 6) * 4),
      ip: "192.168.1.42",
      ssid: "DemoWiFi-2.4G",
      uptime_s: uptime,
      heap: 39424 - Math.round((uptime % 10) * 64),
      adc,
      failsafe_ms: simState.failsafe_ms,
      telemetry_ms: simState.telemetry_ms,
      cmd_count: simState.cmd_count,
      last_cmd: simState.last_cmd,
      last_seq: simState.last_seq
    });
  }

  function handleSimCommand({ cmd, mode, duration, seq }) {
    simState.cmd_count++;
    simState.last_cmd = cmd;
    simState.last_seq = seq || 0;
    if (mode === "hold" || mode === "latch") simState.mode = mode;

    clearTimeout(simPulseTimeout);

    if (cmd === "estop") {
      simState.estop = true;
      simState.state = "estop";
      simState.motors = { fl: 0, fr: 0, rl: 0, rr: 0 };
      addLog("EVT", "[warn] E-STOP activated (simulated)");
    } else if (cmd === "clear_estop" || cmd === "reset_estop") {
      simState.estop = false;
      simState.state = "stop";
      simState.motors = { fl: 0, fr: 0, rl: 0, rr: 0 };
      addLog("EVT", "[info] E-STOP cleared (simulated)");
    } else if (cmd === "ping" || cmd === "status") {
      // respond immediately
    } else if (simState.estop) {
      addLog("EVT", `[warn] Ignored '${cmd}' — E-STOP is active`);
    } else if (MOTOR_TABLE[cmd]) {
      simState.state = cmd;
      simState.motors = { ...MOTOR_TABLE[cmd] };
      if (duration > 0) {
        simPulseTimeout = setTimeout(() => {
          simState.state = "stop";
          simState.motors = { fl: 0, fr: 0, rl: 0, rr: 0 };
          addLog("EVT", "[info] Timed pulse finished (simulated)");
          publishSimTelemetry();
        }, duration);
      }
    }
    setTimeout(publishSimTelemetry, 32);
  }

  function handleSimConfig(cfg) {
    if ("invert_fl" in cfg) simState.invert.fl = Boolean(cfg.invert_fl);
    if ("invert_fr" in cfg) simState.invert.fr = Boolean(cfg.invert_fr);
    if ("invert_rl" in cfg) simState.invert.rl = Boolean(cfg.invert_rl);
    if ("invert_rr" in cfg) simState.invert.rr = Boolean(cfg.invert_rr);
    if (cfg.failsafe_ms) simState.failsafe_ms = Number(cfg.failsafe_ms);
    if (cfg.telemetry_ms) {
      simState.telemetry_ms = Number(cfg.telemetry_ms);
      startSimulator();
    }
    if (cfg.reboot) {
      simBootTime = Date.now();
      simState.state = "stop";
      simState.motors = { fl: 0, fr: 0, rl: 0, rr: 0 };
      addLog("EVT", "[warn] Simulated ESP-12E rebooted");
    }
    publishSimTelemetry();
  }

  function startSimulator() {
    clearInterval(simTimer);
    publishSimTelemetry();
    simTimer = setInterval(publishSimTelemetry, simState.telemetry_ms);
  }

  function stopSimulator() {
    clearInterval(simTimer);
    clearTimeout(simPulseTimeout);
    simTimer = null;
  }

  // ---- Export Helpers ----
  function downloadFile(filename, content, mime) {
    const blob = new Blob([content], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  }

  // ---- Theme ----
  function applyTheme(theme) {
    document.documentElement.setAttribute("data-theme", theme);
    try { localStorage.setItem(THEME_KEY, theme); } catch (_) {}
  }

  // ---- Event Wiring ----
  function bindEvents() {
    // Theme toggle
    const savedTheme = localStorage.getItem(THEME_KEY) || "dark";
    applyTheme(savedTheme);
    $("theme-toggle-btn").addEventListener("click", () => {
      const next = document.documentElement.getAttribute("data-theme") === "dark" ? "light" : "dark";
      applyTheme(next);
    });

    // Copy shareable link
    $("copy-link-btn").addEventListener("click", async () => {
      const shareUrl = `${window.location.origin}${window.location.pathname}?id=${encodeURIComponent(config.roverId)}`;
      try {
        await navigator.clipboard.writeText(shareUrl);
        showToast("Shareable dashboard link copied!");
      } catch (_) {
        showToast(`Rover ID: ${config.roverId}`);
      }
    });

    // Demo Mode quick toggle
    $("demo-toggle-btn").addEventListener("click", () => {
      config.demoMode = !config.demoMode;
      saveConfig();
      connectMqtt();
    });

    // Mode segmented buttons
    $("mode-hold-btn").addEventListener("click", () => {
      driveMode = "hold";
      $("mode-hold-btn").classList.add("active");
      $("mode-hold-btn").setAttribute("aria-pressed", "true");
      $("mode-latch-btn").classList.remove("active");
      $("mode-latch-btn").setAttribute("aria-pressed", "false");
      sendCommand("stop", { mode: "hold" });
      showToast("Hold Mode: Rover stops when you release");
    });

    $("mode-latch-btn").addEventListener("click", () => {
      driveMode = "latch";
      $("mode-latch-btn").classList.add("active");
      $("mode-latch-btn").setAttribute("aria-pressed", "true");
      $("mode-hold-btn").classList.remove("active");
      $("mode-hold-btn").setAttribute("aria-pressed", "false");
      stopHoldCommand(false);
      showToast("Latch Mode: Tap direction once, tap Stop to halt");
    });

    // Pulse duration chips
    document.querySelectorAll(".chip[data-duration]").forEach((chip) => {
      chip.addEventListener("click", () => {
        pulseDuration = Number(chip.dataset.duration) || 0;
        document.querySelectorAll(".chip[data-duration]").forEach((c) => c.classList.remove("active"));
        chip.classList.add("active");
      });
    });

    // Direction pad buttons (Pointer Events for touch + mouse!)
    document.querySelectorAll(".dir-btn[data-cmd]").forEach((btn) => {
      const cmd = btn.dataset.cmd;
      btn.addEventListener("pointerdown", (e) => {
        e.preventDefault();
        btn.setPointerCapture?.(e.pointerId);
        if (cmd === "stop") {
          stopHoldCommand(false);
          sendCommand("stop");
        } else {
          startHoldCommand(cmd);
        }
      });
      const release = () => {
        if (cmd !== "stop" && driveMode === "hold" && pulseDuration === 0) {
          stopHoldCommand(true);
        }
      };
      btn.addEventListener("pointerup", release);
      btn.addEventListener("pointercancel", release);
      btn.addEventListener("contextmenu", (e) => e.preventDefault());
    });

    // Keyboard control (ignored while typing inside inputs/dialogs)
    window.addEventListener("keydown", (e) => {
      const tag = e.target.tagName;
      if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || $("settings-dialog").open) return;
      const key = e.key.toLowerCase();
      if (!(key in KEY_TO_CMD)) return;
      e.preventDefault();
      if (pressedKeys.has(key)) return;
      pressedKeys.add(key);
      const cmd = KEY_TO_CMD[key];
      if (cmd === "stop") {
        stopHoldCommand(false);
        sendCommand("stop");
      } else {
        startHoldCommand(cmd);
      }
    });

    window.addEventListener("keyup", (e) => {
      const key = e.key.toLowerCase();
      if (!pressedKeys.has(key)) return;
      pressedKeys.delete(key);
      if (driveMode === "hold" && pulseDuration === 0 && KEY_TO_CMD[key] && KEY_TO_CMD[key] !== "stop") {
        if (pressedKeys.size === 0) stopHoldCommand(true);
      }
    });

    // Safety stop if browser tab loses focus while holding
    window.addEventListener("blur", () => {
      pressedKeys.clear();
      if (activeHoldCmd) stopHoldCommand(true);
    });

    // E-Stop & Ping
    $("estop-btn").addEventListener("click", () => {
      stopHoldCommand(false);
      sendCommand(estopActive ? "clear_estop" : "estop");
    });
    $("ping-btn").addEventListener("click", () => sendCommand("ping"));

    // Tabs
    document.querySelectorAll(".tab-btn").forEach((tab) => {
      tab.addEventListener("click", () => {
        const target = tab.dataset.tab;
        document.querySelectorAll(".tab-btn").forEach((t) => {
          const active = t === tab;
          t.classList.toggle("active", active);
          t.setAttribute("aria-selected", String(active));
        });
        document.querySelectorAll(".tab-panel").forEach((p) => {
          const show = p.id === `panel-${target}`;
          p.hidden = !show;
          p.classList.toggle("active", show);
        });
      });
    });

    // Custom JSON / text command form
    $("custom-cmd-form").addEventListener("submit", (e) => {
      e.preventDefault();
      const raw = $("custom-cmd-input").value.trim();
      if (!raw) return;
      if (raw.startsWith("{")) {
        try {
          const parsed = JSON.parse(raw);
          const cmd = parsed.cmd || "status";
          sendCommand(cmd, { mode: parsed.mode, duration: parsed.duration });
        } catch (_) {
          showToast("Invalid JSON syntax");
          return;
        }
      } else {
        sendCommand(raw);
      }
      $("custom-cmd-input").value = "";
    });

    $("action-status").addEventListener("click", () => sendCommand("status"));
    $("action-ping").addEventListener("click", () => sendCommand("ping"));
    $("action-stop").addEventListener("click", () => sendCommand("stop"));
    $("action-reboot").addEventListener("click", () => {
      if (confirm("Reboot the ESP-12E now? Motors will stop immediately.")) {
        sendConfig({ reboot: true });
      }
    });

    $("copy-json-btn").addEventListener("click", async () => {
      try {
        await navigator.clipboard.writeText($("raw-json").textContent);
        showToast("Telemetry JSON copied");
      } catch (_) {}
    });

    // Log filters & export
    document.querySelectorAll(".chip[data-filter]").forEach((chip) => {
      chip.addEventListener("click", () => {
        activeFilter = chip.dataset.filter;
        document.querySelectorAll(".chip[data-filter]").forEach((c) => c.classList.remove("active"));
        chip.classList.add("active");
        renderLogs();
      });
    });

    $("clear-log-btn").addEventListener("click", () => {
      logs.length = 0;
      renderLogs();
    });

    $("export-json-btn").addEventListener("click", () => {
      downloadFile(
        `rover-log-${Date.now()}.json`,
        JSON.stringify({ roverId: config.roverId, latestTelemetry: lastTelemetryObj, logs }, null, 2),
        "application/json"
      );
    });

    $("export-csv-btn").addEventListener("click", () => {
      const rows = [["timestamp", "tag", "message"]];
      for (const l of logs) {
        rows.push([l.ts.toISOString(), l.tag, `"${l.message.replace(/"/g, '""')}"`]);
      }
      downloadFile(`rover-log-${Date.now()}.csv`, rows.map((r) => r.join(",")).join("\n"), "text/csv");
    });

    // Individual motor tests (1-second pulse for safety)
    document.querySelectorAll("[data-test]").forEach((btn) => {
      btn.addEventListener("click", () => sendCommand(btn.dataset.test, { duration: 1000 }));
    });

    // Apply calibration config
    $("apply-config-btn").addEventListener("click", () => {
      sendConfig({
        invert_fl: $("inv-fl").checked,
        invert_fr: $("inv-fr").checked,
        invert_rl: $("inv-rl").checked,
        invert_rr: $("inv-rr").checked,
        failsafe_ms: Number($("cfg-failsafe").value) || 1500,
        telemetry_ms: Number($("cfg-telemetry").value) || 1000
      });
    });

    // Settings dialog
    const dialog = $("settings-dialog");
    const syncBrokerPreset = () => {
      const preset = $("set-broker-preset").value;
      $("custom-broker-field").hidden = preset !== "custom";
    };
    $("set-broker-preset").addEventListener("change", syncBrokerPreset);
    $("set-rover-id").addEventListener("input", () => {
      const id = sanitizeRoverId($("set-rover-id").value);
      $("dlg-topic-base").textContent = `iot-rover/${id}`;
    });
    $("gen-id-btn").addEventListener("click", () => {
      const rand = "rover-" + Math.random().toString(16).slice(2, 10);
      $("set-rover-id").value = rand;
      $("dlg-topic-base").textContent = `iot-rover/${rand}`;
    });

    $("settings-btn").addEventListener("click", () => {
      const presetEl = $("set-broker-preset");
      const knownPresets = Array.from(presetEl.options).map((o) => o.value).filter((v) => v !== "custom");
      if (knownPresets.includes(config.brokerUrl)) {
        presetEl.value = config.brokerUrl;
      } else {
        presetEl.value = "custom";
        $("set-broker-url").value = config.brokerUrl;
      }
      syncBrokerPreset();
      $("set-rover-id").value = config.roverId;
      $("set-username").value = config.username;
      $("set-password").value = config.password;
      $("set-demo-mode").checked = config.demoMode;
      $("dlg-topic-base").textContent = `iot-rover/${config.roverId}`;
      dialog.showModal();
    });

    const closeDialog = () => dialog.close();
    $("close-settings-btn").addEventListener("click", closeDialog);
    $("cancel-settings-btn").addEventListener("click", closeDialog);
    // Light dismiss on backdrop click
    dialog.addEventListener("click", (e) => {
      if (e.target === dialog) dialog.close();
    });

    $("settings-form").addEventListener("submit", (e) => {
      e.preventDefault();
      const preset = $("set-broker-preset").value;
      config = {
        brokerUrl: preset === "custom" ? ($("set-broker-url").value.trim() || DEFAULT_CONFIG.brokerUrl) : preset,
        roverId: sanitizeRoverId($("set-rover-id").value),
        username: $("set-username").value.trim(),
        password: $("set-password").value,
        demoMode: $("set-demo-mode").checked
      };
      saveConfig();
      const nextUrl = new URL(window.location.href);
      nextUrl.searchParams.set("id", config.roverId);
      window.history.replaceState({}, "", nextUrl.toString());
      dialog.close();
      connectMqtt();
      showToast("Settings saved — reconnecting");
    });

    // Mark rover stale if no telemetry arrives for >6 seconds (when not in demo)
    setInterval(() => {
      if (!config.demoMode && lastTelemetryAt > 0 && Date.now() - lastTelemetryAt > 6500) {
        setRoverBadge(false, "Rover: Offline (timeout)");
      }
    }, 2000);
  }

  // ---- Init ----
  document.addEventListener("DOMContentLoaded", () => {
    bindEvents();
    renderLogs();
    connectMqtt();
  });
})();
