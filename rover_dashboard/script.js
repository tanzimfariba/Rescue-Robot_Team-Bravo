// <---- Settings ---->
const MODES = { teleop: "Teleoperation", auto: "Autonomous" };
const SENSORS = ["audio", "qr", "ping", "sonar", "shape", "motion"];
const KEYS = {
    w: "fwd", ArrowUp: "fwd", s: "rev", ArrowDown: "rev",
    a: "left", ArrowLeft: "left", d: "right", ArrowRight: "right"
};

// Length of the battery ring (2 x pi x radius 52)
const GAUGE_LENGTH = 327;

const state = { connected: false, mode: null, estop: false, changed: null, battery: null };

let roverHost = "";
let camHost = "";
let socket = null;
let retryTimer = null;
const held = new Set();
let driveTimer = null;

// <---- Helpers ---->
function setText(id, text) {
    const el = document.getElementById(id);
    if (el) el.textContent = text;
}

function formatTime(ts) {
    return ts ? new Date(ts).toLocaleTimeString([], { hour12: false }) : "--";
}

let messageTimer = null;

// Messages show at the bottom of the screen for a few seconds
function showMessage(text) {
    setText("message", text || "");
    clearTimeout(messageTimer);
    if (text) messageTimer = setTimeout(() => setText("message", ""), 6000);
}

function cleanHost(value) {
    return value.trim().replace(/^https?:\/\//, "").replace(/\/+$/, "");
}

function setStatus(connected) {
    const dot = document.getElementById("statusDot");
    if (dot) {
        dot.classList.toggle("online", connected);
        dot.classList.toggle("offline", !connected);
    }
    setText("statusLabel", connected ? "Connected" : "Disconnected");
}

function updateClock() {
    setText("clock", new Date().toLocaleTimeString([], { hour12: false }));
}

// <---- Rover interface (Table 6 of the rulebook) ---->
// If the organizers publish a different endpoint list, change it here only.
function roverUrl(path) {
    return "http://" + roverHost + path;
}

async function callRover(method, path, body) {
    const response = await fetch(roverUrl(path), {
        method: method,
        headers: body ? { "Content-Type": "application/json" } : undefined,
        body: body ? JSON.stringify(body) : undefined
    });
    const text = await response.text();
    let data = {};
    try { data = text ? JSON.parse(text) : {}; } catch (error) { /* reply was not JSON */ }
    if (!response.ok) throw new Error(data.error || response.statusText || "Request failed");
    return data;
}

function getStatus() { return callRover("GET", "/api/status"); }
function getSensors() { return callRover("GET", "/api/sensors"); }
function setMode(mode) { return callRover("POST", "/api/mode", { mode: mode }); }
function sendDrive(command) { return callRover("POST", "/api/drive", command); }
function engageEstop() { return callRover("POST", "/api/estop"); }
function releaseEstop() { return callRover("POST", "/api/estop/reset"); }

// <---- ESP32-S3 camera: video on port 81, QR result on port 80 ---->
const CAM_STREAM_PORT = 81;
const QR_POLL_MS = 500;
let qrTimer = null;
let qrBusy = false;

// Host name only. A port typed into the camera box is ignored.
function camName() { return (camHost || roverHost).replace(/:\d+$/, ""); }

function streamUrl() {
    // Separate camera board: its stream is on port 81. No camera address: the rover serves it.
    if (camHost) return "http://" + camName() + ":" + CAM_STREAM_PORT + "/api/camera/stream";
    return "http://" + roverHost + "/api/camera/stream";
}

async function pollQr() {
    if (!camHost || qrBusy) return;
    qrBusy = true;
    try {
        const response = await fetch("http://" + camName() + "/api/qr", {
            cache: "no-store",
            signal: AbortSignal.timeout(1500)
        });
        const data = await response.json();
        // The last decoded code stays on screen until a new one is read
        if (data.text) {
            setText("qrValue", data.text);
            setText("qrTime", formatTime(Date.now() - data.age_ms));
        }
        if (data.fps != null) setText("camFps", data.fps + " fps");
        // Optional: the S3 can report a ping to the IP it decoded (ping_ms = -1 means no reply)
        if (data.ping_ms != null) {
            setText("pingValue", data.ping_ms >= 0 ? data.ping_ms + " ms" : "No reply");
            setText("pingTime", formatTime(Date.now()));
        }
    } catch (error) { /* camera not reachable yet, try again on the next poll */ }
    qrBusy = false;
}

function startQrPolling() {
    clearInterval(qrTimer);
    qrTimer = setInterval(pollQr, QR_POLL_MS);
    pollQr();
}

// <---- Live socket (/ws) ---->
function openSocket() {
    clearTimeout(retryTimer);
    let ws;
    try {
        ws = new WebSocket("ws://" + roverHost + "/ws");
    } catch (error) {
        retryTimer = setTimeout(openSocket, 1500);
        return;
    }
    socket = ws;
    ws.onopen = () => onConnection(true);
    ws.onmessage = (event) => {
        try { onMessage(JSON.parse(event.data)); } catch (error) { /* ignore bad frame */ }
    };
    ws.onclose = () => {
        if (socket !== ws) return;
        onConnection(false);
        retryTimer = setTimeout(openSocket, 1500);
    };
}

function connectToRover(rover, cam) {
    clearTimeout(retryTimer);
    if (socket) {
        const old = socket;
        socket = null;
        old.close();
        onConnection(false);
    }
    roverHost = rover;
    camHost = cam;
    openSocket();
}

function onConnection(open) {
    state.connected = open;
    if (open) {
        showMessage("");
        getStatus().then(applyStatus).catch((error) => showMessage("Status request failed: " + error.message));
        getSensors().then(applySensors).catch(() => {});
    }
    updateScreen();
}

function onMessage(message) {
    if (message.type === "sensors") {
        applySensors(message.data);
    } else if (message.type === "status") {
        applyStatus(message.data);
    } else if (message.type === "estop") {
        applyStatus({ estop: !!message.data.engaged });
    }
}

// <---- Screen updates ---->
function updateScreen() {
    document.body.dataset.mode = state.mode || "teleop";
    document.body.dataset.estop = state.estop ? "on" : "off";
    setStatus(state.connected);

    setText("modeValue", MODES[state.mode] || "--");
    setText("camMode", MODES[state.mode] || "--");
    setText("modeChanged", formatTime(state.changed));

    const fill = document.getElementById("battGaugeFill");
    if (state.battery == null) {
        setText("battValue", "--");
        if (fill) fill.style.strokeDashoffset = GAUGE_LENGTH;
    } else {
        const percent = Math.min(Math.max(state.battery, 0), 100);
        setText("battValue", Math.round(percent));
        if (fill) fill.style.strokeDashoffset = GAUGE_LENGTH * (1 - percent / 100);
    }

    setText("estopState", state.estop ? "Engaged. All actuators stopped." : "Released");
    document.getElementById("resetBtn").hidden = !state.estop;

    document.querySelectorAll("[data-choose]").forEach((button) => {
        button.setAttribute("aria-pressed", String(button.dataset.choose === state.mode));
        button.disabled = !state.connected;
    });

    const allowed = canDrive();
    document.querySelectorAll("[data-act], #speedInput").forEach((el) => { el.disabled = !allowed; });
    if (!allowed) releaseAll();

    const banner = document.getElementById("banner");
    if (state.estop) {
        banner.textContent = "E-stop engaged. Release it to resume.";
        banner.hidden = false;
    } else if (state.mode === "auto") {
        banner.textContent = "Autonomous mode declared. All drive controls are locked.";
        banner.hidden = false;
    } else {
        banner.hidden = true;
    }
}

function applyStatus(data) {
    if ("mode" in data) {
        if (state.mode !== null && data.mode !== state.mode && !data.mode_changed) state.changed = Date.now();
        state.mode = data.mode;
    }
    if (data.mode_changed) state.changed = data.mode_changed;
    if ("estop" in data) state.estop = !!data.estop;
    if ("battery" in data) state.battery = data.battery;
    if (data.camera_fps != null) {
        let text = data.camera_fps + " fps";
        if (data.camera_latency_ms != null) text += ", " + data.camera_latency_ms + " ms";
        setText("camFps", text);
    }
    updateScreen();
}

function applySensors(data) {
    SENSORS.forEach((key) => {
        const reading = data[key];
        if (!reading) return;
        let value = reading.value;
        if (key === "sonar" && typeof value === "number") value += " mm";
        setText(key + "Value", value == null || value === "" ? "--" : value);
        setText(key + "Time", formatTime(reading.ts || Date.now()));
    });
}

// <---- Drive controls ---->
function canDrive() {
    return state.connected && state.mode === "teleop" && !state.estop;
}

function buildCommand() {
    const speed = document.getElementById("speedInput").value / 100;
    const on = (action) => (held.has(action) ? 1 : 0);
    return {
        linear: (on("fwd") - on("rev")) * speed,
        angular: (on("right") - on("left")) * speed,
        // No flipper controls on this dashboard; the rover still expects the fields
        flipper_front: 0,
        flipper_rear: 0
    };
}

function sendCommand() {
    sendDrive(buildCommand()).catch((error) => {
        if (canDrive()) showMessage("Drive command failed: " + error.message);
    });
}

function markHeld() {
    document.querySelectorAll("[data-act]").forEach((button) => {
        button.classList.toggle("active", held.has(button.dataset.act));
    });
}

function pressAction(action) {
    if (!canDrive()) return;
    held.add(action);
    markHeld();
    if (!driveTimer) {
        sendCommand();
        driveTimer = setInterval(sendCommand, 100);
    }
}

function releaseAction(action) {
    held.delete(action);
    markHeld();
    if (!held.size) stopDrive();
}

function stopDrive() {
    if (!driveTimer) return;
    clearInterval(driveTimer);
    driveTimer = null;
    sendCommand();
}

function releaseAll() {
    held.clear();
    markHeld();
    stopDrive();
}

// <---- Buttons and keys ---->
document.querySelectorAll("[data-act]").forEach((button) => {
    button.addEventListener("pointerdown", (event) => {
        event.preventDefault();
        pressAction(button.dataset.act);
    });
    ["pointerup", "pointerleave", "pointercancel"].forEach((type) => {
        button.addEventListener(type, () => releaseAction(button.dataset.act));
    });
});

function actionForKey(event) {
    return KEYS[event.key.length === 1 ? event.key.toLowerCase() : event.key];
}

document.addEventListener("keydown", (event) => {
    if (event.target.tagName === "INPUT" && event.target.type !== "range") return;
    const action = actionForKey(event);
    if (action && !event.repeat) {
        event.preventDefault();
        pressAction(action);
    }
});

document.addEventListener("keyup", (event) => {
    const action = actionForKey(event);
    if (action) releaseAction(action);
});

window.addEventListener("blur", releaseAll);

function updateSpeed() {
    const input = document.getElementById("speedInput");
    setText("speedValue", input.value + "%");
    // Used by the light theme to colour the filled part of the slider
    input.style.setProperty("--fill", ((input.value - input.min) / (input.max - input.min)) * 100 + "%");
}

document.getElementById("speedInput").addEventListener("input", updateSpeed);
updateSpeed();

document.querySelectorAll("[data-choose]").forEach((button) => {
    button.addEventListener("click", () => {
        const mode = button.dataset.choose;
        if (mode === state.mode) return;
        releaseAll();
        showMessage("");
        setMode(mode)
            .then((reply) => applyStatus(Object.assign({ mode: mode, mode_changed: Date.now() }, reply)))
            .catch((error) => showMessage("Mode change failed: " + error.message));
    });
});

document.getElementById("estopBtn").addEventListener("click", () => {
    releaseAll();
    applyStatus({ estop: true });
    engageEstop().catch((error) => {
        showMessage("E-stop request failed: " + error.message + ". Use the hardware E-stop.");
    });
});

document.getElementById("resetBtn").addEventListener("click", () => {
    showMessage("");
    // With no rover connected there is nothing to release. The rover's own E-stop state is read again on connect.
    if (!state.connected) {
        applyStatus({ estop: false });
        return;
    }
    releaseEstop()
        .then(() => applyStatus({ estop: false }))
        .catch((error) => showMessage("Release failed: " + error.message));
});

// <---- Connect form and camera ---->
function connect() {
    const rover = cleanHost(document.getElementById("roverHost").value);
    const cam = cleanHost(document.getElementById("camHost").value);
    if (!rover) return showMessage("Enter the rover address.");
    try {
        localStorage.setItem("rover-hosts", JSON.stringify({ rover: rover, cam: cam }));
    } catch (error) { /* storage unavailable */ }
    showMessage("");
    connectToRover(rover, cam);
    document.getElementById("camImage").src = streamUrl();
    startQrPolling();
    startAudio();
}

const camImage = document.getElementById("camImage");
camImage.addEventListener("load", () => { document.getElementById("camPlaceholder").hidden = true; });
camImage.addEventListener("error", () => { document.getElementById("camPlaceholder").hidden = false; });

document.getElementById("connectForm").addEventListener("submit", (event) => {
    event.preventDefault();
    connect();
});

// <---- Theme (dark is the default) ---->
const themeToggle = document.getElementById("themeToggle");

function currentTheme() {
    return document.documentElement.dataset.theme === "light" ? "light" : "dark";
}

function paintTheme(theme) {
    if (theme === "light") document.documentElement.dataset.theme = "light";
    else delete document.documentElement.dataset.theme;
    themeToggle.setAttribute("aria-label", theme === "light" ? "Switch to dark theme" : "Switch to light theme");
}

// The new theme grows out of the toggle as a circle, like the reference clip
function switchTheme() {
    const next = currentTheme() === "light" ? "dark" : "light";

    const reduced = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
    if (!document.startViewTransition || reduced) {
        paintTheme(next);
        return;
    }

    const box = themeToggle.getBoundingClientRect();
    const x = box.left + box.width / 2;
    const y = box.top + box.height / 2;
    const radius = Math.hypot(Math.max(x, innerWidth - x), Math.max(y, innerHeight - y));

    // Dark is the base. The light theme is the circle: it grows out of the toggle,
    // and on the way back it shrinks into the toggle to uncover dark.
    const toLight = next === "light";
    const root = document.documentElement;
    const from = "circle(0px at " + x + "px " + y + "px)";
    const full = "circle(" + radius + "px at " + x + "px " + y + "px)";
    root.style.setProperty("--vt-x", x + "px");
    root.style.setProperty("--vt-y", y + "px");
    root.dataset.vt = toLight ? "grow" : "shrink";

    // The icon spins a full turn while the circle moves
    themeToggle.querySelector("svg").animate(
        { transform: ["rotate(0deg)", "rotate(360deg)"] },
        { duration: 650, easing: "cubic-bezier(0.65, 0, 0.35, 1)" }
    );

    const transition = document.startViewTransition(() => paintTheme(next));
    let circle = null;
    transition.ready.then(() => {
        circle = root.animate(
            { clipPath: toLight ? [from, full] : [full, from] },
            {
                duration: 650,
                easing: "cubic-bezier(0.65, 0, 0.35, 1)",
                fill: "forwards",
                pseudoElement: toLight ? "::view-transition-new(root)" : "::view-transition-old(root)"
            }
        );
    }).catch(() => {});
    // Remove the circle animation afterwards so it can never leak into the next switch
    transition.finished.finally(() => {
        if (circle) circle.cancel();
        delete root.dataset.vt;
    });
}

themeToggle.addEventListener("click", switchTheme);
paintTheme(currentTheme());

// <---- Push-to-talk audio (2-way) ---->
// Talk = hold. Listen = click to turn on / off. Listening pauses while you talk, so there is no echo.
// Rover side: ws://<rover>/audio, binary frames = 16 kHz 16-bit mono PCM, text frames = {"ptt":"talk"|"listen","on":true|false}
const AUDIO_RATE = 16000;
const audioState = { ws: null, ctx: null, out: null, node: null, talking: false, listening: false, playAt: 0 };
let audioRetry = null;
let unmuteTimer = null;
let talkHeld = false;

function audioOpen() {
    return audioState.ws && audioState.ws.readyState === WebSocket.OPEN;
}

function updatePtt() {
    const open = audioOpen();
    const talk = document.getElementById("talkBtn");
    const listen = document.getElementById("listenBtn");
    if (!talk || !listen) return;
    talk.disabled = !open;
    listen.disabled = !open;
    talk.classList.toggle("active", audioState.talking);
    listen.classList.toggle("active", audioState.listening);
    listen.setAttribute("aria-pressed", String(audioState.listening));
    listen.textContent = audioState.listening ? "Listening: on (L)" : "Listen: off (L)";
    let label = "Audio: ready";
    if (!open) label = "Audio: offline";
    else if (audioState.talking) label = audioState.listening ? "Talking (listening paused)" : "Talking...";
    else if (audioState.listening) label = "Listening...";
    setText("pttState", label);
}

// Called from connect(). Keeps retrying until the rover's /audio socket answers.
function startAudio() {
    clearTimeout(audioRetry);
    if (audioState.ws) {
        const old = audioState.ws;
        audioState.ws = null;
        old.onclose = null;
        old.close();
    }
    let ws;
    try {
        ws = new WebSocket("ws://" + roverHost + "/audio");
    } catch (error) {
        audioRetry = setTimeout(startAudio, 3000);
        return;
    }
    ws.binaryType = "arraybuffer";
    ws.onopen = updatePtt;
    ws.onmessage = (event) => {
        if (audioState.listening && !audioState.talking && event.data instanceof ArrayBuffer) playChunk(event.data);
    };
    ws.onclose = () => {
        if (audioState.ws !== ws) return;
        audioState.ws = null;
        audioState.talking = false;
        audioState.listening = false;
        if (audioState.out) audioState.out.gain.value = 1;
        updatePtt();
        audioRetry = setTimeout(startAudio, 3000);
    };
    audioState.ws = ws;
    updatePtt();
}

async function resumeAudio() {
    if (!audioState.ctx) {
        audioState.ctx = new AudioContext();
        audioState.out = audioState.ctx.createGain();   // one volume control for everything we play
        audioState.out.connect(audioState.ctx.destination);
    }
    if (audioState.ctx.state === "suspended") await audioState.ctx.resume();
}

// Silence the laptop speakers while talking. They come back 300 ms after you let go.
function muteSpeakers(mute) {
    clearTimeout(unmuteTimer);
    if (!audioState.out) return;
    if (mute) {
        audioState.out.gain.value = 0;
    } else {
        unmuteTimer = setTimeout(() => {
            audioState.out.gain.value = 1;
            audioState.playAt = 0;
        }, 300);
    }
}

// Browser mic -> 16 kHz Int16 PCM
function toPcm16(input, inRate) {
    const ratio = inRate / AUDIO_RATE;
    const outLength = Math.floor(input.length / ratio);
    const out = new Int16Array(outLength);
    for (let i = 0; i < outLength; i++) {
        const start = Math.floor(i * ratio);
        const end = Math.min(Math.floor((i + 1) * ratio), input.length);
        let sum = 0;
        for (let j = start; j < end; j++) sum += input[j];
        const s = Math.max(-1, Math.min(1, sum / Math.max(end - start, 1)));
        out[i] = s < 0 ? s * 0x8000 : s * 0x7fff;
    }
    return out.buffer;
}

async function prepareMic() {
    await resumeAudio();
    if (audioState.node) return;
    const stream = await navigator.mediaDevices.getUserMedia({
        audio: { echoCancellation: true, noiseSuppression: true, channelCount: 1 }
    });
    const source = audioState.ctx.createMediaStreamSource(stream);
    const node = audioState.ctx.createScriptProcessor(2048, 1, 1);
    node.onaudioprocess = (event) => {
        // Nothing is sent unless the talk button is held
        if (!audioState.talking || !audioOpen()) return;
        audioState.ws.send(toPcm16(event.inputBuffer.getChannelData(0), audioState.ctx.sampleRate));
    };
    source.connect(node);
    node.connect(audioState.ctx.destination);   // needed for the node to run; it outputs silence
    audioState.node = node;
}

// Rover mic -> laptop speakers
function playChunk(buffer) {
    if (buffer.byteLength < 2 || !audioState.ctx || audioState.out.gain.value === 0) return;
    const samples = new Int16Array(buffer, 0, buffer.byteLength >> 1);
    const audio = audioState.ctx.createBuffer(1, samples.length, AUDIO_RATE);
    const channel = audio.getChannelData(0);
    for (let i = 0; i < samples.length; i++) channel[i] = samples[i] / 32768;
    const source = audioState.ctx.createBufferSource();
    source.buffer = audio;
    source.connect(audioState.out);
    const now = audioState.ctx.currentTime;
    if (audioState.playAt < now + 0.05) audioState.playAt = now + 0.1;   // small buffer against Wi-Fi jitter
    source.start(audioState.playAt);
    audioState.playAt += audio.duration;
}

function sendPtt(kind, on) {
    if (audioOpen()) audioState.ws.send(JSON.stringify({ ptt: kind, on: on }));
}

// Talk: hold
async function pressTalk() {
    talkHeld = true;
    if (!audioOpen() || audioState.talking) return;
    try {
        await prepareMic();
    } catch (error) {
        talkHeld = false;
        showMessage("Microphone not available: " + error.message);
        return;
    }
    if (!talkHeld || !audioOpen()) return;   // released while the mic was starting
    audioState.talking = true;
    muteSpeakers(true);
    sendPtt("talk", true);
    updatePtt();
}

function releaseTalk() {
    talkHeld = false;
    if (!audioState.talking) return;
    audioState.talking = false;
    sendPtt("talk", false);
    muteSpeakers(false);
    updatePtt();
}

// Listen: click to switch on, click again to switch off
async function toggleListen() {
    if (!audioOpen()) return;
    if (audioState.listening) {
        audioState.listening = false;
        sendPtt("listen", false);
        updatePtt();
        return;
    }
    try {
        await resumeAudio();
    } catch (error) {
        showMessage("Audio output not available: " + error.message);
        return;
    }
    if (!audioOpen()) return;
    audioState.listening = true;
    audioState.playAt = 0;
    sendPtt("listen", true);
    updatePtt();
}

// The buttons are optional: if index.html does not have them yet, the rest of the dashboard still works
const talkButton = document.getElementById("talkBtn");
const listenButton = document.getElementById("listenBtn");
if (talkButton && listenButton) {
    talkButton.addEventListener("pointerdown", (event) => {
        event.preventDefault();
        pressTalk();
    });
    ["pointerup", "pointerleave", "pointercancel"].forEach((type) => talkButton.addEventListener(type, releaseTalk));
    listenButton.addEventListener("click", toggleListen);
}

document.addEventListener("keydown", (event) => {
    if (event.repeat || (event.target.tagName === "INPUT" && event.target.type !== "range")) return;
    const key = event.key.toLowerCase();
    if (key === "t") pressTalk();
    else if (key === "l") toggleListen();
});

document.addEventListener("keyup", (event) => {
    if (event.key.toLowerCase() === "t") releaseTalk();
});

window.addEventListener("blur", releaseTalk);

// <---- Start ---->
setInterval(updateClock, 1000);
document.addEventListener("DOMContentLoaded", () => {
    try {
        const saved = JSON.parse(localStorage.getItem("rover-hosts"));
        if (saved) {
            document.getElementById("roverHost").value = saved.rover || document.getElementById("roverHost").value;
            document.getElementById("camHost").value = saved.cam || "";
        }
    } catch (error) { /* no saved addresses */ }
    updateClock();
    updateScreen();
    connect();
});