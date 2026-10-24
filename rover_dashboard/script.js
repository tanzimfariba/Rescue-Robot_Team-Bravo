// <---- Settings ---->
const MODES = { teleop: "Teleoperation", auto: "Autonomous" };
const SENSORS = ["audio", "qr", "ping", "sonar", "shape", "motion"];
const KEYS = {
    w: "fwd", ArrowUp: "fwd", s: "rev", ArrowDown: "rev",
    a: "left", ArrowLeft: "left", d: "right", ArrowRight: "right",
    r: "fup", f: "fdown", t: "rup", g: "rdown"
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
function streamUrl() { return "http://" + (camHost || roverHost) + "/api/camera/stream"; }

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

    updateAudioButtons();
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
        flipper_front: on("fup") - on("fdown"),
        flipper_rear: on("rup") - on("rdown")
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

document.getElementById("speedInput").addEventListener("input", () => {
    setText("speedValue", document.getElementById("speedInput").value + "%");
});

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

// <---- Two-way audio (/audio socket) ---->
// Audio travels as raw 16-bit mono samples at 16000 per second, in both directions.
const AUDIO_RATE = 16000;
let audioSocket = null;
let audioContext = null;
let listening = false;
let talking = false;
let micStream = null;
let micSource = null;
let micNode = null;
let playTime = 0;

function openAudioSocket() {
    if (audioSocket && audioSocket.readyState <= 1) return;
    audioSocket = new WebSocket("ws://" + roverHost + "/audio");
    audioSocket.binaryType = "arraybuffer";
    audioSocket.onmessage = (event) => { if (listening) playChunk(event.data); };
    audioSocket.onclose = () => { audioSocket = null; };
}

function closeAudioIfIdle() {
    if (!listening && !talking && audioSocket) audioSocket.close();
}

// Rover to operator: play each chunk straight after the previous one
function playChunk(buffer) {
    const pcm = new Int16Array(buffer);
    const samples = new Float32Array(pcm.length);
    for (let i = 0; i < pcm.length; i++) samples[i] = pcm[i] / 32768;
    const chunk = audioContext.createBuffer(1, samples.length, AUDIO_RATE);
    chunk.copyToChannel(samples, 0);
    const source = audioContext.createBufferSource();
    source.buffer = chunk;
    source.connect(audioContext.destination);
    playTime = Math.max(playTime, audioContext.currentTime + 0.1);
    source.start(playTime);
    playTime += chunk.duration;
}

function setListening(on) {
    listening = on;
    document.getElementById("listenBtn").setAttribute("aria-pressed", String(on));
    if (on) {
        audioContext = audioContext || new AudioContext();
        audioContext.resume();
        playTime = 0;
        openAudioSocket();
    } else {
        closeAudioIfIdle();
    }
}

// Operator to rover: push to talk
async function startTalking() {
    if (talking || !state.connected || state.mode !== "teleop") return;
    talking = true;
    document.getElementById("talkBtn").classList.add("active");
    try {
        audioContext = audioContext || new AudioContext();
        await audioContext.resume();
        micStream = micStream || await navigator.mediaDevices.getUserMedia({
            audio: { echoCancellation: true, noiseSuppression: true }
        });
    } catch (error) {
        showMessage("Microphone unavailable: " + error.message);
        stopTalking();
        return;
    }
    if (!talking) return;   // the button was released while the browser asked for permission

    openAudioSocket();
    const ratio = audioContext.sampleRate / AUDIO_RATE;
    micSource = audioContext.createMediaStreamSource(micStream);
    micNode = audioContext.createScriptProcessor(2048, 1, 1);
    micNode.onaudioprocess = (event) => {
        const input = event.inputBuffer.getChannelData(0);
        const out = new Int16Array(Math.floor(input.length / ratio));
        for (let i = 0; i < out.length; i++) {
            let sum = 0, count = 0;
            for (let j = Math.floor(i * ratio); j < Math.floor((i + 1) * ratio) && j < input.length; j++) {
                sum += input[j];
                count++;
            }
            out[i] = Math.max(-1, Math.min(1, sum / count)) * 32767;
        }
        if (audioSocket && audioSocket.readyState === 1) audioSocket.send(out.buffer);
    };
    micSource.connect(micNode);
    micNode.connect(audioContext.destination);   // needed for the processor to run; it outputs silence
}

function stopTalking() {
    talking = false;
    document.getElementById("talkBtn").classList.remove("active");
    if (micNode) { micNode.disconnect(); micNode.onaudioprocess = null; micNode = null; }
    if (micSource) { micSource.disconnect(); micSource = null; }
    closeAudioIfIdle();
}

// Audio is for teleoperation only, so the buttons are locked in autonomous mode
function updateAudioButtons() {
    const ok = state.connected && state.mode === "teleop";
    document.getElementById("talkBtn").disabled = !ok;
    document.getElementById("listenBtn").disabled = !ok;
    if (!ok) {
        stopTalking();
        setListening(false);
    }
}

const talkBtn = document.getElementById("talkBtn");
talkBtn.addEventListener("pointerdown", (event) => { event.preventDefault(); startTalking(); });
["pointerup", "pointerleave", "pointercancel"].forEach((type) => talkBtn.addEventListener(type, stopTalking));
document.getElementById("listenBtn").addEventListener("click", () => setListening(!listening));

// Hold V to talk
document.addEventListener("keydown", (event) => {
    if (event.key.toLowerCase() === "v" && !event.repeat && event.target.tagName !== "INPUT") startTalking();
});
document.addEventListener("keyup", (event) => {
    if (event.key.toLowerCase() === "v") stopTalking();
});
window.addEventListener("blur", stopTalking);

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
}

const camImage = document.getElementById("camImage");
camImage.addEventListener("load", () => { document.getElementById("camPlaceholder").hidden = true; });
camImage.addEventListener("error", () => { document.getElementById("camPlaceholder").hidden = false; });

document.getElementById("connectForm").addEventListener("submit", (event) => {
    event.preventDefault();
    connect();
});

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
