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
