
// <---- Settings ---->
const MODES = { teleop: "Teleoperation", auto: "Autonomous" };

const AUTO_STATE_TEXT = {
    TELEOP: "Not active",
    DRIVE_FORWARD: "Driving forward",
    DRIVE_CORRECT_LEFT: "Adjusting left",
    DRIVE_CORRECT_RIGHT: "Adjusting right",
    OBSTACLE_STOP: "Obstacle detected — stopped before turning",
    TURN_LEFT: "Turning left to avoid obstacle",
    TURN_RIGHT: "Turning right to avoid obstacle",
    BLOCKED_STOP: "Blocked — stopped safely",
    SENSOR_FAULT_STOP: "Sensor missing/stale — stopped safely",
    E_STOP: "Emergency stop active"
};
// "audio" is not listed here: the audio row is driven by the live two-way audio link below.
// Proximity is not listed: it comes from the ESP32-S3-CAM (QMC5883P magnetic sensor), see pollCameraStatus().
// Hazmat is not listed: the row is a placeholder until the Hazmat sensor code is added.
const SENSORS = ["sonarFront", "sonarLeft", "sonarRight", "motion"];
// Rover distance sensors (number = millimetres). Colour changes as an obstacle gets close.
const DISTANCE_SENSORS = ["sonarFront", "sonarLeft", "sonarRight"];
const NEAR_MM = 500;      // amber below this
const DANGER_MM = 250;    // red below this
const CONTROL_WS_PORT = 82;   // rover control WebSocket (CONTROL_WS_PORT in ESP32_Rover_Drive.ino)

// Every drive button is one pair of track commands: [left track, right track], -1 .. +1.
//   left / right      = rotate on the spot (tracks run in opposite directions)
//   turnleft / turnright = turn with one track stopped (the other track drives)
const TRACKS = {
    fwd: [1, 1],
    rev: [-1, -1],
    left: [-1, 1],
    right: [1, -1],
    turnleft: [0, 1],
    turnright: [1, 0]
};

const KEYS = {
    w: "fwd", ArrowUp: "fwd", s: "rev", ArrowDown: "rev",
    a: "left", ArrowLeft: "left", d: "right", ArrowRight: "right",
    q: "turnleft", e: "turnright"
};

const SPEED_MIN = 20;
const SPEED_MAX = 100;

const GAUGE_LENGTH = 327;

const state = {
    connected: false,
    mode: null,
    autoState: "--",
    estop: false,
    changed: null,
    battery: null,
    drive: null,
    relay: null,
    estopHw: false,       // E-stop button on the rover held down right now
    estopSource: "none",  // hardware | dashboard | handheld | serial
    handheld: null,       // none | idle | driving | locked
};

const ESTOP_SOURCE_TEXT = {
    hardware: "E-stop button on the rover",
    dashboard: "dashboard",
    handheld: "handheld remote",
    serial: "serial monitor"
};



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
    return ts
        ? new Date(ts).toLocaleTimeString([], { hour12: false })
        : "--";
}

let messageTimer = null;

function showMessage(text) {
    setText("message", text || "");
    clearTimeout(messageTimer);

    if (text) {
        messageTimer = setTimeout(
            () => setText("message", ""),
            6000
        );
    }
}

function cleanHost(value) {
    return value.trim()
        .replace(/^https?:\/\//, "")
        .replace(/\/+$/, "");
}

function setStatus(connected) {
    const dot = document.getElementById("statusDot");

    if (dot) {
        dot.classList.toggle("online", connected);
        dot.classList.toggle("offline", !connected);
    }

    setText(
        "statusLabel",
        connected ? "Connected" : "Disconnected"
    );
}

function updateClock() {
    setText(
        "clock",
        new Date().toLocaleTimeString([], { hour12: false })
    );
}

// <---- Rover interface ---->
function roverUrl(path) {
    return "http://" + roverHost + path;
}

async function callRover(method, path, body) {
    const response = await fetch(roverUrl(path), {
        method: method,
        // text/plain keeps this a "simple" request: no CORS preflight before every drive command.
        headers: body
            ? { "Content-Type": "text/plain" }
            : undefined,
        body: body ? JSON.stringify(body) : undefined
    });

    const text = await response.text();

    let data = {};

    try {
        data = text ? JSON.parse(text) : {};
    } catch (error) {
        // Reply was not JSON.
    }

    if (!response.ok) {
        throw new Error(
            data.error || response.statusText || "Request failed"
        );
    }

    return data;
}

function setRelay(on) {
    return callRover("POST", "/api/relay", { on: !!on });
}

function getStatus() {
    return callRover("GET", "/api/status");
}

function getSensors() {
    return callRover("GET", "/api/sensors");
}

function setMode(mode) {
    return callRover("POST", "/api/mode", { mode: mode });
}

function sendDrive(command) {
    return callRover("POST", "/api/drive", command);
}

function sendSpeed(percent) {
    return callRover("POST", "/api/speed", { speed: percent });
}

function engageEstop() {
    return callRover("POST", "/api/estop");
}

function releaseEstop() {
    return callRover("POST", "/api/estop/reset");
}

// <---- ESP32-S3 camera stream ---->
const CAM_STREAM_PORT = 81;

let cameraRetryTimer = null;
let cameraStatusTimer = null;
let activeCameraUrl = "";

function camName() {
    return (camHost || roverHost).replace(/:\d+$/, "");
}

function cameraSourceUrl() {
    return "http://" + camName() +
        ":" + CAM_STREAM_PORT +
        "/api/camera/stream";
}

function startCameraStream(url) {
    const image = document.getElementById("camImage");

    activeCameraUrl = url;

    clearTimeout(cameraRetryTimer);

    // Required for reading camera frames through canvas.
    // Must be set BEFORE image.src.
    image.crossOrigin = "anonymous";

    image.src = url +
        (url.includes("?") ? "&" : "?") +
        "_retry=" + Date.now();
}

let cameraPollBusy = false;
let cameraPollFails = 0;
let proximityKind = "";

function clearProximity() {
    proximityKind = "";
    setText("proximityValue", "--");
    setText("proximityTime", "--");

    const el = document.getElementById("proximityValue");
    if (el) { el.title = ""; delete el.dataset.level; }
}

// Magnetic sensor (QMC5883P) on the ESP32-S3-CAM: {detected, delta, threshold, strength, value, detail, available}
function applyProximity(reading) {
    if (!reading) return;

    const kind = reading.available === false ? "offline" : (reading.detected ? "magnet" : "clear");

    let text = reading.value || "--";
    if (reading.available === false) text = "Sensor offline";
    else if (typeof reading.delta === "number") text = (reading.detected ? "Magnet detected" : "No magnet") + " (\u0394 " + reading.delta + ")";
    setText("proximityValue", text);

    const el = document.getElementById("proximityValue");
    if (el) {
        el.title = reading.detail || "";
        el.dataset.level = reading.available === false ? "" : (reading.detected ? "danger" : "");
    }

    // Time = when the sensor last changed between "magnet" and "no magnet".
    if (kind !== proximityKind) {
        proximityKind = kind;
        setText("proximityTime", formatTime(Date.now()));
    }
}

async function pollCameraStatus() {
    if (!camName() || cameraPollBusy) return;

    cameraPollBusy = true;

    try {
        const response = await fetch(
            "http://" + camName() + "/api/camera/status",
            {
                cache: "no-store",
                signal: AbortSignal.timeout(1500)
            }
        );

        if (!response.ok) {
            throw new Error("Camera status unavailable");
        }

        const data = await response.json();

        cameraPollFails = 0;

        if (data.fps != null) {
            setText("camFps", Math.round(data.fps) + " fps");
        }

        applyProximity(data.proximity);

    } catch (error) {
        // Keep the last measured FPS; drop the proximity value if the camera stays unreachable.
        if (++cameraPollFails >= 5) clearProximity();

    } finally {
        cameraPollBusy = false;
    }
}

function startCameraStatusPolling() {
    clearInterval(cameraStatusTimer);

    cameraPollFails = 0;
    clearProximity();

    pollCameraStatus();

    // Fast enough for the proximity value to feel live (the sensor is read every 20 ms).
    cameraStatusTimer = setInterval(
        pollCameraStatus,
        150
    );
}

// <---- Dashboard live-feed QR scanner ---->
// Reads frames from the existing ESP32-S3-CAM image in the dashboard.
// It never opens the laptop webcam and uses jsQR only (no Python/OpenCV).

const qrCanvas = document.createElement("canvas");
const qrContext = qrCanvas.getContext("2d", {
    willReadFrequently: true
});

let qrScanTimer = null;
let lastDecodedIP = "";
let lastPingIP = "";
let lastPingTime = 0;
let lastQrSeenAt = 0;
let pingInProgress = false;

function isValidIPv4(value) {
    const parts = value.trim().split(".");
    if (parts.length !== 4) return false;

    return parts.every(part =>
        /^\d{1,3}$/.test(part) &&
        Number(part) >= 0 &&
        Number(part) <= 255
    );
}

function resetQrReadout() {
    if (Date.now() - lastQrSeenAt < 1800) return;

    lastDecodedIP = "";
    lastPingIP = "";
    lastPingTime = 0;
    setText("qrValue", "--");
    setText("qrTime", "--");
    setText("pingValue", "--");
    setText("pingTime", "--");
}

async function pingDecodedIP(ip) {
    const now = Date.now();
    if (pingInProgress) return;

    // Avoid sending a new request for every camera frame.
    if (ip === lastPingIP && now - lastPingTime < 5000) return;

    pingInProgress = true;
    lastPingIP = ip;
    lastPingTime = now;
    setText("pingValue", "Pinging...");
    setText("pingTime", formatTime(now));

    try {
        // The ESP32-S3-CAM performs the ICMP ping.
        const response = await fetch(
            "http://" + camName() + "/api/ping",
            {
                method: "POST",
                headers: { "Content-Type": "text/plain" },
                body: ip,
                cache: "no-store",
                signal: AbortSignal.timeout(12000)
            }
        );

        const result = await response.json();
        if (!response.ok) {
            throw new Error(result.error || "Ping request failed");
        }

        // Do not let an old response overwrite a newer QR reading.
        if (lastDecodedIP === ip) {
            setText(
                "pingValue",
                result.success
                    ? "SUCCESS (" + Number(result.time_ms).toFixed(1) + " ms)"
                    : "FAILED"
            );
            setText("pingTime", formatTime(Date.now()));
        }
    } catch (error) {
        if (lastDecodedIP === ip) {
            setText("pingValue", "ERROR: " + error.message);
            setText("pingTime", formatTime(Date.now()));
        }
        // Permit the same QR to be retried on a later scan.
        lastPingTime = 0;
    } finally {
        pingInProgress = false;
    }
}

function scanDashboardCamera() {
    const image = document.getElementById("camImage");

    if (!image.complete || !image.naturalWidth || !image.naturalHeight) {
        resetQrReadout();
        return;
    }

    try {
        // Downscale the existing camera frame to reduce CPU use.
        const width = 480;
        const height = Math.round(
            image.naturalHeight * width / image.naturalWidth
        );
        qrCanvas.width = width;
        qrCanvas.height = height;
        qrContext.drawImage(image, 0, 0, width, height);

        const frame = qrContext.getImageData(0, 0, width, height);
        const result = jsQR(
            frame.data,
            frame.width,
            frame.height,
            { inversionAttempts: "dontInvert" }
        );

        if (!result) {
            resetQrReadout();
            return;
        }

        lastQrSeenAt = Date.now();
        const decoded = result.data.trim();

        if (!isValidIPv4(decoded)) {
            lastDecodedIP = "";
            lastPingIP = "";
            lastPingTime = 0;
            setText("qrValue", "Invalid IPv4: " + decoded);
            setText("qrTime", formatTime(lastQrSeenAt));
            setText("pingValue", "Not tested");
            setText("pingTime", "--");
            return;
        }

        const changed = decoded !== lastDecodedIP;
        lastDecodedIP = decoded;
        setText("qrValue", decoded);
        if (changed) setText("qrTime", formatTime(lastQrSeenAt));

        // A valid QR starts the ping and changes the value to Pinging...
        pingDecodedIP(decoded);
    } catch (error) {
        console.error("Dashboard QR scan error:", error);
        setText("qrValue", "Camera frame access error");
        setText("qrTime", formatTime(Date.now()));
    }
}

function startDashboardQRScanner() {
    clearInterval(qrScanTimer);
    lastDecodedIP = "";
    lastPingIP = "";
    lastPingTime = 0;
    lastQrSeenAt = 0;
    pingInProgress = false;

    // Match the other sensor readouts: show -- until a QR is actually seen.
    setText("qrValue", "--");
    setText("qrTime", "--");
    setText("pingValue", "--");
    setText("pingTime", "--");

    if (typeof jsQR !== "function") {
        setText("qrValue", "QR library not loaded");
        console.error("jsQR.min.js was not loaded.");
        return;
    }

    // Four scans per second; the MJPEG display itself remains unchanged.
    qrScanTimer = setInterval(scanDashboardCamera, 250);
}


// <---- Laptop-side HAZMAT detector overlay ---->
// Send frames from the dashboard image to Python; do not open a second ESP32 stream.
const HAZMAT_API = "http://127.0.0.1:5000/detections";
const HAZMAT_FRAME_API = "http://127.0.0.1:5000/frame";
let hazmatPollTimer = null;
let hazmatFrameTimer = null;
let hazmatPollBusy = false;
let hazmatFrameBusy = false;
let hazmatFrameCanvas = null;

function drawHazmatDetections(data) {
    const canvas = document.getElementById("hazmatOverlay");
    const image = document.getElementById("camImage");
    if (!canvas || !image) return;

    const ratio = window.devicePixelRatio || 1;
    const cw = canvas.clientWidth;
    const ch = canvas.clientHeight;
    if (canvas.width !== Math.round(cw * ratio) || canvas.height !== Math.round(ch * ratio)) {
        canvas.width = Math.round(cw * ratio);
        canvas.height = Math.round(ch * ratio);
    }

    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, cw, ch);

    const iw = image.naturalWidth || data.frame_width || 640;
    const ih = image.naturalHeight || data.frame_height || 480;
    const scale = Math.min(cw / iw, ch / ih);
    const displayW = iw * scale;
    const displayH = ih * scale;
    const offsetX = (cw - displayW) / 2;
    const offsetY = (ch - displayH) / 2;

    ctx.font = "600 13px Arial, sans-serif";
    ctx.lineWidth = 2.5;
    ctx.textBaseline = "top";

    (data.detections || []).forEach(detection => {
        const x = offsetX + detection.x1 * displayW;
        const y = offsetY + detection.y1 * displayH;
        const w = Math.max(1, (detection.x2 - detection.x1) * displayW);
        const h = Math.max(1, (detection.y2 - detection.y1) * displayH);
        const label = detection.name + " " + Math.round(detection.confidence * 100) + "%";
        const labelW = ctx.measureText(label).width + 12;
        const labelH = 22;
        const labelY = Math.max(0, y - labelH);

        ctx.strokeStyle = "#ff8a24";
        ctx.strokeRect(x, y, w, h);
        ctx.fillStyle = "rgba(12, 12, 14, 0.88)";
        ctx.fillRect(x, labelY, labelW, labelH);
        ctx.fillStyle = "#ffffff";
        ctx.fillText(label, x + 6, labelY + 4);
    });
}

async function pollHazmatDetections() {
    if (hazmatPollBusy) return;
    hazmatPollBusy = true;

    try {
        const camera = camName();
        const response = await fetch(
            HAZMAT_API + "?camera=" + encodeURIComponent(camera),
            { cache: "no-store" }
        );
        if (!response.ok) throw new Error("Detector API returned " + response.status);

        const data = await response.json();
        drawHazmatDetections(data);

        if (data.status === "connected") {
            const detections = data.detections || [];
            if (detections.length) {
                const best = detections[0];
                setText("hazmatValue", best.name + " (" + Math.round(best.confidence * 100) + "%)");
            } else {
                setText("hazmatValue", "No detection");
            }
            setText("hazmatTime", formatTime(data.updated_at ? data.updated_at * 1000 : Date.now()));
        } else if (data.status === "error") {
            setText("hazmatValue", "Detector error");
            setText("hazmatTime", "--");
        } else {
            setText("hazmatValue", "Connecting...");
            setText("hazmatTime", "--");
        }
    } catch (error) {
        const canvas = document.getElementById("hazmatOverlay");
        if (canvas) {
            const ctx = canvas.getContext("2d");
            ctx.clearRect(0, 0, canvas.width, canvas.height);
        }
        setText("hazmatValue", "Detector offline");
        setText("hazmatTime", "--");
    } finally {
        hazmatPollBusy = false;
    }
}

async function sendHazmatFrame() {
    if (hazmatFrameBusy) return;

    const image = document.getElementById("camImage");
    if (!image || !image.complete || !image.naturalWidth || !image.naturalHeight) return;

    hazmatFrameBusy = true;
    try {
        if (!hazmatFrameCanvas) hazmatFrameCanvas = document.createElement("canvas");

        // Resize before upload to keep Wi-Fi traffic and laptop processing reasonable.
        const maxWidth = 640;
        const scale = Math.min(1, maxWidth / image.naturalWidth);
        hazmatFrameCanvas.width = Math.max(1, Math.round(image.naturalWidth * scale));
        hazmatFrameCanvas.height = Math.max(1, Math.round(image.naturalHeight * scale));

        const context = hazmatFrameCanvas.getContext("2d");
        context.drawImage(image, 0, 0, hazmatFrameCanvas.width, hazmatFrameCanvas.height);

        const blob = await new Promise(resolve =>
            hazmatFrameCanvas.toBlob(resolve, "image/jpeg", 0.78)
        );
        if (!blob) throw new Error("Could not encode camera frame");

        const response = await fetch(HAZMAT_FRAME_API, {
            method: "POST",
            headers: { "Content-Type": "image/jpeg" },
            body: blob
        });
        if (!response.ok) throw new Error("Frame upload returned " + response.status);
    } catch (error) {
        // A CORS/tainted-canvas or API error is shown in the browser console.
        console.warn("HAZMAT frame upload:", error);
    } finally {
        hazmatFrameBusy = false;
    }
}

function startHazmatPolling() {
    clearInterval(hazmatPollTimer);
    clearInterval(hazmatFrameTimer);
    setText("hazmatValue", "Starting...");
    setText("hazmatTime", "--");
    hazmatPollBusy = false;
    hazmatFrameBusy = false;

    // Send a few frames per second from the already-open dashboard camera.
    sendHazmatFrame();
    hazmatFrameTimer = setInterval(sendHazmatFrame, 350);

    pollHazmatDetections();
    hazmatPollTimer = setInterval(pollHazmatDetections, 400);
}


// <---- Dashboard live-feed object tracking ---->
// Browser-side, no internet and no OpenCV needed. Reads the ESP32-S3-CAM picture shown in the dashboard.
// Automatic tracking: detect the FIRST moving object and keep following it (Kalman filter). If several
// objects move at once, the most prominent (largest) one is chosen. It does not switch to another object
// until the first one has been taken away.
// Rover driving -> paused. Rover stopped -> settle -> learn the background -> find the target -> track.

// Analysis runs at the camera's full VGA resolution: shrinking the picture first averaged a small
// object into its surroundings until it no longer stood out. All distances below are in VGA pixels.
const TRK_W = 640, TRK_H = 480, TRK_N = TRK_W * TRK_H;
const TRK_INTERVAL_MS = 70;        // ~14 analyses per second
const TRK_SETTLE_MS = 1200;        // camera must stay still this long before learning
const TRK_LEARN_N = 12, TRK_LEARN_STEP_MS = 200;
const TRK_BUILD_CHUNKS = 8;        // background is built over 8 steps so the page never freezes
const TRK_MIN_DIFF = 30;           // minimum RGB distance from the background
const TRK_NOISE_K = 5;             // threshold = K x the pixel's own noise
const TRK_MOVE_DIFF = 28;          // change since the previous frame = "this pixel moved"
const TRK_MIN_AREA = 6;            // a target of about 3 x 2 VGA pixels is enough
const TRK_MAX_FRACTION = 0.5;      // a target may fill up to half of the picture
const TRK_DILATE = 4;              // px: joins the pieces of one object into one blob
const TRK_BG_RATE = 0.01;
const TRK_GATE = 80;               // search radius around the predicted position (px)
const TRK_LOCK_HITS = 6;           // frames in a row before the box appears
const TRK_LOCK_TRAVEL = 16;        // px the object must have travelled (slow walking speed is enough)
const TRK_STATIC_FRAMES = 40;      // a blob that has not moved after this many frames is clutter
const TRK_LOCK_SPEED = 8;          // px/s the object must be moving at
const TRK_LOST_FRAMES = 28;        // ~2 s without the object -> let go
const TRK_PATH_MS = 6000, TRK_PATH_STEP_MS = 90;
const TRK_MIN_SWEEP = 4.2;         // radians (~240 deg) before the path counts as circular
const TRK_MAX_RESID = 0.22;
const TRK_COLOR = "#39ff14";

const trkCanvas = document.createElement("canvas");
trkCanvas.width = TRK_W;
trkCanvas.height = TRK_H;
const trkContext = trkCanvas.getContext("2d", { willReadFrequently: true });

const trk = {
    timer: null, shown: "", lockedCam: false, hi: 0,
    bg: new Float32Array(TRK_N * 3), thr: new Float32Array(TRK_N), off: [0, 0, 0],
    hist: [new Uint8Array(TRK_N * 3), new Uint8Array(TRK_N * 3), new Uint8Array(TRK_N * 3)], mvm: new Uint8Array(TRK_N),
    fg: new Uint8Array(TRK_N), clean: new Uint8Array(TRK_N), dil: new Uint8Array(TRK_N), dtmp: new Uint8Array(TRK_N),
    lab: new Int32Array(TRK_N), stack: new Int32Array(TRK_N)
};

function trkReset() {
    Object.assign(trk, {
        mode: "settle", t0: Date.now(), samples: [], lastSample: 0, buildAt: 0, tr: null, locked: false,
        box: null, trail: [], path: [], fit: null, okAt: 0, bigRun: 0, lastT: 0, lastPath: 0, lockAt: 0
    });
}
trkReset();

// ----- Kalman filter, one axis (position + velocity) -----
class Kf {
    constructor(z) { this.x = z; this.v = 0; this.a = 8; this.b = 0; this.c = 24000; this.q = 1200000; this.r = 8; }
    predict(dt) {
        this.x += this.v * dt;
        const a = this.a + dt * (2 * this.b + dt * this.c) + this.q * dt * dt * dt / 3;
        const b = this.b + dt * this.c + this.q * dt * dt / 2;
        this.a = a; this.b = b; this.c += this.q * dt;
    }
    update(z) {
        const s = this.a + this.r, k0 = this.a / s, k1 = this.b / s, y = z - this.x;
        this.x += k0 * y; this.v += k1 * y;
        const a = (1 - k0) * this.a, b = (1 - k0) * this.b;
        this.c -= k1 * this.b; this.a = a; this.b = b;
    }
}

// ----- source: the ESP32-S3-CAM picture in the dashboard -----
function trkEl() { return document.getElementById("camImage"); }
function trkDims(el) { return [el.naturalWidth || 640, el.naturalHeight || 480]; }
function trkReady(el) { return el.complete && el.naturalWidth > 0; }

// Rover moving = a drive button is held, a drive command is running, or the rover reports moving tracks.
// If the rover link is down nothing is being driven from here, so tracking is allowed.
function trkDriving() {
    const d = state.drive;
    return held.size > 0 || !!driveTimer || (!!d && !!(d.left || d.right));
}

// Lock / unlock the ESP32-S3-CAM auto exposure + white balance while the rover stands still.
function trkLockCam(on) {
    if (trk.lockedCam === on) return;
    trk.lockedCam = on;
    try { fetch("http://" + camName() + "/api/camera/lock?on=" + (on ? 1 : 0), { mode: "no-cors" }).catch(() => {}); } catch (e) {}
}

// ----- overlay (the box only exists while an object is locked) -----
function trkDraw() {
    const canvas = document.getElementById("trackOverlay");
    if (!canvas) return;
    const ratio = window.devicePixelRatio || 1, cw = canvas.clientWidth, ch = canvas.clientHeight;
    if (canvas.width !== Math.round(cw * ratio) || canvas.height !== Math.round(ch * ratio)) {
        canvas.width = Math.round(cw * ratio); canvas.height = Math.round(ch * ratio);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, cw, ch);
    if (!trk.box || !trk.locked) return;

    const [iw, ih] = trkDims(trkEl()), scale = Math.min(cw / iw, ch / ih);
    const w = iw * scale, h = ih * scale, ox = (cw - w) / 2, oy = (ch - h) / 2;
    const sx = w / TRK_W, sy = h / TRK_H, X = v => ox + v * sx, Y = v => oy + v * sy;
    const circ = trk.fit && Date.now() - trk.okAt < 1500;

    ctx.lineCap = "round"; ctx.lineWidth = 2; ctx.strokeStyle = TRK_COLOR;
    for (let i = 1; i < trk.trail.length; i++) {
        ctx.globalAlpha = 0.15 + 0.6 * i / trk.trail.length;
        ctx.beginPath(); ctx.moveTo(X(trk.trail[i - 1][0]), Y(trk.trail[i - 1][1]));
        ctx.lineTo(X(trk.trail[i][0]), Y(trk.trail[i][1])); ctx.stroke();
    }
    ctx.globalAlpha = 1;
    if (circ) {
        ctx.setLineDash([6, 5]); ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.ellipse(X(trk.fit.cx), Y(trk.fit.cy), trk.fit.r * sx, trk.fit.r * sy, 0, 0, Math.PI * 2); ctx.stroke();
        ctx.setLineDash([]);
    }
    const b = trk.box, pad = 3, x = X(b.x0) - pad, y = Y(b.y0) - pad;
    ctx.lineWidth = 3; ctx.shadowColor = "rgba(0,0,0,0.7)"; ctx.shadowBlur = 4;
    ctx.strokeRect(x, y, (b.x1 - b.x0 + 1) * sx + pad * 2, (b.y1 - b.y0 + 1) * sy + pad * 2);
    ctx.shadowBlur = 0; ctx.fillStyle = TRK_COLOR;
    ctx.beginPath(); ctx.arc(X(b.cx), Y(b.cy), 3, 0, Math.PI * 2); ctx.fill();
    const label = circ ? "CIRCLE " + (trk.fit.omega > 0 ? "CW" : "CCW") : "TRACKING";
    ctx.font = "600 12px sans-serif";
    const lw = ctx.measureText(label).width + 10, ly = y - 18 >= 0 ? y - 18 : y + 2;
    ctx.fillRect(x - 1.5, ly, lw, 18); ctx.fillStyle = "#04210a"; ctx.fillText(label, x + 3, ly + 13);
}

// The time column changes only when the state changes.
function showMotion(kind, text, detail, stamp) {
    setText("motionValue", text);
    const el = document.getElementById("motionValue");
    if (el) el.title = detail || "";
    if (kind !== trk.shown) { trk.shown = kind; setText("motionTime", stamp ? formatTime(stamp) : "--"); }
}

// ----- helpers -----
// Keep the last 3 frames: a pixel "moved" if it differs from the frame 3 steps ago (also catches slow targets).
function trkSavePrev(rgba) {
    const pv = trk.hist[trk.hi];
    for (let i = 0; i < TRK_N; i++) { pv[i * 3] = rgba[i * 4]; pv[i * 3 + 1] = rgba[i * 4 + 1]; pv[i * 3 + 2] = rgba[i * 4 + 2]; }
    trk.hi = (trk.hi + 1) % 3;
}

// A blob that never moves (a box, a sign) joins the background so it cannot block the real target.
function trkAbsorb(rgba, b) {
    for (let y = Math.max(0, b.y0 - 6); y <= Math.min(TRK_H - 1, b.y1 + 6); y++)
        for (let x = Math.max(0, b.x0 - 6); x <= Math.min(TRK_W - 1, b.x1 + 6); x++) {
            const i = y * TRK_W + x;
            trk.bg[i * 3] = rgba[i * 4]; trk.bg[i * 3 + 1] = rgba[i * 4 + 1]; trk.bg[i * 3 + 2] = rgba[i * 4 + 2];
        }
}

function trkMedian(a, n) {
    for (let i = 1; i < n; i++) { const v = a[i]; let j = i - 1; while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; } a[j + 1] = v; }
    return a[n >> 1];
}

// Background = per-pixel median of the learning frames (a circling object averages out), threshold = noise.
// Builds pixels [from, to); the last chunk frees the samples.
function trkBuildBg(from, to) {
    const S = trk.samples, n = S.length, t = new Float32Array(n), d = new Float32Array(n);
    for (let i = from; i < to; i++) {
        let mad = 0;
        for (let c = 0; c < 3; c++) {
            const o = i * 3 + c;
            for (let k = 0; k < n; k++) t[k] = S[k][o];
            const m = trkMedian(t, n); trk.bg[o] = m;
            for (let k = 0; k < n; k++) d[k] = Math.abs(S[k][o] - m);
            mad += trkMedian(d, n);
        }
        trk.thr[i] = Math.max(TRK_MIN_DIFF, TRK_NOISE_K * mad);
    }
    if (to >= TRK_N) { trk.samples = []; trk.off = [0, 0, 0]; }
}

// Square dilation of radius TRK_DILATE in two 1-D passes (fast even at VGA size).
function trkDilate(src, tmp, dst) {
    const R = TRK_DILATE, W = TRK_W, H = TRK_H;
    for (let y = 0; y < H; y++) {
        const o = y * W; let c = 0;
        for (let x = 0; x < W + R; x++) {
            if (x < W) c += src[o + x];
            const xr = x - 2 * R - 1; if (xr >= 0) c -= src[o + xr];
            const xo = x - R; if (xo >= 0) tmp[o + xo] = c > 0 ? 1 : 0;
        }
    }
    for (let x = 0; x < W; x++) {
        let c = 0;
        for (let y = 0; y < H + R; y++) {
            if (y < H) c += tmp[y * W + x];
            const yr = y - 2 * R - 1; if (yr >= 0) c -= tmp[yr * W + x];
            const yo = y - R; if (yo >= 0) dst[yo * W + x] = c > 0 ? 1 : 0;
        }
    }
}

// Global brightness drift (auto exposure): average difference to the background, clipped.
function trkGain(rgba) {
    const o = [0, 0, 0]; let n = 0;
    for (let i = 0; i < TRK_N; i += 11) {
        for (let c = 0; c < 3; c++) { let d = rgba[i * 4 + c] - trk.bg[i * 3 + c]; d = d > 40 ? 40 : d < -40 ? -40 : d; o[c] += d; }
        n++;
    }
    trk.off = [o[0] / n, o[1] / n, o[2] / n];
}

// Moving foreground -> blobs ({area, box, centre, moving pixels, shape ok}).
function trkBlobs(rgba) {
    const { bg, thr, off, mvm, fg, clean, dil, dtmp, lab, stack } = trk, prev = trk.hist[trk.hi];
    let fgc = 0;
    for (let i = 0, p = 0; i < TRK_N; i++, p += 3) {
        const r = rgba[i * 4], g = rgba[i * 4 + 1], b = rgba[i * 4 + 2];
        const d = Math.abs(r - bg[p] - off[0]) + Math.abs(g - bg[p + 1] - off[1]) + Math.abs(b - bg[p + 2] - off[2]);
        fg[i] = d > thr[i] ? 1 : 0; fgc += fg[i];
        mvm[i] = (Math.abs(r - prev[p]) + Math.abs(g - prev[p + 1]) + Math.abs(b - prev[p + 2])) > TRK_MOVE_DIFF ? 1 : 0;
    }
    clean.fill(0); lab.fill(0);
    for (let y = 1; y < TRK_H - 1; y++) for (let x = 1; x < TRK_W - 1; x++) {
        const i = y * TRK_W + x;
        if (fg[i] && fg[i - 1] + fg[i + 1] + fg[i - TRK_W] + fg[i + TRK_W] + fg[i - TRK_W - 1] + fg[i - TRK_W + 1] + fg[i + TRK_W - 1] + fg[i + TRK_W + 1] >= 2) clean[i] = 1;
    }
    trkDilate(clean, dtmp, dil);
    const blobs = [];
    for (let s = 0, id = 0; s < TRK_N; s++) {
        if (!dil[s] || lab[s]) continue;
        id++; let top = 0; stack[top++] = s; lab[s] = id;
        let area = 0, mv = 0, sx = 0, sy = 0, x0 = TRK_W, y0 = TRK_H, x1 = -1, y1 = -1;
        while (top > 0) {
            const i = stack[--top], x = i % TRK_W, y = (i / TRK_W) | 0;
            if (clean[i]) { area++; mv += mvm[i]; sx += x; sy += y; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; }
            for (let dy = -1; dy <= 1; dy++) { const yy = y + dy; if (yy < 0 || yy >= TRK_H) continue;
                for (let dx = -1; dx <= 1; dx++) { const xx = x + dx; if (xx < 0 || xx >= TRK_W) continue;
                    const j = yy * TRK_W + xx; if (dil[j] && !lab[j]) { lab[j] = id; stack[top++] = j; } } }
        }
        if (area < TRK_MIN_AREA || area > TRK_N * TRK_MAX_FRACTION) continue;
        const w = x1 - x0 + 1, h = y1 - y0 + 1;
        if (area / (w * h) < 0.12 || Math.max(w / h, h / w) > 10) continue;   // (fast targets smear into streaks)   // thin edges / streaks are not objects
        blobs.push({ area, x0, y0, x1, y1, cx: sx / area, cy: sy / area, moving: mv >= Math.max(2, area * 0.02) });
    }
    return { blobs, fgc };
}

// Circle through the recent path (algebraic least squares) + direction and time per lap.
function trkFitCircle(pts) {
    const n = pts.length;
    if (n < 12) return null;
    let mx = 0, my = 0;
    for (const p of pts) { mx += p.x; my += p.y; }
    mx /= n; my /= n;
    let Suu = 0, Svv = 0, Suv = 0, Suuu = 0, Svvv = 0, Suvv = 0, Svuu = 0;
    for (const p of pts) {
        const u = p.x - mx, v = p.y - my;
        Suu += u * u; Svv += v * v; Suv += u * v; Suuu += u * u * u; Svvv += v * v * v; Suvv += u * v * v; Svuu += v * u * u;
    }
    const det = Suu * Svv - Suv * Suv;
    if (Math.abs(det) < 1e-6) return null;
    const b1 = 0.5 * (Suuu + Suvv), b2 = 0.5 * (Svvv + Svuu);
    const uc = (b1 * Svv - b2 * Suv) / det, vc = (Suu * b2 - Suv * b1) / det;
    const cx = uc + mx, cy = vc + my, r = Math.sqrt(uc * uc + vc * vc + (Suu + Svv) / n);
    if (!(r >= 12)) return null;
    let err = 0, sweep = 0, prev = null;
    for (const p of pts) {
        err += Math.pow(Math.hypot(p.x - cx, p.y - cy) - r, 2);
        const a = Math.atan2(p.y - cy, p.x - cx);
        if (prev !== null) { let d = a - prev; while (d > Math.PI) d -= 2 * Math.PI; while (d < -Math.PI) d += 2 * Math.PI; sweep += d; }
        prev = a;
    }
    const resid = Math.sqrt(err / n) / r, span = (pts[n - 1].t - pts[0].t) / 1000;
    if (resid > TRK_MAX_RESID || Math.abs(sweep) < TRK_MIN_SWEEP || span <= 0) return null;
    return { cx, cy, r, resid, sweep, omega: sweep / span };
}

function trkDrop() {
    trk.tr = null; trk.locked = false; trk.box = null; trk.trail = []; trk.path = []; trk.fit = null;
}

// ----- one analysis step -----
function trkProcess(rgba, now, driving, dims) {
    // 1) rover moving -> pause and forget the background
    if (driving) {
        if (trk.mode !== "paused") { trkReset(); trk.mode = "paused"; trkLockCam(false); }
        trkSavePrev(rgba); trkDraw();
        showMotion("paused", "Paused (rover moving)", "Tracking starts when the rover stops", now); return;
    }
    if (trk.mode === "paused") { trkReset(); trkLockCam(true); }

    // 2) rover just stopped: wait a moment for vibration and exposure to settle
    if (trk.mode === "settle") {
        trkSavePrev(rgba); trkDraw();
        if (now - trk.t0 < TRK_SETTLE_MS) { showMotion("settle", "Rover stopped, settling", "", now); return; }
        trk.mode = "learn";
    }

    // 3) learn the surface (an object that keeps moving averages out of the background)
    if (trk.mode === "learn") {
        if (now - trk.lastSample >= TRK_LEARN_STEP_MS) {
            const f = new Uint8Array(TRK_N * 3);
            for (let i = 0; i < TRK_N; i++) { f[i * 3] = rgba[i * 4]; f[i * 3 + 1] = rgba[i * 4 + 1]; f[i * 3 + 2] = rgba[i * 4 + 2]; }
            trk.samples.push(f); trk.lastSample = now;
        }
        if (trk.samples.length >= TRK_LEARN_N) { trk.mode = "build"; trk.buildAt = 0; }
        else { trkSavePrev(rgba); trkDraw(); showMotion("learn", "Learning background", trk.samples.length + " / " + TRK_LEARN_N, now); return; }
    }
    if (trk.mode === "build") {
        const to = Math.min(TRK_N, trk.buildAt + Math.ceil(TRK_N / TRK_BUILD_CHUNKS));
        trkBuildBg(trk.buildAt, to); trk.buildAt = to;
        trkSavePrev(rgba); trkDraw();
        if (to < TRK_N) { showMotion("learn", "Learning background", "finishing", now); return; }
        trk.mode = "track"; trk.lastT = now; return;
    }

    // 4) find moving blobs
    trkGain(rgba);
    const { blobs, fgc } = trkBlobs(rgba);
    trk.bigRun = fgc > TRK_N * 0.6 ? trk.bigRun + 1 : 0;   // the whole picture changed (lighting): relearn
    if (trk.bigRun > 5) { trkReset(); trkSavePrev(rgba); trkDraw(); showMotion("settle", "Scene changed, relearning", "", now); return; }

    // 5) Kalman tracking: follow the blob nearest to the prediction
    const dt = Math.min(0.3, Math.max(0.02, (now - trk.lastT) / 1000)); trk.lastT = now;
    let T = trk.tr, pick = null;
    if (T) {
        // Where should the object be now? Along the fitted circle if there is one (fast circular motion),
        // otherwise from the Kalman filter's constant-velocity prediction.
        const x0 = T.kx.x, y0 = T.ky.x;
        T.kx.predict(dt); T.ky.predict(dt);
        const f = trk.locked && trk.fit && now - trk.okAt < 2500 ? trk.fit : null;
        if (f) {
            const R = Math.hypot(x0 - f.cx, y0 - f.cy) || f.r, th = Math.atan2(y0 - f.cy, x0 - f.cx) + f.omega * dt;
            T.kx.x = f.cx + R * Math.cos(th); T.ky.x = f.cy + R * Math.sin(th);
            T.kx.v = -R * f.omega * Math.sin(th); T.ky.v = R * f.omega * Math.cos(th);
        }
        const speed = Math.hypot(T.kx.v, T.ky.v);
        // the gate grows with speed and with every frame the object was not seen (then it searches wider)
        let best = (trk.locked ? Math.max(TRK_GATE, speed * dt * 2.5 + 50) : 140) + 24 * Math.min(T.miss, 8);
        let bestCost = 1e9;
        for (const b of blobs) {
            if (!trk.locked && !b.moving) continue;           // before locking, only moving blobs count
            const d = Math.hypot(b.cx - T.kx.x, b.cy - T.ky.x);
            if (d >= best) continue;
            const ratio = b.area / (T.area || b.area);
            // two objects merged / a different object: keep the first one. A small object's pixel count
            // naturally jumps around (6 -> 20 px), so the size test only applies to a real size change.
            if (T.miss < 10 && Math.abs(b.area - (T.area || b.area)) > 40 && (ratio > 3 || ratio < 0.33)) continue;
            const cost = d + 1.5 * Math.abs(Math.sqrt(b.area) - Math.sqrt(T.area || b.area));
            if (cost < bestCost) { bestCost = cost; pick = b; }
        }
    } else {
        for (const b of blobs) if (b.moving && (!pick || b.area > pick.area)) pick = b;
    }
    if (pick) {
        if (!T) { T = trk.tr = { kx: new Kf(pick.cx), ky: new Kf(pick.cy), hits: 0, miss: 0, pts: [], area: pick.area }; }
        else { T.kx.update(pick.cx); T.ky.update(pick.cy); T.area += 0.2 * (pick.area - T.area); }
        T.hits++; T.miss = 0;
        T.pts.push({ x: pick.cx, y: pick.cy, t: now });
        trk.box = { x0: pick.x0, y0: pick.y0, x1: pick.x1, y1: pick.y1, cx: T.kx.x, cy: T.ky.x };
        if (!trk.locked) {
            // lock only when it has really been moving
            let mnx = 1e9, mxx = -1e9, mny = 1e9, mxy = -1e9, len = 0;
            for (let i = 0; i < T.pts.length; i++) {
                const p = T.pts[i];
                mnx = Math.min(mnx, p.x); mxx = Math.max(mxx, p.x); mny = Math.min(mny, p.y); mxy = Math.max(mxy, p.y);
                if (i) len += Math.hypot(p.x - T.pts[i - 1].x, p.y - T.pts[i - 1].y);
            }
            const el = (now - T.pts[0].t) / 1000 || 1, travel = Math.hypot(mxx - mnx, mxy - mny);
            if (T.hits >= TRK_STATIC_FRAMES && travel < TRK_LOCK_TRAVEL) { trkAbsorb(rgba, pick); trkDrop(); }
            else if (T.hits >= TRK_LOCK_HITS && travel >= TRK_LOCK_TRAVEL && len / el >= TRK_LOCK_SPEED) {
                trk.locked = true; trk.lockAt = now; trk.path = T.pts.slice(); trk.lastPath = now;
                trk.trail = T.pts.map(p => [p.x, p.y]);
            }
        } else {
            trk.trail.push([T.kx.x, T.ky.x]); if (trk.trail.length > 90) trk.trail.shift();
            if (now - trk.lastPath >= TRK_PATH_STEP_MS) { trk.path.push({ x: T.kx.x, y: T.ky.x, t: now }); trk.lastPath = now; }
        }
    } else if (T) {
        T.miss++;
        if (T.miss > (trk.locked ? TRK_LOST_FRAMES : 3)) trkDrop();      // object taken away
        else if (T.miss > 8) trk.box = null;                              // briefly out of sight: hide the box, keep the lock
    }
    if (!trk.locked) trk.box = null;

    trk.path = trk.path.filter(p => now - p.t <= TRK_PATH_MS);
    if (trk.locked && trk.path.length) { const f = trkFitCircle(trk.path); if (f) { trk.fit = f; trk.okAt = now; } }

    // 6) slow background adaptation, never under the object
    if (!(trk.tr && trk.tr.miss)) {
        const { bg, dil, off } = trk;
        for (let i = 0, p = 0; i < TRK_N; i++, p += 3) {
            if (dil[i]) continue;
            bg[p] += (rgba[i * 4] - off[0] - bg[p]) * TRK_BG_RATE;
            bg[p + 1] += (rgba[i * 4 + 1] - off[1] - bg[p + 1]) * TRK_BG_RATE;
            bg[p + 2] += (rgba[i * 4 + 2] - off[2] - bg[p + 2]) * TRK_BG_RATE;
        }
    }
    trkSavePrev(rgba);

    trkDraw();
    if (trk.locked) {
        const secs = Math.floor((now - trk.lockAt) / 1000);
        let detail = "Following the first moving object for " + secs + " s";
        if (trk.box) {
            const k = dims[0] / TRK_W;
            detail += "; position " + Math.round(trk.box.cx * k) + ", " + Math.round(trk.box.cy * dims[1] / TRK_H) + " px";
        } else detail += "; out of sight for a moment";
        if (trk.fit && now - trk.okAt < 1500) detail += "; circular path " + (trk.fit.omega > 0 ? "CW" : "CCW") + ", " + (2 * Math.PI / Math.abs(trk.fit.omega)).toFixed(1) + " s per lap";
        showMotion("track", "Tracking object (" + secs + " s)", detail, trk.lockAt);
    } else {
        showMotion("search", "Searching for moving object", "Background learned, waiting for something to move", now);
    }
}

function scanMotion() {
    const el = trkEl();
    if (!trkReady(el)) { trkReset(); trkDraw(); showMotion("off", "--", "", 0); return; }
    let rgba;
    try { trkContext.drawImage(el, 0, 0, TRK_W, TRK_H); rgba = trkContext.getImageData(0, 0, TRK_W, TRK_H).data; }
    catch (e) { trkReset(); trkDraw(); showMotion("off", "Camera frame unavailable", "Check camera stream access", Date.now()); return; }
    trkProcess(rgba, Date.now(), trkDriving(), trkDims(el));
}

function startMotionTracking() {
    clearInterval(trk.timer);
    trkReset(); trk.shown = "";
    setText("motionValue", "--"); setText("motionTime", "--");
    trk.timer = setInterval(scanMotion, TRK_INTERVAL_MS);
}

window.addEventListener("resize", trkDraw);
if (window.ResizeObserver) new ResizeObserver(() => { trkDraw(); pollHazmatDetections(); }).observe(document.querySelector(".cam-feed"));
document.getElementById("trkRelearn").addEventListener("click", () => trkReset());



// <---- Live socket ---->
function openSocket() {
    clearTimeout(retryTimer);

    let ws;

    try {
        ws = new WebSocket(
            "ws://" + roverHost.replace(/:\d+$/, "") +
            ":" + CONTROL_WS_PORT + "/ws"
        );
    } catch (error) {
        retryTimer = setTimeout(openSocket, 1500);
        return;
    }

    socket = ws;

    ws.onopen = () => onConnection(true);

    ws.onmessage = (event) => {
        try {
            onMessage(JSON.parse(event.data));
        } catch (error) {
            // Ignore invalid messages.
        }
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

function clearRoverReadouts() {
    state.battery = null;
    state.drive = null;
    state.relay = null;
    state.handheld = null;

    ["sonarFront", "sonarLeft", "sonarRight"].forEach(key => {
        setText(key + "Value", "--");
        setText(key + "Time", "--");

        const el = document.getElementById(key + "Value");
        if (el) {
            el.title = "";
            delete el.dataset.level;
        }
    });
}

function onConnection(open) {
    state.connected = open;

    if (!open) {
        releaseAll();
        clearRoverReadouts();
    }

    if (open) {
        showMessage("");

        getStatus()
            .then(applyStatus)
            .catch(error =>
                showMessage(
                    "Status request failed: " +
                    error.message
                )
            );

        getSensors()
            .then(applySensors)
            .catch(() => {});
    }

    updateScreen();
}

function onMessage(message) {
    if (message.type === "sensors") {
        applySensors(message.data);

    } else if (message.type === "status") {
        applyStatus(message.data);

    } else if (message.type === "estop") {
        applyStatus({
            estop: !!message.data.engaged,
            estop_hw: !!message.data.hw,
            estop_source: message.data.source || "none"
        });
    }
}

// <---- Screen updates ---->
function updateScreen() {
    document.body.dataset.mode =
        state.mode || "teleop";

    document.body.dataset.estop =
        state.estop ? "on" : "off";

    setStatus(state.connected);

    setText(
        "modeValue",
        MODES[state.mode] || "--"
    );

    setText(
        "camMode",
        MODES[state.mode] || "--"
    );

    setText(
        "modeChanged",
        formatTime(state.changed)
    );
    setText("autoStateValue", state.mode === "auto" ? (AUTO_STATE_TEXT[state.autoState] || (state.autoState === "--" ? "Waiting for sensor data" : state.autoState)) : "Not active");

    setText("driveValue", driveText());

    const fill = document.getElementById("battGaugeFill");

    if (state.battery == null) {
        setText("battValue", "--");

        if (fill) {
            fill.style.strokeDashoffset = GAUGE_LENGTH;
        }

    } else {
        const percent = Math.min(
            Math.max(state.battery, 0),
            100
        );

        setText("battValue", Math.round(percent));

        if (fill) {
            fill.style.strokeDashoffset =
                GAUGE_LENGTH * (1 - percent / 100);
        }
    }

    setText(
        "estopState",
        !state.estop
            ? "Released"
            : state.estopHw
                ? "Engaged. Button on the rover is held down."
                : "Engaged by the " + (ESTOP_SOURCE_TEXT[state.estopSource] || "operator") +
                  ". All actuators stopped."
    );

    document.getElementById("resetBtn").hidden =
        !state.estop;

    document.querySelectorAll("[data-choose]").forEach(button => {
        button.setAttribute(
            "aria-pressed",
            String(button.dataset.choose === state.mode)
        );

        button.disabled = !state.connected;
    });

    const relayBtn = document.getElementById("relayBtn");

    if (relayBtn) {
        const known = state.connected && state.relay !== null;

        relayBtn.disabled = !known || state.mode === "auto";
        relayBtn.classList.toggle("active", known && state.relay);
        relayBtn.setAttribute("aria-pressed", String(known && state.relay));
        relayBtn.textContent = !known
            ? "Power: --"
            : state.relay ? "Motor power: ON" : "Motor power: OFF";

        setText(
            "relayState",
            !known ? "--" : state.relay ? "Click to cut" : "Click to switch on"
        );
    }

    const allowed = canDrive();

    document.querySelectorAll(
        "[data-act], #speedInput, #stopBtn"
    ).forEach(el => {
        el.disabled = !allowed;
    });

    if (!allowed) releaseAll();

    const banner = document.getElementById("banner");

    if (state.estop && state.estopHw) {
        banner.textContent =
            "E-stop button on the rover is held down. Let go of it, then press Release E-stop.";

        banner.hidden = false;

    } else if (state.estop) {
        banner.textContent =
            "E-stop engaged by the " + (ESTOP_SOURCE_TEXT[state.estopSource] || "operator") +
            ". Release it to resume.";

        banner.hidden = false;

    } else if (state.mode === "auto") {
        banner.textContent =
            "Autonomous mode declared. All controls are locked (dashboard, handheld, talk). " +
            "Only the E-stop works.";

        banner.hidden = false;

    } else if (state.connected && state.relay === false) {
        banner.textContent =
            "Motor power relay is OFF. The tracks cannot move until you switch it on.";

        banner.hidden = false;

    } else {
        banner.hidden = true;
    }
}

function driveText() {
    const d = state.drive;

    if (!state.connected || !d) return "--";
    if (!d.left && !d.right) return "Stopped";

    return d.action + " (L " + d.left + "%, R " + d.right + "%)";
}

function applyStatus(data) {
    // The rover has no clock: it reports how long ago the mode last changed.
    if (data.mode_age_ms != null) {
        const stamp = Date.now() - data.mode_age_ms;

        // Ignore the +/- 1 s jitter of the periodic status so the time does not flicker.
        data.mode_changed =
            state.changed && Math.abs(stamp - state.changed) < 1500
                ? state.changed
                : stamp;
    }

    if ("auto_state" in data) state.autoState = String(data.auto_state || "--");

    if ("mode" in data) {
        if (
            state.mode !== null &&
            data.mode !== state.mode &&
            !data.mode_changed
        ) {
            state.changed = Date.now();
        }

        state.mode = data.mode;
    }

    if (data.mode_changed) {
        state.changed = data.mode_changed;
    }

    if ("estop" in data) {
        state.estop = !!data.estop;
    }

    if ("battery" in data) {
        state.battery = data.battery;
    }


    if (data.drive) {
        state.drive = data.drive;
    }

    if ("relay" in data) {
        state.relay = !!data.relay;
    }

    if ("estop_hw" in data) state.estopHw = !!data.estop_hw;
    if ("estop_source" in data) state.estopSource = data.estop_source;
    if ("handheld" in data) state.handheld = data.handheld;


    // Keep the speed slider in step with the rover (another dashboard, serial test, reboot).
    if (data.speed != null && Date.now() - lastSpeedEdit > 1200) {
        setSpeedUi(data.speed);
    }

    if (data.camera_fps != null) {
        let text = data.camera_fps + " fps";

        if (data.camera_latency_ms != null) {
            text += ", " + data.camera_latency_ms + " ms";
        }

        setText("camFps", text);
    }

    updateScreen();
}

function applySensors(data) {
    SENSORS.forEach(key => {
        const reading = data[key];

        if (!reading) return;

        let value = reading.value;

        const isDistance = DISTANCE_SENSORS.includes(key);
        const mm = typeof value === "number" ? value : null;

        if (isDistance && mm !== null) {
            value = mm + " mm";
        }

        setText(
            key + "Value",
            value == null || value === ""
                ? "--"
                : value
        );

        // The rover reports how long ago each reading was taken (age_ms): rulebook 3.3 time stamps.
        setText(
            key + "Time",
            formatTime(
                reading.ts ||
                (reading.age_ms != null ? Date.now() - reading.age_ms : Date.now())
            )
        );

        const valueEl = document.getElementById(key + "Value");

        if (valueEl) {
            valueEl.title = reading.detail || "";

            if (isDistance && mm !== null) {
                valueEl.dataset.level =
                    mm < DANGER_MM ? "danger" :
                    mm < NEAR_MM ? "near" : "clear";
            } else {
                delete valueEl.dataset.level;
            }
        }
    });
}

// <---- Drive controls ---->
function canDrive() {
    return (
        state.connected &&
        state.mode === "teleop" &&
        !state.estop
    );
}

function buildCommand() {
    const speed =
        document.getElementById("speedInput").value / 100;

    // Add up every held button, then clamp: Forward + Rotate Left = left track stopped.
    let left = 0;
    let right = 0;

    held.forEach(action => {
        const pair = TRACKS[action];

        if (pair) {
            left += pair[0];
            right += pair[1];
        }
    });

    const clamp = v => Math.max(-1, Math.min(1, v));
    const round = v => Math.round(v * 1000) / 1000;

    left = clamp(left) * speed;
    right = clamp(right) * speed;

    return {
        linear: round((left + right) / 2),
        angular: round((left - right) / 2),
        left: round(left),
        right: round(right),
        speed: Math.round(speed * 100),
        flipper_front: 0,
        flipper_rear: 0
    };
}

function sendCommand() {
    sendDrive(buildCommand()).catch(error => {
        if (canDrive()) {
            showMessage(
                "Drive command failed: " +
                error.message
            );
        }
    });
}

function markHeld() {
    document.querySelectorAll("[data-act]").forEach(button => {
        button.classList.toggle(
            "active",
            held.has(button.dataset.act)
        );
    });
}

function pressAction(action) {
    if (!canDrive()) return;

    held.add(action);
    markHeld();

    if (!driveTimer) {
        sendCommand();

        driveTimer = setInterval(
            sendCommand,
            100
        );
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

// Stop button / Space: always sends a zero command, even if nothing was held.
function stopNow() {
    held.clear();
    markHeld();

    clearInterval(driveTimer);
    driveTimer = null;

    if (state.connected && !state.estop) sendCommand();
}

// <---- Buttons and keys ---->
document.querySelectorAll("[data-act]").forEach(button => {
    button.addEventListener("pointerdown", event => {
        event.preventDefault();
        pressAction(button.dataset.act);
    });

    [
        "pointerup",
        "pointerleave",
        "pointercancel"
    ].forEach(type => {
        button.addEventListener(type, () => {
            releaseAction(button.dataset.act);
        });
    });
});

function actionForKey(event) {
    return KEYS[
        event.key.length === 1
            ? event.key.toLowerCase()
            : event.key
    ];
}

document.addEventListener("keydown", event => {
    if (
        event.target.tagName === "INPUT" &&
        event.target.type !== "range"
    ) {
        return;
    }

    // Escape = E-stop. Avoid an X shortcut that can trigger from accidental text/key input.
    if (event.key === "Escape" && !event.repeat) {
        event.preventDefault();
        document.getElementById("estopBtn").click();
        return;
    }

    const action = actionForKey(event);

    if (action && !event.repeat) {
        event.preventDefault();
        pressAction(action);
    }
});

document.addEventListener("keyup", event => {
    const action = actionForKey(event);

    if (action) releaseAction(action);
});

window.addEventListener("blur", releaseAll);

function updateSpeed() {
    const input = document.getElementById("speedInput");

    setText("speedValue", input.value + "%");

    input.style.setProperty(
        "--fill",
        (
            (input.value - input.min) /
            (input.max - input.min)
        ) * 100 + "%"
    );
}

let lastSpeedEdit = 0;
let speedTimer = null;

function setSpeedUi(value) {
    const input = document.getElementById("speedInput");
    const v = Math.max(
        SPEED_MIN,
        Math.min(SPEED_MAX, Math.round(Number(value)))
    );

    if (Number.isNaN(v)) return;

    input.value = v;
    updateSpeed();
}

// Tell the rover the new speed (also while standing still), after the slider settles.
function pushSpeed() {
    lastSpeedEdit = Date.now();

    clearTimeout(speedTimer);

    speedTimer = setTimeout(() => {
        if (!state.connected) return;

        sendSpeed(
            Number(document.getElementById("speedInput").value)
        ).catch(error => {
            showMessage("Speed update failed: " + error.message);
        });
    }, 60);
}

document.getElementById("speedInput")
    .addEventListener("input", () => {
        updateSpeed();
        pushSpeed();
    });

updateSpeed();

document.getElementById("stopBtn")
    .addEventListener("click", stopNow);

// Space = stop, 1-9 = speed 20% ... 100% (same idea as the 1-9 keys of the serial test sketch).
document.addEventListener("keydown", event => {
    if (
        event.repeat ||
        (event.target.tagName === "INPUT" && event.target.type !== "range")
    ) {
        return;
    }

    if (event.key === " ") {
        event.preventDefault();
        stopNow();
        return;
    }

    if (/^[1-9]$/.test(event.key) && canDrive()) {
        setSpeedUi(
            SPEED_MIN + (Number(event.key) - 1) *
            (SPEED_MAX - SPEED_MIN) / 8
        );

        pushSpeed();
    }
});

document.querySelectorAll("[data-choose]").forEach(button => {
    button.addEventListener("click", () => {
        const mode = button.dataset.choose;

        if (mode === state.mode) return;

        releaseAll();
        showMessage("");

        setMode(mode)
            .then(reply => {
                applyStatus(
                    Object.assign(
                        {
                            mode: mode,
                            mode_changed: Date.now()
                        },
                        reply
                    )
                );
            })
            .catch(error => {
                showMessage(
                    "Mode change failed: " +
                    error.message
                );
            });
    });
});

document.getElementById("estopBtn")
    .addEventListener("click", () => {
        releaseAll();
        applyStatus({ estop: true });

        engageEstop().catch(error => {
            showMessage(
                "E-stop request failed: " +
                error.message +
                ". Use the hardware E-stop."
            );
        });
    });

document.getElementById("resetBtn")
    .addEventListener("click", () => {
        showMessage("");

        if (!state.connected) {
            applyStatus({ estop: false });
            return;
        }

        releaseEstop()
            .then(() => applyStatus({ estop: false }))
            .catch(error => {
                showMessage(
                    "Release failed: " +
                    error.message
                );
            });
    });

document.getElementById("relayBtn")
    .addEventListener("click", () => {
        if (!state.connected || state.relay === null) return;

        const next = !state.relay;

        if (!next) releaseAll();

        setRelay(next)
            .then(reply => {
                applyStatus({
                    relay: reply.relay !== undefined ? reply.relay : next
                });
            })
            .catch(error => {
                showMessage(
                    "Relay change failed: " +
                    error.message
                );
            });
    });

// <---- Connect form and camera ---->
function connect() {
    const rover = cleanHost(
        document.getElementById("roverHost").value
    );

    const cam = cleanHost(
        document.getElementById("camHost").value
    );

    if (!rover) {
        return showMessage("Enter the rover address.");
    }

    try {
        localStorage.setItem(
            "rover-hosts",
            JSON.stringify({
                rover: rover,
                cam: cam
            })
        );
    } catch (error) {
        // Storage unavailable.
    }

    showMessage("");

    connectToRover(rover, cam);

    startCameraStream(cameraSourceUrl());

    startCameraStatusPolling();

    // Start QR scanning on the dashboard's camera image.
    startDashboardQRScanner();

    // Start laptop-side HAZMAT detection; Python reads the same camera stream.
    startHazmatPolling();

    // Motion tracking on the same camera image.
    startMotionTracking();

    startAudio();
}

const camImage = document.getElementById("camImage");

camImage.addEventListener("load", () => {
    document.getElementById("camPlaceholder").hidden = true;

    clearTimeout(cameraRetryTimer);
});

camImage.addEventListener("error", () => {
    document.getElementById("camPlaceholder").hidden = false;

    clearTimeout(cameraRetryTimer);

    if (activeCameraUrl) {
        cameraRetryTimer = setTimeout(
            () => startCameraStream(activeCameraUrl),
            2000
        );
    }
});

document.getElementById("connectForm")
    .addEventListener("submit", event => {
        event.preventDefault();
        connect();
    });

// <---- Theme ---->
const themeToggle =
    document.getElementById("themeToggle");

function currentTheme() {
    return document.documentElement.dataset.theme === "light"
        ? "light"
        : "dark";
}

function paintTheme(theme) {
    if (theme === "light") {
        document.documentElement.dataset.theme = "light";
    } else {
        delete document.documentElement.dataset.theme;
    }

    themeToggle.setAttribute(
        "aria-label",
        theme === "light"
            ? "Switch to dark theme"
            : "Switch to light theme"
    );
}

function switchTheme() {
    const next =
        currentTheme() === "light"
            ? "dark"
            : "light";

    const reduced = window.matchMedia(
        "(prefers-reduced-motion: reduce)"
    ).matches;

    if (!document.startViewTransition || reduced) {
        paintTheme(next);
        return;
    }

    const box = themeToggle.getBoundingClientRect();

    const x = box.left + box.width / 2;
    const y = box.top + box.height / 2;

    const radius = Math.hypot(
        Math.max(x, innerWidth - x),
        Math.max(y, innerHeight - y)
    );

    const toLight = next === "light";
    const root = document.documentElement;

    const from =
        "circle(0px at " + x + "px " + y + "px)";

    const full =
        "circle(" + radius + "px at " + x + "px " + y + "px)";

    root.style.setProperty("--vt-x", x + "px");
    root.style.setProperty("--vt-y", y + "px");

    root.dataset.vt = toLight ? "grow" : "shrink";

    themeToggle.querySelector("svg").animate(
        {
            transform: [
                "rotate(0deg)",
                "rotate(360deg)"
            ]
        },
        {
            duration: 650,
            easing: "cubic-bezier(0.65, 0, 0.35, 1)"
        }
    );

    const transition =
        document.startViewTransition(() => paintTheme(next));

    let circle = null;

    transition.ready.then(() => {
        circle = root.animate(
            {
                clipPath: toLight
                    ? [from, full]
                    : [full, from]
            },
            {
                duration: 650,
                easing: "cubic-bezier(0.65, 0, 0.35, 1)",
                fill: "forwards",
                pseudoElement: toLight
                    ? "::view-transition-new(root)"
                    : "::view-transition-old(root)"
            }
        );
    }).catch(() => {});

    transition.finished.finally(() => {
        if (circle) circle.cancel();
        delete root.dataset.vt;
    });
}

themeToggle.addEventListener("click", switchTheme);
paintTheme(currentTheme());

// <---- Two-way audio (push-to-talk) ---->
// Talk   : hold the button (or T). Your voice plays on the rover speaker.
// Listen : click to turn on / off (or L). You hear the rover microphone.
// Half duplex on purpose: while you talk, the rover mic is muted and your own
// speakers are muted, so the audio can never loop back (no echo / howl).

const AUDIO_PORT = 83;            // audio WebSocket port on the ESP32-S3-CAM
const AUDIO_RATE = 16000;         // Hz, 16-bit mono PCM on the wire
const AUDIO_FRAME = 320;          // samples per message = 20 ms
const FRAME_MS = 20;
const JITTER_TARGET_MS = 40;      // laptop playback buffer before sound starts
const JITTER_MAX_MS = 120;        // never play further behind than this (skips ahead instead)
const ROVER_PREBUFFER_MS = 40;    // must match PREBUFFER_SAMPLES (640 = 40 ms) in the camera firmware
const ROVER_DMA_MS = 16;          // I2S DMA delay on the rover (mic and speaker)
const TALK_TAIL_MS = 120;         // keep sending a moment after release so the last word is not cut
const UNMUTE_DELAY_MS = 350;      // laptop speakers stay muted this long after you stop talking
const TX_BACKLOG_BYTES = 1920;    // if more than ~60 ms is queued in the socket, drop instead of lag

// Runs on the audio thread (AudioWorklet), so tab activity cannot make it stutter.
const AUDIO_WORKLET_SRC = `
class UplinkCapture extends AudioWorkletProcessor {
  constructor() {
    super();
    this.ratio = sampleRate / ${AUDIO_RATE};
    this.phase = 0; this.sum = 0; this.count = 0;
    this.frame = new Int16Array(${AUDIO_FRAME}); this.n = 0;
  }
  process(inputs) {
    const ch = inputs[0] && inputs[0][0];
    if (!ch) return true;
    for (let i = 0; i < ch.length; i++) {
      this.sum += ch[i]; this.count++; this.phase += 1;
      if (this.phase >= this.ratio) {
        this.phase -= this.ratio;
        let v = this.sum / this.count; this.sum = 0; this.count = 0;
        v = v < -1 ? -1 : (v > 1 ? 1 : v);
        this.frame[this.n++] = v < 0 ? v * 32768 : v * 32767;
        if (this.n === this.frame.length) {
          const out = this.frame.slice();
          this.port.postMessage(out.buffer, [out.buffer]);
          this.n = 0;
        }
      }
    }
    return true;
  }
}
registerProcessor("uplink-capture", UplinkCapture);

class DownlinkPlayer extends AudioWorkletProcessor {
  constructor() {
    super();
    this.step = ${AUDIO_RATE} / sampleRate;
    this.q = []; this.cur = null; this.ci = 0; this.buffered = 0;
    this.last = 0; this.next = 0; this.frac = 1; this.started = false;
    this.target = ${AUDIO_RATE} * ${JITTER_TARGET_MS} / 1000;
    this.max = ${AUDIO_RATE} * ${JITTER_MAX_MS} / 1000;
    this.trimmed = 0; this.underruns = 0; this.calls = 0;
    this.port.onmessage = (e) => {
      const m = e.data;
      if (m.flush) {
        this.q = []; this.cur = null; this.ci = 0; this.buffered = 0;
        this.started = false; this.last = 0; this.next = 0; this.frac = 1;
        return;
      }
      if (m.pcm) {
        this.q.push(m.pcm); this.buffered += m.pcm.length;
        // Too far behind (Wi-Fi burst): skip the oldest audio so the delay stays small.
        if (this.buffered > this.max) {
          while (this.buffered > this.target + ${AUDIO_FRAME} && this.q.length > 1) {
            const d = this.q.shift(); this.buffered -= d.length; this.trimmed += d.length;
          }
        }
      }
    };
  }
  pull() {
    if (!this.cur || this.ci >= this.cur.length) {
      this.cur = this.q.shift() || null; this.ci = 0;
      if (!this.cur) return null;
    }
    this.buffered--;
    return this.cur[this.ci++];
  }
  process(inputs, outputs) {
    const out = outputs[0];
    const ch0 = out[0];
    for (let i = 0; i < ch0.length; i++) {
      if (!this.started && this.buffered >= this.target) {
        this.started = true; this.frac = 1; this.last = 0; this.next = 0;
      }
      let y = 0;
      if (this.started) {
        this.frac += this.step;
        while (this.frac >= 1) {
          this.frac -= 1;
          this.last = this.next;
          const s = this.pull();
          if (s === null) { this.started = false; this.underruns++; break; }
          this.next = s;
        }
        if (this.started) y = this.last + (this.next - this.last) * this.frac;
      }
      ch0[i] = y;
    }
    for (let c = 1; c < out.length; c++) out[c].set(ch0);
    if (++this.calls % 40 === 0) {
      this.port.postMessage({
        ms: this.buffered * 1000 / ${AUDIO_RATE},
        trimmed: this.trimmed,
        underruns: this.underruns
      });
    }
    return true;
  }
}
registerProcessor("downlink-player", DownlinkPlayer);
`;

const audio = {
    ws: null,
    ctx: null,
    ready: null,          // promise while the audio graph is being built
    out: null,            // output gain (used to mute the laptop speakers)
    player: null,
    capture: null,
    micStream: null,
    micPromise: null,
    pre: [],              // last 2 mic frames, sent when Talk is pressed so the first syllable is not clipped
    talkReq: false,       // Talk button / key is down
    talking: false,       // actually transmitting (includes the short tail)
    muted: false,         // laptop speakers muted (while talking + a short hang time)
    listening: false,
    tailTimer: null,
    unmuteTimer: null,
    pingTimer: null,
    retryTimer: null,
    rtt: null,            // smoothed round trip, ms
    rover: null,          // last status message from the rover
    micSilentTicks: 0,
    rxBufMs: 0,           // laptop jitter buffer, ms
    rxTrimmed: 0,         // samples skipped on the laptop to stay live
    rxUnderruns: 0,
    txDropped: 0,
    txLevel: 0,           // 0..1 meters
    rxLevel: 0,
    since: Date.now()
};

let talkHeld = false;

function audioOpen() {
    return !!audio.ws && audio.ws.readyState === WebSocket.OPEN;
}

function audioUrl() {
    return "ws://" + camName() + ":" + AUDIO_PORT + "/audio";
}

function sendPtt(kind, on) {
    if (audioOpen()) {
        audio.ws.send(JSON.stringify({ ptt: kind, on: on }));
    }
}

function levelOf(int16) {
    let sum = 0;
    for (let i = 0; i < int16.length; i++) sum += int16[i] * int16[i];
    const rms = Math.sqrt(sum / Math.max(int16.length, 1));
    return Math.min(1, Math.sqrt(rms / 6000));
}

// <---- Audio graph ---->
function ensureAudioContext() {
    if (audio.ready) return audio.ready;

    audio.ready = (async () => {
        if (!window.AudioWorkletNode) {
            throw new Error(
                "this page must be opened from http://localhost or https"
            );
        }

        audio.ctx = new (window.AudioContext || window.webkitAudioContext)({ latencyHint: "interactive", sampleRate: 48000 });

        const url = URL.createObjectURL(
            new Blob([AUDIO_WORKLET_SRC], { type: "text/javascript" })
        );

        try {
            await audio.ctx.audioWorklet.addModule(url);
        } finally {
            URL.revokeObjectURL(url);
        }

        audio.player = new AudioWorkletNode(audio.ctx, "downlink-player", {
            numberOfInputs: 0,
            outputChannelCount: [1]
        });

        audio.player.port.onmessage = event => {
            audio.rxBufMs = event.data.ms;
            audio.rxTrimmed = event.data.trimmed;
            audio.rxUnderruns = event.data.underruns;
        };

        audio.out = audio.ctx.createGain();
        audio.player.connect(audio.out);
        audio.out.connect(audio.ctx.destination);
    })();

    audio.ready.catch(() => { audio.ready = null; });

    return audio.ready;
}

async function resumeAudio() {
    await ensureAudioContext();

    if (audio.ctx.state === "suspended") {
        await audio.ctx.resume();
    }
}

function ensureMic() {
    if (audio.micPromise) return audio.micPromise;

    audio.micPromise = (async () => {
        if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
            throw new Error(
                "open the dashboard from http://localhost or https to allow the microphone"
            );
        }

        await resumeAudio();

        audio.micStream = await navigator.mediaDevices.getUserMedia({
            audio: {
                echoCancellation: true,
                noiseSuppression: true,
                autoGainControl: true,
                channelCount: { ideal: 1 },
                latency: { ideal: 0.02 }
            }
        });

        const source = audio.ctx.createMediaStreamSource(audio.micStream);

        audio.capture = new AudioWorkletNode(audio.ctx, "uplink-capture", {
            numberOfInputs: 1,
            numberOfOutputs: 1,
            outputChannelCount: [1]
        });

        // Silent sink: keeps the worklet running without playing the mic locally.
        const sink = audio.ctx.createGain();
        sink.gain.value = 0;

        source.connect(audio.capture);
        audio.capture.connect(sink);
        sink.connect(audio.ctx.destination);

        audio.capture.port.onmessage = event => onMicFrame(event.data);
    })();

    audio.micPromise.catch(() => { audio.micPromise = null; });

    return audio.micPromise;
}

function onMicFrame(buffer) {
    if (!audio.talking) {
        // Not transmitting: only remember the last 2 frames as pre-roll.
        audio.pre.push(buffer);
        if (audio.pre.length > 2) audio.pre.shift();
        return;
    }

    if (!audioOpen()) return;

    // Socket is backed up: drop this frame instead of letting the delay grow.
    if (audio.ws.bufferedAmount > TX_BACKLOG_BYTES) {
        audio.txDropped++;
        return;
    }

    audio.ws.send(buffer instanceof ArrayBuffer ? buffer : buffer.buffer);
    audio.txLevel = Math.max(audio.txLevel, levelOf(new Int16Array(buffer)));
}

function muteSpeakers(mute) {
    clearTimeout(audio.unmuteTimer);

    if (mute) {
        audio.muted = true;
        if (audio.out) audio.out.gain.value = 0;
        if (audio.player) audio.player.port.postMessage({ flush: true });
        return;
    }

    // Stay muted a little after the last word so the rover speaker's tail is not replayed to you.
    audio.unmuteTimer = setTimeout(() => {
        audio.muted = false;
        if (audio.player) audio.player.port.postMessage({ flush: true });
        if (audio.out) audio.out.gain.value = 1;
        updateAudioUi();
    }, UNMUTE_DELAY_MS);
}

// <---- Downlink: rover mic -> laptop speakers ---->
function playChunk(buffer) {
    if (!audio.player || buffer.byteLength < 2) return;

    const pcm = new Int16Array(buffer, 0, buffer.byteLength >> 1);
    const samples = new Float32Array(pcm.length);

    for (let i = 0; i < pcm.length; i++) samples[i] = pcm[i] / 32768;

    audio.rxLevel = Math.max(audio.rxLevel, levelOf(pcm));
    audio.player.port.postMessage({ pcm: samples }, [samples.buffer]);
}

// <---- Socket ---->
function startAudio() {
    clearTimeout(audio.retryTimer);
    clearInterval(audio.pingTimer);

    if (audio.ws) {
        const old = audio.ws;
        audio.ws = null;
        old.onclose = null;
        old.close();
    }

    if (!camName()) return;

    let ws;

    try {
        ws = new WebSocket(audioUrl());
    } catch (error) {
        audio.retryTimer = setTimeout(startAudio, 2000);
        return;
    }

    ws.binaryType = "arraybuffer";
    audio.ws = ws;

    ws.onopen = () => {
        audio.since = Date.now();
        audio.rtt = null;
        audio.rover = null;
        audio.micSilentTicks = 0;
        pingRover();
        audio.pingTimer = setInterval(pingRover, 1000);
        updateAudioUi();
    };

    ws.onmessage = event => {
        if (typeof event.data === "string") {
            let message;

            try { message = JSON.parse(event.data); } catch (error) { return; }

            if (message.type === "pong") {
                const rtt = performance.now() - Number(message.t);

                if (rtt >= 0 && rtt < 10000) {
                    audio.rtt = audio.rtt == null
                        ? rtt
                        : audio.rtt * 0.7 + rtt * 0.3;
                }
            } else if (message.type === "audio") {
                audio.rover = message;

                // The rover mic reads exactly 0 only when it is not wired / not clocked.
                audio.micSilentTicks = message.mic === 0
                    ? audio.micSilentTicks + 1
                    : 0;

                if (!audio.listening) {
                    audio.rxLevel = Math.max(audio.rxLevel, (message.mic || 0) / 100);
                }
            }

            return;
        }

        if (audio.listening && !audio.muted && !audio.talking) {
            playChunk(event.data);
        }
    };

    ws.onclose = () => {
        if (audio.ws !== ws) return;

        clearInterval(audio.pingTimer);
        clearTimeout(audio.tailTimer);

        audio.ws = null;
        audio.talkReq = false;
        audio.talking = false;
        audio.listening = false;
        audio.rover = null;
        audio.rtt = null;

        if (audio.out) audio.out.gain.value = 1;
        audio.muted = false;

        updateAudioUi();

        audio.retryTimer = setTimeout(startAudio, 2000);
    };

    updateAudioUi();
}

function pingRover() {
    if (audioOpen()) {
        audio.ws.send(JSON.stringify({ type: "ping", t: performance.now() }));
    }
}

// <---- Talk (hold) ---->
async function pressTalk() {
    // Rulebook 1.2.2: no hints through any channel during an autonomous task.
    if (state.mode === "auto") {
        showMessage("Talk is locked in Autonomous mode.");
        return;
    }

    talkHeld = true;

    if (!audioOpen() || audio.talkReq) return;

    try {
        await ensureMic();
    } catch (error) {
        talkHeld = false;

        showMessage(
            error.name === "NotAllowedError"
                ? "Microphone blocked. Allow microphone access for this page and try again."
                : "Microphone not available: " + error.message
        );

        return;
    }

    if (!talkHeld || !audioOpen()) return;

    audio.talkReq = true;
    clearTimeout(audio.tailTimer);

    if (!audio.talking) {
        audio.talking = true;

        muteSpeakers(true);       // half duplex: no playback while we transmit
        sendPtt("talk", true);

        // Send the last ~40 ms captured before the press so the first syllable is intact.
        audio.pre.forEach(frame => audio.ws.send(frame));
        audio.pre = [];
    }

    updateAudioUi();
}

function releaseTalk() {
    talkHeld = false;

    if (!audio.talkReq) return;

    audio.talkReq = false;
    updateAudioUi();

    clearTimeout(audio.tailTimer);

    audio.tailTimer = setTimeout(() => {
        if (audio.talkReq) return;

        audio.talking = false;
        sendPtt("talk", false);
        muteSpeakers(false);
        updateAudioUi();
    }, TALK_TAIL_MS);
}

// <---- Listen (click to toggle) ---->
async function toggleListen() {
    if (!audioOpen()) return;

    if (audio.listening) {
        audio.listening = false;
        sendPtt("listen", false);
        audio.rxLevel = 0;
        updateAudioUi();
        return;
    }

    try {
        await resumeAudio();
    } catch (error) {
        showMessage("Audio output not available: " + error.message);
        return;
    }

    if (!audioOpen()) return;

    audio.listening = true;
    audio.player.port.postMessage({ flush: true });
    sendPtt("listen", true);
    updateAudioUi();
}

// <---- Dashboard readout ---->
function audioState() {
    if (!audioOpen()) return "offline";
    if (audio.talkReq || audio.talking) return "talking";
    if (audio.listening) return "listening";
    return "ready";
}

let lastAudioState = "";

function updateAudioUi() {
    const open = audioOpen();
    const state = audioState();

    const talk = document.getElementById("talkBtn");
    const listen = document.getElementById("listenBtn");

    if (!talk || !listen) return;

    talk.disabled = !open;
    listen.disabled = !open;

    talk.classList.toggle("active", audio.talkReq);
    listen.classList.toggle("active", audio.listening);

    listen.setAttribute("aria-pressed", String(audio.listening));
    listen.textContent = audio.listening ? "Listening: on (L)" : "Listen: off (L)";

    let label = "Audio: offline";

    if (state === "talking") {
        label = audio.listening
            ? "Talking \u2192 rover speaker (listening paused)"
            : "Talking \u2192 rover speaker";
    } else if (state === "listening") {
        label = "Listening to rover mic";
    } else if (state === "ready") {
        label = "Audio: ready";
    }

    const pill = document.getElementById("pttState");

    pill.textContent = label;
    pill.dataset.state = state;

    // Sensor list row
    const names = {
        offline: "Offline",
        ready: "Ready",
        talking: "Talking",
        listening: "Listening"
    };

    setText("audioValue", names[state]);

    if (state !== lastAudioState) {
        lastAudioState = state;
        setText("audioTime", formatTime(Date.now()));
    }

    renderAudioStats();
}

function setStat(id, text, level) {
    const el = document.getElementById(id);

    if (!el) return;

    el.textContent = text;
    el.dataset.level = level || "";
}

function delayLevel(ms) {
    return ms < 180 ? "good" : (ms < 320 ? "warn" : "bad");
}

function renderAudioStats() {
    if (!audioOpen()) {
        ["aRtt", "aTalk", "aListen", "aGlitch"].forEach(id => setStat(id, "--"));
        return;
    }

    const rover = audio.rover || {};
    const half = (audio.rtt || 0) / 2;

    if (audio.rtt == null) {
        setStat("aRtt", "--");
    } else {
        setStat(
            "aRtt",
            Math.round(audio.rtt) + " ms",
            audio.rtt < 60 ? "good" : (audio.rtt < 150 ? "warn" : "bad")
        );
    }

    // Mouth-to-ear estimates built from the real buffer sizes (not a guess of the network).
    const roverBuf = Math.max(rover.spk_ms || 0, ROVER_PREBUFFER_MS);
    const talkDelay = FRAME_MS + half + roverBuf + ROVER_DMA_MS;

    const outLatency = audio.ctx
        ? ((audio.ctx.outputLatency || 0) + (audio.ctx.baseLatency || 0)) * 1000
        : 0;

    const listenDelay = FRAME_MS + ROVER_DMA_MS + half +
        Math.max(audio.rxBufMs, JITTER_TARGET_MS) + outLatency;

    if (audio.rtt == null) {
        setStat("aTalk", "--");
        setStat("aListen", "--");
    } else {
        setStat("aTalk", "\u2248 " + Math.round(talkDelay) + " ms", delayLevel(talkDelay));
        setStat("aListen", "\u2248 " + Math.round(listenDelay) + " ms", delayLevel(listenDelay));
    }

    // Glitches = audio skipped or gaps since the link opened.
    const skipped = Math.round(audio.rxTrimmed / AUDIO_FRAME);
    const glitches =
        (rover.under || 0) + (rover.over || 0) + (rover.trim || 0) +
        (rover.txdrop || 0) + audio.txDropped + audio.rxUnderruns + skipped;

    const el = document.getElementById("aGlitch");

    if (el) el.title =
        "rover gaps " + (rover.under || 0) +
        ", rover skips " + (rover.trim || 0) +
        ", rover dropped mic frames " + (rover.txdrop || 0) +
        ", rover overflow " + (rover.over || 0) +
        ", laptop send drops " + audio.txDropped +
        ", laptop gaps " + audio.rxUnderruns +
        ", laptop skips " + skipped;

    setStat("aGlitch", String(glitches), glitches === 0 ? "good" : (glitches < 20 ? "warn" : "bad"));

    // Wiring hint: the rover reports mic level 0 only if the INMP441 is not delivering data.
    if (audio.micSilentTicks >= 6 && !audio.talking) {
        const pill = document.getElementById("pttState");
        pill.textContent = "Rover mic: no signal - check INMP441 wiring";
        pill.dataset.state = "warn";
    }
}

function meterLoop() {
    audio.txLevel *= 0.9;
    audio.rxLevel *= 0.9;

    const tx = document.getElementById("txBar");
    const rx = document.getElementById("rxBar");

    if (tx) tx.style.transform = "scaleX(" + audio.txLevel.toFixed(3) + ")";
    if (rx) rx.style.transform = "scaleX(" + audio.rxLevel.toFixed(3) + ")";

    requestAnimationFrame(meterLoop);
}

// <---- Buttons and keys ---->
const talkButton = document.getElementById("talkBtn");
const listenButton = document.getElementById("listenBtn");

if (talkButton && listenButton) {
    talkButton.addEventListener("pointerdown", event => {
        event.preventDefault();
        pressTalk();
    });

    ["pointerup", "pointerleave", "pointercancel"].forEach(type => {
        talkButton.addEventListener(type, releaseTalk);
    });

    listenButton.addEventListener("click", toggleListen);
}

document.addEventListener("keydown", event => {
    if (
        event.repeat ||
        (event.target.tagName === "INPUT" && event.target.type !== "range")
    ) {
        return;
    }

    const key = event.key.toLowerCase();

    if (key === "t") {
        pressTalk();
    } else if (key === "l") {
        toggleListen();
    }
});

document.addEventListener("keyup", event => {
    if (event.key.toLowerCase() === "t") releaseTalk();
});

window.addEventListener("blur", releaseTalk);

document.addEventListener("visibilitychange", () => {
    if (document.hidden) releaseTalk();
});

setInterval(renderAudioStats, 250);
requestAnimationFrame(meterLoop);

// <---- Start ---->
setInterval(updateClock, 1000);

document.addEventListener("DOMContentLoaded", () => {
    try {
        const saved = JSON.parse(
            localStorage.getItem("rover-hosts")
        );

        if (saved) {
            document.getElementById("roverHost").value =
                saved.rover ||
                document.getElementById("roverHost").value;

            document.getElementById("camHost").value =
                saved.cam || document.getElementById("camHost").value;
        }

    } catch (error) {
        // No saved addresses.
    }

    updateClock();
    updateScreen();
    connect();
});
