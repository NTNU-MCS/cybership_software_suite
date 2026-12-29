import {
    activate, call, connect, deactivate, getStringArrays, lifecycleState, ros, sendGoal,
    setParameters, subscribe, unsubscribeAll,
} from "./ros.js";

const ROSBRIDGE_PORT = 9090;
const STATE_UPDATE_MS = 1000;
const POSE_UPDATE_MS = 100;
const MAX_ODOM_AGE_SECONDS = 10;
const MAX_VARIANCE = 3;

const el = (id) => document.getElementById(id);
const number = (id, fallback = 0) => {
    const value = parseFloat(el(id).value);
    return Number.isFinite(value) ? value : fallback;
};

function log(text) {
    el("log").textContent += text + "\n";
    el("log").scrollTop = el("log").scrollHeight;
}

/** Run something when a button is pressed, and show how it went next to it. */
function onClick(buttonId, resultId, busyText, action) {
    el(buttonId).onclick = () => report(resultId, busyText, action);
}

async function report(resultId, busyText, action) {
    // Only the latest result, older ones may no longer be true
    ["controllerResult", "forceResult", "velResult"].forEach((id) => { el(id).textContent = ""; });
    const show = (text) => { if (resultId) el(resultId).textContent = text; };
    show(busyText);
    try {
        const text = await action();
        show(text);
        log(text);
    } catch (error) {
        show(`Error: ${error.message}`);
        log(`Error: ${error.message}`);
    }
    updateStates();
}

// ---------------- Connection and vessel ----------------

let vessel = ""; // Namespace, such as /voyager
const inVessel = (name) => `${vessel}/${name}`;
/** The name without the vessel's namespace. */
const relative = (name) => name.startsWith(`${vessel}/`) ? name.slice(vessel.length + 1) : name;

el("url").value = `ws://${window.location.hostname || "localhost"}:${ROSBRIDGE_PORT}`;
el("connect").onclick = () => {
    el("status").textContent = "connecting…";
    connect(el("url").value.trim());
};

ros.on("connection", () => {
    el("status").textContent = "connected";
    log("Connected");
    selectVessel();
    findVessels();
});
ros.on("close", () => {
    if (el("status").textContent === "connected") log("Connection lost");
    el("status").textContent = "disconnected, trying again…";
    clearStates();
});

/** List the vessels that have odometry, and choose one if none is chosen. */
async function findVessels() {
    try {
        const { topics } = await call("/rosapi/topics_for_type", "rosapi_msgs/srv/TopicsForType",
            { type: "nav_msgs/msg/Odometry" });
        const vessels = topics.filter((topic) => topic.endsWith("/measurement/odom"))
            .map((topic) => topic.slice(0, -"/measurement/odom".length)).filter(Boolean).sort();
        el("nsList").replaceChildren(...vessels.map((name) => new Option(name, name)));
        if (!vessel && vessels.length > 0) {
            el("ns").value = vessels[0];
            selectVessel();
        }
    } catch (error) {
        log(`Cannot list the vessels: ${error.message}`);
    }
}

el("ns").onchange = selectVessel;

function selectVessel() {
    const name = el("ns").value.trim().replace(/^\/+|\/+$/g, "");
    vessel = name ? `/${name}` : "";
    unsubscribeAll();
    clearStates();
    if (!vessel || !ros.isConnected) return;

    log(`Vessel: ${vessel}`);
    subscribe(inVessel("measurement/odom"), "nav_msgs/msg/Odometry", showOdometry, POSE_UPDATE_MS);
    subscribe(inVessel("controller_selector/selected"), "std_msgs/msg/String", (msg) => {
        selectedTopic = msg.data;
        updateStates();
    });
    subscribeStraightLine();
    updateStates();
}

function clearStates() {
    selectedTopic = null;
    controllerOf = null;
    showControllers([], "");
    showAllocation(null);
    showMux("force");
    showMux("vel");
    odometry = null;
    showCovariance();
}

// ---------------- States, updated every second ----------------

let selectedTopic = null; // Force topic that drives the vessel
let controllerOf = null; // Force topic -> controller node, from the controller selector
let updating = false;

const ALLOCATION_NODE = "thrust_allocation_node";

const POSITION = "control/force/command/position";
const VELOCITY = "control/force/command/velocity";
const TELEOP = "control/force/command/teleop";
const MANUAL = "control/force/command/manual";
const NAMES = {
    [POSITION]: "Position control",
    [VELOCITY]: "Velocity control",
    [TELEOP]: "Teleop",
    [MANUAL]: "Manual",
};
const nameOf = (topic) => NAMES[topic] ?? topic;

async function updateStates() {
    if (updating || !vessel || !ros.isConnected || document.hidden) return;
    updating = true;
    const asked = vessel;
    try {
        const [allocation, controllers, forces, velocities] = await Promise.allSettled([
            lifecycleState(inVessel(ALLOCATION_NODE)), findControllers(),
            muxTopics("force_mux"), muxTopics("velocity_mux")]);
        if (asked !== vessel) return;
        showAllocation(allocation.value ?? null);
        showMux("force", forces.value);
        showMux("vel", velocities.value);
        if (controllers.status === "fulfilled") showControllers(controllers.value,
            selectedTopic === "" ? "The force multiplexer was switched to a topic without a sender." : "");
        else {
            controllerOf = null;
            showControllers([], "The controller_selector was not found. Is dp.launch.py running?");
        }
    } finally {
        updating = false;
    }
}
setInterval(updateStates, STATE_UPDATE_MS);
setInterval(() => { if (ros.isConnected && !vessel) findVessels(); }, 3000);

function showBadge(badge, state) {
    const kind = state === "active" ? "active" : state ? "deactive" : "unknown";
    badge.className = `lifecycle-state lifecycle-state-${kind}`;
    badge.textContent = state ?? "unknown";
}

/** Colour a panel: good true or false, or null when unknown. */
function showPanel(id, good) {
    el(id).classList.remove("panel-unknown", "panel-good", "panel-bad");
    el(id).classList.add(good == null ? "panel-unknown" : good ? "panel-good" : "panel-bad");
}

// ---------------- Controllers ----------------

async function findControllers() {
    if (!controllerOf) {
        const [controllers, topics] = await getStringArrays(
            inVessel("controller_selector"), ["controllers", "topics"]);
        controllerOf = Object.fromEntries(topics.map((topic, i) => [topic, controllers[i]]));
    }
    // Also what is in use now, if it is something else
    const topics = new Set([...Object.keys(controllerOf), TELEOP, MANUAL]);
    if (selectedTopic) topics.add(selectedTopic);
    return Promise.all([...topics].map(async (topic) => {
        const controller = controllerOf[topic];
        const state = controller
            ? await lifecycleState(inVessel(controller)).catch(() => null) : undefined;
        return { topic, controller, state };
    }));
}

/** One line of the list. Without a node there is no state, and without use it cannot be used. */
function controlRow({ name, topic, node, state, inUse = false, use }) {
    const row = document.createElement("tr");
    if (inUse) row.className = "in-use";
    row.insertCell().append(name);
    const code = document.createElement("code");
    code.textContent = topic;
    row.insertCell().append(code);

    const stateCell = row.insertCell();
    if (node) {
        const badge = document.createElement("span");
        showBadge(badge, state);
        stateCell.append(badge);
    }
    row.insertCell().append(inUse ? "In use" : "");

    const buttons = row.insertCell();
    const add = (text, kind, disabled, action) => {
        const button = document.createElement("button");
        button.textContent = text;
        button.className = kind;
        button.disabled = disabled;
        button.onclick = () => report("controllerResult", "…", action);
        buttons.append(button);
    };
    if (node && state === "active") {
        add("Deactivate", "btn-danger", false, async () => {
            await deactivate(node);
            return `${name} deactivated`;
        });
    } else if (node) {
        add("Activate", "btn-secondary", state === null, async () => {
            await activate(node);
            return `${name} activated`;
        });
    }
    if (use) add("Use", "", inUse && (!node || state === "active"), use);
    return row;
}

function showControllers(rows, message) {
    el("controllerMessage").textContent = message;
    el("controllers").replaceChildren(...rows.map(({ topic, controller, state }) => controlRow({
        name: NAMES[topic] ?? "Other", topic, state,
        node: controller && inVessel(controller),
        inUse: topic === selectedTopic,
        use: () => use(topic),
    })));
}

/** Thrust allocation turns the force into thruster commands, whichever is in use. */
function showAllocation(state) {
    el("allocation").replaceChildren(controlRow({
        name: "Thrust allocation", topic: "thruster/*/command", state,
        node: inVessel(ALLOCATION_NODE),
    }));
}

/** Use a force, and only its controller. */
async function use(topic) {
    const response = await call(inVessel("controller_selector/select"), MUX_SELECT, { topic });
    if (!response.success) {
        throw new Error(`${nameOf(topic)} could not be selected. Is there odometry?`);
    }
    return `Switched to ${nameOf(topic)}`;
}

// ---------------- Multiplexers ----------------

const MUX_SELECT = "topic_tools_interfaces/srv/MuxSelect";
const TOPIC_NAME = /^\/?[A-Za-z_]\w*(\/[A-Za-z_]\w*)*$/;

async function muxTopics(mux) {
    const { topics } = await call(inVessel(`${mux}/list`), "topic_tools_interfaces/srv/MuxList");
    return [...new Set(topics.map(relative))];
}

/** Fill the list of a multiplexer, without changing what is chosen in it. */
function showMux(id, topics = []) {
    const list = el(`${id}Select`);
    if (topics.join() !== [...list.options].map((option) => option.value).join()) {
        const chosen = list.value;
        list.replaceChildren(...topics.map((topic) => new Option(topic, topic)));
        if (topics.includes(chosen)) list.value = chosen;
    }
    list.disabled = el(`${id}Choose`).disabled = el(`${id}Add`).disabled = topics.length === 0;
}

function setUpMux(id, mux, select) {
    onClick(`${id}Choose`, `${id}Result`, "Selecting…", async () => {
        const topic = el(`${id}Select`).value;
        const response = await select(topic);
        if (!response.success) throw new Error("the multiplexer did not accept it");
        return `Selected ${topic}`;
    });
    onClick(`${id}Add`, `${id}Result`, "Adding…", async () => {
        const topic = relative(el(`${id}New`).value.trim());
        // A name that ROS does not accept stops the multiplexer
        if (!TOPIC_NAME.test(topic)) throw new Error("that is not a topic name");
        if (!(await muxTopics(mux)).includes(topic)) {
            const { success } = await call(
                inVessel(`${mux}/add`), "topic_tools_interfaces/srv/MuxAdd", { topic });
            if (!success) throw new Error("the multiplexer did not accept it");
        }
        showMux(id, await muxTopics(mux));
        el(`${id}Select`).value = topic;
        el(`${id}New`).value = "";
        return `Added ${topic}, now select it`;
    });
}

// Through the selector, which then knows what is in use. It may not be running.
setUpMux("force", "force_mux", (topic) => call(
    inVessel(controllerOf ? "controller_selector/select_topic" : "force_mux/select"),
    MUX_SELECT, { topic }));
setUpMux("vel", "velocity_mux", (topic) => call(
    inVessel("velocity_mux/select"), MUX_SELECT, { topic }));

// ---------------- Thrusters ----------------

onClick("thrActivate", "thrResult", "Activating…", async () => {
    await call(inVessel("thruster/enable"), "std_srvs/srv/Empty");
    return "Thrusters activated";
});
onClick("thrDeactivate", "thrResult", "Deactivating…", async () => {
    await call(inVessel("thruster/disable"), "std_srvs/srv/Empty");
    return "Thrusters deactivated";
});

// ---------------- Pose and covariance ----------------

let odometry = null; // { x, y, yaw, xVariance, yVariance, received }

const yawOf = (q) => Math.atan2(
    2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
const quaternion = (yaw) => ({ x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) });

function showOdometry(msg) {
    const { pose, covariance } = msg.pose;
    odometry = {
        x: pose.position.x, y: pose.position.y, yaw: yawOf(pose.orientation),
        xVariance: covariance[0], yVariance: covariance[7], received: Date.now(),
    };
    showCovariance();
}

const mapState = { x: 0, y: 0, yaw: 0, x_cov: 0.1, y_cov: 0.1, cov_age_sec: null };

/** Show the odometry. Also called every second, to notice when it stops. */
function showCovariance() {
    const age = odometry ? (Date.now() - odometry.received) / 1000 : null;
    const stale = age > MAX_ODOM_AGE_SECONDS;
    const good = {};
    for (const axis of ["x", "y"]) {
        const variance = odometry?.[`${axis}Variance`];
        good[axis] = variance < MAX_VARIANCE;
        const id = axis.toUpperCase();
        el(`covarianceIndicator${id}`).className = "covariance-indicator" + (
            !odometry ? "" : stale ? " covariance-stale"
                : good[axis] ? " covariance-good" : " covariance-bad");
        el(`covarianceValue${id}`).textContent = !odometry ? "-"
            : formatCompactScientific(variance) + (stale ? ` (${age.toFixed(0)} s old)` : "");
    }
    showPanel("localizationPanel", !odometry || stale ? null : good.x && good.y);

    if (odometry) {
        Object.assign(mapState, {
            x: odometry.x, y: odometry.y, yaw: odometry.yaw,
            x_cov: odometry.xVariance, y_cov: odometry.yVariance, cov_age_sec: age,
        });
    }
    drawPositionMap();
}
setInterval(showCovariance, STATE_UPDATE_MS);

function formatCompactScientific(value) {
    const num = Number(value);
    if (!Number.isFinite(num)) return '-';
    if (num === 0) return '0.000e00';

    const [mantissa, exponentRaw] = num.toExponential(3).split('e');
    const exponent = Number(exponentRaw);
    const expSign = exponent < 0 ? '-' : '';
    const expAbs = Math.abs(exponent).toString().padStart(2, '0');

    return `${mantissa}e${expSign}${expAbs}`;
}

function drawPositionMap() {
    const canvas = el('positionMap');
    if (!canvas) return;

    const ctx = canvas.getContext('2d');
    const scale = parseFloat(el('mapScale').value) || 2;

    const width = canvas.width;
    const height = canvas.height;
    const centerX = width / 2;
    const centerY = height / 2;
    const pixelsPerMeter = 50 * scale;

    // Clear canvas
    ctx.fillStyle = '#f9fcff';
    ctx.fillRect(0, 0, width, height);

    // Draw grid (1m spacing)
    ctx.strokeStyle = '#e8f0f8';
    ctx.lineWidth = 1;
    const gridSpacing = pixelsPerMeter;

    // Vertical lines (East/West - Y axis)
    for (let x = centerX % gridSpacing - gridSpacing; x < width; x += gridSpacing) {
        ctx.beginPath();
        ctx.moveTo(x, 0);
        ctx.lineTo(x, height);
        ctx.stroke();
    }

    // Horizontal lines (North/South - X axis)
    for (let y = centerY % gridSpacing - gridSpacing; y < height; y += gridSpacing) {
        ctx.beginPath();
        ctx.moveTo(0, y);
        ctx.lineTo(width, y);
        ctx.stroke();
    }

    // Draw axes (thicker)
    ctx.strokeStyle = '#b0c4dc';
    ctx.lineWidth = 2;

    // North-South axis (X)
    ctx.beginPath();
    ctx.moveTo(centerX, 0);
    ctx.lineTo(centerX, height);
    ctx.stroke();

    // East-West axis (Y)
    ctx.beginPath();
    ctx.moveTo(0, centerY);
    ctx.lineTo(width, centerY);
    ctx.stroke();

    // Draw axis labels
    ctx.fillStyle = '#486081';
    ctx.font = 'bold 14px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('N', centerX, 25);  // North (up)
    ctx.textAlign = 'left';
    ctx.fillText('E', width - 25, centerY + 5);  // East (right)

    // NED frame conversion:
    // NED: X=North, Y=East
    // Screen: +X=right, +Y=down
    // So: screen_x = centerX + ned_y * ppm, screen_y = centerY - ned_x * ppm
    const screenX = centerX + mapState.y * pixelsPerMeter;
    const screenY = centerY - mapState.x * pixelsPerMeter;

    // Draw covariance ellipse (2 sigma = 95% confidence)
    const sigma = 2;
    const ellipseA = Math.sqrt(mapState.y_cov) * sigma * pixelsPerMeter;  // Y variance
    const ellipseB = Math.sqrt(mapState.x_cov) * sigma * pixelsPerMeter;  // X variance
    const covAgeNum = Number(mapState.cov_age_sec);
    const covarianceIsStale = Number.isFinite(covAgeNum) && covAgeNum > MAX_ODOM_AGE_SECONDS;

    ctx.fillStyle = covarianceIsStale
        ? 'rgba(158, 167, 179, 0.35)'
        : 'rgba(227, 111, 101, 0.35)';
    ctx.beginPath();
    ctx.ellipse(screenX, screenY, ellipseA, ellipseB, 0, 0, 2 * Math.PI);
    ctx.fill();

    // Draw position point
    ctx.fillStyle = '#0f9d8b';
    ctx.beginPath();
    ctx.arc(screenX, screenY, 7, 0, 2 * Math.PI);
    ctx.fill();

    // Draw yaw arrow
    // In NED: yaw=0 points North (+X), yaw=π/2 points East (+Y)
    // On screen: N=up(-Y), E=right(+X)
    const screenYaw = Math.PI / 2 + mapState.yaw;
    const arrowLength = 40;
    const arrowX = screenX - arrowLength * Math.cos(screenYaw);
    const arrowY = screenY - arrowLength * Math.sin(screenYaw);

    ctx.strokeStyle = '#0f9d8b';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(screenX, screenY);
    ctx.lineTo(arrowX, arrowY);
    ctx.stroke();

    // Draw arrowhead
    const headLen = 12;
    const angle1 = screenYaw + Math.PI * 0.75;
    const angle2 = screenYaw - Math.PI * 0.75;

    ctx.beginPath();
    ctx.moveTo(arrowX, arrowY);
    ctx.lineTo(arrowX - headLen * Math.cos(angle1), arrowY - headLen * Math.sin(angle1));
    ctx.moveTo(arrowX, arrowY);
    ctx.lineTo(arrowX - headLen * Math.cos(angle2), arrowY - headLen * Math.sin(angle2));
    ctx.stroke();

    // Draw position values overlay
    const padding = 12;
    const lineHeight = 18;
    const textX = padding + 10;
    let textY = padding + 20;

    ctx.font = 'bold 12px monospace';
    ctx.fillStyle = 'rgba(19, 35, 61, 0.85)';
    ctx.textAlign = 'left';

    ctx.fillText(`  X: ${mapState.x.toFixed(2)} m`, textX, textY);
    textY += lineHeight;
    ctx.fillText(`  Y: ${mapState.y.toFixed(2)} m`, textX, textY);
    textY += lineHeight;
    ctx.fillText(`Yaw: ${mapState.yaw.toFixed(3)} rad`, textX, textY);
}

el('mapScale').oninput = function() {
    el('mapScaleValue').textContent = this.value + 'x';
    drawPositionMap();
};

// ---------------- Set pose and go to point ----------------

onClick("setPose", "poseResult", "Setting pose…", async () => {
    const [x, y, yaw] = [number("poseX"), number("poseY"), number("poseTheta")];
    const covariance = Array(36).fill(0);
    for (let i = 0; i < 6; i++) covariance[7 * i] = 1e-3;
    await call(inVessel("set_pose"), "robot_localization/srv/SetPose", {
        pose: {
            header: { stamp: "now", frame_id: "world" }, // rosbridge fills in the time
            pose: { pose: { position: { x, y, z: 0 }, orientation: quaternion(yaw) }, covariance },
        },
    });
    return `Pose of the EKF set to (${x}, ${y}, ${yaw})`;
});

el("goToGetPose").onclick = () => {
    if (!odometry) {
        el("goToResult").textContent = "Error: there is no odometry";
        return;
    }
    el("gotoX").value = odometry.x.toFixed(3);
    el("gotoY").value = odometry.y.toFixed(3);
    el("gotoYaw").value = odometry.yaw.toFixed(3);
    el("goToResult").textContent = "";
};

let goalCount = 0;
el("goToPoint").onclick = async () => {
    const [x, y, yaw] = [number("gotoX"), number("gotoY"), number("gotoYaw")];
    const target = `(${x}, ${y}, ${yaw})`;
    const goal = ++goalCount;
    const show = (text) => { if (goal === goalCount) el("goToResult").textContent = text; };
    show("Sending goal…");
    try {
        await sendGoal(inVessel("navigate_to_pose"), "nav2_msgs/action/NavigateToPose", {
            pose: {
                header: { frame_id: el("gotoFrame").value.trim() || "world" },
                pose: { position: { x, y, z: 0 }, orientation: quaternion(yaw) },
            },
        }, (feedback) => show(`${feedback.distance_remaining.toFixed(2)} m to ${target}`));
        show(`Arrived at ${target}`);
        log(`Arrived at ${target}`);
    } catch (error) {
        show("Error: the goal was refused or given up. Is position control in use?");
        log(`Goal ${target}: ${error.message}`);
    }
};

// ---------------- Straight-line guidance ----------------

const SLG_NODE = "straight_line_guidance";
const SLG_HISTORY = 120; // Samples at 2 Hz, so 60 s
const slgErr = { ex: [], ey: [], epsi: [] };
const degrees = (radians) => radians * 180 / Math.PI;

function subscribeStraightLine() {
    const listen = (name, type, show) => subscribe(
        inVessel(`guidance/straight_line/${name}`), type, show, 500);
    listen("path_length", "std_msgs/msg/Float64", (msg) => {
        el("slgPathLength").textContent = `${msg.data.toFixed(2)} m`;
    });
    listen("bearing", "std_msgs/msg/Float64", (msg) => {
        el("slgBearing").textContent = `${degrees(msg.data).toFixed(1)}°`;
    });
    listen("theta", "std_msgs/msg/Float64", (msg) => {
        el("slgProgress").textContent = msg.data.toFixed(2);
    });
    listen("state", "std_msgs/msg/String", (msg) => { el("slgState").textContent = msg.data; });
    listen("tracking_error", "geometry_msgs/msg/Vector3", (msg) => {
        pushSlgError(msg.x, msg.y, degrees(msg.z));
        drawSlgPlots();
    });
}

/** A coordinate, or null when the field is empty. */
function coordinate(id) {
    const value = parseFloat(el(id).value);
    return Number.isFinite(value) ? value : null;
}

onClick("slgSetLine", null, "", async () => {
    await setParameters(inVessel(SLG_NODE), {
        "guidance.v_d": number("slgVelocity"),
        "guidance.psi_ref_deg": number("slgHeading"),
        "guidance.sigma": { integer: el("slgSmoothAccel").checked ? 1 : 0 },
        "guidance.align_heading": el("slgAlignHeading").checked,
        "guidance.use_vessel_pos": el("slgUseVesselPos").checked,
        "guidance.p_start_x": number("slgStartX"),
        "guidance.p_start_y": number("slgStartY"),
        "guidance.p_end_x": coordinate("slgEndX"),
        "guidance.p_end_y": coordinate("slgEndY"),
        "guidance.lam": number("slgLambda", 0.01),
        "guidance.k": number("slgKRamp", 8),
    });
    await call(inVessel("guidance/straight_line/set_line"), "std_srvs/srv/Empty");
    el("slgState").textContent = "running";
    return "Straight line set";
});
onClick("slgStop", null, "", async () => {
    await call(inVessel("guidance/straight_line/stop"), "std_srvs/srv/Empty");
    el("slgState").textContent = "idle";
    return "Straight line stopped";
});

/** Change a parameter while following a line, shortly after the last change. */
let liveTimer = null;
let liveChanges = {};
function changeLive(name, value) {
    if (el("slgState").textContent !== "running") return;
    liveChanges[name] = value;
    clearTimeout(liveTimer);
    liveTimer = setTimeout(() => {
        const changes = liveChanges;
        liveChanges = {};
        setParameters(inVessel(SLG_NODE), changes).catch((error) => log(`Error: ${error.message}`));
    }, 150);
}

el("slgVelocity").oninput = function () {
    if (Math.abs(this.value) < 0.02) this.value = 0; // Easier to find zero
    el("slgVelocityValue").value = parseFloat(this.value).toFixed(2);
    changeLive("guidance.v_d", number("slgVelocity"));
};
el("slgVelocityValue").oninput = function () {
    if (!Number.isFinite(parseFloat(this.value))) return;
    el("slgVelocity").value = this.value; // Limited by the slider
    changeLive("guidance.v_d", number("slgVelocity"));
};
el("slgHeading").oninput = () => changeLive("guidance.psi_ref_deg", number("slgHeading"));
el("slgSmoothAccel").onchange = function () {
    changeLive("guidance.sigma", { integer: this.checked ? 1 : 0 });
};
el("slgAlignHeading").onchange = function () {
    el("slgHeading").disabled = this.checked;
    changeLive("guidance.align_heading", this.checked);
};
el("slgUseVesselPos").onchange = function () {
    el("slgStartX").disabled = el("slgStartY").disabled = this.checked;
    el("slgStartNote").style.display = this.checked ? "" : "none";
};

function pushSlgError(ex, ey, epsi) {
    slgErr.ex.push(ex);     if (slgErr.ex.length   > SLG_HISTORY) slgErr.ex.shift();
    slgErr.ey.push(ey);     if (slgErr.ey.length   > SLG_HISTORY) slgErr.ey.shift();
    slgErr.epsi.push(epsi); if (slgErr.epsi.length > SLG_HISTORY) slgErr.epsi.shift();
}

function _drawPlot(canvasId, series, colors, waitMsg) {
    const canvas = el(canvasId);
    if (!canvas) return;
    canvas.width = canvas.offsetWidth;
    const W = canvas.width, H = canvas.height;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = '#111c2d';
    ctx.fillRect(0, 0, W, H);

    const pad = { t: 6, b: 18, l: 44, r: 8 };
    const pw = W - pad.l - pad.r;
    const ph = H - pad.t - pad.b;
    const n  = series[0].length;

    if (n < 2) {
        ctx.fillStyle = 'rgba(138,170,214,0.25)';
        ctx.font = '11px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(waitMsg ?? 'waiting for data…', W / 2, H / 2);
        return;
    }

    const allVals = series.flat();
    const maxAbs  = Math.max(0.01, ...allVals.map(Math.abs));
    const yMax    = maxAbs * 1.25;
    const gridY   = v => pad.t + ph / 2 - (v / yMax) * (ph / 2);

    // Half-range grid lines
    ctx.strokeStyle = 'rgba(138,170,214,0.12)';
    ctx.lineWidth = 1;
    for (const v of [-yMax / 2, yMax / 2]) {
        ctx.beginPath(); ctx.moveTo(pad.l, gridY(v)); ctx.lineTo(pad.l + pw, gridY(v)); ctx.stroke();
    }
    // Zero line
    ctx.strokeStyle = 'rgba(138,170,214,0.3)';
    ctx.beginPath(); ctx.moveTo(pad.l, gridY(0)); ctx.lineTo(pad.l + pw, gridY(0)); ctx.stroke();

    // Y-axis labels
    ctx.fillStyle = '#486081';
    ctx.font = '9px monospace';
    ctx.textAlign = 'right';
    const fmt = v => Math.abs(v) < 10 ? v.toFixed(2) : v.toFixed(1);
    ctx.fillText(fmt(yMax),  pad.l - 3, gridY(yMax) + 3);
    ctx.fillText('0',        pad.l - 3, gridY(0) + 3);
    ctx.fillText(fmt(-yMax), pad.l - 3, gridY(-yMax) + 3);

    // Series lines
    series.forEach((data, i) => {
        ctx.strokeStyle = colors[i];
        ctx.lineWidth = 1.5;
        ctx.lineJoin = 'round';
        ctx.beginPath();
        for (let j = 0; j < n; j++) {
            const x = pad.l + (j / (n - 1)) * pw;
            const y = gridY(data[j]);
            j === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
        }
        ctx.stroke();
    });
}

function drawSlgPlots() {
    _drawPlot('slgPosPlot',  [slgErr.ex, slgErr.ey], ['#e36f65', '#17b4a0']);
    _drawPlot('slgHeadPlot', [slgErr.epsi],           ['#9b7fe8']);
}

el("connect").click();
