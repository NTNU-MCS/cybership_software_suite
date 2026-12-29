import {
    TRANSITIONS, call, changeState, connect, lifecycleState, ros, sendGoal, setParameters,
    subscribe, unsubscribeAll,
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
    ["nodeResult", "forceResult", "velResult"].forEach((id) => { el(id).textContent = ""; });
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
    if (updating) updateAgain = true; // It may have asked before the change
    else updateStates();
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
    subscribeStraightLine();
    updateStates();
}

function clearStates() {
    nodeStates = {};
    showNodes([], "");
    MUXES.forEach((mux) => { mux.chosen = null; showMux(mux, [], null); });
    odometry = null;
    showCovariance();
}

// ---------------- States, updated every second ----------------

let updating = false;
let updateAgain = false;

async function updateStates() {
    if (updating || !vessel || !ros.isConnected || document.hidden) return;
    updating = true;
    const asked = vessel;
    const ifStill = (show) => (value) => { if (asked === vessel) show(value); };
    try {
        await Promise.all([
            findNodes().then(
                ifStill((nodes) => showNodes(nodes, nodes.length ? "" : "No lifecycle nodes found.")),
                ifStill((error) => showNodes([], `Cannot list the nodes: ${error.message}`))),
            ...MUXES.map((mux) => {
                const changes = mux.changes;
                // An answer from before the last change is out of date
                const ifCurrent = (show) => ifStill((value) => {
                    if (changes === mux.changes) show(value);
                });
                return findMux(mux).then(
                    ifCurrent(({ topics, current }) => showMux(mux, topics, current)),
                    ifCurrent(() => showMux(mux, [], null)));
            }),
        ]);
    } finally {
        updating = false;
        if (updateAgain) {
            updateAgain = false;
            updateStates();
        }
    }
}
setInterval(updateStates, STATE_UPDATE_MS);
setInterval(() => { if (ros.isConnected && !vessel) findVessels(); }, 3000);

/** Show something new in an element. Leaves it alone otherwise, so clicks are not lost. */
function update(element, content, build) {
    const key = JSON.stringify(content);
    if (element.dataset.shown === key) return;
    element.dataset.shown = key;
    element.replaceChildren(...build());
}

/** Colour a panel: good true or false, or null when unknown. */
function showPanel(id, good) {
    el(id).classList.remove("panel-unknown", "panel-good", "panel-bad");
    el(id).classList.add(good == null ? "panel-unknown" : good ? "panel-good" : "panel-bad");
}

// ---------------- Lifecycle nodes ----------------

// Shown first, in this order. Other lifecycle nodes of the vessel follow.
const KNOWN_NODES = {
    position_controller: "Position control",
    velocity_controller: "Velocity control",
    thrust_allocation_node: "Thrust allocation",
};
let nodeStates = {}; // Node -> state

async function findNodes() {
    const { services } = await call("/rosapi/services_for_type",
        "rosapi_msgs/srv/ServicesForType", { type: "lifecycle_msgs/srv/GetState" });
    const found = services.filter((name) => name.startsWith(`${vessel}/`))
        .map((name) => relative(name).replace(/\/get_state$/, "")).sort();
    const known = Object.keys(KNOWN_NODES);
    const nodes = [...known.filter((node) => found.includes(node)),
        ...found.filter((node) => !known.includes(node))];
    return Promise.all(nodes.map(async (node) => (
        { node, state: await lifecycleState(inVessel(node), 1500).catch(() => "no answer") })));
}

function showNodes(nodes, message) {
    nodeStates = Object.fromEntries(nodes.map(({ node, state }) => [node, state]));
    el("nodeMessage").textContent = message;
    update(el("nodes"), nodes, () => nodes.map(nodeRow));
}

function nodeRow({ node, state }) {
    const row = document.createElement("tr");
    row.insertCell().append(KNOWN_NODES[node] ?? node);
    const code = document.createElement("code");
    code.textContent = KNOWN_NODES[node] ? node : "";
    row.insertCell().append(code);

    const badge = document.createElement("span");
    const kind = ["active", "inactive", "unconfigured"].includes(state) ? state : "unknown";
    badge.className = `lifecycle-state lifecycle-state-${kind}`;
    badge.textContent = state;
    row.insertCell().append(badge);

    const buttons = row.insertCell();
    for (const [name, { from }] of Object.entries(TRANSITIONS)) {
        const button = document.createElement("button");
        button.textContent = name[0].toUpperCase() + name.slice(1);
        button.disabled = state !== from;
        button.onclick = () => report("nodeResult", "…", async () => {
            await changeState(inVessel(node), name);
            return `${KNOWN_NODES[node] ?? node}: ${TRANSITIONS[name].to}`;
        });
        buttons.append(button);
    }
    return row;
}

// ---------------- Topics, chosen in the multiplexers ----------------

const TOPIC_NAME = /^\/?[A-Za-z_]\w*(\/[A-Za-z_]\w*)*$/;

// chosen is the topic last selected on this page, if any, and changes counts what
// this page changed
const MUXES = [
    { id: "force", name: "force_mux", output: "control/force/command/mux" },
    { id: "vel", name: "velocity_mux", output: "control/velocity/command/mux" },
].map((mux) => ({ ...mux, chosen: null, others: 0, changes: 0 }));

// The controller that sends on a topic
const SENDERS = {
    "control/force/command/position": "position_controller",
    "control/force/command/velocity": "velocity_controller",
};

/** The topics of a multiplexer, and the one it passes on or null if there is none. */
async function findMux({ name, output }) {
    const [{ topics }, { subscribing, publishing }] = await Promise.all([
        call(inVessel(`${name}/list`), "topic_tools_interfaces/srv/MuxList"),
        call("/rosapi/node_details", "rosapi_msgs/srv/NodeDetails", { node: inVessel(name) }),
    ]);
    const names = [...new Set(topics.map(relative))];
    // It cannot be asked, but it only subscribes to the topic it passes on, and
    // only has an output when there is a sender on that topic
    const current = publishing.includes(inVessel(output))
        ? names.find((topic) => subscribing.includes(topic.startsWith("/") ? topic : inVessel(topic)))
        : null;
    return { topics: names, current: current ?? null };
}

function showMux(mux, topics, current) {
    const { id } = mux;
    const list = el(`${id}Select`);
    const chosen = list.value; // Not selected yet, so keep it
    update(list, topics, () => topics.map((topic) => new Option(topic, topic)));
    if (topics.includes(chosen)) list.value = chosen;
    else if (topics.includes(current)) list.value = current;
    for (const part of ["Select", "Choose", "Add"]) el(id + part).disabled = topics.length === 0;

    // Changed by someone else. Not at once, because a new choice takes a moment
    mux.others = current && mux.chosen && current !== mux.chosen ? mux.others + 1 : 0;
    if (mux.others === 1) current = mux.chosen;
    else if (mux.others > 1) mux.chosen = null;
    const sender = SENDERS[current];
    const silent = sender && nodeStates[sender] && nodeStates[sender] !== "active";
    el(`${id}Current`).textContent = topics.length === 0 ? "not available"
        : current ?? mux.chosen ?? "a topic without a sender";
    el(`${id}Note`).textContent = topics.length === 0 ? ""
        : !current && mux.chosen ? "Nobody sends on it yet."
            : silent ? `${KNOWN_NODES[sender]} is ${nodeStates[sender]}, so it sends nothing.` : "";
}

for (const mux of MUXES) {
    const { id, name } = mux;
    onClick(`${id}Choose`, `${id}Result`, "Selecting…", async () => {
        const topic = el(`${id}Select`).value;
        if (!topic) throw new Error("choose a topic first"); // Would stop the multiplexer
        const { success } = await call(
            inVessel(`${name}/select`), "topic_tools_interfaces/srv/MuxSelect", { topic });
        if (!success) throw new Error("the multiplexer did not accept it");
        mux.chosen = topic;
        mux.changes++;
        return `Selected ${topic}`;
    });
    onClick(`${id}Add`, `${id}Result`, "Adding…", async () => {
        const topic = relative(el(`${id}New`).value.trim());
        // A name that ROS does not accept stops the multiplexer
        if (!TOPIC_NAME.test(topic)) throw new Error("that is not a topic name");
        const { topics, current } = await findMux(mux);
        if (!topics.includes(topic)) {
            const { success } = await call(
                inVessel(`${name}/add`), "topic_tools_interfaces/srv/MuxAdd", { topic });
            if (!success) throw new Error("the multiplexer did not accept it");
            topics.push(topic);
            mux.changes++;
        }
        showMux(mux, topics, current);
        el(`${id}Select`).value = topic;
        el(`${id}New`).value = "";
        return `Added ${topic}, now select it`;
    });
}

// ---------------- Thrusters ----------------

onClick("thrActivate", "thrResult", "Enabling…", async () => {
    await call(inVessel("thruster/enable"), "std_srvs/srv/Empty");
    return "Thrusters enabled";
});
onClick("thrDeactivate", "thrResult", "Disabling…", async () => {
    await call(inVessel("thruster/disable"), "std_srvs/srv/Empty");
    return "Thrusters disabled";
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
        show("Error: the goal was refused or given up. Is position control active?");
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
