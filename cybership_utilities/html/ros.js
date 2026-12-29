// The connection to ROS 2, through rosbridge.
import { Action, Ros, Service, Topic } from "./vendor/roslib.js";

export const ros = new Ros({});

const RECONNECT_MS = 3000;
let url = null;
let reconnectNow = false;
let subscriptions = [];

/** Connect, and connect again whenever the connection is lost. */
export function connect(newUrl) {
    url = newUrl;
    if (ros.transport && !ros.transport.isClosed()) {
        reconnectNow = true;
        ros.close(); // The close event below connects to the new URL
    } else {
        ros.connect(url);
    }
}

ros.on("close", () => {
    unsubscribeAll();
    setTimeout(() => ros.connect(url), reconnectNow ? 0 : RECONNECT_MS);
    reconnectNow = false;
});
ros.on("error", () => { }); // Followed by close

/** Call a service. Fails with an Error if it does not answer or does not exist. */
export function call(name, type, request = {}, timeoutMs = 6000) {
    return new Promise((resolve, reject) => {
        if (!ros.isConnected) return reject(new Error("not connected"));
        const timer = setTimeout(() => reject(new Error(`${name} does not answer`)), timeoutMs);
        const settle = (done) => (value) => { clearTimeout(timer); done(value); };
        new Service({ ros, name, serviceType: type }).callService(
            request, settle(resolve), settle((error) => reject(new Error(String(error)))));
    });
}

/** Subscribe until unsubscribeAll() or the connection is lost. */
export function subscribe(name, type, callback, throttleMs = 0) {
    const topic = new Topic({
        ros, name, messageType: type,
        throttle_rate: throttleMs, queue_length: 1, reconnect_on_close: false,
    });
    topic.subscribe(callback);
    subscriptions.push(topic);
}

export function unsubscribeAll() {
    subscriptions.forEach((topic) => topic.unsubscribe());
    subscriptions = [];
}

/** Send an action goal. Resolves when it succeeds, fails when it is refused or aborted. */
export function sendGoal(name, type, goal, onFeedback) {
    return new Promise((resolve, reject) => {
        if (!ros.isConnected) return reject(new Error("not connected"));
        new Action({ ros, name, actionType: type }).sendGoal(
            goal, resolve, onFeedback, (error) => reject(new Error(String(error))));
    });
}

// ---- lifecycle nodes ----

const TRANSITION = { configure: 1, activate: 3, deactivate: 4 };

/** The state's name: unconfigured, inactive, active or finalized. */
export async function lifecycleState(node) {
    const response = await call(`${node}/get_state`, "lifecycle_msgs/srv/GetState");
    return response.current_state.label;
}

function transition(node, name) {
    return call(`${node}/change_state`, "lifecycle_msgs/srv/ChangeState",
        { transition: { id: TRANSITION[name] } });
}

// The state counts, not the answer: someone else may have made the same transition

export async function activate(node) {
    if (await lifecycleState(node) === "unconfigured") await transition(node, "configure");
    if (await lifecycleState(node) !== "active") await transition(node, "activate");
    if (await lifecycleState(node) !== "active") throw new Error(`${node} did not activate`);
}

export async function deactivate(node) {
    if (await lifecycleState(node) === "active") await transition(node, "deactivate");
    if (await lifecycleState(node) === "active") throw new Error(`${node} did not deactivate`);
}

// ---- parameters ----

function parameterValue(value) {
    if (value === null) return { type: 0 };
    if (typeof value === "boolean") return { type: 1, bool_value: value };
    if (value.integer !== undefined) return { type: 2, integer_value: value.integer };
    return { type: 3, double_value: value };
}

/** Set parameters. Write integers as {integer: 1}, other numbers are doubles. */
export async function setParameters(node, values) {
    const parameters = Object.entries(values).map(
        ([name, value]) => ({ name, value: parameterValue(value) }));
    const response = await call(
        `${node}/set_parameters`, "rcl_interfaces/srv/SetParameters", { parameters });
    const failed = response.results.find((result) => !result.successful);
    if (failed) throw new Error(failed.reason || "parameter not accepted");
}

export async function getStringArrays(node, names) {
    const response = await call(
        `${node}/get_parameters`, "rcl_interfaces/srv/GetParameters", { names });
    return response.values.map((value) => value.string_array_value);
}
