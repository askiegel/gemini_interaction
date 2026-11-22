/* Manual client for the EXISTING one-action proof API. Loading never moves.
 * Use only in the existing localhost dashboard after separate trial approval.
 * No voice, mission, Bridge, cmd_vel, or servo interface is used here.
 */
(function (window) {
    "use strict";
    if (window.MaydaySearchTrial) throw new Error("Trial client already loaded");
    if (!["http://localhost:8765", "http://127.0.0.1:8765"].includes(window.location.origin)) {
        throw new Error("Use the existing local Mayday dashboard");
    }
    const live = window.document.getElementById("liveMode");
    const stop = window.document.getElementById("stopButton");
    if (!live || !stop) throw new Error("Existing Live Motion and STOP controls required");
    const runtime = "http://127.0.0.1:8770"; // Existing local Runtime, not Bridge.
    const profile = "apriltag_left_search";
    let pending = false, armed = true, completed = false, cancelled = false;
    function enabled() {
        if (live.checked !== true) throw new Error("Operator Live Motion is disabled");
        if (pending) throw new Error("One-action request already pending");
    }
    async function request(path, body) {
        const reply = await window.fetch(runtime + path, {
            method: "POST", headers: {"Content-Type": "application/json"},
            body: JSON.stringify(body)
        });
        const result = await reply.json();
        if (!reply.ok || result.ok !== true) throw new Error(JSON.stringify(result));
        return result;
    }
    live.addEventListener("change", () => {
        if (live.checked === true) return;
        if (pending) {
            armed = false;
            cancelled = true;
            // The already-installed dashboard/native cancellation mechanism.
            // Do not abort the proof HTTP request and guess the robot stopped.
            window.fetch("/stop", {method: "POST", headers: {"Content-Type": "application/json"},
                body: "{}"}).then(async reply => {
                    const result = await reply.json();
                    if (!reply.ok || result.ok !== true) throw new Error("STOP unverified");
                }).catch(error => window.console.error("STOP unresolved; use independent STOP", error));
        }
    });
    stop.addEventListener("click", () => { if (pending) cancelled = true; armed = false; });
    window.MaydaySearchTrial = Object.freeze({
        async step(seconds) {
            enabled();
            if (![.25, .5, 1.0].includes(seconds) || typeof seconds !== "number") {
                throw new Error("Only 0.25, 0.50 or 1.00 seconds permitted");
            }
            if (!armed) throw new Error("Trial consumed or disabled; explicit rearm required");
            armed = false; pending = true; completed = false; cancelled = false;
            try {
                const result = await request("/find-marvin/live-proof-step", {
                    max_physical_actions: 1, profile, duration: seconds, execute: live.checked === true
                });
                completed = !cancelled && result.proof_state === "COMPLETE_DISARMED";
                return result;
            } finally { pending = false; }
        },
        async rearm() {
            enabled();
            if (!completed || cancelled || armed) throw new Error("No verified completed trial to rearm");
            pending = true;
            try {
                const result = await request("/find-marvin/live-proof-rearm", {
                    rearm: true, profile, execute: live.checked === true
                });
                armed = !cancelled && live.checked === true && result.proof_state === "ARMED";
                completed = false;
                if (!armed) throw new Error("Rearm was not confirmed");
                return result;
            } finally { pending = false; }
        }
    });
})(window);
