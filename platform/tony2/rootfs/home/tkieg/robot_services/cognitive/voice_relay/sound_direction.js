(function (root) {
    "use strict";
    const sectors = ["FRONT", "RIGHT", "BEHIND", "LEFT"];
    function present(data, networkMs, robotId) {
        if (!Number.isFinite(networkMs) || networkMs < 0 || !data || data.robot_id !== robotId ||
            data.fresh !== true || typeof data.voice_activity !== "boolean" ||
            !Number.isFinite(data.age_seconds) || data.age_seconds < 0 || data.age_seconds >= 1.5 ||
            !Number.isFinite(data.expires_in_ms) || data.expires_in_ms <= networkMs ||
            data.expires_in_ms > 1500 || data.max_age_ms !== 1500 ||
            Math.abs(data.age_seconds * 1000 + data.expires_in_ms - 1500) > .1 ||
            typeof data.sample_utc !== "string" || !Number.isFinite(Date.parse(data.sample_utc)) ||
            !/(Z|[+-]\d\d:\d\d)$/.test(data.sample_utc)) return null;
        const profile = data.calibration;
        if (robotId === "jackie" && profile === null && data.reason === "uncalibrated" &&
            data.valid === false && data.relative_degrees === null && data.direction === null &&
            data.raw_degrees === null && Number.isInteger(data.device_raw_degrees) &&
            data.device_raw_degrees >= 0 && data.device_raw_degrees < 360)
            return {data, ttl: data.expires_in_ms - networkMs, ageMs: data.age_seconds * 1000 + networkMs};
        if (!profile || !Number.isInteger(profile.front_raw_degrees) || profile.front_raw_degrees < 0 ||
            profile.front_raw_degrees >= 360 || ![-1, 1].includes(profile.clockwise_sign)) return null;
        if (data.valid === true) {
            if (data.reason !== "voice_detected" || data.voice_activity !== true || !Number.isInteger(data.raw_degrees) ||
                data.raw_degrees < 0 || data.raw_degrees >= 360) return null;
            const angle = ((profile.clockwise_sign * (data.raw_degrees - profile.front_raw_degrees)) % 360 + 360) % 360;
            if (angle !== data.relative_degrees || data.direction !== sectors[Math.floor(((angle + 45) % 360) / 90)]) return null;
        } else if (data.valid !== false || data.direction !== null || data.relative_degrees !== null ||
                   data.raw_degrees !== null || !["silence", "waiting_for_silence"].includes(data.reason)) return null;
        return {data, ttl: data.expires_in_ms - networkMs, ageMs: data.age_seconds * 1000 + networkMs};
    }
    function networkBudget(roundTripMs, serverMs) {
        if (!Number.isFinite(roundTripMs) || !Number.isFinite(serverMs) ||
            roundTripMs < 0 || serverMs < 0 || serverMs > roundTripMs) return null;
        // Only unaccounted network transit is deducted; SSH sampling is asynchronous.
        return roundTripMs - serverMs;
    }
    function attach(doc, env) {
        const panels = new Map();
        for (const panel of doc.querySelectorAll("[data-audio-robot]")) {
            const id = panel.dataset.audioRobot;
            if (["mayday", "jackie"].includes(id)) panels.set(id, {panel, expires: 0, view: null, last: null});
        }
        if (!panels.size) return;
        let stopped = false, inflight = null, generation = 0;
        const field = (item, name) => item.panel.querySelector(`[data-audio="${name}"]`);
        function lastAge(item) {
            if (!item.last) return "—";
            const seconds = Math.max(0, (item.last.ageMs + env.performance.now() - item.last.received) / 1000);
            return `${Math.floor(seconds)} s ago`;
        }
        function bearing(item, status) {
            const last = item.last?.data;
            const direction = last && env.MaydayDualSensors && last.direction === "BEHIND" ? "REAR" : last?.direction;
            field(item, "pointer").setAttribute("visibility", last ? "visible" : "hidden");
            if (last) field(item, "pointer").setAttribute("transform", `rotate(${last.relative_degrees} 120 120)`);
            field(item, "status").textContent = status;
            field(item, "dial-state").textContent = last ? direction :
                status === "OFFLINE" ? "OFFLINE" : "NO AUDIO DETECTED YET";
            field(item, "angle").textContent = last ? `${last.relative_degrees}° clockwise` : "—";
            field(item, "direction").textContent = last ? direction : "—";
            field(item, "timestamp").textContent = last ? last.sample_utc : "—";
            field(item, "freshness").textContent = lastAge(item);
        }
        function clear(id, reason = "unavailable") {
            const item = panels.get(id); if (!item) return;
            if (item.expiryTimer) env.clearTimeout(item.expiryTimer);
            item.expiryTimer = null; item.expires = 0; item.view = null; item.panel.dataset.live = "false";
            const offline = ["offline", "unavailable"].includes(reason);
            const currentAge = field(item, "observation-age");
            if (currentAge) currentAge.textContent = offline ? "OFFLINE" : "STALE";
            bearing(item, offline ? "OFFLINE" : item.last ? "LAST DETECTED" : "NO AUDIO DETECTED YET");
            const connection = field(item, "connection");
            if (connection) connection.textContent = `${offline ? "OFFLINE" : "AWAITING FRESH TELEMETRY"} · Informational only · no movement`;
            item.panel.dataset.online = "false";
            field(item, "voice").textContent = offline ? "OFFLINE" :
                ["playback", "waiting_for_silence"].includes(reason) ? "SUPPRESSED" :
                reason === "silence" ? "QUIET" : "UNKNOWN";
            if (offline && !item.last) field(item, "calibration").textContent = "Calibration not connected";
        }
        function render(id, view) {
            const item = panels.get(id); if (!item) return;
            const data = view.data, now = env.performance.now();
            const observation = field(item, "observation"), observationAge = field(item, "observation-age");
            if (observation) observation.textContent = data.sample_utc;
            if (observationAge) observationAge.textContent = `FRESH · ${Math.round(view.ageMs)} ms`;
            item.panel.dataset.online = "true";
            const connection = field(item, "connection");
            if (connection) connection.textContent = "ONLINE · Informational only · no movement";
            // Only a newer qualifying observation replaces the retained bearing and timestamp.
            // Repeated HTTP delivery of a cached sample is not another detection.
            if (data.valid && (!item.last || Date.parse(data.sample_utc) > Date.parse(item.last.data.sample_utc))) {
                item.last = {data: {...data}, ageMs: view.ageMs, received: now};
            }
            item.view = view; item.expires = now + view.ttl;
            if (item.expiryTimer) env.clearTimeout(item.expiryTimer);
            const deadline = item.expires;
            item.expiryTimer = env.setTimeout(() => {
                if (item.expires === deadline) clear(id, "stale");
            }, view.ttl);
            item.received = now;
            if (data.reason === "uncalibrated") {
                item.panel.dataset.live = "false";
                bearing(item, "CALIBRATION REQUIRED");
                field(item, "voice").textContent = data.voice_activity ? "ACTIVE" : "QUIET";
                field(item, "calibration").textContent = `Device raw ${data.device_raw_degrees}° · orientation calibration pending`;
                field(item, "timestamp").textContent = data.sample_utc;
                field(item, "freshness").textContent = `FRESH · ${Math.round(view.ageMs)} ms`;
                return;
            }
            const live = data.valid && item.last?.data.sample_utc === data.sample_utc;
            item.panel.dataset.live = String(live);
            bearing(item, live ? "LIVE" : item.last ? "LAST DETECTED" : "NO AUDIO DETECTED YET");
            field(item, "voice").textContent = data.reason === "waiting_for_silence" ? "SUPPRESSED" : data.voice_activity ? "ACTIVE" : "QUIET";
            field(item, "calibration").textContent = `Front = raw ${data.calibration.front_raw_degrees}° · ${data.calibration.clockwise_sign === 1 ? "clockwise" : "counterclockwise"}`;
            if (live) field(item, "freshness").textContent = `FRESH · ${Math.round(view.ageMs)} ms`;
        }
        function syncLayout() {
            const pair = doc.querySelector(".camera-lidar-pair"), row = doc.getElementById("audioDirectionRow");
            if (!pair || !row) return;
            const frames = [doc.querySelector('.camera-stage'), doc.querySelector('.mission-lidar-stage')].filter(Boolean);
            const top = (frames.length ? frames : [...pair.children]).map(el => el.getBoundingClientRect().height);
            const height = Math.ceil(Math.max(...top));
            if (height > 0) row.style.setProperty("--audio-panel-height", `${height}px`);
            const style = env.getComputedStyle(pair);
            row.style.gridTemplateColumns = style.gridTemplateColumns;
            row.style.columnGap = style.columnGap;
        }
        const pair = doc.querySelector(".camera-lidar-pair");
        let observer = null;
        if (pair && env.ResizeObserver) {
            observer = new env.ResizeObserver(syncLayout); observer.observe(pair);
            for (const child of pair.children) observer.observe(child);
        }
        env.addEventListener("resize", syncLayout); syncLayout();
        async function poll() {
            if (stopped || doc.hidden || inflight) return;
            const controller = new env.AbortController(); inflight = controller;
            const requestGeneration = generation, start = env.performance.now();
            const timeout = env.setTimeout(() => controller.abort(), 1500);
            try {
                const response = await env.fetch("/onboard-voice/direction", {method: "GET", cache: "no-store", priority: "high", signal: controller.signal});
                const packet = await response.json();
                if (stopped || doc.hidden || controller.signal.aborted || generation !== requestGeneration) return;
                const networkMs = networkBudget(env.performance.now() - start, packet?.response_elapsed_ms);
                for (const id of panels.keys()) {
                    const data = packet?.robots?.[id];
                    const view = response.ok && networkMs !== null && present(data, networkMs, id);
                    if (view) render(id, view);
                    else clear(id, data?.reason === "offline" ? "offline" : data?.fresh === true ? "stale" : data?.reason);
                }
            } catch (_) {
                if (!stopped && generation === requestGeneration) for (const id of panels.keys()) clear(id, id === "jackie" ? "offline" : "unavailable");
            } finally {env.clearTimeout(timeout); if (inflight === controller) inflight = null;}
        }
        const timer = env.setInterval(() => {
            for (const [id, item] of panels) {
                const now = env.performance.now();
                const observationAge = field(item, "observation-age");
                if (item.view && item.expires > now && observationAge)
                    observationAge.textContent = `FRESH · ${Math.round(item.view.ageMs + now - item.received)} ms`;
                if (item.expires && now >= item.expires) clear(id, "stale");
                else if (item.panel.dataset.live === "true" && item.view)
                    field(item, "freshness").textContent = `FRESH · ${Math.round(item.view.ageMs + now - item.received)} ms`;
                else if (item.last) field(item, "freshness").textContent = lastAge(item);
            }
        }, 100);
        const pollTimer = env.setInterval(poll, 500);
        doc.addEventListener("visibilitychange", () => {
            generation += 1;
            for (const id of panels.keys()) clear(id, id === "jackie" ? "offline" : "connecting");
            if (inflight) inflight.abort(); if (!doc.hidden) poll();
        });
        env.addEventListener("pagehide", () => {
            stopped = true; generation += 1; if (inflight) inflight.abort();
            env.clearInterval(timer); env.clearInterval(pollTimer); if (observer) observer.disconnect();
            for (const id of panels.keys()) clear(id, id === "jackie" ? "offline" : "unavailable");
        });
        for (const id of panels.keys()) clear(id, id === "jackie" ? "offline" : "connecting");
        poll(); return {poll, syncLayout};
    }
    if (typeof module !== "undefined") module.exports = {present, networkBudget, attach};
    if (root.document) attach(root.document, root);
})(typeof window !== "undefined" ? window : globalThis);
