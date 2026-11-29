(function (root) {
    "use strict";
    const IDS = ["mayday", "jackie"], MAX_AGE = 1500;
    // Persistent dashboard settings from the operator's physical observation.
    // These change only plotted points, never ROS calibration or scan data.
    const LIDAR_DISPLAY = Object.freeze({
        mayday: Object.freeze({label: "Mayday Forward", halfTurn: false}),
        jackie: Object.freeze({label: "Jackie Forward", halfTurn: true})
    });
    const finite = x => typeof x === "number" && Number.isFinite(x);
    function stamp(headers) {
        const sec = headers.get("x-mayday-source-stamp-sec"), ns = headers.get("x-mayday-source-stamp-nanosec");
        return /^\d+$/.test(sec || "") && /^\d{1,9}$/.test(ns || "")
            ? BigInt(sec) * 1000000000n + BigInt(ns) : null;
    }
    function cameraNetworkStart(response, start, now, timings) {
        // Fetch may wait for a browser connection before the server selects its
        // latest frame. Count actual request/transfer/decode time, not that queue.
        // Missing/incomplete browser timing keeps the conservative old bound.
        const entry = timings.find(e => e.name === response.url && e.initiatorType === "fetch"
            && [e.startTime, e.requestStart, e.responseStart, e.responseEnd].every(finite)
            && e.startTime >= start && e.requestStart >= e.startTime
            && e.responseStart >= e.requestStart && e.responseEnd >= e.responseStart
            && e.responseEnd <= now);
        return entry ? entry.requestStart : start;
    }
    function sourceAge(ageSeconds, preselectSeconds, networkStart, now) {
        const elapsed = now - networkStart;
        // Only subtract server-measured work known to precede source selection.
        // Missing metadata preserves the conservative prior bound.
        const before = finite(preselectSeconds) && preselectSeconds >= 0
            && preselectSeconds * 1000 <= elapsed ? preselectSeconds * 1000 : 0;
        return ageSeconds * 1000 + elapsed - before;
    }
    function scanPoints(scan, rotation, robotId) {
        if (!scan || !Array.isArray(scan.ranges) || ![scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max].every(finite) || scan.angle_increment === 0) return [];
        return scan.ranges.flatMap((r, i) => {
            if (!finite(r) || r < scan.range_min || r > Math.min(scan.range_max, 4)) return [];
            const a = scan.angle_min + i * scan.angle_increment;
            // Preserve the existing source projection, including Mayday's offset.
            const [x, y] = rotation === null ? [Math.cos(a) * r, Math.sin(a) * r]
                : [-Math.sin(a + rotation) * r, Math.cos(a + rotation) * r];
            // Jackie needs exactly one additional half-turn about the center.
            return [LIDAR_DISPLAY[robotId]?.halfTurn ? [-x, -y] : [x, y]];
        });
    }
    function renderScan(canvas, scan, rotation, verified, robotId) {
        const display = LIDAR_DISPLAY[robotId], forwardUp = verified || display?.halfTurn === true;
        const ctx = canvas.getContext("2d"), w = canvas.width, h = canvas.height;
        const cx = w / 2, cy = h / 2, scale = Math.min(w, h) / 10;
        ctx.fillStyle = "#020617"; ctx.fillRect(0, 0, w, h);
        ctx.strokeStyle = "#475569"; ctx.fillStyle = "#cbd5e1"; ctx.font = "14px sans-serif";
        for (let m = 1; m <= 4; m++) {
            ctx.beginPath(); ctx.arc(cx, cy, m * scale, 0, Math.PI * 2); ctx.stroke();
            ctx.fillText(`${m} m`, cx + 4, cy - m * scale + 15);
        }
        ctx.fillText(forwardUp ? `${display?.label || "ROBOT FORWARD"} ↑` : "RAW SENSOR AXES · ROBOT FORWARD UNCALIBRATED", 12, 20);
        ctx.fillStyle = "#38bdf8";
        for (const [x, y] of scanPoints(scan, rotation, robotId)) ctx.fillRect(cx + x * scale - 1.5, cy - y * scale - 1.5, 3, 3);
        ctx.fillStyle = "#f59e0b"; ctx.beginPath(); ctx.arc(cx, cy, 6, 0, Math.PI * 2); ctx.fill();
        if (forwardUp) {
            ctx.beginPath(); ctx.moveTo(cx, cy - 18); ctx.lineTo(cx - 7, cy - 7);
            ctx.lineTo(cx + 7, cy - 7); ctx.closePath(); ctx.fill();
        }
    }
    function aborted(signal) { if (signal.aborted) throw new Error("cancelled"); }
    async function decode(image, signal) {
        let cancel;
        try {
            await Promise.race([image.decode(), new Promise((_, reject) => {
                cancel = () => reject(new Error("cancelled"));
                signal.addEventListener("abort", cancel, {once: true});
                if (signal.aborted) cancel();
            })]);
        } finally { if (cancel) signal.removeEventListener("abort", cancel); }
    }
    class Panel {
        constructor(id, node, env) {
            if (!IDS.includes(id)) throw new Error("unknown robot");
            this.id = id; this.node = node; this.env = env; this.generation = 0;
            this.inflight = new Map(); this.last = {}; this.url = null; this.stopped = false;
            this.image = node.querySelector("[data-sensor-image]");
            this.canvas = node.querySelector("[data-sensor-scan]");
        }
        field(name) { return this.node.querySelector(`[data-sensor="${name}"]`); }
        set(name, text) { const node = this.field(name); if (node) node.textContent = text; }
        state(kind, state, detail = "") {
            const node = this.field(kind + "-state");
            if (node) { node.textContent = `${kind.toUpperCase()} ${state}`; node.dataset.state = state; }
            if (kind === "lidar") {
                this.lidarState = state;
                const last = this.last.lidar;
                if (state !== "LIVE" && last) {
                    const age = last.ageMs + this.env.performance.now() - last.received;
                    detail = `${detail || "Awaiting verified scan"} · retained scan ${last.stamp} · age ${Math.round(age)} ms · ${last.orientation}`;
                }
                // Status changes never erase the last verified plot or its
                // calibrated orientation. Only a usable new scan redraws it.
            }
            if (detail) this.set(kind + "-meta", detail);
            if (kind === "camera") {
                this.cameraState = state;
                const caption = this.node.querySelector(".camera-caption");
                if (caption) caption.textContent = `${this.id.toUpperCase()} camera ${state}`;
                const message = this.field("camera-message");
                if (message) { message.hidden = state === "LIVE" || Boolean(this.last.camera); message.textContent = `CAMERA ${state}`; }
                if (state !== "LIVE") {
                    if (this.id === "mayday") this.env.MaydayMarvinCamera?.receiveFrame(null);
                    else this.env.JackieMarvinCamera?.receiveFrame(null);
                }
            }
        }
        current(generation, controller) {
            return !this.stopped && !this.env.document.hidden && generation === this.generation && !controller.signal.aborted;
        }
        identity(data) { return data?.robot_id === this.id && data?.identity?.robot_id === this.id && data.isolation_verified === true; }
        async camera(response, generation, controller, start, timing) {
            if (response.headers.get("x-robot-id") !== this.id) throw new Error("wrong camera identity");
            const session = response.headers.get("x-camera-session"), source = stamp(response.headers);
            const age = Number(response.headers.get("x-frame-age-seconds") ?? NaN);
            if (!session || source === null || !finite(age) || age < 0 || age * 1000 >= MAX_AGE)
                throw new Error("STALE camera metadata");
            const blob = await response.blob();
            if (!this.current(generation, controller)) return;
            const previous = this.last.camera;
            if (previous?.session === session && source <= previous.stamp) {
                if (source < previous.stamp) this.state("camera", "STALE", "Regressing source timestamp");
                else {
                    const oldAge = previous.ageMs + this.env.performance.now() - previous.received;
                    this.state("camera", oldAge >= MAX_AGE ? "STALE" : "LIVE",
                        `Last observation age ${Math.round(oldAge)} ms`);
                }
                return; // Same cached frame never refreshes freshness or swaps src.
            }
            let url = this.env.URL.createObjectURL(blob);
            try {
                const image = new this.env.Image(); image.src = url;
                await decode(image, controller.signal);
                if (!this.current(generation, controller)) return;
                const now = this.env.performance.now();
                const timings = timing ? [...timing.entries, ...(timing.observer?.takeRecords() || [])] : [];
                const requestStart = cameraNetworkStart(response, start, now, timings);
                const ageMs = sourceAge(age, Number(response.headers.get("x-frame-proxy-preselect-seconds") ?? NaN), requestStart, now);
                if (ageMs >= MAX_AGE) throw new Error("STALE camera decode");
                const display = this.id === "mayday" ? this.env.MaydayMarvinCamera : this.env.JackieMarvinCamera;
                const passiveDisplay = Boolean(display?.receivePassiveFrame);
                if (passiveDisplay) {
                    this.image.src = url; this.image.style.display = "block";
                    if (this.url) this.env.URL.revokeObjectURL(this.url);
                    this.url = url; url = null;
                    let evidence = null;
                    try {
                        const raw = response.headers.get("x-camera-detections");
                        if (raw && raw.length <= 12000) evidence = JSON.parse(raw);
                    } catch (_) { /* Missing evidence must never break camera delivery. */ }
                    display.receivePassiveFrame({robot_id: this.id,
                        domain_id: Number(response.headers.get("x-ros-domain-id")), camera_session: session,
                        publisher_gid: response.headers.get("x-camera-publisher-gid"), stamp: String(source),
                        advancedAt: now - ageMs, width: image.naturalWidth, height: image.naturalHeight, url: this.url}, evidence);
                } else if (this.id === "jackie" && this.env.JackieMarvinCamera?.receiveLiveFrame) {
                    // Transfer this already-verified live JPEG to the existing
                    // renderer, which atomically presents matched image/evidence.
                    this.env.JackieMarvinCamera.receiveLiveFrame({robot_id: this.id,
                        domain_id: Number(response.headers.get("x-ros-domain-id")), camera_session: session,
                        publisher_gid: response.headers.get("x-camera-publisher-gid"), stamp: String(source),
                        advancedAt: now - ageMs, width: image.naturalWidth, height: image.naturalHeight, url});
                    url = null;
                } else {
                    this.image.src = url; this.image.style.display = "block";
                    if (this.url) this.env.URL.revokeObjectURL(this.url);
                    this.url = url; url = null;
                }
                this.last.camera = {session, stamp: source, received: now, ageMs};
                this.state("camera", "LIVE");
                if (passiveDisplay || this.id !== "jackie" || !this.env.JackieMarvinCamera?.receiveLiveFrame)
                    this.set("camera-meta", `Source ${source} ns · age ${Math.round(ageMs)} ms`);
                if (!passiveDisplay && this.id === "mayday") this.env.MaydayMarvinCamera?.receiveFrame({stamp: String(source),
                    advancedAt: now - ageMs, width: image.naturalWidth, height: image.naturalHeight});
                else if (!passiveDisplay && !this.env.JackieMarvinCamera?.receiveLiveFrame) this.env.JackieMarvinCamera?.receiveFrame({robot_id: this.id,
                    domain_id: Number(response.headers.get("x-ros-domain-id")), camera_session: session,
                    publisher_gid: response.headers.get("x-camera-publisher-gid"), stamp: String(source),
                    advancedAt: now - ageMs, width: image.naturalWidth, height: image.naturalHeight});
            } finally { if (url) this.env.URL.revokeObjectURL(url); }
        }
        async lidar(response, generation, controller, start, timing) {
            let data;
            try { data = await response.json(); }
            catch (_) { throw new Error("STALE invalid scan response"); }
            if (!this.current(generation, controller)) return;
            if (!this.identity(data)) throw new Error("wrong lidar identity");
            const scan = data.telemetry?.scan, age = data.telemetry?.age_seconds;
            const now = this.env.performance.now();
            const timings = timing ? [...timing.entries, ...(timing.observer?.takeRecords() || [])] : [];
            // As for cameras, browser connection queuing precedes selection of
            // the source's latest scan. Keep transfer/parse time in its age.
            const ageMs = sourceAge(age, data.proxy_preselect_seconds, cameraNetworkStart(response, start, now, timings), now);
            if (data.status !== "LIVE" || !finite(age) || age < 0 || ageMs >= MAX_AGE || !scan
                || !finite(scan.stamp_seconds) || !Array.isArray(scan.ranges)) throw new Error("STALE scan");
            if (![scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max].every(finite)
                || scan.angle_increment === 0 || scan.range_min < 0 || scan.range_max <= scan.range_min
                || !scan.ranges.some(r => finite(r) && r >= scan.range_min && r <= scan.range_max))
                throw new Error("STALE unusable scan");
            const session = data.identity.session, previous = this.last.lidar;
            if (!session) throw new Error("missing scan session");
            if (previous?.session === session && scan.stamp_seconds <= previous.stamp) {
                if (scan.stamp_seconds < previous.stamp) this.state("lidar", "STALE", "Regressing scan timestamp");
                else {
                    const oldAge = previous.ageMs + now - previous.received;
                    this.state("lidar", oldAge >= MAX_AGE ? "STALE" : "LIVE",
                        `Scan ${previous.stamp} · age ${Math.round(oldAge)} ms · unchanged source timestamp · ${previous.orientation} · visualization only`);
                }
                return;
            }
            const rotation = data.orientation_verified === true && finite(data.display_rotation_radians)
                ? data.display_rotation_radians : null;
            const orientation = LIDAR_DISPLAY[this.id].halfTurn
                ? "forward up · operator display setting (180°)"
                : rotation === null ? "robot orientation UNCALIBRATED" : "forward up";
            this.last.lidar = {session, stamp: scan.stamp_seconds, received: now, ageMs, orientation};
            renderScan(this.canvas, scan, rotation, rotation !== null, this.id);
            this.state("lidar", "LIVE");
            this.set("lidar-meta", `Scan ${scan.stamp_seconds} · age ${Math.round(ageMs)} ms · ${scan.ranges.length} measured slots · ${orientation} · visualization only`);
        }
        async status(response, generation, controller, start, timing) {
            const data = await response.json();
            if (!this.current(generation, controller)) return;
            if (!this.identity(data)) throw new Error("wrong status identity");
            const now = this.env.performance.now();
            const timings = timing ? [...timing.entries, ...(timing.observer?.takeRecords() || [])] : [];
            const ageMs = sourceAge(data.controller_age_seconds, data.proxy_preselect_seconds,
                cameraNetworkStart(response, start, now, timings), now);
            const current = data.controller_available === true && finite(data.controller_age_seconds) && finite(ageMs) && ageMs >= 0 && ageMs < 3000;
            this.last.status = {received: now, ageMs: finite(ageMs) ? ageMs : Infinity};
            this.state("robot", data.status === "OFFLINE" ? "OFFLINE" : current && data.status === "LIVE" ? "LIVE" : "STALE");
            this.set("mission", `Mission ${data.mission_available ? data.mission_state : "UNAVAILABLE"} · role ${data.role || "UNASSIGNED"}`);
            this.set("identity", `${this.id.toUpperCase()} · ${data.identity.hostname} · DDS ${data.identity.domain_id}`);
            const m = data.motion;
            this.set("motion", !current || data.status !== "LIVE" ? "Motion telemetry STALE · current controller observation unavailable" : m ? `Bridge reported x ${m.linear_x ?? "—"} / yaw ${m.angular_z ?? "—"} · streaming ${m.streaming === true}` : "Motion telemetry unavailable");
        }
        async poll(kind) {
            if (this.stopped || this.env.document.hidden || this.inflight.has(kind)) return;
            const controller = new this.env.AbortController(), generation = this.generation;
            this.inflight.set(kind, controller);
            const timeout = this.env.setTimeout(() => controller.abort(), 3500), start = this.env.performance.now();
            const timing = {entries: [], observer: null};
            if (this.env.PerformanceObserver) {
                try {
                    timing.observer = new this.env.PerformanceObserver(list => {
                        timing.entries.push(...list.getEntries().filter(e =>
                            e.name.split("?")[0].endsWith(`/dashboard/robots/${this.id}/${kind === "camera" ? "camera-frame" : kind}`)
                            && e.startTime >= start));
                    });
                    timing.observer.observe({type: "resource"});
                } catch (_) { timing.observer?.disconnect(); timing.observer = null; }
            }
            let response;
            try {
                response = await this.env.fetch(`/dashboard/robots/${this.id}/${kind === "camera" ? "camera-frame?detections=1" : kind}`,
                    {method: "GET", cache: "no-store", priority: "high", signal: controller.signal});
                if (!this.current(generation, controller)) return;
                if (!response.ok) {
                    const data = await response.json();
                    if (kind !== "camera" && data.status === "UNVERIFIED"
                        && data.failure_stage === "camera_status_get") {
                        // Keep the last verified observation's original age. This
                        // failure grants no new freshness or sensor-health credit.
                        this.state(kind === "status" ? "robot" : kind, "UNVERIFIED",
                            "Camera source verification unavailable; no new verified observation");
                        return;
                    }
                    throw new Error(/stale/i.test(data.error || "") ? "STALE source" : "source unavailable or isolation unverified");
                }
                await this[kind](response, generation, controller, start, timing);
            } catch (error) {
                if (this.current(generation, controller)) this.state(kind === "status" ? "robot" : kind,
                    /STALE/.test(error.message) ? "STALE" : "OFFLINE", error.message);
                else if (!this.stopped && !this.env.document.hidden && generation === this.generation)
                    this.state(kind === "status" ? "robot" : kind, kind === "status" ? "OFFLINE" : "STALE", "Request deadline expired");
            } finally {
                timing.observer?.disconnect();
                // A rejected header must not leave an unread body overlapping
                // the next refresh of this camera.
                if (kind === "camera" && response?.body && !response.bodyUsed) {
                    try { await response.body.cancel(); } catch (_) { /* Already aborted. */ }
                }
                this.env.clearTimeout(timeout);
                if (this.inflight.get(kind) === controller) this.inflight.delete(kind);
            }
        }
        tick() {
            const now = this.env.performance.now();
            for (const kind of ["camera", "lidar", "status"]) {
                const last = this.last[kind];
                if (!last) continue;
                // A known source/connection failure remains OFFLINE until a
                // verified response returns; an age tick is not a reconnect.
                if (kind === "camera" && this.cameraState === "OFFLINE") continue;
                if (kind === "lidar" && this.lidarState === "OFFLINE") {
                    this.state("lidar", "OFFLINE", "Source or connection unavailable");
                    continue;
                }
                const age = last.ageMs + now - last.received;
                if (age >= (kind === "status" ? 3000 : MAX_AGE)) {
                    this.state(kind === "status" ? "robot" : kind, "STALE", `Last observation age ${Math.round(age)} ms`);
                    if (kind === "status") { this.set("mission", "Mission STALE · role UNASSIGNED"); this.set("motion", "Motion telemetry STALE"); }
                }
            }
        }
        cancel(stop = false) {
            this.generation++; this.stopped = stop;
            for (const controller of this.inflight.values()) controller.abort();
            this.inflight.clear();
            for (const kind of ["camera", "lidar", "robot"]) this.state(kind, "STALE");
            if (stop && this.url) { this.env.URL.revokeObjectURL(this.url); this.url = null; }
        }
    }
    function attach(doc, env) {
        const panels = IDS.map(id => new Panel(id, doc.querySelector(`[data-sensor-robot="${id}"]`), env));
        const timers = [];
        for (const panel of panels) {
            for (const [kind, ms] of [["camera", 200], ["lidar", 250], ["status", 1000]]) {
                timers.push(env.setInterval(() => panel.poll(kind), ms)); panel.poll(kind);
            }
            timers.push(env.setInterval(() => panel.tick(), 100));
        }
        doc.addEventListener("visibilitychange", () => {
            for (const panel of panels) { panel.cancel(); if (!doc.hidden) for (const kind of ["camera", "lidar", "status"]) panel.poll(kind); }
        });
        env.addEventListener("pagehide", () => { timers.forEach(env.clearInterval); panels.forEach(p => p.cancel(true)); });
        return panels;
    }
    const api = {Panel, attach, scanPoints, renderScan, cameraNetworkStart, sourceAge};
    if (typeof module !== "undefined") module.exports = api;
    if (root.document) {
        root.MaydayDualSensors = api;
        root.document.addEventListener("DOMContentLoaded", () => attach(root.document, root));
    }
})(typeof window !== "undefined" ? window : globalThis);
