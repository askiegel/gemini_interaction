"use strict";

/* Shared read-only transport. Command requests pass directly to native fetch. */
(() => {
    const nativeFetch = window.fetch.bind(window);
    const requests = new Map();
    const cadences = new Map([
        ["/dashboard/status", 500],
        ["/dashboard/lidar", 125],
    ]);

    // Keep legacy telemetry from occupying all six HTTP/1 browser slots.
    // Identity-bound camera/LiDAR/audio/lease requests retain their own transport.
    let activeReads = 0;
    const waitingReads = [];
    function pumpReads() {
        while (activeReads < 2 && waitingReads.length) {
            const next = waitingReads.shift();
            if (next.signal.aborted) { next.reject(cancelled()); continue; }
            activeReads++;
            next.resolve(() => { activeReads--; pumpReads(); });
        }
    }
    function readSlot(signal) {
        return new Promise((resolve, reject) => {
            waitingReads.push({resolve, reject, signal}); pumpReads();
        });
    }

    function cancelled() {
        return new DOMException("Telemetry request superseded or hidden", "AbortError");
    }

    function invalidate() {
        for (const state of requests.values()) {
            state.generation += 1;
            if (state.controller) state.controller.abort();
            state.pending = null;
            state.response = null;
        }
    }

    function currentResponse(response, state, generation) {
        const clone = response.clone();
        for (const method of ["json", "text", "arrayBuffer", "blob", "formData"]) {
            const read = clone[method].bind(clone);
            clone[method] = async () => {
                const payload = await read();
                if (document.hidden || generation !== state.generation) throw cancelled();
                return payload;
            };
        }
        return clone;
    }

    async function telemetryFetch(url, options = {}) {
        const method = String(options.method || (url && url.method) || "GET").toUpperCase();
        if (method !== "GET") {
            // Never cache, coalesce, abort, or retry a command, including STOP.
            invalidate();
            try { return await nativeFetch(url, options); }
            finally { invalidate(); }
        }
        if (document.hidden || (options.signal && options.signal.aborted)) throw cancelled();
        const key = typeof url === "string" ? url : url.url;
        const interval = cadences.get(key) || 0;
        let state = requests.get(key);
        if (!state) {
            state = {generation: 0, pending: null, response: null, started: -Infinity};
            requests.set(key, state);
        }
        if (!state.pending && state.response && performance.now() - state.started < interval) {
            return currentResponse(state.response, state, state.generation);
        }
        if (!state.pending) {
            const generation = ++state.generation;
            const controller = new AbortController();
            state.controller = controller;
            state.response = null;
            state.started = performance.now();
            const timeout = window.setTimeout(() => controller.abort(), interval ? 3000 : 30000);
            state.pending = (async () => {
                let release;
                try {
                    release = await readSlot(controller.signal);
                    if (controller.signal.aborted || document.hidden) throw cancelled();
                    const response = await nativeFetch(url, {
                        ...options, cache: "no-store", priority: "low", signal: controller.signal,
                    });
                    // Finish reading before another generation can begin.
                    const body = await response.arrayBuffer();
                    if (document.hidden || generation !== state.generation || controller.signal.aborted) {
                        throw cancelled();
                    }
                    const complete = new Response([204, 205, 304].includes(response.status) ? null : body, {
                        status: response.status, statusText: response.statusText,
                        headers: response.headers,
                    });
                    state.response = interval && response.ok ? complete : null;
                    return complete;
                } finally {
                    if (release) release();
                    window.clearTimeout(timeout);
                    if (generation === state.generation) {
                        state.pending = null;
                        state.controller = null;
                    }
                }
            })();
        }
        // A consumer's cancellation must not abort a coalesced peer request.
        const generation = state.generation;
        const response = await state.pending;
        if (document.hidden || (options.signal && options.signal.aborted)) throw cancelled();
        return currentResponse(response, state, generation);
    }

    function bridgeScanVisible(payload) {
        const telemetry = payload && payload.telemetry;
        return Boolean(payload && payload.ok && telemetry && telemetry.available
            && telemetry.scan && typeof telemetry.age_seconds === "number"
            && Number.isFinite(telemetry.age_seconds)
            && telemetry.age_seconds >= 0 && telemetry.age_seconds <= 0.30);
    }

    function marvinOutcome(result) {
        if (result.state === "SAFE_APPROACH_COMPLETE"
                || result.state === "ARRIVED" && result.target === "marvin") {
            return "MARVIN FOUND — APPROACH COMPLETE";
        }
        if (result.state === "MARVIN_FOUND") {
            return "MARVIN FOUND — approach stopped before calibrated arrival";
        }
        return (result.state || "UNKNOWN") + (result.target === "marvin" && result.target_identified === true
            ? " — Marvin identified earlier; approach incomplete" : "");
    }

    function presentation(status) {
        const runtime = status.runtime || {};
        const missions = status.missions || {};
        const tracking = runtime.tracking || {};
        const robot = status.robot || {};
        const controller = robot.guarded_controller || {};
        let currentState = runtime.state || "UNKNOWN";
        if (runtime.connected === false) currentState = "OFFLINE";
        else if (missions.active && tracking.active !== false) {
            currentState = tracking.state || currentState;
        } else if (!missions.active && currentState === "IDLE"
                && tracking.state === "STOPPED") currentState = "STOPPED";
        const previous = missions.last_mission_result || {};
        const lastMission = previous.mission_id
            ? [previous.mission_id, previous.completed_at || "timestamp unavailable",
                marvinOutcome(previous), previous.reason || "reason unavailable"].join(" · ")
            : "No retained terminal mission result";
        const quarantined = controller.admission_quarantined === true;
        const admission = quarantined ? "QUARANTINED"
            : controller.available !== true || typeof controller.admission_quarantined !== "boolean"
                ? "UNKNOWN" : controller.command_pending ? "COMMAND PENDING" : "NOT QUARANTINED";
        return {currentState, lastMission, quarantined, admission};
    }

    window.MaydayTelemetry = {fetch: telemetryFetch, invalidate, bridgeScanVisible, presentation, marvinOutcome};
    document.addEventListener("visibilitychange", () => { if (document.hidden) invalidate(); });
})();

/* Operator console modules */
"use strict";

/*
 * Mission camera layout and indicators. Presentation only; no command path.
 */

(() => {
    // Layout and existing read-only camera indicators. Mission/robot status is
    // presented by the cooperative controls and robot-specific sensor cards.
    const STATUS_URL = "/dashboard/status";
    const REFRESH_INTERVAL_MS = 500;

    function findCardByHeading(title) {
        return Array.from(
            document.querySelectorAll(".card")
        ).find((card) => {
            const heading = card.querySelector("h2");

            return (
                heading &&
                heading.textContent.trim() === title
            );
        });
    }

    function addCameraIndicators(cameraStage) {
        const leftArrow = document.createElement("div");
        leftArrow.id = "operatorLeftArrow";
        leftArrow.className =
            "operator-steering-arrow left";
        leftArrow.textContent = "←";
        leftArrow.hidden = true;

        const rightArrow = document.createElement("div");
        rightArrow.id = "operatorRightArrow";
        rightArrow.className =
            "operator-steering-arrow right";
        rightArrow.textContent = "→";
        rightArrow.hidden = true;

        const centered = document.createElement("div");
        centered.id = "operatorCentered";
        centered.className =
            "operator-centered-indicator";
        centered.textContent = "● CENTERED";

        cameraStage.append(
            leftArrow,
            rightArrow,
            centered
        );
    }

    function buildLayout() {
        const existingGrid =
            document.querySelector(".dashboard-grid");

        const cameraCard =
            findCardByHeading("Perception");

        if (!existingGrid || !cameraCard) {
            console.error(
                "Operator Console could not locate dashboard cards."
            );
            return false;
        }

        const operatorConsole =
            document.createElement("section");

        operatorConsole.className =
            "operator-console";

        cameraCard.classList.add(
            "operator-camera-card"
        );

        operatorConsole.append(cameraCard);

        existingGrid.insertAdjacentElement(
            "beforebegin",
            operatorConsole
        );

        existingGrid.classList.add(
            "operator-controls-grid"
        );

        const cameraStage =
            cameraCard.querySelector(
                ".camera-stage"
            );

        if (cameraStage) {
            addCameraIndicators(cameraStage);
        }

        return true;
    }

    function stateClass(state, direction) {
        const normalizedState =
            String(state || "").toUpperCase();

        const normalizedDirection =
            String(direction || "").toUpperCase();

        if (
            normalizedState === "STOPPED" ||
            normalizedState === "IDLE"
        ) {
            return "stopped";
        }

        if (
            normalizedDirection === "CENTER" ||
            normalizedState === "CENTERED" ||
            normalizedState === "APPROACHING" ||
            normalizedState === "ARRIVED" ||
            normalizedState ===
                "MAINTAINING_DISTANCE"
        ) {
            return "centered";
        }

        return "active";
    }

    function updateIndicators(tracking) {
        const state =
            tracking.state || "IDLE";

        const direction =
            String(
                tracking.steering_direction || ""
            ).toUpperCase();

        const classification =
            stateClass(state, direction);

        const leftArrow =
            document.getElementById(
                "operatorLeftArrow"
            );

        const rightArrow =
            document.getElementById(
                "operatorRightArrow"
            );

        const centered =
            document.getElementById(
                "operatorCentered"
            );

        if (leftArrow) {
            leftArrow.hidden = direction !== "LEFT";
        }

        if (rightArrow) {
            rightArrow.hidden = direction !== "RIGHT";
        }

        if (centered) {
            centered.classList.toggle(
                "visible",
                classification === "centered"
            );
        }
    }

    function missionControlIsVisible() {
        const page =
            document.getElementById("missionPage");

        return Boolean(
            page
            && !page.hidden
            && page.classList.contains("active")
        );
    }

    async function refreshCameraIndicators() {
        if (!missionControlIsVisible()) return;
        try {
            const response = await window.MaydayTelemetry.fetch(STATUS_URL, {cache: "no-store"});
            if (!response.ok) throw new Error(`Dashboard status returned ${response.status}`);
            const status = await response.json();
            const tracking = status.runtime?.tracking || {};
            const display = window.MaydayTelemetry.presentation(status);
            updateIndicators({...tracking, state: display.currentState,
                steering_direction: status.missions?.active ? tracking.steering_direction : ""});
        } catch (error) {
            if (error.name !== "AbortError") console.error("Camera indicators status error:", error);
        }
    }

    function initialize() {
        if (!buildLayout()) {
            return;
        }

        refreshCameraIndicators();

        window.setInterval(
            refreshCameraIndicators,
            REFRESH_INTERVAL_MS
        );
    }

    if (document.readyState === "loading") {
        document.addEventListener("DOMContentLoaded", initialize, {once: true});
    } else {
        initialize();
    }
})();

/* Mission camera companion: read-only robot-relative LiDAR */
(function () {
    "use strict";
    const LIDAR_URL = "/dashboard/lidar";
    const STATUS_URL = "/dashboard/status";
    // Mirrors voice_relay/lidar_sectors.py: raw lidar_link angles require
    // +90 degrees to become robot bearings (0 forward, positive left).
    const SCAN_TO_ROBOT_ROTATION_RADIANS = Math.PI / 2;
    // Visualization-only mirror of production front sector [-20, +20).
    const FRONT_SECTOR_HALF_RADIANS = 20 * Math.PI / 180;
    let scanRequestInFlight = false;
    let safetyRequestInFlight = false;
    let frontState = "UNKNOWN";

    function byId(id) { return document.getElementById(id); }
    function setText(id, value) {
        const node = byId(id);
        if (node) node.textContent = value;
    }
    function visible() {
        const page = byId("missionPage");
        return Boolean(page && !page.hidden && page.classList.contains("active"));
    }
    function clear(message, state) {
        const canvas = byId("missionLidarCanvas");
        if (canvas) {
            const context = canvas.getContext("2d");
            context.fillStyle = "#020617";
            context.fillRect(0, 0, canvas.width, canvas.height);
        }
        const overlay = byId("missionLidarMessage");
        if (overlay) {
            overlay.textContent = message;
            overlay.hidden = false;
        }
        setText("missionLidarState", state || "Unavailable");
    }
    function robotRelativePoint(centerX, centerY, bearing, range, scale) {
        return {
            // Positive robot bearings are left, so screen X decreases.
            x: centerX - Math.sin(bearing) * range * scale,
            y: centerY - Math.cos(bearing) * range * scale,
        };
    }
    function draw(scan, frontState) {
        const canvas = byId("missionLidarCanvas");
        if (!canvas) return;
        const context = canvas.getContext("2d");
        const width = canvas.width;
        const height = canvas.height;
        const centerX = width / 2;
        const centerY = height / 2;
        const scale = Math.min(width, height) / 10;
        context.fillStyle = "#020617";
        context.fillRect(0, 0, width, height);

        context.fillStyle = frontState === "CLEAR"
            ? "rgba(34,197,94,.15)"
            : "rgba(239,68,68,.20)";
        context.beginPath();
        context.moveTo(centerX, centerY);
        context.arc(
            centerX,
            centerY,
            4 * scale,
            -Math.PI / 2 - FRONT_SECTOR_HALF_RADIANS,
            -Math.PI / 2 + FRONT_SECTOR_HALF_RADIANS
        );
        context.closePath();
        context.fill();

        context.strokeStyle = "rgba(148,163,184,.3)";
        for (let meters = 1; meters <= 4; meters += 1) {
            context.beginPath();
            context.arc(centerX, centerY, meters * scale, 0, Math.PI * 2);
            context.stroke();
        }
        context.fillStyle = "#e2e8f0";
        context.textAlign = "center";
        context.fillText("FORWARD ↑", centerX, 18);

        let rawAngle = Number(scan.angle_min);
        const increment = Number(scan.angle_increment);
        const minimum = Number(scan.range_min);
        const maximum = Math.min(Number(scan.range_max), 4);
        context.fillStyle = "#38bdf8";
        (scan.ranges || []).forEach(function (raw) {
            const range = Number(raw);
            if (raw !== null && Number.isFinite(range)
                && range >= minimum && range <= maximum) {
                const robotBearing = (
                    rawAngle + SCAN_TO_ROBOT_ROTATION_RADIANS
                );
                const point = robotRelativePoint(
                    centerX, centerY, robotBearing, range, scale
                );
                context.fillRect(point.x - 1.5, point.y - 1.5, 3, 3);
            }
            rawAngle += increment;
        });
        context.fillStyle = "#f59e0b";
        context.beginPath();
        context.moveTo(centerX, centerY - 14);
        context.lineTo(centerX + 11, centerY + 11);
        context.lineTo(centerX - 11, centerY + 11);
        context.closePath();
        context.fill();
    }
    async function refreshSafety() {
        if (!visible() || safetyRequestInFlight) return;
        safetyRequestInFlight = true;
        try {
            const response = await window.MaydayTelemetry.fetch(STATUS_URL, {cache: "no-store"});
            const status = await response.json();
            const lidar = (status.runtime || {}).lidar || {};
            setText("missionLidarSession", lidar.producer_session || "—");
            setText("missionLidarSequence", String(lidar.acquisition_sequence ?? "—"));
            setText("missionLidarReason", lidar.reason || "unavailable");
            setText("missionLidarFront", lidar.front_state || "UNKNOWN");
            const age = Number(lidar.effective_age_seconds);
            setText("missionLidarAge", Number.isFinite(age) ? age.toFixed(3) + " s" : "—");
            const fresh = response.ok
                && lidar.running === true && lidar.available === true
                && lidar.valid === true && lidar.reason === "fresh";
            frontState = fresh ? lidar.front_state : "UNKNOWN";
            setText("missionCognitiveLidarState", fresh ? "Fresh" : (lidar.reason || "Unavailable"));
        } catch (error) {
            if (error.name !== "AbortError") setText("missionCognitiveLidarState", "Unavailable");
        } finally {
            safetyRequestInFlight = false;
        }
    }
    async function refreshScan() {
        if (!visible() || scanRequestInFlight) return;
        scanRequestInFlight = true;
        try {
            const response = await window.MaydayTelemetry.fetch(LIDAR_URL, {cache: "no-store"});
            const scanPayload = await response.json();
            if (!response.ok || !window.MaydayTelemetry.bridgeScanVisible(scanPayload)) {
                clear("Bridge scan is stale or unavailable.", "Bridge stale / unavailable");
                return;
            }
            draw(scanPayload.telemetry.scan, frontState);
            setText("missionBridgeLidarAge", Number(scanPayload.telemetry.age_seconds).toFixed(3) + " s");
            setText("missionLidarState", "Bridge scan fresh");
            const overlay = byId("missionLidarMessage");
            if (overlay) overlay.hidden = true;
        } catch (error) {
            if (error.name !== "AbortError") clear("Bridge LiDAR unavailable: " + error.message, "Unavailable");
        } finally {
            scanRequestInFlight = false;
        }
    }
    function initialize() {
        if (!byId("missionLidarCanvas")) return;
        clear("Waiting for fresh LiDAR telemetry.", "Unavailable");
        refreshSafety();
        refreshScan();
        window.setInterval(refreshSafety, 500);
        window.setInterval(refreshScan, 125);
    }
    if (document.readyState === "loading") {
        document.addEventListener("DOMContentLoaded", initialize);
    } else {
        initialize();
    }
})();

/* =========================================================
 * Operator Console v3 page navigation
 * ========================================================= */

(() => {
    function activateConsolePage(pageId, remember = true) {
        const pages = document.querySelectorAll(".console-page");
        const buttons = document.querySelectorAll("[data-console-page]");
        const target = document.getElementById(pageId);

        if (!target) {
            return;
        }

        pages.forEach((page) => {
            const selected = page === target;
            page.hidden = !selected;
            page.classList.toggle("active", selected);
        });

        buttons.forEach((button) => {
            const selected = button.dataset.consolePage === pageId;
            button.classList.toggle("active", selected);
            button.setAttribute("aria-selected", selected ? "true" : "false");
        });

        if (remember) {
            try {
                window.sessionStorage.setItem("miniPupperConsolePage", pageId);
            }
            catch (error) {
                // Navigation remains functional without session storage.
            }
        }

        window.scrollTo({top: 0, behavior: "smooth"});
    }

    function initializeConsoleNavigation() {
        const buttons = document.querySelectorAll("[data-console-page]");

        buttons.forEach((button) => {
            button.addEventListener("click", () => {
                activateConsolePage(button.dataset.consolePage);
            });
        });

        let initialPage = "missionPage";

        try {
            const savedPage = window.sessionStorage.getItem("miniPupperConsolePage");
            if (savedPage && document.getElementById(savedPage)) {
                initialPage = savedPage;
            }
        }
        catch (error) {
            initialPage = "missionPage";
        }

        activateConsolePage(initialPage, false);
    }

    if (document.readyState === "loading") {
        document.addEventListener("DOMContentLoaded", initializeConsoleNavigation);
    }
    else {
        initializeConsoleNavigation();
    }
})();

/* Operator Console v4 mission history */
(function () {
    var HISTORY_URL = "/dashboard/mission-history";
    var missions = [];
    var selectedMissionId = null;
    var timer = null;

    function byId(id) { return document.getElementById(id); }
    function text(value) { return value == null || value === "" ? "—" : String(value); }
    function escapeHtml(value) { return text(value).replace(/[&<>"']/g, function (character) { return {"&":"&amp;","<":"&lt;",">":"&gt;","\"":"&quot;","'":"&#039;"}[character]; }); }
    function formatTimestamp(value) { if (!value) return "—"; var date = new Date(value); return isNaN(date.getTime()) ? value : date.toLocaleString(); }
    function duration(mission) { if (!mission.started_at || !mission.completed_at) return "—"; var start = new Date(mission.started_at); var end = new Date(mission.completed_at); var seconds = (end - start) / 1000; return isFinite(seconds) && seconds >= 0 ? seconds.toFixed(1) + " s" : "—"; }
    function missionLabel(mission) { return text(mission.mission_type) + (mission.target ? " — " + mission.target : ""); }

    function filteredMissions() {
        var search = (byId("missionHistorySearch").value || "").toLowerCase().trim();
        var status = byId("missionHistoryFilter").value;
        return missions.filter(function (mission) {
            if (status !== "ALL" && mission.status !== status) return false;
            if (!search) return true;
            return [mission.mission_type, mission.target, mission.speech, mission.status, mission.source, mission.mission_id].join(" ").toLowerCase().indexOf(search) !== -1;
        });
    }

    function renderDetail(mission) {
        var detail = byId("missionHistoryDetail");
        if (!mission) { detail.className = "mission-history-empty"; detail.textContent = "Select a mission to inspect its details."; return; }
        detail.className = "mission-history-detail";
        detail.innerHTML = '<div class="mission-history-speech">' + escapeHtml(mission.speech || "No speech recorded.") + '</div>' +
            '<div class="mission-history-detail-grid">' +
            field("Mission", missionLabel(mission)) + field("Status", mission.status) +
            field("Mission ID", mission.mission_id) + field("Source", mission.source) +
            field("Created", formatTimestamp(mission.created_at)) + field("Started", formatTimestamp(mission.started_at)) +
            field("Completed", formatTimestamp(mission.completed_at)) + field("Duration", duration(mission)) +
            field("Priority", mission.priority) + field("Target", mission.target || "None") +
            '</div><a href="/dashboard/runtime-details" target="_blank" rel="noopener">Open retained runtime diagnostics</a>';
    }

    function field(label, value) { return '<div class="mission-history-detail-field"><span>' + escapeHtml(label) + '</span><strong>' + escapeHtml(value) + '</strong></div>'; }

    function render() {
        var list = byId("missionHistoryList");
        var visible = filteredMissions();
        byId("missionHistorySummary").textContent = visible.length + " shown of " + missions.length + " recorded missions.";
        if (!visible.length) { list.innerHTML = '<div class="mission-history-empty">No missions match the current filters.</div>'; renderDetail(null); return; }
        if (!selectedMissionId || !visible.some(function (mission) { return mission.mission_id === selectedMissionId; })) selectedMissionId = visible[0].mission_id;
        list.innerHTML = visible.map(function (mission) {
            var selected = mission.mission_id === selectedMissionId ? " selected" : "";
            return '<button type="button" class="mission-history-item status-' + escapeHtml(String(mission.status || "unknown").toLowerCase()) + selected + '" data-mission-id="' + escapeHtml(mission.mission_id) + '">' +
                '<div class="mission-history-item-top"><span class="mission-history-item-title">' + escapeHtml(missionLabel(mission)) + '</span><span class="mission-history-badge">' + escapeHtml(mission.status) + '</span></div>' +
                '<div class="mission-history-item-meta">' + escapeHtml(formatTimestamp(mission.created_at)) + ' · ' + escapeHtml(duration(mission)) + '</div></button>';
        }).join("");
        Array.prototype.forEach.call(list.querySelectorAll("[data-mission-id]"), function (button) {
            button.addEventListener("click", function () { selectedMissionId = button.getAttribute("data-mission-id"); render(); });
        });
        renderDetail(visible.filter(function (mission) { return mission.mission_id === selectedMissionId; })[0]);
    }

    function missionHistoryIsVisible() {
        var page = byId("historyPage");

        return Boolean(
            page
            && !page.hidden
            && page.classList.contains("active")
        );
    }

    async function refresh() {
        if (!missionHistoryIsVisible()) return;

        var pill = byId("missionHistoryStatusPill");
        var message = byId("missionHistoryMessage");
        try {
            var response = await window.MaydayTelemetry.fetch(HISTORY_URL, {cache: "no-store"});
            var payload = await response.json();
            if (!response.ok || payload.ok === false) throw new Error(payload.error || "Mission history request failed.");
            missions = Array.isArray(payload.missions) ? payload.missions : [];
            pill.textContent = missions.length ? missions.length + " missions recorded" : "No missions recorded";
            pill.className = "console-status-pill ready";
            message.hidden = true;
            render();
        } catch (error) {
            if (error.name === "AbortError") return;
            pill.textContent = "History offline";
            pill.className = "console-status-pill error";
            message.textContent = error.message;
            message.hidden = false;
        }
    }

    function initialize() {
        if (!byId("historyPage")) return;
        byId("refreshMissionHistoryButton").addEventListener("click", refresh);
        byId("missionHistorySearch").addEventListener("input", render);
        byId("missionHistoryFilter").addEventListener("change", render);
        refresh();
        // History is loaded on opening this page or explicit refresh only.
        new MutationObserver(function () { if (missionHistoryIsVisible()) refresh(); })
            .observe(byId("historyPage"), {attributes: true, attributeFilter: ["class", "hidden"]});
    }
    if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", initialize, {once: true}); else initialize();
})();


