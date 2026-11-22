"use strict";

/* Diagnostic only. All requests here are read-only; no detector or motion API. */
(() => {
    const MAX_AGE_MS = 500;
    const MAX_FRAME_DELTA_NS = 250000000n;
    const number = value => typeof value === "number" && Number.isFinite(value);
    function stamp(value) {
        return typeof value === "string" && /^\d+$/.test(value) ? BigInt(value) : null;
    }
    function geometry(tracker, frame, now, width, height) {
        if (!tracker || !frame || !["runtime_opencv_marvin", "runtime_apriltag_marvin"].includes(tracker.source)
                || tracker.diagnostic_only !== true || !number(tracker.age_ms)
                || !number(tracker.receivedAt) || tracker.age_ms < 0
                || now < tracker.receivedAt
                || tracker.age_ms + now - tracker.receivedAt >= MAX_AGE_MS
                || !number(frame.advancedAt) || now < frame.advancedAt
                || now - frame.advancedAt >= MAX_AGE_MS
                || !number(tracker.quality) || tracker.quality < 0.8 || tracker.quality > 1
                || frame.width !== tracker.image_width || frame.height !== tracker.image_height
                || !number(frame.width) || !number(frame.height)
                || frame.width <= 0 || frame.height <= 0 || width <= 0 || height <= 0) return null;
        const source = stamp(tracker.source_frame_stamp_ns);
        const camera = stamp(frame.stamp);
        if (source === null || camera === null
                || camera < source || camera - source > MAX_FRAME_DELTA_NS) return null;
        const b = tracker.bbox;
        if (!b || ![b.x1, b.y1, b.x2, b.y2].every(number)
                || !(0 <= b.x1 && b.x1 < b.x2 && b.x2 <= frame.width
                && 0 <= b.y1 && b.y1 < b.y2 && b.y2 <= frame.height)) return null;
        if (tracker.source === "runtime_apriltag_marvin" && (tracker.marker_id !== 0
                || tracker.family !== "36h11" || !number(tracker.center_x) || !number(tracker.center_y) || !Array.isArray(tracker.corners) || tracker.corners.length !== 4
                || !tracker.corners.every(p => Array.isArray(p) && p.length === 2 && p.every(number)
                    && p[0] > 0 && p[0] < frame.width && p[1] > 0 && p[1] < frame.height))) return null;
        // Match object-fit: contain, including any letterboxing.
        const scale = Math.min(width / frame.width, height / frame.height);
        const corners = tracker.source === "runtime_apriltag_marvin" ? tracker.corners.map(p => [
            (width - frame.width * scale) / 2 + p[0] * scale,
            (height - frame.height * scale) / 2 + p[1] * scale]) : null;
        return {corners, x: (width - frame.width * scale) / 2 + b.x1 * scale,
            y: (height - frame.height * scale) / 2 + b.y1 * scale,
            width: (b.x2 - b.x1) * scale, height: (b.y2 - b.y1) * scale};
    }

    let available = false, image, canvas, tracker = null, frame = null;
    let frameBusy = false, trackingBusy = false, imageURL = null, generation = 0;
    let lastStamp = null, advancedAt = -Infinity;
    function render() {
        if (!canvas || !image) return;
        const rect = image.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;
        canvas.width = Math.round(rect.width * dpr);
        canvas.height = Math.round(rect.height * dpr);
        const ctx = canvas.getContext("2d");
        ctx.scale(dpr, dpr);
        const box = available && !document.hidden && image.complete
            ? geometry(tracker, frame, performance.now(), rect.width, rect.height) : null;
        canvas.dataset.tracking = box ? "current" : "hidden";
        const status = document.getElementById("apriltagStatus");
        if (status) status.textContent = box && box.corners
            ? "APRILTAG 0 DETECTED · center " + tracker.center_x.toFixed(1) + ", " + tracker.center_y.toFixed(1)
                + (number(tracker.estimated_distance_m) ? " · distance " + tracker.estimated_distance_m.toFixed(2) + " m" : " · distance unverified")
            : "AprilTag not detected / searching";
        if (!box) return;
        ctx.strokeStyle = "#00D95F";
        ctx.lineWidth = 2.5;
        ctx.setLineDash([8, 5]);
        if (box.corners) {
            ctx.setLineDash([]);
            ctx.beginPath();
            ctx.moveTo(...box.corners[0]);
            box.corners.slice(1).forEach(p => ctx.lineTo(...p));
            ctx.closePath(); ctx.stroke();
        } else ctx.strokeRect(box.x, box.y, box.width, box.height);
        ctx.setLineDash([]);
        ctx.font = "bold 14px sans-serif";
        const labelY = Math.max(19, box.y);
        ctx.fillStyle = "rgba(0, 30, 12, 0.9)";
        ctx.fillRect(box.x, labelY - 19, box.corners ? 165 : 64, 19);
        ctx.fillStyle = "#00D95F";
        ctx.fillText(box.corners ? "APRILTAG 0 DETECTED" : "Marvin", box.x + 5, labelY - 4);
    }
    function clear() { tracker = null; frame = null; render(); }
    window.MaydayMarvinCamera = {
        setAvailable(value) {
            if (available === value) return;
            available = value === true;
            generation++;
            if (!available) clear();
            else { updateFrame(); updateTracking(); }
        },
    };
    // Pure geometry/freshness contract shared by offline fixtures.
    window.MaydayMarvinOverlay = {geometry};

    async function updateTracking() {
        if (!available || document.hidden || trackingBusy) return;
        trackingBusy = true;
        const current = generation, started = performance.now();
        const controller = new AbortController();
        const timeout = window.setTimeout(() => controller.abort(), 750);
        try {
            const response = await fetch("/dashboard/marvin-tracking", {cache: "no-store", signal: controller.signal});
            if (!response.ok) throw new Error("Tracking unavailable");
            const data = await response.json();
            if (current !== generation || controller.signal.aborted) return;
            tracker = data.tracker ? {...data.tracker, receivedAt: started} : null;
        } catch (_) { if (current === generation) tracker = null; }
        finally { window.clearTimeout(timeout); trackingBusy = false; render(); }
    }
    async function updateFrame() {
        if (!available || !image || document.hidden || frameBusy) return;
        frameBusy = true;
        const current = generation, started = performance.now();
        const controller = new AbortController();
        const timeout = window.setTimeout(() => controller.abort(), 1000);
        let nextURL = null;
        try {
            const response = await fetch("/dashboard/camera-frame", {cache: "no-store", signal: controller.signal});
            if (!response.ok) throw new Error("Camera unavailable");
            const sec = response.headers.get("X-Mayday-Source-Stamp-Sec");
            const ns = response.headers.get("X-Mayday-Source-Stamp-Nanosec");
            const source = sec && ns && /^\d+$/.test(sec) && /^\d{1,9}$/.test(ns)
                ? String(BigInt(sec) * 1000000000n + BigInt(ns)) : null;
            const blob = await response.blob();
            nextURL = URL.createObjectURL(blob);
            const decoded = new Image();
            decoded.src = nextURL;
            await decoded.decode();
            if (current !== generation || controller.signal.aborted || !available) return;
            if (source !== null && (lastStamp === null || BigInt(source) > BigInt(lastStamp))) {
                lastStamp = source; advancedAt = started;
            }
            // Repeated cached frames never refresh the freeze expiry.
            frame = {stamp: source === lastStamp ? source : null, advancedAt,
                width: decoded.naturalWidth, height: decoded.naturalHeight};
            image.src = nextURL;
            if (imageURL) URL.revokeObjectURL(imageURL);
            imageURL = nextURL; nextURL = null;
        } catch (_) { if (current === generation) frame = null; }
        finally {
            if (nextURL) URL.revokeObjectURL(nextURL);
            window.clearTimeout(timeout); frameBusy = false; render();
        }
    }
    document.addEventListener("DOMContentLoaded", () => {
        image = document.getElementById("cameraImage");
        if (!image) return;
        canvas = document.createElement("canvas");
        canvas.id = "marvinTrackingOverlay";
        canvas.setAttribute("aria-label", "Current OpenCV Marvin tracking; diagnostic only");
        Object.assign(canvas.style, {position: "absolute", inset: "0", width: "100%",
            height: "100%", pointerEvents: "none", zIndex: "4"});
        image.parentElement.appendChild(canvas);
        image.addEventListener("error", () => { frame = null; render(); });
        image.addEventListener("load", render);
        new ResizeObserver(render).observe(image);
        document.addEventListener("visibilitychange", () => {
            generation++; clear();
            if (!document.hidden) { updateFrame(); updateTracking(); }
        });
        window.setInterval(updateFrame, 200);
        window.setInterval(updateTracking, 200);
        window.setInterval(render, 50);
    });
})();
