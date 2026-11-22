"use strict";

/* Diagnostic only. All requests here are read-only; no detector or motion API. */
(() => {
    const MAX_AGE_MS = 500;
    const MAX_FRAME_DELTA_NS = 500000000n;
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

    function jackieGeometry(tracker, frame, now, width, height) {
        if (!tracker || !frame || tracker.robot_id !== "jackie" || frame.robot_id !== "jackie"
                || tracker.domain_id !== 43 || frame.domain_id !== 43
                || tracker.source !== "runtime_apriltag_marvin"
                || tracker.quality_kind !== "dictionary_decode_acceptance_not_probability"
                || !tracker.camera_session || tracker.camera_session !== frame.camera_session
                || !tracker.publisher_gid || tracker.publisher_gid !== frame.publisher_gid
                || tracker.source_frame_stamp_ns !== frame.stamp) return null;
        return geometry(tracker, frame, now, width, height);
    }

    // Passive display evidence travels with the exact JPEG in one response.
    // Mission telemetry remains available separately; it never gates this path.
    function passiveBoxes(data, frame, robot, now, width, height) {
        if (!data || !frame || data.mode !== "passive" || data.reason !== "observed"
                || data.robot_id !== robot || frame.robot_id !== robot
                || data.domain_id !== String(frame.domain_id)
                || frame.domain_id !== (robot === "mayday" ? 42 : 43)
                || !data.camera_session || data.camera_session !== frame.camera_session
                || !data.publisher_gid || data.publisher_gid !== frame.publisher_gid
                || stamp(data.source_frame_stamp_ns) === null || data.source_frame_stamp_ns !== frame.stamp
                || data.image_width !== frame.width || data.image_height !== frame.height
                || ![frame.width, frame.height, frame.advancedAt, now, width, height].every(number)
                || Math.min(frame.width, frame.height, width, height) <= 0
                || now < frame.advancedAt || now - frame.advancedAt >= MAX_AGE_MS) return null;
        const scale = Math.min(width / frame.width, height / frame.height);
        function box(b, label, kind) {
            if (!b || ![b.x1, b.y1, b.x2, b.y2].every(number)
                    || !(0 <= b.x1 && b.x1 < b.x2 && b.x2 <= frame.width
                    && 0 <= b.y1 && b.y1 < b.y2 && b.y2 <= frame.height)) return null;
            return {x: (width - frame.width * scale) / 2 + b.x1 * scale,
                y: (height - frame.height * scale) / 2 + b.y1 * scale,
                width: (b.x2 - b.x1) * scale, height: (b.y2 - b.y1) * scale, label, kind};
        }
        const boxes = [], tag = data.apriltag;
        if (tag?.valid === true && tag.decode_completed === true && tag.family === "36h11"
                && tag.marker_id === 0 && tag.quality?.decoded === true
                && Array.isArray(tag.corners) && tag.corners.length === 4
                && tag.corners.every(p => Array.isArray(p) && p.length === 2 && p.every(number)
                    && p[0] > 0 && p[0] < frame.width && p[1] > 0 && p[1] < frame.height)) {
            const b = box(tag.bbox, "AprilTag 36h11 · ID 0", "apriltag");
            if (b) boxes.push(b);
        }
        for (const item of Array.isArray(data.yolo) ? data.yolo.slice(0, 24) : []) {
            if (item.image_width !== frame.width || item.image_height !== frame.height
                    || typeof item.label !== "string" || !item.label.trim()
                    || !number(item.confidence) || item.confidence < 0 || item.confidence > 1) continue;
            const b = box(item, `YOLO ${item.label.slice(0, 80)} ${(item.confidence * 100).toFixed(0)}%`, "yolo");
            if (b) boxes.push(b);
        }
        return boxes;
    }

    function createOverlay(robot, imageId, statusId) {
        let available = false, image, canvas, tracker = null, frame = null, passive = null;
        let frameBusy = false, trackingBusy = false, imageURL = null, generation = 0;
        let lastStamp = null, advancedAt = -Infinity;
        // Jackie receives the exact already-captured JPEG with its observation.
        // Live camera polling continues; a matched image is shown only for the
        // remainder of its original 500 ms lifetime, then the latest live image.
        let live = null, paired = null, displayed = null, pending = null, presentation = 0;
        const ownedURLs = new Set();
        let overlayDiagnostic = {reason: "awaiting_camera"};
        function traceOverlay(reason, detail = {}) {
            if (robot !== "jackie") return;
            const changed = overlayDiagnostic.reason !== reason;
            overlayDiagnostic = {...overlayDiagnostic, ...detail, reason};
            if (["pair_metadata_rejected", "evidence_expired", "geometry_or_detection_rejected",
                    "image_decode_or_geometry_failed", "response_superseded_or_aborted", "tracking_request_or_decode_failed"].includes(reason))
                overlayDiagnostic.last_rejection = reason;
            if (canvas) canvas.dataset.overlayReason = reason;
            if (changed) window.console?.debug?.("[jackie-overlay]", JSON.stringify(overlayDiagnostic));
        }
        function fresh(sample) {
            return sample && number(sample.frame.advancedAt)
                && performance.now() >= sample.frame.advancedAt
                && performance.now() - sample.frame.advancedAt < MAX_AGE_MS;
        }
        function sameSource(a, b) {
            return a && b && a.robot_id === "jackie" && b.robot_id === "jackie"
                && a.domain_id === 43 && b.domain_id === 43
                && a.camera_session && a.camera_session === b.camera_session
                && a.publisher_gid && a.publisher_gid === b.publisher_gid;
        }
        function releaseURLs() {
            for (const url of ownedURLs) {
                if (![live, displayed, pending].some(sample => sample?.url === url)) {
                    URL.revokeObjectURL(url); ownedURLs.delete(url);
                }
            }
        }
        function selectedFrame() {
            return fresh(paired) && available && sameSource(paired.frame, live?.frame) ? paired : live;
        }
        async function presentJackie() {
            if (robot !== "jackie" || !image || !live || !available || document.hidden) return;
            const selected = selectedFrame();
            if (displayed === selected && !pending) { render(); return; }
            if (pending === selected) return;
            const version = ++presentation;
            traceOverlay("image_decoding", {selected_stamp: selected.frame.stamp, selected_kind: selected === paired ? "paired" : "live"});
            pending = selected; frame = null; tracker = null; render();
            image.src = selected.url; image.style.display = "block";
            try {
                await image.decode();
                if (version !== presentation || !available || document.hidden || selectedFrame() !== selected) return;
                if (image.naturalWidth !== selected.frame.width || image.naturalHeight !== selected.frame.height)
                    throw new Error("Matched image geometry changed");
                displayed = selected; frame = selected.frame; tracker = selected.tracker || null;
            } catch (error) {
                if (version === presentation) {
                    traceOverlay("image_decode_or_geometry_failed", {error_type: error?.name || "Error"});
                    frame = null; tracker = null; displayed = null; paired = null;
                }
            } finally {
                if (version === presentation) {
                    pending = null;
                    if (available && !document.hidden && selectedFrame() !== selected) presentJackie();
                }
                releaseURLs(); render();
            }
        }
        async function acceptPair(data, started) {
            const f = data.frame, evidence = data.tracker || data.detection;
            if (!f || !evidence || data.robot_id !== "jackie" || typeof data.mission_id !== "string"
                    || !sameSource(f, evidence) || !sameSource(f, live?.frame)
                    || stamp(f.source_frame_stamp_ns) === null || f.source_frame_stamp_ns !== evidence.source_frame_stamp_ns
                    || f.image_width !== evidence.image_width || f.image_height !== evidence.image_height
                    || f.content_type !== "image/jpeg" || typeof f.jpeg_base64 !== "string"
                    || !/^[A-Za-z0-9+/]+={0,2}$/.test(f.jpeg_base64) || f.jpeg_base64.length > 2796204
                    || !number(f.age_ms) || !number(evidence.age_ms) || f.age_ms < 0 || evidence.age_ms < 0) {
                traceOverlay("pair_metadata_rejected", {
                    pair_present: Boolean(f), evidence_present: Boolean(evidence),
                    payload_robot_valid: data.robot_id === "jackie", mission_id_present: typeof data.mission_id === "string",
                    pair_evidence_same_source: Boolean(sameSource(f, evidence)), pair_camera_same_source: Boolean(sameSource(f, live?.frame)),
                    pair_stamp_matches: Boolean(f && evidence && f.source_frame_stamp_ns === evidence.source_frame_stamp_ns),
                    pair_geometry_matches: Boolean(f && evidence && f.image_width === evidence.image_width && f.image_height === evidence.image_height),
                    jpeg_present: Boolean(f && typeof f.jpeg_base64 === "string" && f.jpeg_base64.length),
                    jpeg_type_valid: f?.content_type === "image/jpeg"});
                paired = null; tracker = null; await presentJackie(); return;
            }
            const t = data.tracker ? {...data.tracker, receivedAt: started} : null;
            const negative = !t && evidence.status === "not_detected" && evidence.family === "36h11" && evidence.marker_id === 0;
            const meta = {robot_id: "jackie", domain_id: 43, camera_session: f.camera_session,
                publisher_gid: f.publisher_gid, stamp: f.source_frame_stamp_ns,
                advancedAt: started - Math.max(f.age_ms, evidence.age_ms), width: f.image_width, height: f.image_height};
            if (!fresh({frame: meta}) || (t && !jackieGeometry(t, meta, performance.now(), meta.width, meta.height)) || (!t && !negative)) {
                traceOverlay(!fresh({frame: meta}) ? "evidence_expired" : "geometry_or_detection_rejected", {
                    effective_age_ms: performance.now() - meta.advancedAt,
                    exact_stamp_matches: !t || t.source_frame_stamp_ns === meta.stamp,
                    negative_verified: negative});
                paired = null; tracker = null; await presentJackie(); return;
            }
            traceOverlay(negative ? "negative_pair_accepted" : "positive_pair_accepted", {
                effective_age_ms: performance.now() - meta.advancedAt, pair_source_stamp: meta.stamp});
            // Reject out-of-order detection replies within the same camera session.
            if (paired && sameSource(paired.frame, meta) && stamp(meta.stamp) < stamp(paired.frame.stamp)) return;
            if (paired && paired.frame.stamp === meta.stamp) {
                // Re-polling cannot rejuvenate either source or decode receipt.
                paired.frame.advancedAt = Math.min(paired.frame.advancedAt, meta.advancedAt);
                if (paired.tracker && t) paired.tracker.receivedAt = Math.min(paired.tracker.receivedAt, t.receivedAt);
            } else paired = {url: "data:image/jpeg;base64," + f.jpeg_base64, frame: meta, tracker: t, negative};
            await presentJackie();
        }
        function render() {
            if (robot === "jackie" && paired && !fresh(paired)) {
                traceOverlay("evidence_expired", {effective_age_ms: performance.now() - paired.frame.advancedAt});
                paired = null; tracker = null;
                if (displayed && displayed !== live) { frame = null; presentJackie(); }
            }
            if (!canvas || !image) return;
            const rect = image.getBoundingClientRect();
            const dpr = window.devicePixelRatio || 1;
            canvas.width = Math.round(rect.width * dpr);
            canvas.height = Math.round(rect.height * dpr);
            const ctx = canvas.getContext("2d");
            ctx.scale(dpr, dpr);
            if (window.MaydayDualSensors) {
                const boxes = available && !document.hidden && image.complete
                    && frame?.url === image.src && image.naturalWidth === frame.width && image.naturalHeight === frame.height
                    ? passiveBoxes(passive, frame, robot, performance.now(), rect.width, rect.height) : null;
                const tag = boxes?.find(b => b.kind === "apriltag");
                const negative = boxes && passive?.apriltag?.valid === false
                    && passive.apriltag.decode_completed === true && passive.apriltag.reason === "apriltag_id0_absent";
                const status = document.getElementById(statusId);
                if (status) status.textContent = tag ? "AprilTag 36h11 · ID 0 DETECTED · dictionary decode verified (not probability/confidence)"
                    : negative ? "AprilTag 36h11 · ID 0 not detected (verified frame)" : "No matching overlay evidence";
                canvas.dataset.tracking = boxes?.length ? "current" : "hidden";
                canvas.dataset.overlayReason = tag ? "passive_box_drawn" : negative ? "passive_negative_detection"
                    : passive?.reason || "passive_evidence_missing_or_expired";
                for (const b of boxes || []) {
                    ctx.strokeStyle = b.kind === "apriltag" ? "#00D95F" : "#38BDF8";
                    ctx.lineWidth = 2.5; ctx.setLineDash([]); ctx.strokeRect(b.x, b.y, b.width, b.height);
                    ctx.font = "bold 14px sans-serif";
                    const y = Math.max(19, b.y);
                    ctx.fillStyle = "rgba(0, 20, 12, 0.9)";
                    ctx.fillRect(b.x, y - 19, ctx.measureText(b.label).width + 10, 19);
                    ctx.fillStyle = ctx.strokeStyle; ctx.fillText(b.label, b.x + 5, y - 4);
                }
                return;
            }
            const box = available && !document.hidden && image.complete
                ? (robot === "jackie" ? jackieGeometry : geometry)(tracker, frame, performance.now(), rect.width, rect.height) : null;
            canvas.dataset.tracking = box ? "current" : "hidden";
            if (robot === "jackie") {
                Object.assign(overlayDiagnostic, {
                    camera_available: available, page_hidden: document.hidden, image_complete: image.complete,
                    box_visible: Boolean(box), tracker_present: Boolean(tracker),
                    displayed_source_stamp: frame?.stamp || null, tracker_source_stamp: tracker?.source_frame_stamp_ns || null,
                    camera_session: frame?.camera_session || null, publisher_gid: frame?.publisher_gid || null,
                    displayed_age_ms: frame ? performance.now() - frame.advancedAt : null,
                    tracker_age_ms: tracker ? tracker.age_ms + performance.now() - tracker.receivedAt : null,
                    canvas_width: canvas.width, canvas_height: canvas.height});
                if (box) traceOverlay("box_drawn");
                else if (available && displayed?.negative && displayed === selectedFrame() && fresh(displayed))
                    traceOverlay("negative_detection_displayed");
            }
            if (robot === "jackie" && frame && displayed) {
                if (image.dataset) {
                    image.dataset.sourceFrameStampNs = frame.stamp;
                    image.dataset.cameraSession = frame.camera_session;
                    image.dataset.publisherGid = frame.publisher_gid;
                }
                const meta = image.closest?.("[data-sensor-robot]")?.querySelector('[data-sensor="camera-meta"]');
                if (meta) meta.textContent = `Source ${frame.stamp} ns · age ${Math.round(performance.now() - frame.advancedAt)} ms`
                    + (displayed === paired ? " · matched AprilTag observation" : " · live camera");
            }
            const status = document.getElementById(statusId);
            if (status) status.textContent = box && box.corners
                ? "APRILTAG 0 DETECTED · center " + tracker.center_x.toFixed(1) + ", " + tracker.center_y.toFixed(1)
                    + (number(tracker.estimated_distance_m) ? " · distance " + tracker.estimated_distance_m.toFixed(2) + " m" : " · distance unverified")
                : "AprilTag not detected / searching";
            if (status && robot === "jackie") status.textContent = box && box.corners
                ? `APRILTAG ${tracker.family} · ID ${tracker.marker_id} DETECTED · decode quality ${tracker.quality.toFixed(2)} (not probability/confidence)`
                : available && displayed?.negative && displayed === selectedFrame() && fresh(displayed)
                    ? "AprilTag 36h11 · ID 0 not detected (verified frame)"
                    : "No matching overlay evidence";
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
                if (robot === "jackie") ctx.strokeRect(box.x, box.y, box.width, box.height);
            } else ctx.strokeRect(box.x, box.y, box.width, box.height);
            ctx.setLineDash([]);
            ctx.font = "bold 14px sans-serif";
            const labelY = Math.max(19, box.y);
            ctx.fillStyle = "rgba(0, 30, 12, 0.9)";
            ctx.fillRect(box.x, labelY - 19, box.corners ? 165 : 64, 19);
            ctx.fillStyle = "#00D95F";
            ctx.fillText(box.corners ? (robot === "jackie" ? "APRILTAG 36h11 · ID 0" : "APRILTAG 0 DETECTED") : "Marvin", box.x + 5, labelY - 4);
        }
        function clear() {
            tracker = null; frame = null; passive = null;
            if (robot === "jackie") { paired = null; presentation++; pending = null; displayed = null; releaseURLs(); }
            render();
        }
        const cameraAPI = {
            receivePassiveFrame(value, evidence) {
                if (!window.MaydayDualSensors) return;
                available = Boolean(value); frame = value; passive = evidence; render();
            },
            getOverlayDiagnostics() {
                const style = canvas && window.getComputedStyle?.(canvas);
                return JSON.parse(JSON.stringify({...overlayDiagnostic,
                    image_is_paired_jpeg: Boolean(image?.src?.startsWith("data:image/jpeg;base64,")),
                    canvas_css_display: style?.display, canvas_css_visibility: style?.visibility,
                    canvas_css_opacity: style?.opacity, canvas_css_z_index: style?.zIndex}));
            },
            receiveLiveFrame(value) {
                if (robot !== "jackie") return;
                if (!value || !sameSource(value, value)) { cameraAPI.receiveFrame(null); return; }
                ownedURLs.add(value.url);
                const changed = live && !sameSource(live.frame, value);
                live = {url: value.url, frame: value};
                if (changed) { paired = null; tracker = null; generation++; }
                if (!available) { available = true; generation++; updateTracking(); }
                presentJackie(); releaseURLs();
            },
            receiveFrame(value) {
                if (!window.MaydayDualSensors) return;
                if (!value) { traceOverlay("camera_unavailable"); available = false; generation++; clear(); return; }
                if (!available) { available = true; generation++; updateTracking(); }
                frame = value; render();
            },
            setAvailable(value) {
                if (window.MaydayDualSensors) return;
                if (available === value) return;
                available = value === true;
                generation++;
                if (!available) clear();
                else { updateFrame(); updateTracking(); }
            },
        };

        async function updateTracking() {
            if (window.MaydayDualSensors || !available || document.hidden || trackingBusy) return;
            trackingBusy = true;
            const current = generation, started = performance.now();
            const controller = new AbortController();
            const timeout = window.setTimeout(() => controller.abort(), 750);
            try {
                const response = await fetch(robot === "mayday" ? "/dashboard/marvin-tracking" : "/dashboard/robots/jackie/marvin-tracking", {cache: "no-store", signal: controller.signal});
                if (!response.ok) throw new Error("Tracking unavailable");
                const data = await response.json();
                if (robot === "jackie") traceOverlay("telemetry_received", {
                    request_id: typeof data.overlay_request_id === "string" ? data.overlay_request_id : null,
                    runtime_reason: data.overlay_diagnostics?.reason || null,
                    runtime_tracking_age_ms: data.overlay_diagnostics?.tracking_age_ms ?? null,
                    runtime_effective_age_ms: data.overlay_diagnostics?.effective_age_ms ?? null,
                    runtime_jpeg_saved: data.overlay_diagnostics?.jpeg_saved ?? null,
                    runtime_jpeg_bytes: data.overlay_diagnostics?.jpeg_bytes ?? null,
                    response_tracker_present: Boolean(data.tracker), response_pair_present: Boolean(data.frame),
                    request_elapsed_ms: performance.now() - started,
                    response_generation_matches: current === generation, response_aborted: controller.signal.aborted});
                if (current !== generation || controller.signal.aborted) {
                    traceOverlay("response_superseded_or_aborted"); return;
                }
                if (robot === "jackie" && live) {
                    await acceptPair(data, started);
                    return;
                }
                tracker = data.tracker && (robot === "mayday" || data.robot_id === "jackie"
                    && typeof data.mission_id === "string" && data.tracker.robot_id === "jackie")
                    ? {...data.tracker, receivedAt: started} : null;
            } catch (error) {
                traceOverlay("tracking_request_or_decode_failed", {error_type: error?.name || "Error"});
                if (current === generation) {
                    tracker = null;
                    if (robot === "jackie" && live) { paired = null; await presentJackie(); }
                }
            }
            finally { window.clearTimeout(timeout); trackingBusy = false; render(); }
        }
        async function updateFrame() {
            if (window.MaydayDualSensors || robot !== "mayday") return;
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
            image = document.getElementById(imageId);
            if (!image) return;
            canvas = document.createElement("canvas");
            canvas.id = robot === "mayday" ? "marvinTrackingOverlay" : "jackieMarvinTrackingOverlay";
            canvas.setAttribute("aria-label", "Current OpenCV Marvin tracking; diagnostic only");
            Object.assign(canvas.style, {position: "absolute", inset: "0", width: "100%",
                height: "100%", pointerEvents: "none", zIndex: "4"});
            image.parentElement.appendChild(canvas);
            image.addEventListener("error", () => { frame = null; render(); });
            if (robot === "jackie") window.addEventListener?.("pagehide", () => {
                available = false; live = null; paired = null; displayed = null; pending = null; presentation++;
                releaseURLs();
            });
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
        return cameraAPI;
    }

    window.MaydayMarvinOverlay = {geometry, jackieGeometry, passiveBoxes};
    window.MaydayMarvinCamera = createOverlay("mayday", "cameraImage", "apriltagStatus");
    window.JackieMarvinCamera = createOverlay("jackie", "jackieCameraImage", "jackieApriltagStatus");
})();
