(function(root) {
    "use strict";
    const IDS = ["mayday", "jackie"];
    // Presentation of retained Runtime evidence; never authorization or motion.
    function arrivalVerified(mission, robot) {
        const r=mission.results?.[robot], stop=r?.stop_result, ack=stop?.stop_result, cert=stop?.stop_certificate;
        if (!r || r.ok!==true || r.completed!==true || r.robot_id!==robot || !r.mission_id ||
            r.parent_mission_id!==mission.parent_mission_id || stop?.ok!==true || stop.native_operation!=="STOP" ||
            stop.robot_id!==robot || stop.child_mission_id!==r.mission_id || stop.parent_mission_id!==mission.parent_mission_id ||
            ack?.ok!==true || ack.controller_gait_zero!==true || cert?.last_operation!==3 || cert.last_request_accepted!==true ||
            cert.active!==false || cert.gait_zero!==true || ["linear_x","linear_y","angular_z"].some(k=>cert[k]!==0)) return false;
        if (!cert.controller_session || !cert.bridge_epoch || cert.generation!==cert.last_request_generation || cert.sequence!==cert.last_request_sequence ||
            ["controller_session","bridge_epoch","generation","sequence","last_operation","last_request_issued_ns"].some(k=>ack.stop_certificate?.[k]!==cert[k])) return false;
        if (robot===mission.leader && ["controller_session","bridge_epoch"].some(k=>r.safe_approach_evidence?.controller_owner?.[k]!==cert[k])) return false;
        if (robot==="jackie" && mission.follower==="jackie" && mission.leader==="mayday" && r.arrival_source==="OPERATOR_CONFIRMED") {
            const c=r.operator_confirmation, scope=c?.stop_scope;
            return r.state==="LEADER_REACHED" && r.sensor_verified===false && r.visual_proximity_met===false && r.associated_range_m===null &&
                c?.method==="OPERATOR_CONFIRMED" && c.sensor_verified===false && c.operator_identified_Mayday===true && c.operator_accepted_position===true &&
                c.parent_mission_id===mission.parent_mission_id && c.follower_mission_id===r.mission_id && c.robot_id==="jackie" &&
                typeof c.confirmation_id==="string" && c.confirmation_id.length===32 && c.frame?.robot_id==="jackie" &&
                c.frame.domain_id===43 && Boolean(c.frame.image_sha256) && Boolean(c.frame.source_session) && Boolean(c.frame.publisher_gid) &&
                ["controller_session","bridge_epoch","generation","sequence","last_operation","last_request_issued_ns"].every(k=>scope?.[k]===cert[k]);
        }
        const frames=robot===mission.leader ? r.safe_approach_evidence?.visual_frames : r.arrival_frames;
        const operatorReference=robot===mission.leader && r.safe_approach_evidence?.arrival_basis==='operator_reference_apriltag_area';
        if (operatorReference && (r.safe_approach_evidence.required_observations!==2 || r.safe_approach_evidence.arrival_reference?.operator_arrival_reference?.confirmation_observations!==2)) return false;
        const taggedEndpoint=robot===mission.follower && IDS.includes(mission.leader) && mission.leader!==robot &&
            r.arrival_qualification===mission.leader.toUpperCase()+'_REFLECTOR_AND_MARVIN_ID0';
        if (taggedEndpoint) {
            const evidence=frames?.[0], tag=evidence?.marvin_apriltag, range=evidence?.camera_lidar;
            if (r.sensor_verified!==true || tag?.valid!==true || tag.family!=='36h11' || tag.marker_id!==0 ||
                tag.source_frame_stamp_ns!==evidence.source_frame_stamp_ns || tag.image_sha256!==range?.image_sha256 ||
                range.arrival_method!=='camera_confirmed_lidar_proximity' || range.at_boundary!==true ||
                // Runtime's at_boundary proof uses the applicable robot policy.
                !(range.median_range_m>0)) return false;
        }
        const required=taggedEndpoint?1:operatorReference?2:3;
        if (!Array.isArray(frames) || frames.length!==required) return false;
        try {
            const stamps=frames.map(x=>{const n=x.source_frame_stamp_ns;if(typeof n==="number"&&!Number.isSafeInteger(n))throw Error();return BigInt(n);});
            if (!(stamps[0]>=0n && stamps.slice(1).every((s,i)=>stamps[i]<s))) return false;
        } catch (_) {return false;}
        return robot===mission.leader ? r.state==="SAFE_APPROACH_COMPLETE" && r.safe_approach_complete===true && r.safe_approach_evidence?.ok===true :
            r.state==="LEADER_REACHED" && r.visual_proximity_met===true;
    }
    function beaconView(mission) {
        const audio=mission.acoustic || {}, beacon=audio.beacon || {};
        if (beacon.status==="FAILED") return {state:"FAILED",label:"FAILED · "+(beacon.reason||audio.reason||"playback unverified")};
        if ((beacon.status==="COMPLETED" && beacon.playback_confirmed===true) || audio.beacon_playback_verified===true)
            return {state:"COMPLETED",label:"COMPLETED · software playback confirmed; audibility unverified"};
        if (audio.reason) return {state:"FAILED",label:"FAILED · "+audio.reason};
        if (beacon.status==="ACTIVE" && beacon.playback_confirmed===true)
            return {state:"ACTIVE",label:"ACTIVE / PLAYBACK CONFIRMED · audibility unverified"};
        if (beacon.status==="REQUESTED") return {state:"REQUESTED",label:"REQUESTED · awaiting physical playback result"};
        return {state:"PENDING",label:"PENDING"};
    }
    function robotMissionView(mission, robot) {
        const role=mission.leader===robot?"LEADER":mission.follower===robot || (IDS.includes(mission.leader)&&mission.leader!==robot)?"FOLLOWER":"UNASSIGNED";
        const r=mission.results?.[robot] || {}, phase=mission.robots?.[robot] || mission.state || "IDLE";
        if (arrivalVerified(mission,robot)) {
            if (role==="FOLLOWER" && r.arrival_source==="OPERATOR_CONFIRMED") return {role,arrived:true,label:"JACKIE ARRIVED — OPERATOR CONFIRMED — STOP VERIFIED"};
            const audio=beaconView(mission);
            const method=role==="FOLLOWER" && r.arrival_source==="CAMERA_CONFIRMED_LIDAR_PROXIMITY"
                ? " · CAMERA/LIDAR · SENSOR VERIFIED" : role==="FOLLOWER" && r.arrival_source==="OPERATOR_CONFIRMED" ? " · OPERATOR CONFIRMED" : "";
            if (role==='FOLLOWER' && r.arrival_qualification===mission.leader.toUpperCase()+'_REFLECTOR_AND_MARVIN_ID0')
                return {role,arrived:true,label:`${robot.toUpperCase()} ARRIVED — SENSOR VERIFIED — STOP VERIFIED`};
            return {role,arrived:true,label:role==="LEADER"&&audio.state==="ACTIVE" ? `AUDIO BEACON ACTIVE · ${robot.toUpperCase()} ARRIVED — STOP VERIFIED` : `${robot.toUpperCase()} ARRIVED — STOP VERIFIED${method}`};
        }
        if (mission.state === "PAUSED_WAITING_FOR_RECOVERY" || mission.state === "RECOVERY_STOPPING")
            return {role,arrived:false,label:mission.pause?.waiting_for === "AUTHORIZATION" ?
                "PAUSED — AUTHORIZATION REQUIRED" : "PAUSED — RECOVERING EVIDENCE"};
        if (r.state==="MOTION_LIMIT_REACHED" && mission.state==="PARTIAL_COMPLETE") return {role,arrived:false,label:"PARTIAL · Motion limit reached; approved arrival unverified."};
        if (r.state==="LEADER_VISUALLY_LOCATED") return {role,arrived:false,label:"PARTIAL COMPLETION · LEADER FOUND; stationary; proximity unknown"};
        if (["BLOCKED","CANCELLED","STOPPED","FAILED"].includes(mission.state) || ["BLOCKED","FAILED"].includes(r.state))
            return {role,arrived:false,label:"FAILED / STOPPED · arrival unverified"};
        const labels={IDLE:"WAITING",SEARCHING:"SEARCHING FOR MARVIN",SEARCHING_FOR_MARVIN:"SEARCHING FOR MARVIN",
            TARGET_ACQUIRED:"LEADER SELECTED",LEADER_APPROACHING:"APPROACHING MARVIN",ARRIVAL_PENDING_VERIFICATION:"AT MARVIN — VERIFYING STOP",
            FOLLOWER_WAITING:mission.marvin_found?.state==="MARVIN_FOUND" && ["REQUESTED","ACTIVE","COMPLETED"].includes(beaconView(mission).state)?"LISTENING FOR LEADER":"WAITING FOR LEADER",FOLLOWER_HOMING:"SEARCHING FOR LEADER VISUALLY",SEARCHING_VISUAL_LEADER:"SEARCHING FOR LEADER VISUALLY",
            FOLLOWER_FOUND:"LEADER FOUND",FOLLOWER_ALIGNED:"ALIGNED WITH LEADER",FOLLOWER_APPROACHING:"APPROACHING LEADER",FOLLOWER_TURNING:mission.leader_visual?.acquired?"CENTERING LEADER VISUALLY":"TURNING TOWARD SOUND / SEARCHING",FOLLOWER_VISUALLY_TRACKING_LEADER:"LEADER FOUND",LEADER_TRACKING:"LEADER VISUALLY FOUND",MARVIN_FOUND:"ARRIVAL PENDING VERIFICATION"};
        return {role,arrived:false,label:labels[phase]||"WAITING"};
    }
    function jointCompletion(mission) {
        if (mission.state==="PARTIAL_COMPLETE") return "PARTIAL · Motion limit reached; approved arrival unverified.";
        if (mission.state==="BOTH_ARRIVED" && IDS.every(r=>arrivalVerified(mission,r))) return "BOTH ROBOTS ARRIVED — MISSION COMPLETE";
        if (mission.state==="AUDIO_VISUAL_COMPLETE") return "PARTIAL · leader visually located; follower stationary; proximity unknown";
        return "Joint arrival incomplete";
    }
    function missionLifecycle(mission) {
        if (mission.state==="PARTIAL_COMPLETE") return "PARTIAL — Motion limit reached; approved arrival unverified.";
        if (mission.state === "BOTH_ARRIVED" && IDS.every(r=>arrivalVerified(mission,r)))
            return "COMPLETED — BOTH ARRIVED";
        if (mission.state === "PAUSED_WAITING_FOR_RECOVERY" || mission.state === "RECOVERY_STOPPING")
            return mission.pause?.waiting_for === "AUTHORIZATION" ?
                "PAUSED — AUTHORIZATION REQUIRED" : "PAUSED — RECOVERING EVIDENCE";
        if (["BLOCKED","FAILED","JOIN_BLOCKED","CANCELLED","STOPPED"].includes(mission.state)) {
            const first=firstCooperativeCause(mission);
            // Older retained cancellation events omitted this allowlisted code.
            // Keep their timestamp; show the retained execution reason when the
            // diagnostic sentinel supplies no cause. A classified first cause wins.
            const cause=(first?.reason_code && first.reason_code!=="unclassified_reason" ? first.reason_code :
                mission.reason || first?.reason_code || "cause unavailable");
            if (cause === "explicit_stop") return "STOPPED — OPERATOR STOP";
            if (["live_motion_off","live_motion_or_supervision_withdrawn"].includes(cause)) return "STOPPED — LIVE MOTION OFF";
            if (cause === "page_hidden") return "STOPPED — AUTHORIZATION WITHDRAWN · page_hidden (historical visibility event)";
            if (cause === "page_closed") return "STOPPED — DASHBOARD CLOSED / NAVIGATED";
            if (cause === "authorization_expired") return "STOPPED — AUTHORIZATION EXPIRED";
            return "FAILED / STOPPED — " + cause;
        }
        return mission.state === "IDLE" ? "IDLE" : "RUNNING · " + (mission.state || "IDLE");
    }
    // Scheduling only: the same client-owned five-second backend lease and
    // endpoint. No attestation, mission submission or locally extended grant.
    function authorizationRenewalWorker() {
        let state = null, pending = false, timer = null, abort = null;
        const epochNow = () => performance.timeOrigin + performance.now();
        function stop() { state = null; clearTimeout(timer); if (abort) abort.abort(); }
        function emit(kind, extra = {}) {
            if (state) postMessage({kind, epoch:state.epoch, ...extra});
        }
        function refuse(reason, reasonCode) {
            emit("refused", {reason, reasonCode}); stop();
        }
        async function renew() {
            if (!state || pending) return;
            const scope = state, started = epochNow();
            if (started >= scope.deadline) { refuse("Authorization expired", "authorization_expired"); return; }
            pending = true; abort = new AbortController();
            const requestAbort = abort;
            let backendRejected = false;
            const timeout = setTimeout(() => requestAbort.abort(), Math.min(3000, scope.deadline - started));
            try {
                const body = {action:"renew",operator_session:scope.session,authorization:scope.authorization,live_motion:true,supervised:true};
                if (scope.scope === "both") body.mission_scope = "both";
                const response = await fetch(scope.endpoint, {
                    method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body),
                    cache:"no-store",priority:"high",signal:requestAbort.signal});
                backendRejected = !response.ok && response.status < 500;
                const data = await response.json();
                if (state !== scope) return;
                if (!response.ok && response.status >= 500 && !data.reason_code) throw new Error("Renewal transport service unavailable");
                if (!response.ok || data.ok !== true) {
                    refuse(data.reason || "Ownership authorization renewal rejected", data.reason_code || "authorization_rejected"); return;
                }
                if (data.authorization !== scope.authorization || data.operator_authorization?.fresh !== true ||
                    data.operator_authorization.live_motion !== true || data.operator_authorization.supervised !== true ||
                    !Number.isFinite(data.expires_in_seconds) || data.expires_in_seconds <= 0 || data.expires_in_seconds > 5) {
                    refuse("Mismatched or unavailable authorization ACK", "authorization_rejected"); return;
                }
                const deadline = started + data.expires_in_seconds * 1000;
                if (epochNow() >= deadline) { refuse("Authorization ACK expired in transit", "authorization_expired"); return; }
                scope.deadline = deadline;
                // timeOrigin translates this worker's monotonic clock to the
                // same browser clock as the page, not a robot/Runtime clock.
                emit("ack", {data,deadlineEpochMilliseconds:deadline});
            } catch (error) {
                if (state === scope) {
                    if (backendRejected) { refuse("Backend rejected authorization renewal; body unavailable", "authorization_rejected"); return; }
                    if (epochNow() >= scope.deadline) refuse("Authorization renewal communication lost; last ACK expired", "authorization_expired");
                    else emit("transport_uncertain", {reason:"Renewal transport unavailable; existing ACK validity unchanged"});
                }
            } finally {
                clearTimeout(timeout); pending = false; abort = null;
                if (state === scope) timer = setTimeout(renew, Math.min(1000, Math.max(0, scope.deadline - epochNow())));
            }
        }
        onmessage = event => {
            const message = event.data;
            if (message.kind === "start") {
                if (state) return; // One owner/session and one request in flight.
                state = message; renew();
            } else if (message.kind === "refresh") { clearTimeout(timer); renew(); }
            else if (message.kind === "stop") stop();
        };
    }
    function firstCooperativeCause(mission) {
        const event = mission.control_diagnostics?.first_cooperative_cancellation?.metadata;
        return event && event.parent_mission_id === mission.parent_mission_id ? event : null;
    }
    class Controls {
        constructor(doc, env) {
            this.doc = doc; this.env = env; this.snapshot = null;
            this.generation = {mayday: 0, jackie: 0, both: 0};
            this.listening = false; this.submitting = new Set(); this.polling = false;
            this.commissioningAuthorization = null; this.commissioningSession = null;
            this.commissioningConsumed = false; this.attesting = false; this.jackieSupervised = false;
            this.pendingRefresh = Promise.resolve();
            this.leaseState = "OFF"; this.leaseError = ""; this.leaseDeadline = 0;
            this.leaseEpoch = 0; this.authorizationSettled = Promise.resolve(); this.readinessAt = 0;
            this.cooperativeMissionId = null;
            this.cooperativeSubmissionPending = false;
            this.renewalWorker = null;
        }
        text(robot, name, value) {
            const node = this.doc.querySelector(`[data-control-robot="${robot}"] [data-control="${name}"]`);
            if (node) node.textContent = value;
        }
        live() { return this.doc.getElementById("liveMode")?.checked === true; }
        supervised() { return this.jackieSupervised === true; }
        now() { return this.env.performance?.now() ?? Date.now(); }
        activeLease() { return this.leaseState === "ACTIVE" && this.leaseDeadline > this.now() && Boolean(this.commissioningAuthorization); }
        pendingCooperative() {
            return Boolean(this.cooperativeMissionId || this.cooperativeSubmissionPending);
        }
        stopRenewalWorker() {
            if (this.renewalWorker) { this.renewalWorker.terminate(); this.renewalWorker = null; }
        }
        startRenewalWorker(epoch) {
            if (!this.env.Worker || !this.env.Blob || !this.env.URL?.createObjectURL) return;
            this.stopRenewalWorker();
            const url = this.env.URL.createObjectURL(new this.env.Blob([
                "(" + authorizationRenewalWorker.toString() + ")()"], {type:"application/javascript"}));
            const worker = new this.env.Worker(url); this.env.URL.revokeObjectURL(url);
            this.renewalWorker = worker;
            let latestAckDeadline = 0;
            const current = () => this.renewalWorker === worker && this.leaseEpoch === epoch && this.live() && this.supervised();
            worker.onmessage = event => {
                if (!current() || event.data.epoch !== epoch) return;
                const message = event.data;
                if (message.kind === "ack") {
                    if (message.data.authorization !== this.commissioningAuthorization) return;
                    if (message.deadlineEpochMilliseconds <= latestAckDeadline) return;
                    const remaining = message.deadlineEpochMilliseconds - (this.env.performance.timeOrigin + this.now());
                    if (!(remaining > 0 && remaining <= 5000)) { worker.postMessage({kind:"refresh"}); return; }
                    latestAckDeadline = message.deadlineEpochMilliseconds;
                    this.leaseDeadline = this.now() + remaining;
                    this.leaseState = "ACTIVE"; this.leaseError = "";
                } else if (message.kind === "transport_uncertain") {
                    this.leaseError = message.reason;
                } else if (message.kind === "refused") {
                    if (message.reasonCode === "authorization_expired") this.authorizationRequired(message.reason);
                    else this.withdraw(message.reason, "renewal_rejected");
                }
                this.render();
            };
            worker.onerror = () => { if (current()) this.authorizationRequired("Authorization renewal scheduler unavailable"); };
            worker.postMessage({kind:"start",epoch,session:this.commissioningSession,authorization:this.commissioningAuthorization,
                scope:this.authorizationScope || "jackie",endpoint:new this.env.URL("/dashboard/controls/jackie/commissioning",this.env.location.href).href,deadline:this.env.performance.timeOrigin + this.leaseDeadline});
        }
        reconcile() {
            // Read/renew current state only. Never attest, submit or replay.
            if (this.renewalWorker) this.renewalWorker.postMessage({kind:"refresh"});
            this.refresh();
        }
        authorizationRequired(reason) {
            this.stopRenewalWorker();
            const session=this.commissioningSession, authorization=this.commissioningAuthorization;
            if (this.pendingCooperative() && session && authorization) {
                this.request("jackie","commissioning",{action:"pause",operator_session:session,authorization},3000).catch(()=>{});
            }
            this.leaseEpoch++; this.commissioningAuthorization = null; this.leaseDeadline = 0;
            this.leaseState = "AUTHORIZATION_REQUIRED"; this.leaseError = reason;
            this.jackieSupervised = false;
            const live = this.doc.getElementById("liveMode");
            if (live) live.checked = false;
            this.render();
        }
        newSession() {
            if (typeof this.env.crypto?.randomUUID === "function") return this.env.crypto.randomUUID().replaceAll("-", "");
            const bytes = new Uint8Array(16); this.env.crypto.getRandomValues(bytes);
            return [...bytes].map(x => x.toString(16).padStart(2, "0")).join("");
        }
        revokeSession(session, diagnosticReason = "replace_session") {
            if (!session) return Promise.resolve();
            return this.env.fetch("/dashboard/controls/jackie/commissioning", {method:"POST",headers:{"Content-Type":"application/json"},keepalive:true,priority:"high",
                body:JSON.stringify({action:"attest",operator_session:session,live_motion:false,supervised:false,diagnostic_reason:diagnosticReason})}).catch(() => {});
        }
        withdraw(reason = "Live Motion or supervision OFF", diagnosticReason = "live_motion_off", revoke = true) {
            this.stopRenewalWorker();
            this.leaseEpoch++; this.commissioningAuthorization = null; this.leaseDeadline = 0;
            this.leaseState = "OFF"; this.leaseError = reason;
            this.jackieSupervised = false;
            this.cooperativeMissionId = null;
            this.cooperativeSubmissionPending = false;
            const live = this.doc.getElementById("liveMode");
            if (live) live.checked = false;
            if (revoke) this.revokeSession(this.commissioningSession, diagnosticReason);
            this.render();
        }
        async attestCommissioning(explicit = false, scope = this.authorizationScope || "jackie") {
            if (!explicit && this.renewalWorker) { this.renewalWorker.postMessage({kind:"refresh"}); return; }
            if (!this.live() || !this.supervised()) {
                if (explicit || this.leaseState === "ACTIVE" || this.leaseState === "PENDING" || this.commissioningAuthorization || this.attesting) this.withdraw();
                return;
            }
            // Consuming the one mission forbids another submission; it must
            // not stop renewal of that mission's existing supervision lease.
            if (explicit && this.commissioningConsumed && !this.pendingCooperative()) {
                if (!this.activeLease()) {
                    this.jackieSupervised = false;
                    this.leaseError = "Attempt already submitted or consumed; no new mission authorization";
                    this.render();
                }
                return;
            }
            if (this.attesting) {
                if (!explicit) return; // One renewal in flight, never duplicate it.
                const epoch = this.leaseEpoch;
                await this.authorizationSettled;
                if (epoch !== this.leaseEpoch || !this.live() || !this.supervised()) return;
                return this.attestCommissioning(true, scope);
            }
            if (!explicit && !this.activeLease()) return; // Never resurrect an expired authorization.
            const generation = ++this.leaseEpoch, started = this.now();
            this.attesting = true;
            let settled;
            this.authorizationSettled = new Promise(resolve => { settled = resolve; });
            let session;
            try {
                if (explicit) {
                    this.authorizationScope = scope;
                    this.commissioningAuthorization = null; this.leaseDeadline = 0;
                    this.leaseState = "PENDING"; this.leaseError = ""; this.render();
                    if (!this.pendingCooperative()) await this.revokeSession(this.commissioningSession);
                    if (generation !== this.leaseEpoch || !this.live() || !this.supervised() ) return;
                    this.commissioningSession = this.newSession();
                    this.commissioningAuthorization = null; this.leaseState = "PENDING"; this.leaseError = ""; this.render();
                }
                session = this.commissioningSession;
                const body = {action: explicit ? "attest" : "renew", operator_session:session, live_motion:true, supervised:true};
                if (scope === "both") body.mission_scope = "both";
                if (!explicit) body.authorization = this.commissioningAuthorization;
                const data = await this.request("jackie", "commissioning", body, 3000);
                if (generation !== this.leaseEpoch || !this.live() || !this.supervised()) { await this.revokeSession(session, "response_no_longer_current"); return; }
                if (data.ok !== true || data.operator_authorization?.fresh !== true ||
                    data.operator_authorization.live_motion !== true || data.operator_authorization.supervised !== true ||
                    typeof data.authorization !== "string" || !/^[a-f0-9]{64}$/.test(data.authorization) ||
                    !Number.isFinite(data.expires_in_seconds) || data.expires_in_seconds <= 0 ||
                    data.expires_in_seconds > 5 || (!explicit && data.authorization !== this.commissioningAuthorization))
                    throw new Error(data.reason || "Backend authorization not active or mismatched");
                this.leaseDeadline = started + data.expires_in_seconds * 1000;
                if (this.now() >= this.leaseDeadline) throw new Error("Authorization expired in transit; explicitly enable Live Motion again");
                this.commissioningAuthorization = data.authorization; this.leaseState = "ACTIVE"; this.leaseError = "";
                if (explicit) this.startRenewalWorker(generation);
            } catch (error) {
                if (generation === this.leaseEpoch) {
                    if (!explicit && this.pendingCooperative() && error.transportFailure && this.activeLease()) {
                        this.leaseError = "Renewal communication interrupted; recovering within current lease";
                        this.text("jackie", "result", this.leaseError + " · " + error.message);
                    } else if (this.pendingCooperative() && ((!explicit && error.transportFailure) ||
                            error.reasonCode === "authorization_expired")) {
                        this.authorizationRequired("PAUSED — AUTHORIZATION REQUIRED · " + error.message);
                    } else {
                        this.withdraw(error.message + "; explicitly enable Live Motion again", "renewal_rejected");
                        this.leaseState = "ERROR";
                        if (session && session !== this.commissioningSession) this.revokeSession(session, "renewal_rejected");
                        this.text("jackie", "result", "Supervision authorization refused · " + error.message);
                    }
                }
            } finally {
                this.attesting = false; this.render(); settled();
            }
        }
        async liveChanged() {
            for (const robot of [...IDS, "both"]) this.generation[robot]++;
            if (!this.live()) {
                if (this.snapshot?.robots?.mayday?.mission_id) this.stop("mayday");
                this.withdraw(); return;
            }
            // An explicit checkbox ON requests a backend lease, never a mission
            // or native motion admission. Polling cannot create this lease.
            this.commissioningConsumed = this.pendingCooperative(); this.jackieSupervised = true;
            const ordinary = this.snapshot?.robots?.jackie?.find_marvin?.commissioning?.mode === "ordinary";
            await this.attestCommissioning(true, ordinary ? "both" : "jackie");
            if (this.live() && this.activeLease() && !this.pendingCooperative()) this.prepareMayday();
        }
        async prepareMayday() {
            // Existing native zero-only SYNC preparation, only after explicit
            // Live Motion ON. No START/motion or mission is submitted here.
            try {
                const data = await this.request("mayday", "prepare", {}, 12000);
                if (!data.ok) this.text("mayday", "result", "Ownership preparation refused · " + (data.reason || "native safety refusal"));
            } catch (error) { this.text("mayday", "result", "Ownership preparation refused · " + error.message); }
            this.refresh();
        }
        health() {
            // A suspended page cannot declare its active worker expired from
            // an old queued UI ACK. Backend expiry stays independently enforced.
            if (this.renewalWorker) { this.render(); return; }
            if (this.leaseState === "ACTIVE" && !this.activeLease()) {
                if (this.pendingCooperative()) {
                    this.authorizationRequired("PAUSED — AUTHORIZATION REQUIRED · enable Live Motion to resume the pending mission");
                    return;
                }
                this.withdraw("Authorization expired; explicitly enable Live Motion again", "authorization_expired"); this.leaseState = "EXPIRED";
                this.text("jackie", "result", "Supervision authorization expired; another command requires fresh authorization");
            }
            this.render();
        }
        async verifyCommissioning() {
            const state = this.snapshot?.robots?.jackie?.find_marvin?.commissioning;
            if (!state?.verification_ready || !this.env.confirm("Confirm you independently watched the correct Jackie locate and approach ID 0, and physically stop. Software completion alone is insufficient.")) return;
            const observation = this.env.prompt("Record your independent physical observation of Jackie's approach and final stop (at least 20 characters):");
            if (!observation || observation.trim().length < 20) return;
            try {
                const data = await this.request("jackie", "commissioning", {action:"verify", mission_id:state.mission_id, physical_observed:true, correct_robot_and_target:true, physical_stop_confirmed:true, observation}, 10000);
                this.text("jackie", "result", data.commissioned ? "COMMISSIONED · retained mission/native/physical evidence" : "Verification refused");
            } catch (error) { this.text("jackie", "result", "Verification refused · " + error.message); }
            this.refresh();
        }
        async request(target, action, body, timeout = 15000) {
            const controller = new this.env.AbortController();
            const timer = this.env.setTimeout(() => controller.abort(), timeout);
            let backendRejected = false, responseStatus = null;
            try {
                const response = await this.env.fetch(`/dashboard/controls/${target}/${action}`, {
                    method: "POST", headers: {"Content-Type": "application/json"},
                    body: JSON.stringify(body), signal: controller.signal, cache: "no-store", priority: "high"});
                responseStatus = response.status;
                backendRejected = !response.ok;
                const data = await response.json();
                if (!response.ok && !data.robots) {
                    const error = new Error(`HTTP ${response.status} · ` + (data.error || data.reason || (data.reasons || []).join("; ") || "Request failed"));
                    error.definitelyNotAccepted = data.accepted === false && !data.mission;
                    error.reasonCode = data.reason_code;
                    throw error;
                }
                return data;
            } catch (error) {
                if (controller.signal.aborted && !backendRejected) {
                    const timeoutError = new Error(`${target}/${action} timed out after ${timeout} ms; backend outcome unconfirmed`);
                    timeoutError.definitelyNotAccepted = false;
                    timeoutError.transportFailure = true;
                    throw timeoutError;
                }
                if (backendRejected && (controller.signal.aborted || error instanceof TypeError || error instanceof SyntaxError))
                    throw new Error(`HTTP ${responseStatus} · backend rejected request; response body unavailable`);
                if (error instanceof TypeError && !error.reasonCode && !backendRejected) error.transportFailure = true;
                throw error;
            } finally { this.env.clearTimeout(timer); }
        }
        canRequestJackie() {
            const state = this.snapshot?.robots?.jackie, c = state?.find_marvin?.commissioning;
            if (c?.mode === "ordinary") return Boolean(state.online && state.native_zero === true && !state.mission_id);
            const terminal = c?.next_attempt?.prepare_available === true;
            return Boolean(state?.online && state.native_zero === true && c && c.state !== "COMMISSIONED" &&
                !state.mission_id && (terminal || !this.commissioningConsumed && (c.next_attempt?.pending || c.eligible === true || !c.attempt_status)));
        }
        async authorizeFollowerTurn(direction, physicalEvidence) {
            // Explicit operator action, never called by polling/mission completion.
            // Reuse the current both-scope lease; do not attest or revive one here.
            const epoch = this.leaseEpoch;
            const current = () => this.live() && this.supervised() && this.activeLease() &&
                this.authorizationScope === "both" && this.leaseEpoch === epoch;
            if (!current()) throw new Error("Current both-scope Live Motion authorization required");
            await this.freshReadiness();
            const state = this.snapshot?.both?.mission || {};
            const follower = state.follower;
            if (!current() || state.state !== "FOLLOWER_WAITING" ||
                !["mayday", "jackie"].includes(follower) || !state.marvin_found ||
                !["LEFT", "RIGHT"].includes(direction)) {
                throw new Error("A verified stationary cooperative follower is required");
            }
            const result = await this.request(follower, "authorize-turn", {
                parent_mission_id: state.parent_mission_id,
                control_token: this.snapshot.robots[follower].find_marvin.control_token,
                motion_authorization: this.commissioningAuthorization,
                direction, physical_evidence: physicalEvidence
            }, 5000);
            if (result.ok !== true || result.accepted !== true) throw new Error(result.reason || "Angular authorization refused");
            return result;
        }
        async freshReadiness() {
            const deadline = this.now() + 6500;
            while (this.polling) {
                await this.pendingRefresh;
                if (this.now() >= deadline) throw new Error("Current readiness request did not retire");
            }
            await this.refresh();
            if (!this.snapshot) throw new Error("Fresh Runtime readiness unavailable");
        }
        async findJackieCommissioning(receipt) {
            if (receipt || !this.live() || !this.activeLease() || this.doc.hidden || this.submitting.has("jackie") || !this.canRequestJackie()) return;
            const generation = this.generation.jackie;
            const current = () => this.live() && this.supervised() && generation === this.generation.jackie;
            this.submitting.add("jackie"); this.commissioningConsumed = false;
            // This explicit mission click selects Jackie scope on the already
            // confirmed lease. Restored/hidden pages never attest supervision.
            this.jackieSupervised = true; this.render();
            let accepted = false;
            try {
                const previous = this.snapshot.robots.jackie.find_marvin.commissioning;
                if (previous.mode !== "ordinary" && previous.next_attempt?.prepare_available === true) {
                    const pending = await this.request("jackie", "commissioning", {
                        action:"prepare_next", previous_attempt_id:previous.attempt_id, operator_confirmed:true}, 8000);
                    if (!current()) return;
                    if (pending.ok !== true || pending.prepared !== true) throw new Error((pending.reasons || []).join("; ") || "Next attempt refused");
                }
                if (!current()) return;
                // A mission click may change a valid lease's robot scope. It
                // cannot recreate authority after OFF, expiry or revocation.
                if (this.authorizationScope !== "jackie" || previous.mode !== "ordinary") await this.attestCommissioning(true, "jackie");
                if (!current() || !this.activeLease()) throw new Error(this.leaseError || "Fresh supervised Live Motion authorization required");
                // Ordinary missions are freshly evaluated by submit() and
                // again at execution. Do not force a duplicate full sensing
                // round trip here; the existing status poll remains intact.
                if (previous.mode !== "ordinary") await this.freshReadiness();
                if (!current() || !this.activeLease()) return;
                const state = this.snapshot.robots.jackie, c = state.find_marvin.commissioning;
                if (previous.mode !== "ordinary" && (state.native_zero !== true || state.find_marvin.available !== true || c?.eligible !== true || c.operator_authorization?.fresh !== true))
                    throw new Error((state.find_marvin.reasons || c?.reasons || []).join("; ") || "Current commissioning admission refused");
                this.commissioningConsumed = true;
                const body = {execute:true,control_token:state.find_marvin.control_token};
                body[c?.mode === "ordinary" ? "motion_authorization" : "commissioning_authorization"] = this.commissioningAuthorization;
                const data = await this.request("jackie", "find-marvin", body, 25000);
                if (!current()) return;
                accepted = data.accepted === true;
                if (data.accepted === false) this.commissioningConsumed = false;
                this.text("jackie", "result", accepted ? `Find Marvin accepted · ${data.mission?.mission_id || "mission ID unavailable"}` :
                    "No mission started · " + (data.error || data.reason || (data.reasons || []).join("; ") || "not admitted"));
            } catch (error) {
                if (error.definitelyNotAccepted) this.commissioningConsumed = false;
                this.text("jackie", "result", "Find Marvin rejected · " + error.message);
            }
            finally {
                if (!accepted && generation === this.generation.jackie) this.withdraw("Command ended without a retained supervised mission", "command_not_accepted");
                this.submitting.delete("jackie"); this.refresh();
            }
        }
        render() {
            // The legacy banner and Mayday controls share this confirmed state.
            this.doc.dispatchEvent(new this.env.Event("live-authorization-change"));
            for (const robot of IDS) {
                const state = this.snapshot?.robots?.[robot];
                let reasons = state?.find_marvin?.reasons || ["Waiting for fresh readiness"];
                const first = robot === "jackie" && state?.find_marvin?.commissioning?.state !== "COMMISSIONED";
                if (first && this.canRequestJackie()) reasons = reasons.filter(r => !r.startsWith("One commissioning authorization already consumed") &&
                    !r.startsWith("Enable Live Motion and explicitly attest") && !r.startsWith("Fresh Live Motion and continuous operator supervision attestation required") &&
                    r !== "Live Motion and explicit Jackie mission request required");
                const message = first && this.canRequestJackie() && !reasons.length ?
                    (this.live() ? "Command will run fresh supervised safety checks" : "Enable Live Motion for a supervised command") :
                    state?.find_marvin.available ? "READY · AprilTag ID 0" : "UNAVAILABLE · " + reasons.join("; ");
                this.text(robot, "readiness", state ? `Motion admission: ${state.motion_admission}. Find Marvin: ${message}` : "Readiness OFFLINE");
                const joint=this.snapshot?.both?.mission || {}, child=joint.results?.[robot];
                const inJoint=joint.parent_mission_id && (!state?.mission_id || state.mission_id===child?.mission_id || state.mission_id===joint.parent_mission_id);
                const view=inJoint ? robotMissionView(joint,robot) : null;
                this.text(robot, "mission", view ? `${view.role} · ${view.label}` : state ? `Mission ${state.mission_state} · ${state.mission_id || "no current mission"}` : "Mission unavailable");
            }
            for (const button of this.doc.querySelectorAll("[data-robot-action]")) {
                const target = button.dataset.robotTarget, action = button.dataset.robotAction;
                if (action === "stop") { button.disabled = false; continue; }
                const state = target === "both" ? this.snapshot?.both : this.snapshot?.robots?.[target];
                const first = target === "jackie" && state?.find_marvin?.commissioning && state.find_marvin.commissioning.state !== "COMMISSIONED";
                const available = action === "listen" ? state?.listening?.available === true :
                    target === "both" ? this.canRequestBoth() :
                    first ? this.canRequestJackie() : state?.find_marvin?.available === true;
                button.disabled = !available || (action === "listen" ? this.listening : !this.live() || !this.activeLease() || this.submitting.has(target) || this.doc.hidden);
                button.title = !available ? ((state?.find_marvin?.reasons || []).join("; ") || "Source unavailable") :
                    action === "find-marvin" && first ? "Requests one supervised Jackie mission; current backend guards must pass" : "";
            }
            const commissioning = this.snapshot?.robots?.jackie?.find_marvin?.commissioning;
            const verify = this.doc.getElementById("jackieCommissioningVerify");
            if (verify) verify.hidden = commissioning?.verification_ready !== true;
            const reason = this.doc.getElementById("dualBothReadiness");
            if (reason) reason.textContent = (this.snapshot?.both?.find_marvin?.reasons || ["Waiting for readiness"]).join("; ");
            const cooperative = this.doc.getElementById("dualCooperativeState");
            if (cooperative) {
                const state = this.snapshot?.both?.mission || {};
                const mayday=robotMissionView(state,"mayday"), jackie=robotMissionView(state,"jackie");
                cooperative.textContent = [
                    `Cooperative${state.retained_display_only ? " retained" : ""} ${state.parent_mission_id || "no current mission"} · ${firstCooperativeCause(state)?.utc || this.snapshot?.observed_at || "time unavailable"}: ${missionLifecycle(state)}`,
                    `Mayday (${mayday.role}): ${mayday.label}`,
                    `Jackie (${jackie.role}): ${jackie.label}`,
                    `Audio: ${beaconView(state).label}`,
                    jointCompletion(state),
                    firstCooperativeCause(state) ? "" : (state.reason || "")
                ].filter(Boolean).join(" · ");
            }
        }
        async refresh() {
            if (this.polling) { this.refreshAgain = true; return this.pendingRefresh; }
            this.polling = true;
            let release; this.pendingRefresh = new Promise(resolve => { release = resolve; });
            const controller = new this.env.AbortController();
            const timer = this.env.setTimeout(() => controller.abort(), 6500);
            try {
                const response = await this.env.fetch("/dashboard/controls/status", {cache: "no-store", priority: "high", signal: controller.signal});
                if (!response.ok) throw new Error("Readiness offline");
                const value = await response.json();
                if (!value.robots?.mayday || !value.robots?.jackie) throw new Error("Readiness identities missing");
                this.snapshot = value; this.readinessAt = this.now();
                const mission=value.both?.mission;
                if (mission?.parent_mission_id && !["IDLE","BLOCKED","FAILED","CANCELLED","STOPPED","BOTH_ARRIVED","AUDIO_VISUAL_COMPLETE","PARTIAL_COMPLETE"].includes(mission.state)) {
                    this.cooperativeMissionId=mission.parent_mission_id;
                    this.cooperativeSubmissionPending=false;
                } else if (mission && !this.cooperativeSubmissionPending) this.cooperativeMissionId=null;
            } catch (_) { this.snapshot = null; }
            finally {
                this.env.clearTimeout(timer); this.polling = false; this.render(); release();
                if (this.refreshAgain) { this.refreshAgain = false; this.refresh(); }
            }
        }
        async stop(target) {
            const selected = target === "both" ? IDS : [target];
            if (selected.includes("jackie") || this.authorizationScope === "both") {
                this.commissioningConsumed = true;
                // The existing STOP endpoint performs cancellation/revocation.
                this.withdraw("STOP requested; explicitly enable Live Motion again", "explicit_stop", false);
            }
            this.generation.both++;
            for (const robot of selected) {
                this.generation[robot]++;
                this.text(robot, "stop", "STOP requested · awaiting native acknowledgment");
            }
            try {
                // One parent cancellation; the server dispatches both native
                // STOPs independently and returns distinct acknowledgment fields.
                const data = await this.request(target, "stop", {}, 32000);
                for (const robot of selected) {
                    const result = data.robots?.[robot];
                    if (!result || result.robot_id !== robot) {
                        this.text(robot, "stop", "STOP UNVERIFIED · identity missing"); continue;
                    }
                    this.text(robot, "stop", `Native ACK ${result.native_acknowledged ? "YES" : "UNVERIFIED"} · controller ZERO ${result.controller_zero ? "YES" : "UNVERIFIED"} · Runtime ${result.runtime_cancelled ? "cancelled" : "UNVERIFIED"}`);
                }
            } catch (error) {
                for (const robot of selected) this.text(robot, "stop", "STOP UNVERIFIED · " + error.message);
            }
            this.refresh();
        }
        canRequestBoth() {
            if (this.pendingCooperative()) return false;
            const mayday = this.snapshot?.robots?.mayday;
            const jackie = this.snapshot?.robots?.jackie;
            const reasons = this.snapshot?.both?.find_marvin?.reasons || ["Readiness unavailable"];
            return this.canRequestJackie() && jackie?.find_marvin?.commissioning?.mode === "ordinary" &&
                mayday?.find_marvin?.available === true && mayday.native_zero === true && !mayday.mission_id &&
                reasons.every(reason => ["jackie: Live Motion and explicit Jackie mission request required",
                    "Cooperative Live Motion authorization required"].includes(reason));
        }
        async findCooperative(receipt) {
            if (receipt || !this.live() || !this.activeLease() || this.doc.hidden || this.submitting.has("both") || !this.canRequestBoth()) return;
            const generation = this.generation.both;
            const current = () => this.live() && generation === this.generation.both;
            this.submitting.add("both"); this.jackieSupervised = true; this.commissioningConsumed = false;
            let accepted = false, refusal = null;
            try {
                if (this.authorizationScope !== "both") await this.attestCommissioning(true, "both");
                if (!current() || !this.activeLease()) throw new Error("Fresh Live Motion authorization required");
                await this.freshReadiness();
                if (!current() || !this.activeLease() || this.snapshot?.both?.find_marvin?.available !== true)
                    throw new Error((this.snapshot?.both?.find_marvin?.reasons || ["Cooperative readiness unavailable"]).join("; "));
                this.commissioningConsumed = true;
                const data = await this.request("both", "find-marvin", {execute:true,
                    control_token:this.snapshot.both.find_marvin.control_token,
                    motion_authorization:this.commissioningAuthorization},25000);
                accepted = data.accepted === true; // Record server outcome even after local withdrawal.
                if (accepted && current()) this.cooperativeMissionId=data.mission?.mission_id || this.cooperativeMissionId;
                if (!current()) return;
                this.text("jackie", "result", accepted ? `Cooperative Find Marvin accepted · ${data.mission?.mission_id}` :
                    "Cooperative request refused · " + (data.reasons || [data.reason || "not admitted"]).join("; "));
            } catch (error) {
                refusal = error.message;
                if (error.transportFailure && error.definitelyNotAccepted !== true && current()) {
                    this.cooperativeSubmissionPending=true;
                    this.commissioningConsumed=true;
                }
                this.text("jackie", "result", (this.cooperativeSubmissionPending ?
                    "Cooperative submission awaiting backend confirmation · " : "Cooperative request refused · ") + refusal);
            }
            finally {
                if (!accepted && !this.cooperativeSubmissionPending && generation === this.generation.both) { this.commissioningConsumed = false; this.withdraw(refusal || this.leaseError || "Cooperative command was not accepted", "command_not_accepted"); }
                this.submitting.delete("both"); this.refresh();
            }
        }
        async find(robot, receipt = null) {
            if (!IDS.includes(robot) && robot !== "both") return;
            if (robot === "both") return this.findCooperative(receipt);
            if (!this.live() || !this.activeLease() || this.submitting.has(robot)) return;
            const commissioning = robot === "jackie" ? this.snapshot?.robots?.jackie?.find_marvin?.commissioning : null;
            const first = commissioning && commissioning.state !== "COMMISSIONED";
            if (first) return this.findJackieCommissioning(receipt);
            if (first && (receipt || commissioning.eligible !== true || this.snapshot?.robots?.jackie?.find_marvin?.available !== true || !this.supervised() || !this.activeLease() || commissioning.operator_authorization?.fresh !== true || this.commissioningConsumed)) return;
            if (first) this.commissioningConsumed = true;
            this.submitting.add(robot); this.render();
            const generation = this.generation[robot];
            try {
                const state = robot === "both" ? this.snapshot?.both : this.snapshot?.robots?.[robot];
                const body = {execute: true, control_token: state?.find_marvin?.control_token};
                if (first) body.commissioning_authorization = this.commissioningAuthorization;
                if (receipt) body.onboard_voice_capture = receipt;
                const data = await this.request(robot, "find-marvin", body, 25000);
                if (generation !== this.generation[robot]) return;
                if (first && data.accepted === false) this.commissioningConsumed = false;
                this.text(robot, "result", data.accepted === true ? `Find Marvin accepted · ${data.mission?.mission_id || "mission ID unavailable"}` : "No mission started · " + (data.error || data.reason || "not admitted"));
            } catch (error) {
                if (first && error.definitelyNotAccepted) this.commissioningConsumed = false;
                this.text(robot, "result", "Find Marvin rejected · " + error.message);
            }
            finally { this.submitting.delete(robot); this.refresh(); }
        }
        async listen(target) {
            if (this.listening) return;
            this.listening = true; this.render();
            const selected = target === "both" ? IDS : [target];
            const generations = {...this.generation}, liveAtStart = this.live();
            for (const robot of selected) this.text(robot, "result", "Recording/transcribing one bounded utterance; say the recipient's name");
            try {
                const data = await this.request(target, "listen", {}, 70000);
                for (const robot of selected) {
                    if (generations[robot] !== this.generation[robot]) continue;
                    const result = data.robots?.[robot];
                    if (!result || result.receiving_robot !== robot) {
                        this.text(robot, "result", "Listening failed or identity unverified"); continue;
                    }
                    const recipient = result.addressing?.addressed_robot_id || "none";
                    this.text(robot, "result", `Heard: ${result.text || "—"} · recipient: ${recipient} · ${result.cancelled ? "CANCELLED" : result.ignored ? "IGNORED" : result.error || result.reply || result.action || "recognized"}`);
                    if (result.ok === true && result.action === "find_marvin" && !result.ignored && liveAtStart && this.live()) {
                        if (typeof result.capture_id !== "string" || !/^[a-f0-9]{32}$/.test(result.capture_id)) continue;
                        await this.find(robot, result.capture_id);
                    }
                }
            } catch (error) { for (const robot of selected) this.text(robot, "result", "Listening failed · " + error.message); }
            finally { this.listening = false; this.refresh(); }
        }
        attach() {
            // Only an explicit Live Motion ON establishes backend supervision.
            this.jackieSupervised = false;
            const live = this.doc.getElementById("liveMode");
            if (live) live.checked = false;
            this.render();
            for (const button of this.doc.querySelectorAll("[data-robot-action]")) {
                button.addEventListener("click", () => {
                    const target = button.dataset.robotTarget, action = button.dataset.robotAction;
                    if (button.disabled) return;
                    if (action === "stop") this.stop(target);
                    else if (action === "listen") this.listen(target);
                    else if (action === "find-marvin") this.find(target);
                });
            }
            this.doc.getElementById("liveMode")?.addEventListener("change", () => this.liveChanged());
            this.doc.getElementById("jackieCommissioningVerify")?.addEventListener("click", () => this.verifyCommissioning());
            const startTimers = () => {
                if (this.commissioningTimer) return;
                this.commissioningTimer = this.env.setInterval(() => { if (!this.renewalWorker) this.attestCommissioning(false); }, 1000);
                this.healthTimer = this.env.setInterval(() => this.health(), 250);
                this.timer = this.env.setInterval(() => this.refresh(), 2500);
                this.refresh();
            };
            this.doc.addEventListener("visibilitychange", () => {
                // Visibility is presentation, not supervision or connectivity.
                // The client renewal worker continues the existing lease.
                if (!this.doc.hidden) this.reconcile();
            });
            this.env.addEventListener("focus", () => this.reconcile());
            this.env.addEventListener("pagehide", () => {
                this.withdraw("Page closed; authorization revoked", "page_closed");
                for (const timer of [this.commissioningTimer,this.healthTimer,this.timer]) this.env.clearInterval(timer);
                this.commissioningTimer = null;
            });
            this.env.addEventListener("pageshow", event => {
                if (!this.activeLease()) {
                    this.jackieSupervised = false;
                }
                if (event.persisted) {
                    this.withdraw("Page restored; explicitly enable Live Motion again", "page_restored");
                    this.jackieSupervised = false;
                }
                startTimers(); this.reconcile();
            });
            startTimers();
            return this;
        }
    }
    if (typeof module !== "undefined") module.exports = {Controls,arrivalVerified,beaconView,robotMissionView,jointCompletion,missionLifecycle,firstCooperativeCause,authorizationRenewalWorker};
    if (root.document) root.addEventListener("DOMContentLoaded", () => { root.DualRobotControlsUI = new Controls(root.document, root).attach(); });
})(typeof window !== "undefined" ? window : globalThis);
