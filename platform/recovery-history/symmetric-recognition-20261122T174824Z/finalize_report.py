from pathlib import Path
import json,hashlib,datetime,xml.etree.ElementTree as ET,difflib,subprocess
R=Path(__file__).resolve().parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();M=json.loads((R/'DEPLOYMENT_MANIFEST.json').read_text());before=json.loads((R/'BASELINE_HASHES.json').read_text());after={p:sha(p)for p in before};changed=[p for p in before if before[p]!=after[p]];assert changed==[M['destination']];assert sha(M['destination'])==M['after_sha256'];assert sha(M['backup'])==M['before_sha256'];assert sha(M['candidate'])==M['after_sha256'];safety=json.loads((R/'deployment/final-safety.json').read_text());assert safety['passed'];test=ET.parse(R/'tests-output/installed.xml').find('testsuite');assert test.get('tests')=='123'and test.get('failures')=='0'and test.get('errors')=='0';provenance=json.loads((R/'tests-output/provenance-installed.json').read_text());assert provenance['exitstatus']==0 and provenance['dependencies']['opencv']=='5.0.0';replay=json.loads((R/'REPLAY_PROVENANCE.json').read_text());assert replay['source']==M['destination']and replay['source_sha256']==M['after_sha256'];activation=json.loads((R/'deployment/activation.json').read_text());assert activation['passed'];when=datetime.datetime.fromtimestamp(activation['completed_utc_ns']/1e9,datetime.timezone.utc).isoformat();now=datetime.datetime.now(datetime.timezone.utc).isoformat()
original_tag=subprocess.check_output(['git','-C','/home/tkieg/mayday_acceptance_runs/reversed-role-0b6d3ebe-20261122T153712Z/review-repo','rev-parse','refs/tags/both-find-marvin-working-2026-11-22^{}'],text=True).strip();assert original_tag=='63fafd2492388046399330a2e93bd1f7a2c8c2b1'
# Save a concrete diff against task-start installed code, excluding earlier deployments.
a=Path(M['backup']).read_text();b=Path(M['destination']).read_text();(R/'DEPLOYED.diff').write_text(''.join(difflib.unified_diff(a.splitlines(True),b.splitlines(True),fromfile='installed-before/cooperative_leader_vision.py',tofile='installed-after/cooperative_leader_vision.py')))
verification=dict(passed=True,completed_utc=now,changed_components=changed,other_protected_files_unchanged=len(after)-1,deployment_time_utc=when,deployed_sha256=M['after_sha256'],backup_sha256=M['before_sha256'],original_working_tag_commit=original_tag,installed_tests=dict(tests=123,failures=0,errors=0),installed_module_provenance='tests-output/provenance-installed.json',installed_replay_provenance=replay,retained_observations=640,detector_and_lock_pipeline_replays=1280,runtime=safety['runtime'],operator_authorization=safety['authorization'],audio_exchange_state=safety['audio']['state'],runtime_PID_before=activation['before']['mayday-cognitive-runtime.service']['MainPID'],runtime_PID_after=activation['after']['mayday-cognitive-runtime.service']['MainPID'],relay_and_vision_restarted=False,native_Bridge_restarted=False,no_physical_mission=True,no_robot_movement=True,no_audio_playback=True,robots={r:{k:v['status']['guarded_controller'][k]for k in ['controller_session','bridge_epoch','active','gait_zero','linear_x','linear_y','angular_z','last_operation','last_request_accepted']}for r,v in safety['robots'].items()})
(R/'FINAL_VERIFICATION.json').write_text(json.dumps(verification,indent=2));(R/'FINAL_SOURCE_HASHES.json').write_text(json.dumps(after,indent=2))
(R/'deployment/ROLLBACK.txt').write_text('Exact guarded rollback while Runtime IDLE and Live Motion OFF:\n\n/home/tkieg/robot_services/cognitive_deployed/.venv/bin/python3 -B '+str(R/'deployment/activate.py')+' --rollback\n\nChecks exact deployed/backup/protected hashes, native identities/zero, inactive ownership, Runtime IDLE, Live Motion OFF and audio IDLE. Restores exactly one pre-task file, preserves metadata, restarts only Runtime, verifies healthy IDLE and unchanged peer service PIDs. Refuses to overwrite later changes. No robot motion, mission, native Bridge restart or audio endpoint is called.\n')
report=f'''MAYDAY + JACKIE — SYMMETRIC FOLLOWER VISUAL RECOGNITION
Completed: {now}
Evidence root: {R}

Outcome
A concrete algorithmic asymmetry was demonstrated and corrected in one file.
Both normal authorized Both Find Marvin followers now instantiate the SAME
JackieLowerHalfYellow detector and JackieLowerHalfYellowTrack implementation,
configured with their respective follower/leader identities. The historical
class/policy names are retained for evidence compatibility; no second detector
or parallel follower architecture was introduced. Existing independent arrival
contracts remain robot-specific, as required to preserve arrival geometry.
123 hardware-disabled installed-code tests pass, including both BOTH_ARRIVED
mission fixtures. Runtime is healthy IDLE; backend Live Motion OFF; audio IDLE.
Physical reliability has not been tested or certified by this software work.

A. Actual installed pipelines before and after
Source: /home/tkieg/robot_services/cognitive_deployed/cooperative_leader_vision.py.
Dispatch: run_homing_child -> homing_leader_track, not the descriptive
identity_method text in cooperative_homing.json. That text did not select the
actual working Jackie implementation.

BEFORE THIS TASK:
Mayday follower/Jackie leader:
 LeaderCamera('mayday') -> LeaderAppearance('jackie') -> LeaderTrack.
 Whole-image grayscale ORB1000, edgeThreshold5, fastThreshold7. Match ratio.72,
 minimum12 correspondences and12 homography inliers; RANSAC3px/max500 iterations.
 Minimum3 yellow/6 body inliers, spatial span >=.35; convex, finite, in-frame
 polygon, aspect .45–3, area >=400; overlapping boxes deduplicated atIoU>.8.
 Local template continuity must match (existing .8 quality gate) and agree with
 body box atIoU>=.5; three detections establish the lock. Alignment uses body-box
 center. Lost imagery clears the track; dedicated yellow-support STOP-on-loss
 semantics were unavailable on this path.

Jackie follower/Mayday leader, normal supervised demo:
 LeaderCamera('jackie') -> JackieLowerHalfYellow -> JackieLowerHalfYellowTrack.
 Lower-half HSV18,120,80 to48,255,255; original eligible yellow pixels supply
 area, centroid and support.3x3 closing groups small gaps; nearby qualifying
 panels merge at.05*min(image width,height). Area fraction.0025–.25, minimum
 spans max(3,.02*width) and max(3,.02*height). Filled/upper-half pixels cannot
 supply area or lock support. Three stable advancing frames, supportIoU>=.5,
 yellow-area ratio>=.5, inter-observation interval strictly<.5s establish lock.
 Normal lower-half candidates do not require ORB. Existing whole-body ORB
 corroboration rejects unsupported upper-scene ROI fragments and disambiguates
 such fragments from a distinct lower target. The partial-body helper was
 explicitly hardcoded to Jackie observing Mayday.

AFTER:
 Both normal authorized directions use that SAME proven pixel detector and
 support tracker with the SAME HSV, morphology, candidate, persistence,
 centroid, continuity and loss rules. Constructors now accept follower/leader;
 freshness checks and result identities bind to those configured robot IDs.
 homing_leader_track selects the shared class only for the registered other-
 robot join child of the existing both/Find Marvin parent in FOLLOWER_HOMING.
 The original generic/legacy fallback outside that scope remains unchanged.
 No Mayday-only recognition class or new perception subsystem was added.

B. Demonstrated differences and preserved independent contracts
This was an algorithm difference, not merely different reference pictures.
The previous extra Jackie oblique reference improved the old ORB path but did
not make it equivalent to Jackie's working pixel/support tracker.
Current body-reference profiles: two Mayday side views, Jackie front/side,
and the recently added Jackie oblique view. No reference data was changed by
this task. Existing body geometry is reused for ROI-fragment corroboration.

Mayday's existing arrival predicate measures whole-body apparent size against
its original reference anchor. Applying that predicate to a yellow patch would
silently redefine stopping geometry. Therefore the shared tracker supplies
navigation identity/centroid, and the existing body recognizer supplies a separate
same-JPEG arrival_body_geometry proof for Mayday. visual_scale_cue consumes that
proof only with matching robot, source stamp/session/GID and geometry identity.
Missing or inconsistent body proof supplies NO scale cue and no forward permit.
Tests prove the cue equals the original whole-body cue numerically and rejects
wrong stamps/session/leader; a yellow patch cannot substitute for body size.

Jackie's camera-confirmed reflector LiDAR/Marvin ID0 endpoint remains unchanged.
The arrival/helper distinction is not a second navigation recognition system.
No AprilTag IDs, camera calibration, learned model or target descriptor changes.

C. Equivalent identity lock, tracking, loss and source proof
Both followers now have three-frame support locks, identical pixel centroid and
horizontal error = eligible-yellow centroid X minus image-width/2. Existing
alignment deadband remains +/-10% width. Neither has a learned confidence score;
these are explicit eligibility/persistence rules, not probability estimates.
Candidates retain scoped two-robot role identity, not unique individual or
cryptographic visual authentication. Duplicate supported targets remain
AMBIGUOUS and do not grant identity, steering or forward movement. The existing
policy can continue finite in-place search while no target identity is acquired.

Both now clear identity after loss, ambiguity, stale/repeated/changed source,
failed continuity or expired observation interval. Loss after a lock sets
loss_requires_stop. The existing loop verifies genuine scoped native STOP
before recovery and requires a renewed fresh lock. Complete native-fault,
watchdog, authorization and source-freshness refusals remain enforced.

LeaderCamera/frame_current are byte-for-byte unchanged. Observer bindings remain
Mayday=minipupperv2/domain42, Jackie=jackie/domain43. Camera session/GID must be
stable, source stamp advancing and consistent with the JPEG; repeated stamps
never obtain new receipt clocks. Source-age bound uses actual local receipt and
request/preselect evidence, not assumed robot/PC clock synchronization. Strict
positive freshness remains<.75s. Negative search evidence does not authorize a
positive lock with relaxed freshness. Source checks run before/after detection.

D. Retained-view recognition and lock measurements
640 observations, replayed before and after through actual detector/lock/helper
code:1280 pipeline observations. Installed-code provenance and hashes are in
REPLAY_PROVENANCE.json and tests-output/provenance-installed.json.

Latest successful native references were preserved with their COMPLETED /
BOTH_ARRIVED attempt records:
 mission-b7bcd8e1, finished2026-11-22T15:26:12.823813 UTC:12 distinct native images.
 mission-ef3849f7, finished2026-11-22T14:27:33.344474 UTC:12 distinct native images.
Both had Mayday leading and Jackie following. Supporting mission-ad6db4f9
COMPLETED attempt is also retained. Native image hashes and observed source
metadata are preserved; images are distinct from dashboard-derived inputs.

Additional views:
 ef3849f7 successful dashboard recording:427 full visible camera crops,
 30–144video seconds at.25s sampling;30 scroll/banner-clipped samples excluded
 rather than fabricating missing image regions. Resize observed768x576 to640x480.
 84bd62a5 reversed-role recording:189 previously retained Mayday camera crops,
 40–87video seconds at.25s;640x471 observed pixels, missing bottom rows unchanged.
Original full recordings remain in their prior preserved acceptance directories.
IMAGE_CORPUS.json identifies every image/hash, robot, label and extraction source.

Single correct-target candidate rates in labeled TARGET-PRESENT samples:
 Dataset/observer                         Before          After
 b7bcd8e1 native / Jackie                 12/12 (100%)    12/12 (100%)
 ef3849f7 native / Jackie                 12/12 (100%)    12/12 (100%)
 ef3849f7 display / Jackie                277/277 (100%)  277/277 (100%)
 84bd62a5 display / Mayday                23/45 (51.1%)   41/45 (91.1%)
The BEFORE Mayday model here already includes the last task's added reference;
its original two-reference0/189 result is documented in the prior report.
All451 Jackie observations (24native+427display) have EXACTLY identical before/
after candidates, raw track and qualified track outputs, not just equal rates.
These are sampled single-scene measures with manual presence labels and target
region review, not independent trials, calibrated IoU ground truth or broad
recognition accuracy. Background/transition samples are reported separately.

First qualified displayed lock:
 Jackie observing Mayday:73.75video seconds before AND after.
 Mayday observing Jackie:57.50before ->55.75after (1.75s earlier in this replay).
 From first single candidate to lock: Jackie22 sampled frames/5.25s unchanged;
 Mayday9 frames/2.00s before,12 frames/2.75s after because the new detector finds
 candidates earlier. This is not slower first acquisition: its lock occurs earlier.
 At fixed fresh retained views, BOTH use exactly3 frames/0.2s of fixture time.
 The native ef3849f7 replay locks on frame3/.281505s from its retained start.
 b7bcd8e1 replay locks on retained frame5/2.033323s; its initial live lock began
 before the sparse retained sequence, so that is NOT physical acquisition latency.

In target-present reverse display samples, qualified lock frames are8before,
7after; including target/transition frames,8before and12after. Shared pixel-support
continuity is stricter/different than ORB/template continuity and resets during
this recorded pan. Lock episodes: reverse4before/7after; forward38/38 unchanged.
No role-identity flips occurred. More raw detections does not guarantee every
frame remains locked. The recorded sweep continues its original25 turns even
when the corrected replay detects Jackie; it is not a physical counterfactual
of the corrected controller, which would hold/acquire/center instead.
Controlled loss/reacquisition and both complete mission fixtures pass.

All replay freshness clocks are explicitly rebased offline fixtures. Native
original source stamps/ages remain recorded separately. Display sampling has no
exact control-JPEG, publisher-clock or source-advancement proof; repeated display
samples are not independent fresh physical camera evidence. Replay cannot
retroactively establish the original live acquisition timing or camera age.

Reference/angle coverage (REFERENCE_COVERAGE.json): both retained Mayday side
reference viewpoints, Jackie side and Jackie oblique qualify the shared detector.
Actual held-out successful native views and reverse oblique views also qualify.
The old very dark Jackie front reference produces NO eligible yellow candidate,
although ORB recognizes its own reference. That illumination/view remains an
explicit coverage limit; no sensitivity or threshold was widened to conceal it.
Reference self-tests are not counted as held-out performance measurements.

E. False positives, ambiguity and partial visibility
 Background-only samples:102 forward +113 reverse =215.
 Before and after:0 single candidates,0 multiple candidates,0 qualified locks.
 This is0/215 in the observed scenes, not a guarantee against arbitrary yellow
 background objects in other environments. The supervised two-robot policy is
 unchanged; appearance does not uniquely authenticate an individual robot.
 Synthetic duplicate supported targets remain AMBIGUOUS in both role directions.
 Stale/wrong host/domain, changed session and repeated stamp cannot acquire.
 Unsupported upper-scene yellow ROI fragments cannot supply qualified identity
 without existing body corroboration. Lock loss requests genuine scoped STOP.

Partial visibility requires precision: the WORKING policy intentionally accepts
some visible yellow robot portions, including approved bottom-edge geometry.
It does NOT impose blanket complete-body visibility for every navigation lock.
The79 manually labeled partial/transition samples include genuine entering/
leaving target views, not just negatives. After the change, forward12/48 have
candidates and4locks (unchanged); reverse20/31 have candidates and5locks.
Those remain the actual other robot, not new background false positives.
Uncorroborated ROI fragments and ambiguous evidence are rejected; unsupported
or missing Mayday whole-body size evidence cannot authorize forward approach
or arrival. This task did not silently replace the established partial-view
policy with a new full-body rule or alter approved arrival geometry.

F. Exact correction, validation, deployment and rollback
Changed ONLY: {M['destination']}
- Parameterize the existing detector/lock and body-corroboration helper by the
  configured leader/follower, preserving default Jackie behavior.
- Select that shared implementation for Mayday's correctly scoped follower.
- Retain Mayday's original whole-body arrival-size proof alongside the shared
  yellow navigation lock; never reinterpret yellow-patch size as body proximity.
Concrete task-start diff: DEPLOYED.diff. No appearance profile changes this task.

123 hardware-disabled candidate tests pass and123 pass against installed code.
Installed replay source SHA matches the deployed file. Native command parsing/
STOP/watchdog gates run only in isolated retained CPU-only CLI state machines;
Bridge/sensor/arrival inputs are fixtures. The harness rejects network/device-
related side effects and production writes and permits no actuator/ROS processes.
Full installed follower loops reach parent BOTH_ARRIVED in BOTH directions with
real installed authorization/ownership/STOP/arrival validators. Forward/near
images and range/ID0 endpoint observations in those fixtures are explicitly
synthetic or rebased evidence, not measured physical movement or new calibration.

Tests include valid FRONT and current3-chirp/UNKNOWN reception, absent/invalid
bearing, exactly25 search pulses with scoped STOP, held-out identity, three-frame
centroid/continuity equivalence, source failures, ambiguity/ROI fragment refusals,
loss/STOP/reacquisition, complete approach/arrival, native STOP failure, emergency
STOP, watchdog expiry, wrong ownership/session/epoch, Live Motion/supervision OFF
or expired authorization, ordinary LiDAR vetoes, wrong arrival tag and missing
required arrival LiDAR. No genuine fault is converted into success.

Motion and safety functions/configurations are unchanged. The 25-turn ceiling,
Jackie64-action supervised ceiling and Mayday's EXISTING narrower32-action/
31-forward legacy ceiling remain; Mayday was not expanded to64. Existing speeds,
bounded pulses, continuous_walking=false, inactive gait smoothing, +/-10% alignment,
ownership/watchdogs/STOP, camera freshness and independent arrival geometry remain.
Other missions/teleoperation retain their original collision and recognition paths.

Activation: {when}. Runtime restarted only for authorized code activation:
PID1162437 ->1191249, healthy active IDLE. Relay659498 and vision259 unchanged.
No native Bridge restart. Before/after/final GET-only safety snapshots verify
inactive native commands/ownership, zero velocities/gait_zero, Runtime IDLE,
empty mission queue, backend Live Motion OFF and audio exchange IDLE.
No physical mission, movement or audio playback occurred during this work.

Before SHA256: {M['before_sha256']}
Deployed SHA256: {M['after_sha256']}
Exact backup: deployment/exact-backups/cooperative_leader_vision.py.
Rollback: deployment/ROLLBACK.txt; activate.py --rollback checks idle/safety and
hashes, restores that exact file and restarts only Runtime. It refuses to overwrite
later changes. All511 other protected task-start files match. Earlier role-policy,
STOP retention and recorded-reference deployments remain intact. The original
Nov22 working GitHub tag still resolves to{original_tag}; WD snapshot untouched.
No backup process was active during this task's production activation.

Exploratory fixture failures are retained: the former synthetic dark reference
had insufficient yellow for the shared detector and was replaced in the HARNESS
with held-out actual Jackie pixels; near-approach scaling remains explicitly
synthetic. A source-introspection test needed its retained module registered in
sys.modules. No production thresholds were changed to make fixtures pass.

G. Remaining physical validation and limits
Software symmetry is implemented and installed. Physical reverse-role reliable
acquisition/approach/arrival still requires a separately authorized trial; none
was initiated. The dark front view remains unsupported by the unchanged HSV/
minimum-support policy. Moving/blurred/partial observations can reset a lock;
new detector coverage is not a guarantee of continuous tracking or all-angle/
all-lighting recognition. Historical reverse-role native control JPEGs and exact
source-clock evidence remain unavailable; this task cannot reconstruct them.
The diagnostic retention KeyError described in the prior report remains separate.
The existing scoped role identity and partial-view policy are preserved, with
their limitations stated above. Runtime is operational IDLE; Live Motion OFF.
'''
(R/'REPORT.txt').write_text(report);(R/'REPORT_SHA256.txt').write_text(sha(R/'REPORT.txt')+'  REPORT.txt\n');print('Final report complete;123 installed tests passed;511 protected files unchanged')
