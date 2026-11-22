from pathlib import Path
import json,hashlib,shutil,datetime,csv
D=Path(Path('/tmp/native-transition-review').read_text());V=json.loads((D/'VALIDATION_SUMMARY.json').read_text());K=json.loads((D/'KNEE_RECONCILIATION.json').read_text());protected=json.loads((D/'PROTECTED.json').read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();assert all(sha(p)==h for p,h in protected.items())
text=f'''CHAMP NORMAL TRANSITION — NATIVE CALLER / KNEE-LIMIT REVIEW
{datetime.datetime.now(datetime.timezone.utc).isoformat()}
Reference: /home/tkieg/mayday_acceptance_runs/gait-transition-validation-20261122T000704Z/REPORT.txt

DECISION
Native caller integration: VERIFIED IN ISOLATED TEST BUILDS for both robots.
Knee-limit interpretation: localized to a REAL EXCURSION OF THE LISTED URDF
RELATIVE-JOINT LIMIT, category C. It is not an IK NaN or radians/degrees error.
The outer motor uses hip+knee and calibrated signs/offsets, so -2.373rad is NOT
the motor command. Host motor-goal encoding stays inside0..1023. That does NOT
prove the physical mechanism or each servo's calibrated hardware limit is safe.
Robot-specific embedded trims, actual servo min/max settings and verified
mechanical allowance remain unknown. No justification was found to widen URDF
limits or treat them as a typo. Therefore PHYSICAL COMPARISON REMAINS BLOCKED;
the50ms candidate remains INACTIVE in production.

No production source/configuration, URDF, calibration, speed, mission behavior,
Bridge or native binary was changed. No service restart, mission, movement,
playback, torque, pose, bus connection or driver initialization occurred.
Only read-only source/status access to the robots occurred. New native processes
ran on TONY2/WSL in private network/IPC namespaces, with actuator output disabled;
these were isolated test processes, not production service restarts.

1. INSTALLED PATH AND PROVENANCE
Mayday nativePID1367 and Jackie1481 remain on their preserved release paths.
Current source, startup parameter chains, effective URDF and library hashes were
preserved separately for each robot. Existing driver path was resolved using the
servo_interface process's PYTHONPATH and PathFinder WITHOUT importing/initializing
the driver. Both resolve to the captured servo_interface.py and the installed
/usr/local/lib/python3.10/dist-packages/MangDang/mini_pupper BSP modules.
The source/driver/calibration files were rehashed after validation: unchanged.
All484 protected local production/reference hashes also remain unchanged.

Native path:
GuardedCommand -> Watchdog.receive -> existing mutually-exclusive callback group
-> controlLoop Watchdog.tick(monotonic now) -> nominal BodyController feet
-> CHAMP LegController/PhaseGenerator/TrajectoryPlanner -> optional50ms envelope
-> EXISTING IK -> existing joint target/status publication.
The ROS constructor reads gait parameters once. Body height.060m, swing_height
.017m, stance.200s, fixed swing period.250s, com_x0, knee_orientation'>>',
pantograph=false and the independently loaded geometry remain unchanged.
Current command is still positive x.15m/s for1s. Continuous walking staysfalse.

2. ACTUAL NATIVE CALLER INTEGRATION — ISOLATED ONLY
A complete small caller was inserted into COPIES of each installed
quadruped_controller.cpp/.h. The exact preserved envelope function is unchanged.
New header bounded_forward_transition.h owns per-command envelope metadata;
normal_transition_enabled defaultsFALSE and was enabled ONLY in private fixture
parameter files. The staged binaries are x86_64 source-test builds, not robot ARM
release binaries and not deployment artifacts to copy to either robot.

Selection: only a native-ACCEPTED operation1 START with x==.15,y==yaw==0 and an
immutable positive duration<=1s is eligible. Other existing native commands keep
their original behavior. Operation5 guided entry/successors, reverse, strafe,
turns, longer bounded profiles and independent body poses are excluded.
No new START, continuation permission, timer, thread, publisher or mission state
is introduced. The envelope cannot create authority from its own state.

Generation lifecycle:
- Each acceptedSTART first clears metadata, then binds controller session, host
  boot, Bridge epoch, native generation and immutable deadline. Its first gait
  output timestamp starts unset, even if a previous generation had completed.
- Accepted heartbeat preserves onset and deadline. A rejected attemptedSTART or
  wrong-scope STOP cannot select or reset metadata of a still-valid owner.
- Accepted guided operation clears bounded metadata. Native inactive state clears
  it on callback and/or control tick: normal expiry, scopedSTOP, emergency,
  watchdog, invalidated heartbeat, cancellation and ownership-loss STOP paths.
- New controller construction starts empty. Identity/generation/deadline mismatch
  discards envelope state. No state survives a revoked owner or a new generation.

Control ordering: watchdog ticks BEFORE trajectory generation on the same sampled
monotonic time. Existing nominal feet are copied before CHAMP offsets are applied;
only those offsets are scaled before IK. Existing inactive output remains nominal
stance. The native gait_zero expression is UNCHANGED: !active && gait_zero_applied.
Envelope value0 while a command is active is NOT treated as zero/STOP evidence.
The first output onset is taken from actual nonzero gait offsets, avoiding the
existing approximately100ms startup hold. Normal end taper stays inside the last
50ms of the native bound; it never finishes a gait cycle after the bound.

Receive, legacy-zero and control-loop callbacks remain in the existing default
mutually-exclusive ROS group. No additional concurrency worker accesses envelope
state. The installed diagnostic thread does not access it. Real ROS tests exercise
those callbacks, not only an emulated function-call ordering.

Normal successful completion still uses native command_deadline_expired followed
by Bridge coverage checks and genuine scopedSTOP. An expired deadline alone is
not success. A normal finalSTOP erases metadata immediately; it does not use a
post-deadline ramp. Emergency and watchdog retain the existing immediate nominal
zero output at the next control invocation. No smoothing is applied AFTER a
safety zero, even if the preceding normal taper had already begun.

Ownership is not a lease interpreted by CHAMP. Current Jackie TrialAdmission
expire checks its unchanged two-second owner heartbeat and calls _stop_owned ->
manager.emergency_stop for its verified native owner. Runtime cancellation/peer
cleanup likewise reaches the existing STOP/emergency path. Native tests exercise
that actual handoff packet; they do NOT create a live lease or claim a new
measurement of ownership transport timing. Existing successful Bridge completion/
scopedSTOP/refusal tests from the reference remain applicable and unchanged.

Exact staged changes: isolated-integration.patch; source hashes in
ISOLATED_NATIVE_MANIFEST.json. No operational checkout was edited or committed.

3. KNEE DISCREPANCY — EXACT COORDINATE TRACE
Each loaded URDF lists the four relative knee joints lf2_lf3,rf2_rf3,lb2_lb3,
rb2_rb3 with lower=-2.18rad and upper=-.22rad. The current CHAMP trajectory
reaches approximately-2.372710rad,11.04degrees beyond that lower model bound.
Actual isolated native ROS publication independently reaches about-2.3726rad in
BOTH baseline and candidate, so this is not an artifact of our standalone URDF
extraction or the new caller.

CHAMP reads link-origin translations from the URDF. Its IK uses the installed
.050m upper leg and.056m lower-to-foot lengths and the configured knee direction.
The URDF knee origins have rpy0 and axis+Y, matching the relative flexion
convention used here (URDF_JOINT_CONVENTIONS.json). The relative knee is the
signed law-of-cosines angle, with geometry offsets
ik_beta-ik_alpha. Those offsets are accounted for by the actual installed code;
there is no hidden conversion that makes the published q_knee=-2.373 equal-2.18.
URDF getPose/fillLeg loads geometry, not joint limits. The IK checks reachability/
NaN but does not constrain joint angles to URDF limits. The native publisher
forwards calculated positions without a position/velocity-limit clamp.

The reason it reaches that value is the steady swing trajectory at the installed
low nominal stance height, not the final50ms transition. One exact modeled
front-left example at345ms (baseline AND candidate are identical in steady gait):
 q_hip = +1.254897714rad
 q_knee = -2.372709751rad
 foot relative to hip =(.002786244,.019700002,-.042580191)m
 modeled planar hip-to-foot reach approximately.0401416m.
With these link lengths, the listed-2.18rad knee bound requires approximately
.0493112m minimum planar reach. The swing retracts beyond that model allowance.
The configured.017m Bezier swing parameter produces about17.42mm vertical offset
at this sample; it is not a joint-limit guarantee. Neither parameter nor URDF
was changed. BSP Configuration.LEG_L2=.060 is an alternate locomotion configuration;
it is not the geometry consumed by this CHAMP->position-conversion path.

The servo interface then changes coordinates and leg order:
 controller order LF,RF,LB,RB -> BSP columns RF,LF,RB,LB
 inner motor angle = q_hip
 outer/knee motor angle = q_hip + q_knee  (absolute lower-segment angle)
At the example above the outer motor angle is-1.117812037rad, NOT-2.372710751rad.
The outer motor is not commanded directly to the URDF relative-joint number.

Installed host conversion, independently verified on BOTH robots:
 goal=int(512 - (550/pi)*(motor_angle - neutral_angle)*direction)
 neutral angles: abduction0degrees, inner hip+45degrees, outer motor-45degrees.
 directions (RF,LF,RB,LB): abduction[+,+,-,-]; inner/outer[-,+,-,+].
 servo IDs: RF1/2/3, LF4/5/6, RB7/8/9, LB10/11/12.
The variable named MICROS_PER_RAD is175.0704374 goal COUNTS/rad here; the result
is packed as a16-bit goal position, not a PWM pulse duration in microseconds.
At the exact front-left example, motorID6 receives calibrated goal570.

The real installed cmd_callback and pure BSP conversion functions were executed
OFFLINE on complete joint-target traces using only an in-memory sink. ServoParams
contains pure NumPy metadata; PWMParams, HardwareInterface, ESP32Interface and ROS
Node constructors were NEVER instantiated. No packets were sent to the existing
proxy. Host goals across the nominal baseline and candidate remain367..656, all
within the source's nominal0..1023 encoding range. Full per-ID results are in
KNEE_RECONCILIATION.json and *-servo-goals.csv.

Therefore the relative-joint URDF exceedance is categoryC, a trajectory exceeding
the listed intended MODEL limit. Comparing that number directly to a motor angle
would also be a coordinate/convention error, but applying the correct conversion
does NOT erase the relative-joint exceedance. A URDF/actual-mechanism discrepancy
is possible; no evidence here establishes that the URDF is wrong or should be
widened. No conclusion of physical mechanical overtravel is justified yet.

4. ACTUAL CALIBRATION / HARDWARE LIMIT BOUNDARY
Pi ServoCalibration.py is verified and identical between robots. It explicitly
states Mini Pupper V2 stores calibration data in ESP32. The on-device source
mini_pupper_app.cpp reads twelve signed trims from the embedded flash filesystem
/data/calib.txt, or defaults them to zero IF its load fails. Actual contents and
whether that load succeeded on these boots are NOT exported by the existing
host interface. No Pi-side archived calib.txt was found in the BSP source/state
roots. This is MCU filesystem storage; it was not read as though it were a Pi
file. No current MCU trim was assumed zero or copied between robots.

Matching workspace firmware SOURCE applies:
 raw_goal=clamp(calibrated_goal - stored_trim,0,1023).
The Pi HardwareInterface itself performs no0..1023 clipping; its modeled inputs
are valid here. Linux proxy copies the encoded goals; it does not enforce the
URDF relative-knee bound. The embedded clamp, if present in flashed firmware,
protects the raw encoding range, not necessarily mechanical joint clearance or
a smaller servo EEPROM min/max range. The installed firmware identity is not
verified by its source tree or the Pi proxy binary hash.

Servo minimum/maximum angle registers9..12 are defined in firmware source, but
actual per-servo values have not been captured. The existing ESP32Interface host
API exports position/load/IMU/power and a calibration-SAVE command, not a verified
safe calibration/minmax dump. Its values may be cached; no bus/register connection
or service-suspending helper was opened to obtain missing values. Saving or
recalibrating would change state and is forbidden for this review.

Per-ID allowable trim intervals for this modeled trace are recorded so existing
calibration records can be checked without motion. Example ID6 host goals471..616
avoid the nominal raw clamp only if its trim is in[-407,471] inclusive. That is
an arithmetic condition, NOT a measured trim or mechanical acceptance range.

Established: the installed trajectory exceeds its listed URDF relative-joint
limit; host encoded goal range is valid and not enlarged by smoothing.
Unestablished: any physical mechanical stop/servo EEPROM limit exceeded; actual
raw goal margin after each embedded trim; actual servo dynamics/speed/position.
The URDF1.5rad/s value is also not a verified measured motor limit in this direct
position path. Sampled target differences are not hardware velocity readback.

The smallest remaining nonmotion evidence is robot-specific saved embedded trim
values, actual servo min/max settings or an existing verified calibration/assembly
record, plus documented effective mechanical joint allowance and flashed-firmware
identity. These must reconcile the relative-knee bound; historical successful
walking, READY or host goals inside0..1023 alone cannot do so. No powered trial,
calibration, firmware update or guessed driver initialization is requested to
obtain them. The candidate stays inactive rather than treating missing data as
permission to widen limits.

5. VALIDATION AND BEFORE/AFTER RESULTS
Both exact installed native implementations were compiled unchanged as baselines;
each also built with the isolated caller. Full ROS controllers ran on TONY2/WSL
in new private NETWORK+IPC namespaces with only loopback, FastDDS UDP restricted
to127.0.0.1 and shared memory disabled. publish_joint_control=false prevents even
the actuator trajectory publisher; no servo driver/consumer was launched. Python
subprocess/socket allowlists and ROS graph checks enforce this boundary. No
connection to either physical robot is possible inside this test namespace.

Cases per robot: baseline native, candidate compiled but disabled, candidate
compiled/enabled. Normal and repeat generations, early scopedSTOP, emergency,
ownership-loss/cancellation emergency handoff,500ms watchdog and attempted
heartbeat deadline mutation all pass. Actual source callbacks, timer, real native
acceptance/status and genuine operation3 STOP are exercised. Synthetic packets
are private test authority only. Source times and outputs are retained separately
from Python receipt times. There is no physical-motion claim.

Deterministic tests additionally use the SAME new caller header with each robot's
own installed Watchdog, CHAMP and URDF. They cover341 phase/fault cases per robot,
including149 normal/delivery/end-phase cases. Explicit lifecycle cases confirm
new-generation and restart reset, heartbeat onset preservation, rejected competing
START, wrong STOP, guided exclusion, other velocity/duration exclusion and native
expiry reset. These close the prior manual-test-seam caller gap.

Nominal.15m/s,1s,5ms deterministic sample, BOTH robot configurations:
                               Installed       Isolated candidate
Largest foot-target step       17.360692mm     3.359207mm
Final normal return step        17.360692mm     .486099mm
Largest joint-target step       .373721rad      .083519rad
Authorized active interval      1000ms          1000ms
Native zero sample              1000ms          1000ms
Worst steady relative knee      -2.372710rad    -2.372710rad  (URDF limit FAIL)
Nominal body-pose command        unchanged       unchanged
All-phase largest candidate foot step3.616mm; joint step.085578rad. Normal end
jump.478–.649mm, versus17.072–23.182mm baseline. Source/clock/phase fixtures are
controlled, not reconstructed physical trajectories.

Real isolated ROS normal/repeat received target-step ranges:
 Mayday baseline about.3959–.3963rad; candidate about.0839–.0843rad.
 Jackie baseline about.3965rad; candidate about.0826–.0837rad.
Candidate-OFF agrees with baseline behavior. These are receiver-sampled JOINT
TARGET differences with scheduler/DDS timing variation, not measured servo
velocities, body rocking, floor displacement or hardware speed-limit approval.
Safety STOP target jumps remain intentionally abrupt (about.534rad for several
sampled mid-gait cuts) and are not delayed to make a smoothness metric pass.

Native tests assert no active status evaluated at/after its immutable deadline,
no accepted post-end heartbeat/continuation, unchanged velocity.15, accepted current-generation scoped
STOP and gait-zero; a late old heartbeat cannot revive the stopped owner. The
state flag is not promoted by an envelope reaching zero. Previous installed
Bridge coverage/STOP/refusal validation is reused for unchanged Bridge code;
it was not replaced by a fake success criterion or a broad regression rerun.

The production native loop still evaluates at control invocations. This review
proves no added post-deadline shaping tail or safety-STOP delay; it cannot prove
hard real-time physical immobility at a mathematical deadline. Servo following,
contact, inertia, communication and scheduler behavior remain outside a kinematic
model. The1s authorized bound is not extended to finish a gait cycle. Nominal
position holding continues as before while native gait velocity is zero.

6. READINESS / PRESERVATION
Native integration gate: PASS IN ISOLATION, complete reviewable caller patch.
Relative-joint limit gate: FAIL against listed URDF; actual hardware allowance
and individual embedded calibration/limits not reconciled.
All required motion limits cannot honestly be declared satisfied. Physical
comparison readiness: BLOCKED. Candidate remains inactive on both robots.

No URDF, servo offset, calibration, watchdog, identity/ownership, camera age,
arrival, mission allowance, gait parameter, speed, pulse duration or dashboard
change was made. Both continuous_walking=false. Successful reference
mission-ee4a0e23 and earlier successful/rollback evidence remain protected.
No production rollback is needed. Future separately authorized activation would
require validated robot-architecture builds, backups and the existing stopped
maintenance/readiness procedure; these host test binaries are not to be deployed.

Final read-only snapshot: Runtime healthy IDLE, no active/queued mission, Live
MotionOFF, audioIDLE, both BridgesREADY, accepted current native zero/gait-zero,
no active/pending/quarantined command/stream or active ownership. No source drift
or production service restart was observed. Isolated native test processes have
been terminated; production native/driver/Bridge processes remain running.

7. REVIEWABLE ARTIFACTS
isolated-integration.patch / ISOLATED_NATIVE_MANIFEST.json: complete caller change.
worktree/native/*/champ_base/include/bounded_forward_transition.h: tested caller.
worktree/native/*/champ_base/src/quadruped_controller.cpp: real isolated integration.
CMAKE.log,BUILD.log,ROS_NATIVE_RUN.log,ROS_NATIVE_RESULTS.json,ROS_ISOLATION.json:
  both baseline/default-off/enabled native builds, callbacks and output isolation.
*-caller-sweep.csv, *-CALLER_LIFECYCLE.txt, VALIDATION_SUMMARY.json: deterministic
  phase/lifecycle/safety evidence. No actuator-capable test publisher exists.
KNEE_RECONCILIATION.json,*-kinematic-trace.csv,*-servo-goals.csv: exact numerical
  joint-to-motor conversion and remaining trim/limit bounds.
*-installed.json,*-actuator-resolution.json,*-final-provenance.json,
actuator-source/: authoritative installed paths/hashes and pure conversion sources.
verification/final-state.json,PROTECTED.json,ARTIFACT_HASHES.json: final state and
preservation. Initial shell/parse/namespace-permission harness setup failures
were corrected only in new test scripts; no robot was touched to make tests pass.
'''
(D/'REPORT.txt').write_text(text);shutil.copy2('/tmp/write_native_integration_review.py',D/'write_report.py')
# Preserve exact pure envelope and original native watchdog implementations.
OLD=Path('/home/tkieg/mayday_acceptance_runs/gait-transition-validation-20261122T000704Z')
for r in ['mayday','jackie']:
 p=D/'worktree/native'/r/'champ_base/include';assert(p/'normal_transition_candidate.h').read_bytes()==(OLD/'exact-candidate/normal_transition_candidate.h').read_bytes();assert(p/'command_watchdog.h').read_bytes()==(D/'native-source'/r/'champ_base/include/command_watchdog.h').read_bytes()
assert all(sha(p)==h for p,h in protected.items());hashes={str(p.relative_to(D)):sha(p)for p in D.rglob('*')if p.is_file()and'.git'not in p.parts and'__pycache__'not in p.parts and p.name!='ARTIFACT_HASHES.json'};(D/'ARTIFACT_HASHES.json').write_text(json.dumps(hashes,indent=2));print('Report complete:',D/'REPORT.txt','preserved artifacts',len(hashes))
