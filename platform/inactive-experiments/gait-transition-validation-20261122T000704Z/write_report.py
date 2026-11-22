from pathlib import Path
import json,hashlib,shutil,datetime
D=Path(Path('/tmp/transition-validation').read_text());O=Path('/home/tkieg/mayday_acceptance_runs/forward-gait-d0a6115b-20261121T233508Z');S=json.loads((D/'SUMMARY.json').read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();C=O/'trajectory-bench/normal_transition_candidate.h';state=json.loads((D/'verification/final-state.json').read_text());protected=json.loads((D/'PROTECTED.json').read_text());assert all(sha(p)==h for p,h in protected.items())
report=f'''SMOOTHER NORMAL GAIT TRANSITIONS — VALIDATION ONLY
{datetime.datetime.now(datetime.timezone.utc).isoformat()}
Reference: {O}/REPORT.txt

VERDICT
The existing inactive prototype produces a consistent reduction in modeled normal
foot-target discontinuity on BOTH installed robot configurations. The preserved
17.36mm ->3.36mm result reproduces. The endpoint itself improves17.36mm ->0.486mm.
The composed native gate remains at zero at the same modeled times, and actual
installed Bridge completion code still requires genuine scopedSTOP evidence.

DO NOT DEPLOY THE PROTOTYPE AS-IS. It is suitable for the next narrow native
integration review, but NOT YET qualified for a physical A/B comparison. Missing
production caller safeguards and an existing joint-limit metadata discrepancy
must be resolved without changing safety limits. This task did not deploy,
restart, change configuration, create live authority or issue physical commands.
The successful baselines, including mission-ee4a0e23, remain unchanged.

1. EXACT CANDIDATE AND INSTALLED COMPARISON
Exact original function: trajectory-bench/normal_transition_candidate.h in the
reference directory. SHA256 {sha(C)}.
An immutable copy is retained under exact-candidate/; both test builds use that
same byte-for-byte function, not a rewritten smoothing algorithm.

The helper computes:
 u=clamp(min(now-first_nonzero_gait_output, deadline-now)/50ms,0,1)
 e=u*u*(3-2*u)
 candidate_foot=nominal_foot+e*(raw_CHAMP_foot-nominal_foot)
All xyz OFFSETS from nominal stance are scaled before the EXISTING IK. Nominal
body height, body pose, gait phase generator, speeds, deadlines, Bridge packets
and native watchdog are unchanged. This is an envelope in the existing CHAMP
trajectory path, not a new locomotion controller, stream, publisher or recovery
system. The50ms window remains an OFFLINE candidate choice, not an installed
physical tuning. A velocity-only ramp is not substituted: it leaves swing-height
snapping largely intact.

The helper's parameter named accepted_start is supplied with FIRST NONZERO GAIT
OUTPUT in the original bench. It is NOT proof of native START acceptance. The
current CHAMP startup gate releases output about100ms after motion begins; a50ms
ramp starting at START would already be over before that initial jump.

Current processes were inspected read-only. Mayday nativePID1367 and Jackie1481,
start ticks, mapped library paths/hashes and source/configuration snapshots match
the reference. The four gait/trajectory headers are the same between robots;
Watchdog implementations are not byte-identical: Jackie has additional bounded
retirement/rejection diagnostics. Both exact headers were independently compiled
and tested, rather than using Jackie's safety gate as a substitute for Mayday's.
No relevant installed source drift was found. Both independently extracted gait
parameters and URDF geometry/hash still match their own preserved bench inputs.

Mapped native libraries:
Mayday bb0753fa4bb6100a5685626acdd2edab3e7e850b243853ed29604b47b70e00dc
Jackie 07381d87e9ab81232b1d89ddb658d35cf992dce6ef055385e24b79236c87aa04
Source, PID and hash checks establish installed provenance; these tests do not
execute the mapped ROS shared libraries or prove scheduler/DDS behavior under load.

Both load x limit.50m/s, y.15, yaw1.0, stance.200s, fixed swing.250s, swing height
.017m, nominal height.060m, stance depth0 and COM x offset0, default200Hz control.
Test forward velocity remains.15m/s. Current Find Marvin settings,1s pulses,
continuous_walking=false, camera/arrival/audio/ownership policies were not changed.

2. NORMAL COMPLETION VERSUS SAFETY ZERO
There is no separate native 'normal completion' callback that may move after an
end. Healthy bounded pulses normally reach the immutable native deadline, which
sets inactive/zero with reason command_deadline_expired. Bridge execute/_finish
then classifies completion from accepted current command coverage, elapsed end,
matching owner/generation/sequence, no earlier cancellation/safety fault, and a
separately accepted mission-scopedSTOP. A reason string or gait-zero alone is not
successful completion. The currently corrected500ms native receipt coverage is
used;250ms packet/ACK/STOP admission remains separate.

Event | Existing behavior | Candidate behavior in tested composition
Healthy pulse | native fixed end, then scopedSTOP/completion proof | taper only
  while active before immutable end; same end and proof requirement.
Emergency | matching native operation4/global emergency or legacy exact-zero
  retires immediately; nominal foot targets on next control output | bypass
  taper on inactive state; same abrupt safety zero, no finishing a gait cycle.
500ms watchdog | expired issued/received heartbeat retires before command end |
  identical retirement and zero timing; no recovery tail.
Ownership loss | Bridge ownership/admission invalidation invokes emergency STOP,
  revokes lease and refuses continuation; native itself does not track the
  two-second ownership lease | same native emergency path; no authority restored
  by the envelope. Offline tests INJECT invalidation into the existing path;
  they do not claim to create/test a real lease or historical ownership transport.
Cancellation | fences future sends, STOP and no completed credit even with late
  ACK or cancellation during STOP | identical zero and Bridge refusal behavior.
Native fixed end | always zero, regardless of whether the request later qualifies
  as successful; missing coverage/STOP remains failed | no post-deadline output
  offset; shaping cannot decide future success or substitute for scopedSTOP.

Pre-deadline taper may already be underway before a later safety fault occurs;
it is still within valid active command authority. Once the fault retires the
command, the ordinary immediate safety-zero output wins. The candidate does not
wait50ms after any safety STOP. Wrong/stale STOP cannot certify the current owner.

3. HARDWARE-DISABLED CONTROLLER VALIDATION
New isolated Git worktree: worktree/; existing dirty operational sources were not
edited. Tests contain exact installed Watchdog, CHAMP BodyController/LegController,
PhaseGenerator/TrajectoryPlanner and IK. There is no ROS participant, network
transport, microphone, BSP initialization, servo interface or actuator driver in
the C++ harness. Bridge tests import its pure manager with an in-memory transport;
all published packets remain local fixture data. No hardware output is possible.
Read-only SSH/source/status inspection occurred separately before the tests.

149 normal cases per robot: native bounds300–1000ms in5ms steps, plus1s bounds
with5/10/20/50/100/150/200/245ms START delivery delay. These varying short bounds
are OFFLINE phase stress, not changes to either installed mission pulse duration
or assertions that Jackie admits all those short durations at mission level.
The tested end phases span the.450s gait cycle. All accepted packets obey the
existing250ms admission limit; a separate exactly250ms delayedSTART is refused.

192 safety cases per robot: emergency, ownership-loss emergency, cancellation,
scopedSTOP and attempted deadline mutation across125–975ms in25ms steps; watchdog
expiry across550–950ms in25ms steps. Native active/inactive, generation/sequence,
reason, immutable deadline and zero times match baseline in every paired case.
Accepted scopedSTOP is then verified; wrong-scope STOP and a late heartbeat are
refused and cannot provide completion/restore the retired generation.

Additional focused cases check same-instance successive pulses with state reset,
unchanged steady output, guided-operation bypass, nominal body pose, delayed
control callback, lateSTART refusal and monotonic clock regression. Exact Bridge
_finish/_stop/_ack/_resolve_stop code from BOTH installed versions consumes native
states produced by the offline C++ model. Cases: successful completion, missing
STOP, missing gait-zero, wrong scope, cancellation before/during STOP, ownership
fault, watchdog reason, stale native status at500ms, missing500ms tail coverage,
and late historical acceptance after cancellation. Only genuine normal completion
with verified scopedSTOP earns success. Missing STOP/zero/scope yields uncertain/
quarantine; zero from deadline expiry alone does not earn completed credit.
These are focused interface compositions, not a full ROS/Bridge/server end-to-end
or physical acceptance test. Missing transport/status conditions are explicit
fixtures, not measured production delays.

Initial harness-only failures are retained separately: const accessors needed
copy-by-value with the installed geometry API; expected mutated-heartbeat reason
was corrected to the actual heartbeat_mutated_command; initial zero before a
lateSTART was excluded from the stop-time metric. No production/controller code
or exact candidate was changed to make the tests pass.

4. RESULTS — SAME FOR EACH INDEPENDENT ROBOT CONFIGURATION
Nominal.15m/s,1s bound,5ms control sampling:
Measurement                              Installed       Candidate
Largest whole-pulse foot-target step     17.360692mm     3.359207mm
Largest whole-pulse joint-target step    .373721rad      .083519rad
Final deadline foot-target step          17.360692mm     .486099mm
Final deadline joint-target step         .365911rad      .010832rad
Authorized active duration               1000ms          1000ms
Native zero first sampled                 1000ms          1000ms
Native outcome before scopedSTOP          fixed expiry    fixed expiry
Nominal commanded body pose jump         zero            zero
Remaining active duration after end      zero            zero

Across149 normal phase/delivery cases per robot:
Final baseline foot step17.072–23.182mm; candidate.478–.649mm.
Largest candidate foot step anywhere in tested normal pulses3.616mm;
largest candidate joint-target step.085578rad. No tested normal case worsens the
maximum foot-target step, including the last50ms. All modeled IK outputs finite.
Unsafe/revoked paths retain their abrupt zero behavior; no promise is made to
smooth emergency or watchdog stops. At safety cuts outside shaping windows,
targets are the same before AND at STOP; during shaping, any smaller pre-STOP
offset still returns to nominal immediately, without waiting for its taper.

The nominal first100ms CHAMP startup hold is unchanged. Start shaping occupies
100–150ms; end shaping950–1000ms. Steady150–950ms targets match installed output.
The envelope has850ms equivalent area over the900ms raw-gait-output interval,
versus900ms unshaped:50ms area reduction,5% of the whole1s request and about5.6%
of the raw output interval. With245ms admission delay the same command deadline
leaves755ms active; the candidate does not reclaim/extend the lost time.
The velocity request remains.15, but scaled foot excursions are not guaranteed
to retain the same actual physical walking speed or net displacement.

Body height/roll/pitch requests are identical and nominal in the model. This does
NOT mean physical body pose/settling is unchanged or improved: contact forces,
loads, ground slip, servo dynamics and IMU response are absent. Shaping redistributes
the return excursion INSIDE the last50ms; it does not eliminate that excursion.
Lower swing clearance/premature contact or altered stance-foot motion could still
reduce progress or worsen stability. Those are physical comparison questions.
NORMAL_TRANSITIONS.png/.svg show target steps, not measured body motion.

5. SAFETY COMPATIBILITY AND REMAINING GATES
Command-level compatibility demonstrated, CONDITIONAL on a correct native caller:
- Watchdog is evaluated before trajectory generation; inactive always produces
  existing nominal zero targets; shaping never independently holds an old pose.
- Scope/identity/sequence/deadline validation is the unchanged native gate.
- Accepted boundedSTART state must be stored per generation. Heartbeats do not
  reset its onset. Retired/new generations and controller restarts discard state.
- Only explicitly selected ordinary bounded positive-forward commands can enter
  shaping. Guided updates, reverse/strafe/turn, emergency and independent pose
  paths remain excluded. The exact function has no operation/generation input
  and cannot enforce those gates on its own. Calling it merely when active is
  insufficient: even a guided positive-forward request fits its numeric arguments.
- Command active/gait_zero status semantics must remain unchanged. An envelope
  value0 during authorized startup is NOT stationary proof. Only the existing
  inactive/gait-zero/current owner/accepted scopedSTOP contract proves native zero.

The C++ composition implements this caller as a TEST SEAM to evaluate the exact
function. It is not a native-controller patch or a deployable binary. The original
prototype manually resets state and cannot be copied into production unchanged.
Actual ROS callback interleaving, accepted-versus-refused dispatch integration,
controller restart and packet/generation lifecycle still require the corresponding
small native integration and focused integration checks before enabling it.

Deadline interpretation: on each control invocation at/after native end, both
versions produce zero immediately; no added gait target or cycle-completion tail
is generated. A modeled callback delayed20ms beyond the end zeros on that first
callback exactly as baseline. This does NOT establish a hard real-time physical
stop at the mathematical end. Existing timer/scheduler/transport latency and
servo/inertia settling remain. Native continues publishing nominal position
holds; its trajectory message time_from_start is1/60s. This model does not execute
the downstream servo interface or prove when a physical actuator settles.
No new delay is introduced relative to the existing safety contract; absolute
physical immobility beyond a deadline cannot be certified by this offline test.

Existing limit discrepancy, independently extracted from EACH loaded URDF:
All four modeled knees reach -2.372710rad in both baseline AND candidate;
URDF lower bound is -2.18rad (difference.192710rad). Their full-pulse joint ranges
are otherwise identical, so shaping introduces no enlarged range here. The URDF
also lists1.5rad/s;5ms target differences imply nominal peak74.744rad/s baseline
and16.704rad/s candidate. These are sampled TARGET differences, NOT measured servo
velocities. The installed native publisher does not apply URDF position/velocity
clamps in this path. Model metadata may differ from effective BSP calibration/
mechanical limits, but that mapping has not been established in this validation.
Do not declare the hardware unsafe from these target calculations alone; equally,
do not treat finite IK or a successful past run as resolving a limit discrepancy.
Do not silently widen limits/clamp trajectories or tune other gait parameters.
Reconcile these existing target ranges with verified installed servo-coordinate
calibration/effective limits using records/source before qualifying a new profile.
No new torque, pose or electrical experiment is needed for this software review.

6. DEPLOYMENT RECOMMENDATION / ROLLBACK
Recommendation: RETAIN INACTIVE. Kinematic improvement PASS; scopedSTOP/expiry
compatibility PASS in the explicit offline composition; production integration
qualification and physical-comparison readiness BLOCKED by the items above.
No production binary/configuration, speeds, pulses, camera/arrival/ownership/audio
policy, dashboard, source file or service was changed. No restart or activation
occurred. There is no new production rollback to perform.

Before a future separately approved activation: make the smallest change inside
the existing native controlLoop using the caller invariants above, default OFF;
validate that actual integration against both current controllers. Preserve
per-robot calibration; do not replace either Bridge or enable continuous walking.
Archive the CURRENT executable/mapped libraries, source, launch parameters,
configuration, modes/ownership and hashes before any activation. The installed
paths/hashes are recorded in each *-installed.json. This task preserves provenance
and the running baseline, not a newly deployed native rollback archive.

If an eventual candidate trial regresses, use the established stopped maintenance
procedure to restore that robot's exact pre-trial native binary/configuration or
its verified disabled profile. Re-establish current controller identity, Bridge
synchronization and accepted native/scoped zero before any future motion. Do not
restore whole old Runtime/Bridge releases or force-clear readiness. No rollback
commands were executed or speculative live binary replacement prepared here.

7. MINIMAL SUPERVISED PHYSICAL COMPARISON — CONDITIONAL, NOT STARTED
Only after the integration/limit gates are closed and the operator separately
approves activation and physical actions:
- Keep.15m/s,1s bounds, bounded-pulse mode, freshness/arrival/ownership and all STOP
  behavior unchanged. Test one robot at a time and retain each robot's calibration.
- Score TWO straight forward pulses per robot for baseline and TWO for candidate,
  with a fixed external side view showing body AND feet, a floor scale and marks.
  Use existing admitted controls. The current generic Forward/local-motion route
  returns409 and is not an equivalent guarded pulse; do not bypass it or fabricate
  authority. If only normal Both Find Marvin provides an admitted Jackie action,
  score the first two forward pulses in operator-started baseline/candidate runs;
  preserve the normal arrival lifecycle, and do not add a new test endpoint.
- Keep starting location/heading, floor, load, power setup and external viewpoint
  comparable. Associate each scored action with native generation/accepted request,
  immutable end and genuine scopedSTOP. A phone view alone cannot establish native
  acceptance; an accepted command alone cannot establish physical travel.
- Measure net forward displacement AFTER settling, greatest forward position and
  backward excursion from it, body pitch/roll/settling where calibrated, and time
  from STOP to first fresh advancing camera frame and to the first fully usable
  mission evidence window. Keep frame age and consensus eligibility separate.
- Accept only if useful retained progress is preserved/improved, body disturbance
  is reduced and no STOP/authority/arrival regression occurs. A smoother trajectory
  with less net progress fails the goal. Stop the comparison on an unsafe symptom.
  Do not deliberately induce watchdog/authority failures through physical motion;
  those checks remain offline.

Past phone mission-08bfff7b demonstrates retained forward progress and successful
arrival, not physical benefit of this candidate. mission-ee4a0e23 remains the
latest successful reference selected by the user. No new physical improvement,
arrival repeatability or camera benefit is claimed by this validation.

8. FINAL STATE / EVIDENCE
Final existing readiness snapshot: Runtime healthy IDLE, no active/queued mission,
Live MotionOFF; both BridgesREADY, identity/currentness checks passed, inactive,
accepted native zero/gait-zero, no stream/pending/quarantine/active ownership.
Audio exchangeIDLE. These are native readiness criteria, not fresh hardware torque
or servo-register measurements. All481 protected production/reference hashes are
unchanged. Recordings and successful/failed mission evidence remain untouched.

Key files:
INSTALLED_COMPARISON.json and *-installed.json: exact sources/process/config hashes.
SUMMARY.json; *-controller-sweep.csv: all paired phase/safety results.
*-joint-ranges.csv and *-edges.log: joint limits, steady/successive/guided/tick cases.
*-cpp-native-evidence.json and BRIDGE_COMPLETION.json: scopedSTOP and classification.
worktree/controller_sweep.cpp,edge_cases.cpp,native_evidence.cpp,bridge_test.py:
  reproducible non-actuating test sources. build_transition_validation.py builds
  the phase sweep; edge/Bridge build commands and compiler logs are preserved.
verification/final-state.json: final existing readiness check.
PROTECTED.json and ARTIFACT_HASHES.json: unchanged originals and new evidence.
'''
(D/'REPORT.txt').write_text(report)
(D/'PHYSICAL_COMPARISON.txt').write_text(report[report.index('7. MINIMAL SUPERVISED'):report.index('8. FINAL STATE')])
(D/'CALLER_REQUIREMENTS.txt').write_text(report[report.index('5. SAFETY COMPATIBILITY'):report.index('7. MINIMAL SUPERVISED')])
shutil.copy2('/tmp/write_transition_validation_report.py',D/'write_report.py')
# Exact original safety source remains unmodified in both robot builds.
for r in ['mayday','jackie']:
 installed=json.loads((D/(r+'-installed.json')).read_text())
 for p,entry in installed['sources'].items():assert (D/'worktree'/r/Path(p).name).read_text()==entry['text']
assert all(sha(p)==h for p,h in protected.items())
hashes={str(p.relative_to(D)):sha(p)for p in D.rglob('*')if p.is_file()and'.git'not in p.parts and p.name not in ('ARTIFACT_HASHES.json','core')and p.suffix!='.pyc'}
(D/'ARTIFACT_HASHES.json').write_text(json.dumps(hashes,indent=2));print('Report complete:',D/'REPORT.txt','artifacts',len(hashes))
