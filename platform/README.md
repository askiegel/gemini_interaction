# Mayday + Jackie — demo-accepted system, November 23, 2026

Annotated backup tag: `both-find-marvin-demo-accepted-2026-11-23`  
Branch: `backup/both-find-marvin-demo-accepted-2026-11-23`  
Repository: https://github.com/askiegel/gemini_interaction

This tree is assembled from fresh copies of the **actual deployed** TONY2 Runtime,
supporting services, Mayday and Jackie code/configuration. Uncommitted installed
changes are included; production checkouts were not reset, switched or changed.
Its parent is the protected public November 22 snapshot. That tag and existing
repository history are preserved; `main` is not changed by this backup.

## Accepted physical missions

Four successive acceptance trials (UTC November 24; local Chicago November 23):

| Mission | Leader | Follower | Authoritative result | Associated follower range |
|---|---|---|---|---|
| mission-9eba1664 | jackie | mayday | BOTH_ARRIVED | 424.0 mm |
| mission-e4455f77 | mayday | jackie | BOTH_ARRIVED | 393.0 mm |
| mission-83fea9b1 | jackie | mayday | BOTH_ARRIVED | 424.0 mm |
| mission-cbb2881d | mayday | jackie | BOTH_ARRIVED | 390.0 mm |

Both child arrivals and genuine scoped native STOPs were independently checked
against the retained results using the deployed presentation validator. The
original records, native body/tag/reflector evidence, timestamps and acceptance
recording are retained on WD in encrypted recovery. Public summaries are in
`platform/acceptance/SUCCESS_MISSIONS.json`.

Earlier reverse-role `mission-d2d6fba7` also genuinely completed sensor-qualified
BOTH_ARRIVED (Jackie leader, Mayday follower). Jackie-follower reference successes
`mission-ad6db4f9` and `mission-ef3849f7` are included as retained references.
These observed successes establish this demo baseline, not universal reliability.

## Deployed behavior preserved

- Shared bounded follower: forward 0.15 m/s for 1 second; alignment 0.40 rad/s.
- Mayday follower search 0.40 rad/s; Jackie follower search 0.80 rad/s.
- 64 movement actions and 25 search turns; `continuous_walking=false`.
- Shared yellow-body tracking, ROI/body corroboration and three-frame identity.
- Shared Marvin AprilTag ID 0 assistance; tag alone does not grant forward travel.
- Current reflector projection and same-image tag/native STOP arrival verifier.
- Mayday operator-defined supervised boundary 434.5 mm and +2.047226-degree
  optical-Y mapping correction; Jackie boundary 394.9 mm remains unchanged.
  Restore the deployed policy and its provenance, not a newly inferred geometry.
- STOP-gated recovery for known stopped heartbeat/deadline failures: uncertain
  actions remain failed and charged; fresh stationary/authorization/tracking
  proof is required before another independent bounded action. Watchdogs remain.
- Gait smoothing remains inactive; no continuous walking was enabled.

Deployment identifiers: recovery `11c9e1632f611a5a406a4d2db37a0dcd358ad8ec`,
dashboard `aa3527ca61b07b1cc6f67b97ba3b88a7eed8cdb0`, mapping `b99b7e6`,
parity `a5cf8077`, diagnostics `fe9de82`, references `4cf5b2e`, shared tag navigation
`56a26d4`, Mayday search adjustment `99308f9`. The manifest records actual deployed
content hashes; directory names containing continuous-walking do not override
bounded mode. Existing deployment and exact rollback records are archived.

## Source layout and recovery

- Repository root -> `/home/tkieg/robot_services/cognitive_deployed` on TONY2 WSL.
- `platform/tony2/rootfs/home/tkieg/robot_services/cognitive` -> actual dashboard,
  voice relay/audio and supporting services; keep this separate from Runtime.
- `platform/{mayday,jackie}/rootfs` -> original per-robot paths, ROS/CHAMP source,
  Bridge, configuration/calibration, wrappers and service definitions.
- `platform/*/SNAPSHOT_MANIFEST.json` and `SYMLINKS.json` -> source hashes,
  original ownership/modes, dependencies and link targets.
- `SOURCE_MAPPING.json` -> every reviewed copied source/configuration path.
- `WD_ONLY_FILES.json` -> exact binaries/models/large data retained on WD.
- `RESTORE.md` -> staged restoration instructions for each host.

Private environment, ownership credentials, SSH identity and network recovery
material are **not public**. Exact originals are in AES256 encrypted WD recovery;
credential templates are explicitly marked. No recordings or microphone audio
are published here. Do not replace required authority with placeholders.

This is a deployable software/configuration backup, not a Windows/WSL/SD-card OS
image. Vendor/OS/ROS packages must be rebuilt from captured versions. Exact custom
ARM binaries are retained on WD. Flashed MCU state, servo EEPROM values and
mechanical placement cannot be established from source copies. No restore,
service restart or physical mission was performed by this backup task.
