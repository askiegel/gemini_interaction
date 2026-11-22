# Mayday + Jackie verified working baseline — 2026-11-22

Tag: `both-find-marvin-working-2026-11-22`  
Branch: `backup/both-find-marvin-working-2026-11-22`  
Existing repository: https://github.com/askiegel/gemini_interaction

This is a backup of the **installed working bounded-pulse platform**, not an
experimental development checkout. Its parent is the existing remote `main`
commit `10a6f94bd3e9cc3b14062ecdfe1b5c058c041798`. The deployed Runtime's original
Git HEAD was detached at `f124151`; its uncommitted installed changes were
captured without committing, resetting or switching the production checkout.
No branch history was rewritten. `main` is not changed by this backup.

## Verified successes

| Parent | Recorded UTC start -> finish | Duration | Mayday F/A/S | Jackie F/A/S |
|---|---|---:|---:|---:|
| mission-ad6db4f9 | 02:37:31.721073 -> 02:39:07.663054, Nov 22 | 95.941981 s | 4/4/0 | 11/11/3 |
| mission-ef3849f7 | 14:25:15.561054 -> 14:27:33.344474, Nov 22 | 137.783420 s | 6/6/0 | 17/23/3 |

Both parents correctly finalized BOTH_ARRIVED, with qualified child arrival and
genuine parent/child-scoped native STOP. Jackie associated reflector ranges were
0.386000007 m and 0.391000003 m against <=0.3949 m, with fresh native Marvin ID 0
imagery and the installed multi-frame identity/primary endpoint rules. Both
12-second microphone recordings qualified three mission-associated beacon chirps;
software playback completed. Human audibility was not independently confirmed.
229/229 and 340/340 recorded ownership renewals validated. Public summaries and
original reports are under `platform/baselines/`; complete original mission,
native/STOP, camera/LiDAR, ownership, audio and video records are in encrypted WD
recovery, with their original artifact manifests verified before backup.

## Active configuration

- `continuous_walking=false` for both robots; bounded forward/alignment pulses.
- Forward 0.15 m/s for 1 second; search 0.80 rad/s for 1 second.
- Fine alignment 0.40 rad/s: Mayday 0.5 s, Jackie 1 s.
- Existing scoped STOP/fresh acquisition between actions; native watchdog/status
  protections 500 ms, ownership heartbeat 2 s, camera source age strictly <750 ms.
- Existing arrival, audio, identity, authorization and cancellation criteria.
- Persistence optimization active: `world/model.py` SHA-256
  `75ff082f61fae89ddb5cc17b119d452e22ba539a8c278fd238b6f15f65c98f0d`.
- 50 ms gait smoothing remains **inactive**. Continuous code retained in the
  installed source is **inactive for Find Marvin**; generic release directory
  names containing `continuous-walking` do not override the false mode setting.

The latest capture matches all 512 protected baseline hashes. Fresh robot source
capture additionally matches all 86 Mayday and 70 Jackie recorded Bridge/startup
parameter/native-library fingerprints. See `platform/NATIVE_BASELINE_SOURCE_VERIFICATION.json`.

## Layout and restore entry point

Root application files are the exact active `cognitive_deployed` source, except
this backup README and the backup-only `.gitignore` additions; their original
administrative files are preserved in `platform/metadata/`. Source code/config
files are not tuned or edited by the backup.

- Root -> `/home/tkieg/robot_services/cognitive_deployed` (Runtime).
- `platform/tony2/rootfs/home/tkieg/robot_services/cognitive` -> supporting
  voice-relay/dashboard/audio source actually used by the current services.
- `platform/tony2/rootfs/home/tkieg/vision_server` -> active vision service source.
- `platform/{mayday,jackie}/rootfs` -> each robot's original absolute paths,
  including active release, ROS 2/CHAMP/driver sources, calibration, configuration,
  service units/drop-ins, wrappers and BSP sources.
- `platform/tony2/rootfs/etc/systemd/system` and robot equivalents -> units.
- `SNAPSHOT_MANIFEST.json` records original SHA-256, modes, uid/gid and package
  versions. `SYMLINKS.json` preserves links as metadata, not unsafe host links in
  the checkout. Reconstruct links only within the correct robot/host image.
- `platform/tony2/windows` contains passive Windows NTP/network/startup records.
- `platform/inactive-experiments` contains candidate source and limit reports;
  these must never be selected automatically by restoration.

Read [RESTORE.md](RESTORE.md) before installation. This backup does not execute
any installer, controller, calibration routine, restore or service restart.
Exact ARM binaries and vision weights are on WD, omitted from GitHub where
unnecessary; `WD_ONLY_FILES.json` records their hashes. GitHub recovery can rebuild
from the captured sources/package versions; binary-identical rebuilding has not
been demonstrated. WD recovery retains the exact installed binary bytes.

## Known limitations

Completion repeated under the observed conditions with the same robot boots,
controller/Bridge sessions and Runtime process. This is not post-reboot physical
repeatability or universal reliability. Initial poses, lighting, power and workload
were not controlled. Latest follower gap median/p95 was 1.006/1.350 s versus
1.020/1.269 s; publication/persistence was 257/291 ms versus171/198 ms. More
alignment actions made the latest run longer. No measured gain in physical travel
or reduced rocking is claimed. Earlier intermittent audio stalls and the prior
adapter-associated actuator loss are not proven fixed by these successes.
Effective knee-servo limits, MCU trims and mechanical clearance remain unresolved;
valid host count ranges do not certify mechanical safety.

This is a software/configuration recovery snapshot, not an SD-card/Windows OS
image. Flashed MCU state/servo EEPROM registers and unverified mechanical
calibration cannot be inferred from copied firmware source or BSP files.

## Security and archived experiments

No private keys, live API/ownership tokens, private environment files, Wi-Fi
credentials, raw process environments, personal audio or dashboard videos belong
in this public repository. They are kept only in AES-256 encrypted WD recovery
where necessary. Unrelated GitHub/default SSH private keys are omitted entirely.
`platform/tony2/service-environment.example` preserves nonsecret settings; replace
its credential placeholder from protected recovery or deliberately re-provision.
Do not use a placeholder as authority or weaken host-key verification.

Existing exact persistence rollback documentation is under
`platform/recovery-history/bounded-pulse-efficiency-20261122T015817Z/ROLLBACK.txt`.
Pulse/continuous reapplication records and inactive smoothing reports are kept in
separate archival directories. They describe history, not permission to activate
old settings or run scripts automatically. Keep the successful pulse mode.
