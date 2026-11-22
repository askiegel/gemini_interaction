# Restoration instructions — staged recovery only

No restoration was performed by this backup. Do not extract anything over a
running installation. Use a NEW staging directory first. Future service activation
requires a separately authorized maintenance window; keep Live Motion OFF and
robots stopped throughout preparation. Do not run archived bringup/install/torque,
firmware-flash, calibration, mission or deployment scripts merely to restore files.

## 1. Verify and inspect independent media

GitHub: clone the existing repository and check out tag
`both-find-marvin-working-2026-11-22`; compare its commit with the backup receipt.
Run `git fsck --strict`. `GITHUB_FILES_SHA256SUMS` covers the reviewed published tree.
WD: verify `SHA256SUMS` before opening archives. `working-platform.tar.gz` contains
the original host/robot layout under `working-platform/`; it needs no secret key.
`private-recovery.tar.gz.gpg` is AES-256 encrypted. Recovery key locations are
listed in the local backup receipt, never in this public repository. Keep a secure
copy of that key separately before retiring TONY2. Without it, the private archive
cannot be recovered; source/configuration remains available and credentials must
be deliberately re-provisioned. The WD drive does not contain its decryption key.

Example DECRYPTION into a NEW protected local staging area only:

    umask 077
    mkdir -m 700 /new/protected-staging
    gpg --output /new/protected-staging/private-recovery.tar.gz --decrypt private-recovery.tar.gz.gpg

Supply the saved key through GPG's secure prompt or a mode-600 passphrase file;
do not put it in command history. Inspect tar member names before unpacking.
Never use `tar -C /` against an unreviewed archive. Encryption/archived extraction
is file recovery, not authorization to activate physical controllers.

## 2. Restore the correct paths and dependencies

On TONY2 WSL, preserve the runtime/supporting split:
- Runtime root source -> `/home/tkieg/robot_services/cognitive_deployed`.
- Dashboard/voice/audio supporting source -> `/home/tkieg/robot_services/cognitive`.
- Vision -> `/home/tkieg/vision_server`.
- Host ROS source/install configuration -> `/home/tkieg/ros2_ws`.

On each ARM64 robot, use its OWN `{robot}/rootfs` files and original paths, not the
other robot's calibration. Current native/Bridge paths are:
- Mayday `/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh/`
  (`champ_install/champ_base` native, `bridge/app.py`).
- Jackie `/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/`
  (`guarded_install/champ_base` native, `bridge/app.py`).
- Both camera relays use `/home/ubuntu/robot_bridge/camera_relay.py`.
- ROS packages/driver/calibration -> each `/home/ubuntu/ros2_ws`.
- BSP/proxy files -> each `/home/ubuntu/mini_pupper_bsp`,
  `/usr/local/lib/python3.10/dist-packages/MangDang`, `/var/lib/mini_pupper_bsp`.

Captured `SNAPSHOT_MANIFEST.json` files supply dpkg versions, Python freeze output,
original file hashes/modes/uid/gid and omitted transient paths. Restore matching
Ubuntu/ROS Humble architecture first. Recreate each Python venv at its original
absolute path from that host's recorded freeze inventory and requirements;
virtualenvs/caches were intentionally not copied. Rebuild ROS only in isolated
non-actuating storage with the captured sources and matching dependencies. For
bit-identical native recovery use WD's exact binary files and compare the captured
library hashes. Rebuilding from source does not itself guarantee identical bytes.
Vision `yolov8n.pt` is on WD with its hash; do not silently substitute another model.
ROS install symlinks were retained in `SYMLINKS.json`; restoring regular files
without those links is insufficient. File archives retain modes and original
metadata; review ownership against the destination's user IDs before installation.

## 3. Credentials, calibration, network and startup

Decrypt private files only in protected storage. Map
`private-recovery/{tony2,mayday,jackie}/rootfs/...` back to each original path,
including `.env`, ownership key(s), SSH access/host verification and Wi-Fi files
where intentionally retained. Preserve 0700 private directories/0600 credential
files. Host keys belong to their original robot; do not clone identities across
robots. Alternatively explicitly re-provision matching ownership credentials and
SSH trust. Do not copy cached mission authorization or revive an old live lease.
Process environment captures are historical recovery evidence; do not blindly
export all their session/runtime variables. The nonsecret environment example
contains the current inline camera/LiDAR calibration and AprilTag file selection.

Restore the exact camera/arrival calibration files and per-robot CHAMP joint/link/
gait configuration from the snapshot. Keep `continuous_walking=false` on BOTH
robots; preserve the recorded speeds and inactive smoothing state. Do not alter
URDF limits, servo trims, firmware or native protections during recovery.

Review captured units/drop-ins and wrappers, especially:
- TONY2 `mayday-cognitive-runtime.service` (deployed root),
  `mayday-voice-relay.service` / `mayday-vision-server.service` (supporting root),
  persistent route service/timer and endpoint restoration definitions.
- Robots `mayday-bringup.service`, `mayday-robot-bridge.service`,
  `mayday-camera-relay.service`, BSP/proxy and LCD startup dependencies.
- `/usr/local/libexec/mayday-bringup-preflight` and priority wrapper,
  referenced release wrapper scripts and robot ROS transport XML.
Use the captured unit enabled-state inventory; do NOT enable every historical
unit in `/etc/systemd/system`. Do not recreate the retired startup hold.

Windows NTP and WSL networking/startup values are documented under
`tony2/windows`, alongside `.wslconfig`; WSL route/endpoints scripts are in
`tony2/rootfs/usr/local/sbin`. Reapply only after checking interfaces, addresses,
firewall and adapter names on the restored host. Robot NTP/time-sync config is in
its own rootfs. Do not infer servo-rail voltage/current from host power telemetry.

## 4. Readiness and evidence before any later physical trial

Restore service definitions only after inspecting their ExecStart paths and
recreating dependencies; a future authorized activation may require daemon-reload
and starting only the intended services. No such action is part of this backup.
Read-only checks must establish Runtime IDLE, Live Motion OFF, identity/session
binding, Bridge READY, no active command/stream, gait-zero/zero axes, working clocks
and fresh camera/LiDAR sources. Historical scoped STOP receipts demonstrate the
saved missions; they cannot authorize a new boot or replace a new genuine scoped
STOP under the current native contract. Never restore mutable WorldModel state
over newer evidence. If needed, recover old evidence into the original acceptance
run directory names without treating it as current authority.

Both complete successful baseline directories are in encrypted recovery under
`evidence/`; their original ARTIFACT_HASHES.json files verified before copying.
Use their recorded relative inventories to recheck retained evidence. The older
successful ee4a0e23 reference is retained too. Baseline reports contain historical
absolute paths; preserve them as evidence or use an explicit staging path map.

## 5. Rollback and limits

The existing persistence rollback/reapplication documentation is preserved in
`recovery-history/`. Do not execute it during file verification. No hardware
firmware readback, actual MCU trim/register dump, servo initialization or
mechanical-clearance measurement was performed by this backup. This is not an OS
image or a proof of physical behavior after restoration. Those limitations remain
explicit; gait smoothing and continuous Find Marvin must remain inactive.
