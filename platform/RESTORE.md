# Restore the demo-accepted TONY2 + Mayday + Jackie system

## Verify media first

GitHub: clone `https://github.com/askiegel/gemini_interaction`, fetch tags and check
out `both-find-marvin-demo-accepted-2026-11-23` into a NEW directory. Verify the
annotated tag/commit against the backup receipt; run `git fsck --strict` and
`sha256sum -c GITHUB_FILES_SHA256SUMS` from the checked-out root.

WD directory: `F:\Mayday_Jackie_Backup_2026-11-23_Demo_Accepted`.
Run `sha256sum -c SHA256SUMS` there before opening archives. The Git bundle contains
the public snapshot/history and tag. `working-platform.tar.gz` preserves the
original host layouts, modes, ownership and symlink metadata. Exact native ARM
binaries and models omitted from GitHub remain in that archive.

`private-recovery.tar.gz.gpg` contains necessary private configuration and complete
mission evidence/recordings. Its separate recovery key is not on GitHub or F:.
The backup receipt names the protected WSL/Windows key files. Preserve another
secure copy before retiring TONY2. Without the key, private originals cannot be
decrypted; credentials must be deliberately re-provisioned.

Decrypt only into a new protected local staging directory using GPG's secure
prompt or a mode-600 passphrase file. Do not put the key on a command line or in
shell history. Inspect archive paths and manifests before extraction. Never
extract over `/` or run archived installers/activation scripts automatically.

## TONY2 / WSL

Restore the repository root to `/home/tkieg/robot_services/cognitive_deployed`;
restore the supporting tree separately to `/home/tkieg/robot_services/cognitive`.
Restore captured vision and host ROS workspace paths only when applicable.
Use captured package/pip inventories to recreate virtual environments. Restore
service units/drop-ins, wrappers, domain isolation, NTP/routing and Windows WSL
startup exports from the TONY2 snapshot. Original runtime README/gitignore are
preserved in `platform/metadata` because this backup's root documents recovery.

Restore the original private `.env`, ownership key files and explicitly needed
robot SSH key/known-host identities from encrypted recovery, with original
permissions. Alternatively re-provision those credentials without weakening
checks. Never use `service-environment.example` placeholders as operational
credentials. Keep API keys, tokens and private SSH material out of public Git.

## Mayday

Use ONLY `mayday/rootfs`, its own calibration, native libraries and package
versions. The active Bridge Python path is
`/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh/bridge/app.py`;
current wrappers/drop-ins also reference other preserved release directories.
The native controller executable is under the same release's `champ_install`.
Restore the actual ordered units/wrappers instead of guessing from working
Directory names. Restore `/home/ubuntu/ros2_ws`, BSP/proxy source and installed
custom binaries from WD where applicable, including symlink targets. ROS domain42.
Preserve the current camera mount/framing; recorded arrival geometry is the
current supervised configuration, not permission to borrow another threshold.

## Jackie

Use ONLY `jackie/rootfs` and its own calibration/configuration. Active Bridge:
`/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/bridge/app.py`.
Restore matching native controller/ROS/BSP paths and wrappers. ROS domain43.
Preserve resident ownership authentication, lease renewal, initial STOP and
watchdog configuration; restore owner credentials privately. Do not remove
admission restrictions merely to make startup succeed.

## Link/ownership and validation

exFAT does not retain Unix permissions. Archive headers and original manifests
record modes, uid/gid and link targets. Reconstruct symlinks only inside the
correct staged host tree; never blindly follow archived absolute symlinks onto
the backup computer. Use the original role-specific source/parameter order.

Do not restore mutable WorldModel mission authority, active leases, expired
permits, socket/PID files or old STOP records as current authority. Historical
records are diagnostic evidence only. Keep Live Motion OFF. A future restore
requires an explicit maintenance window, stationary readiness validation and
operator approval before any physical mission. Native controller sessions and
Bridge epochs may change after restoration and require the existing zero-only
startup synchronization; never fabricate continuity from historical receipts.

Preserve camera/LiDAR policies, body recognition, ID0 processing, 64/25 budgets,
current speeds and inactive smoothing/continuous modes. Do not enable archived
experimental candidates. Exact deployment/rollback records describe their
original state and hashes; review their old assumptions before running anything.

This backup was verified by copied-file/archive hashes, Git recovery and fresh
source comparisons. It was not restored onto robots or a replacement OS. MCU
flash readback, servo EEPROM/trim and physical placement are outside the software
snapshot; package reinstall availability and binary-identical rebuilding are
not guaranteed. All inaccessible/excluded items are listed in the receipt.
