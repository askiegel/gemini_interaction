# Restore longer_distance_improved_gait_CHAMP

This is the exact accepted software/configuration composite at deployment
8a29702149c371d93e8290805cbe21f997813d97, not a checkout of an old Git HEAD.
The public backup branch and annotated tag are
`backup/longer_distance_improved_gait_CHAMP` and
`longer_distance_improved_gait_CHAMP` in
https://github.com/askiegel/gemini_interaction.

## Verify before restoring

Use a new isolated directory, not a production checkout. Clone the public
repository and check out the annotated tag. Compare its peeled commit to the
independent backup receipt, run `git fsck --strict`, and verify
`sha256sum -c SHA256SUMS.txt` in that checkout. The public tree contains source,
non-sensitive configuration and restoration metadata only.

On the verified WD volume, the directory is
`F:\longer_distance_improved_gait_CHAMP` (WSL
`/mnt/f/longer_distance_improved_gait_CHAMP`). Verify `SHA256SUMS.txt` there.
`working-platform.tar.gz` contains exact non-sensitive installed source, custom
binaries and models in original host layouts, with ownership/mode/link metadata.
`accepted-system.git.bundle` contains the public backup branch, tag and history.
Clone that bundle into a NEW directory and compare branch/tag/commit and source
checksums independently of an existing repository.

`private-recovery.tar.gz.gpg` contains original private configuration, original
manifests, service environments, private robot-access recovery, dependencies,
calibration images/maps, original native tar snapshots, development preservation,
and all three acceptance directories with their original checksums and recordings.
The archive uses GnuPG AES256 and an independent per-backup recovery passphrase
with SHA512 iterated derivation and integrity protection. The recovery key is
stored separately under the established protected WSL/Windows key procedure;
its locations are in the WD receipt. The key is NEVER on GitHub or F:. Preserve a
separate secure key copy before retiring TONY2. Do not print it or put its value
on a command line. Use GPG's secure prompt or `--passphrase-file` on the protected
key file and decrypt into a new mode-0700 local staging directory. Verify the
inner FILES_SHA256SUMS before using any contents. No plaintext private archive
was written to WD. Without the separate key, private originals are unrecoverable;
credentials would need explicit reprovisioning, not bypassed authentication.

Inspect tar paths and SYMLINKS.json before extraction. Never unpack blindly over
`/` or run an archived installer. Keep absolute symlinks confined to staged host
trees until their intended destinations exist. exFAT does not preserve Linux
metadata on loose files: use archive headers and snapshot manifests, including
original uid/gid/mode/mtime and recorded symlink targets. Original native capture
tars inside encrypted recovery provide unmodified link and directory metadata.

## TONY2 / WSL

Restore public repository root source to
`/home/tkieg/robot_services/cognitive_deployed`; supporting development/dashboard/
voice source lives separately at `/home/tkieg/robot_services/cognitive` under
`platform/tony2/rootfs` or the corresponding archive tree. Do not substitute the
development copy for the deployed Runtime; DEPLOYED_VS_DEVELOPMENT preserves
the differences. Original Runtime README/gitignore are in platform/metadata.
Restore captured vision/ROS workspaces, host wrappers, systemd units/drop-ins,
WSL/network/time configuration and Windows startup-task exports as applicable.
Windows-specific evidence is private. Current captured process activation and
loaded paths distinguish the exact deployed modules from stale checkout HEADs.

Recreate Python environments from each host's captured `venvs`/pip freeze and
system packages from dpkg inventories. Preserve ROS Humble and architecture,
ABI and vendor package versions; no claim of future package-download availability
or binary-identical rebuilding is made. Restore exact custom binaries from WD
when rebuilding is not appropriate. The source/dependency manifests identify
original absolute paths, versions and source fingerprints. Live .venv caches,
rebuildable build/log directories and installed OS package payloads are excluded.

Restore original .env, ownership key files and needed robot SSH identity privately
with their original permissions. Encrypted process environments preserve the
actual file references; template placeholders in public files are not credentials.
Do not restore mutable WorldModel mission authority, old live leases, expired
permits, PID/socket files or historical STOP certificates as current authority.
Keep operational services under their persistent-service policy; an actual future
restoration requires a separate authorized maintenance window. This backup task
did not restart any service or perform a restoration.

## Mayday (ROS domain 42)

Restore ONLY Mayday's captured rootfs and symlink targets, including
`/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh`, referenced native/gait
release directories, `/home/ubuntu/ros2_ws`, camera calibration, LiDAR registration,
BSP/servo parameters, ALSA/acoustic configuration, robot Bridge, communication
wrappers, unit/drop-ins and captured loaded parameter files from /tmp where used.
Actual executable/library maps and systemd ExecStart identify the active release;
a generic `robot_bridge` working-directory file is not necessarily the loaded app.
Restore exact native controller libraries/executable and the ROS install overlay
with its original ordering. Do not swap Mayday calibration for Jackie calibration.

## Jackie (ROS domain 43)

Restore ONLY Jackie's rootfs and dependencies, including
`/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh`, its referenced native/gait
release and guarded-control wrappers, ROS/BSP trees, camera/LiDAR calibration,
resident ownership authentication and the actual ordered service/parameter paths.
Use Jackie's own native binaries and serial/servo configuration. Shared physical
design and arrival number do not justify sharing camera registration or reference
geometry between robots. Private credentials belong only in their original
restricted paths after decryption.

## Preserved behavior and stationary validation

The exact source/configuration preserves improved CHAMP gait and stance hold;
normal +0.15 m/s x 1.5 s bounded walking, existing qualified shortening; current
search/steering speeds; persistent visual tracking and cylinder-optional distant
following; both inclusive 0.4345 m follower boundaries; shared 77-action allowance;
positive reflector association, post-step forward hold, endpoint alignment and
arrival verification; LiDAR navigation/ranging with the supervised mission's
obstacle envelope disabled; acoustic beacon recovery; native scoped STOP, 500 ms
watchdog, ownership/authentication, existing renewal cadence/deadlines and ACK/
STOP recovery. No arbitrary timing or calibration adjustment belongs to restore.

First validate offline hashes, parameter order, sensor identity, calibration
fingerprints and source imports. Any later native startup synchronization must
use the existing zero-only admission/STOP mechanisms; do not invent continuity
of historical sessions or revive old mission authority. Confirm both native
controllers are stopped and Runtime IDLE before separately authorized supervised
motion. Do not launch a stored mission, play audio or run motion tests merely
because this restore document exists.

## Accepted evidence and limitations

Encrypted recovery preserves accepted-203c1fcb-20261129 (Mayday leader / Jackie
follower, 0.2594999969 m), accepted-6c13fe87-20261129 (Jackie leader / Mayday
follower, 0.4320000112 m), and accepted-b54c0617-20261129, including recordings,
raw arrival images/scans, positive identity, original scoped STOPs, action durations,
recovery evidence and manifests. The older 6c13fe87 record lacks its full historical
parent recovery history. That gap remains documented; no missing evidence is
invented. The two role trials have different documented deployment revisions;
8a29702 is the current accepted restore authority. A successful run is not a
promise of universal physical or transport repeatability.

This is a complete captured application/robot software recovery snapshot, NOT a
Windows/WSL/SD-card disk image. Generic OS/ROS packages require installation from
captured inventories. MCU flash readback, servo EEPROM/trim dumps and mechanical
camera mounting/robot placement are unavailable unless separately recorded.
Physical restoration, movements and package rebuilding were not performed.
The November 22/23 protected checkpoints, all November 29 original acceptance
archives and separate dance development remain untouched.
