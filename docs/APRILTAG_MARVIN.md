# AprilTag Find Marvin

This feature uses the existing FIND_OBJECT / Marvin mission, Runtime loop,
World Model sensing, guarded movement primitives, STOP, BLOCKED_WAIT and search
budgets. It does not start another mission controller or ROS node.

Select **AprilTag 36h11 · ID 0** in the existing webpage. Button, typed and
recognized speech submissions carry `marvin_target_mode="apriltag"`. Runtime
reports the accepted mission configuration. Other clients must explicitly supply
that field. Omitted mode retains legacy `gemini` behavior for rollback; an AprilTag
mission never falls back to Gemini, YOLO or an old semantic tracker. Modes are
scoped to the mission owner and both perception episodes are cleared at a change.

OpenCV's installed `cv2.aruco.ArucoDetector` uses
`DICT_APRILTAG_36h11`, ID 0, subpixel corner refinement, zero error correction and a 103 px maximum adaptive
threshold window. The 23 px default misses the actual large marker at the close
reference; 103 px decodes it without changing dictionary acceptance.
Other IDs, multiple ID-0 markers, clipped/degenerate quads, invalid camera images,
expired observations and repeated source stamps confer no identity. Two advancing
decoded frames support each observation; no Gemini seed timestamp is reused as
an AprilTag identity lease. The adapter's quality 1 means dictionary admission,
not a probability or template similarity. Corners, center, dimensions, source
stamp, original receipt and decode/pose diagnostics remain available.

The marker's projective center drives the existing central-60% forward band and
bounded edge corrections. Confirmed absence uses the current episode's last
verified side and existing bounded search; uncertain detection uses existing
stationary reacquisition. No forward command can use an absent/unverified tag.
The 26-turn bound and completed-action accounting are retained.

## Operator-positioned visual arrival reference

Use **0.080 m between the outer black-border corners**, not the 0.100 m plate.
This is operator-confirmed CAD geometry, not finished-print metrology.

The current goal is **0.305 m from the camera to the marker plane**, replacing
AprilTag's earlier 0.60 m base-horizontal metric proposal. Arrival uses the actual
stationary image reference, not pose, LiDAR target distance or body-size thresholds.
It is a conditional visual stopping criterion, not continuous metric ranging or
physical stopping-distance certification.

Set `MARVIN_APRILTAG_CALIBRATION_FILE` to the reviewed
`configs/marvin_apriltag_visual_reference_305mm.json` on activation. It records the
operator-positioned reference, 19 valid detections from 20 advancing native frames,
640x480 resolution and original evidence path. Median measured border dimensions
are 165.5789 by 164.7441 px and quad area 27278.7648 px². The lower observed envelope,
rounded down only to the stated pixel precision, defines all three minimums:

- Width 165.4 px.
- Height 164.6 px.
- Actual four-corner polygon area 27255 px².

Every supporting frame must decode ID0, be genuinely new and fresh, remain
unclipped, and place the projective center in the central 60%. The dimensions are
recomputed from decoded corners; padded tracker telemetry cannot satisfy arrival.
Three consecutive qualifying observations (two advancing frames each) use the
existing bounded stationary confirmation and acknowledged STOP, unchanged native
owner, applied gait-zero, zero velocities and interlock-zero requirements.
A missing or mismatched reference refuses mission admission; no earlier 0.60 m
AprilTag distance test remains in the completion path. Legacy semantic arrival is
unchanged in its separate rollback mode.

Use the same camera, lens/focus, native resolution, 80 mm marker and facing-marker
configuration. Obliquity can delay size-based completion. One reference does not
establish a general camera calibration, camera tilt/pose, or exact physical range
for other viewing configurations. Never move through a Bridge refusal to make the
marker larger. A command can end closer than the visual reference because checks
occur between bounded commands; exact stopping at 305 mm is not demonstrated.

Optional `solvePnP` distance remains explicitly unverified without full K,
distortion, optical-camera-to-base transform and uncertainty evidence. It does not
authorize or veto the image-reference arrival rule.

The configured camera x offset is +0.081299 m, implying a nominal on-axis marker
position x=0.386299 m. This offset's optical-center agreement is not independently
verified. Observed forward LiDAR returns in the calibration session are approximately
0.378 m from base_link, outside the 0.30 m guard. This is static geometry only:
residual body/foot stopping travel and extrinsic uncertainty remain unmeasured.
The guard is unchanged. Overall physical compatibility is UNVERIFIED.

Forward velocity remains 0.15 m/s, up to 1.0 s, with existing shorter-command
planning. Bridge remains independently responsible for 0.30 m collision protection,
300 ms native LiDAR freshness, command ownership, expiration and STOP. No Bridge,
CHAMP or firmware change is part of this feature.

## Stationary check

With the robot stationary and the marker visible, use the same environment and
camera URL as Runtime, in the isolated worktree:

```
python scripts/check_marvin_apriltag.py --url CAMERA_LATEST_JPEG_URL --output NEW_EVIDENCE_DIRECTORY
```

This only fetches existing camera JPEGs and decodes them. It does not load Runtime,
submit a mission, publish ROS, issue STOP or synchronize ownership. Observations
retain original source stamps and receipts. Acquisition is bounded; a failure
ends the check without retrying a mission. No observer persists after exit.

The overlay reuses the existing camera canvas and freshness/frame matching. It
outlines the actual four corners and shows `APRILTAG 0 DETECTED`, center and valid
base-horizontal distance, or explicitly `distance unverified`. Other IDs, missing
or expired observations hide confirmation.

References: [OpenCV detector API](https://docs.opencv.org/5.0/main_modules/objdetect_aruco.html),
[AprilRobotics marker-size definition](https://github.com/AprilRobotics/apriltag#pose-estimation).
