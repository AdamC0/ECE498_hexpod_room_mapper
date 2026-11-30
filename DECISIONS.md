# Room Mapper Decision Log

This file is intentionally part of the project. Add an entry whenever the
architecture, safety behavior, interface, or robot assumptions change.

## Initial decisions — 2026-10-11

### Goal: autonomous exploration, with manual assistance available

Chosen: the robot autonomously explores until no reachable frontier remains;
the web GUI can pause it or send it to a clicked location.

Considered: manual teleoperation-only mapping. Rejected because the old
project already demonstrated reliable autonomous walking and frontier-style
search, and the requested behavior is to walk around the room.

### Reuse Hector SLAM and the old TF bridge

Chosen: keep `hex_map.launch`, Hector SLAM, `/map`, and `/slam_out_pose`.

Considered: write a new occupancy-grid mapper or use the robot's full
navigation launch. Rejected: the old project already fixed the robot's
prefixed/unprefixed LiDAR TF issue, and the robot navigation launches can
start duplicate controllers.

### Separate, smaller frontier planner

Chosen: `map_explore.py` converts Hector's 5 cm map into a 10 cm planning grid,
inflates obstacles for the 0.25 m leg radius, and uses BFS to reach the
nearest free frontier cell.

Considered: copy the old object's search state machine wholesale. Rejected:
target detection, approach behavior, and remembered-object goals are unrelated
to room coverage and would make the new controller harder to understand.

### Preserve the old web GUI interaction model

Chosen: camera and map JPEG endpoints, updating browser images, status text,
pause/resume/clear controls, and map clicks that create a temporary safe
corridor.

Considered: ROS web tools or a separate desktop UI. Rejected because the old
project's built-in Python server works offline on the robot and is already
familiar.

### Layered LiDAR and depth safety

Chosen: retain LiDAR as the primary scan/planning sensor and add the depth
camera as a conservative central-view obstacle check. The node learns a
per-image-row floor profile while stationary, then flags elevated depth returns
and floor bumps. Missing or stale depth data stops the robot while depth mode
is enabled.

Considered: use depth as a full replacement for LiDAR or fuse both sensors
into Hector SLAM. Rejected for now: the depth camera is useful for collision
checks but its registration/calibration and field of view are installation
specific; Hector continues to consume `/scan`.

### Dry-run remains the default

Chosen: movement is disabled unless `_drive:=true` is supplied.

Reason: this is inherited from the old project's safest demonstrated workflow
and lets sensor/map behavior be checked before servo movement.

## Implementation checkpoint — 2026-10-11

Created the independent project files and retained the old topic names,
walking API, map resolution, body radius, and TF bridge. Offline syntax and
import checks were attempted, but this Windows workspace has only inaccessible
Microsoft Store Python launchers and no available linter. Source-level review
completed; robot validation has not occurred yet.

### Robot connection — 2026-10-11

The target robot is `hiwonder@192.168.137.223`. Documentation and the live
view log message use this address. The SSH password is not stored in the
repository; enter it interactively.

Connection attempt from the development workspace failed before SSH
authentication: TCP port 22 and ICMP to `192.168.137.223` timed out. The
workspace is therefore not currently on the robot's network, so no robot
process was started from here.

### Robot validation — 2026-10-11

The robot is reachable at `192.168.137.223`, and the deployed directory is
`~/room_mapper` (lowercase). The first mapper attempt was made before the
LiDAR launch had finished, so `/scan` and `laser_link` did not yet exist. After
starting `roslaunch jethexa_peripherals lidar.launch` and waiting for the
YDLIDAR G4 to report healthy scanning, the chain resolved correctly:
`jethexa/base_link -> jethexa/body_link -> body_link -> laser_link`.
Hector then published `/map`, and the dry-run node reported approximately 2%
map coverage while planning. The live status endpoint returned successfully
from port 8000. The deployed script's live-view address was corrected to
`192.168.137.223`.

The first real-drive attempt was started from `~/room_mapper`. It reached a
frontier and increased coverage to about 3%, then repeatedly entered
`HOLD -> AVOID -> SEARCH` for LiDAR readings between 0.18 m and 0.23 m. It was
stopped with Ctrl+C after roughly one minute to avoid continued maneuvering in
place. This needs a physical-position check and LiDAR self/obstacle diagnosis
before another drive run; no new navigation behavior was enabled automatically.

### Movement diagnosis — 2026-10-11

The robot's login banner identifies the sensor as `YDLIDAR_G4`, but the new
controller defaulted to `RPLIDAR_A1` when `LIDAR_TYPE` was absent from the
environment. That selected a 180-degree offset even though this robot's raw
angle 0 is forward. The resulting sector inversion explains the repeated
close-obstacle avoidance and circular movement despite open floor. The default
was changed to YDLIDAR/0 degrees; the startup log now prints the active offset.

The subsequent stationary scan showed a persistent approximately 0.342 m
front return in open space while the rear was approximately 1.14 m. This is
consistent with the front leg/body. The default self-filter was raised from
0.15 m to 0.35 m, following the old project's documented self-leg workaround.
The real-drive test still saw 0.34-0.38 m returns, so the robot-specific
default is now 0.50 m. This is a deliberate hardware calibration and should be
re-measured if the LiDAR mount or leg geometry changes.

### Fresh map per run — 2026-10-11

The robot retained the previous Hector map between attempts, so later runs
could plan against geometry from an earlier physical position. The controller
now calls Hector's `/reset_map` (`std_srvs/Trigger`) at startup by default.
`_reset_map:=false` is available for intentional continuation runs.

### Depth implementation checkpoint — 2026-10-11

Depth support is implemented locally but has not yet been deployed and
validated on the robot. The default topic is
`/camera/depth_registered/image_raw`; verify it with `rostopic list` and
`rostopic echo -n1` before a real-drive test. First validate in dry-run, watch
the floor-learning message, confirm the GUI depth status, and only then test
with `_drive:=true` under direct supervision. Tune `_depth_stop`,
`_depth_creep`, and the depth band parameters only from observed data.

## Depth validation and controller corrections - 2026-10-11

Deployed depth integration and `test_room_mapper.py` to the robot. Verified
the DABAI registered stream as 640 x 480 `32FC1` in metres. All 14 tests
passed and the stationary dry-run learned 30 floor rows; GUI status reported
about 0.77 m depth and 0.88 m front LiDAR. These changes have not yet been
tested during real walking.

The initial timed dry-run exposed a late timer command after shutdown's stop.
Added a controller lock and shutdown flag, with a regression test. Camera and
map JPEG endpoints and status all returned HTTP 200 during the final dry-run.

Chosen: retain the full 0.60 m depth threshold, fail closed on unusable depth
or stale mapping data, retry incomplete floor calibration, and treat a large
increase in missing floor pixels as a possible close object. Ported the floor
dropout concept from the old project's depth detector. Alternatives considered:
trusting a clear LiDAR scan to reduce the depth threshold, or interpreting
invalid depth as free space. Rejected because the LiDAR self-filter excludes
close objects and invalid depth can indicate an object inside camera range.

Corrected depth decoding for padding/endian order, delayed stop on entering
HOLD, and command deduplication after failed publication. Paths are discarded
when obstructed. Mapping mode now waits for fresh SLAM pose/map instead of
wandering without localization. The former depth_creep parameter is removed.

Inspected the robot's Hector reset callback: it calls slamProcessor->reset()
but never writes the Trigger response, explaining the false/empty reply.
Retained the working service and clarified logs rather than modifying vendor
SLAM code. Startup now aborts if the reset service cannot be called; silently
continuing with a previous map would violate the requested fresh-run behavior.

## Open questions

### Rotated map overlay diagnosis and local fix — 2026-10-11

Observed behavior: the map is initially correct, then Hector loses heading and
draws rotated copies of the room over the existing occupancy grid. The robot
was disconnected during this work, so no remote deployment or hardware test
was attempted.

The concrete configuration mismatch is that room_mapper ignored the robot's
verified 0.34–0.40 m body/leg returns with a 0.50 m self-filter, while Hector
accepted returns from 0.20 m. Moving legs could therefore become SLAM
landmarks. Hector also received scans continuously during gait and turning,
when a 2D scan is distorted by translation and body rocking. With no external
odometry and no loop closure, a wrong scan match permanently folds the map.

Chosen local changes: Hector minimum range 0.50 m, three multiresolution
levels, scan queue one, and `/scan_stable` input. The controller publishes
stable scans only while stopped after 0.65 seconds settling, and commands
motion in 0.45-second translation or 0.35-second turn bursts. It rejects pose
jumps over 0.50 m or 35 degrees and stops in FAULT. All values are parameters.

Considered: tuning Hector alone, automatically resetting after a jump, or
immediately using `/odom/filtered`/IMU as a pose prior. Tuning alone does not
remove motion-distorted scans. Automatic reset discards the map without
solving the cause. The robot's odometry topic and TF frame semantics were not
captured before disconnection, so enabling it blindly could create conflicting
TF publishers. When reconnected, inspect `/odom/filtered` headers and
`odom -> jethexa/base_link` TF; a valid independent yaw/odometry prior is the
next improvement if stationary scan matching still jumps.

Lower-band depth floor/dropout alarms are ignored only during commanded
zero-stride turns because body tilt was observed to cause these alarms and the
turn does not advance toward them. Upper-band depth and LiDAR remain active.

Added `OBJECT_MAPPING_PLAN.md`. YOLO object placement is deferred until room
mapping is repeatably stable. The planned method combines YOLO boxes,
registered depth, camera intrinsics, and timestamped camera-to-map TF, then
tracks repeated observations separately from the occupancy grid.

### Post-reboot deployment and dry-run — 2026-10-11

Reconnected after the user restarted the robot and deployed the stable-scan
changes. The first dry-run exposed a deterministic TF startup failure:
`lidar.launch`'s `body_link_to_laser_link` node collided by name after reboot,
leaving no `laser_link`. Chosen fix: start the peripheral launch with
`publish_tf:=false` and make `hex_map.launch` publish the verified 0.031 m
`body_link -> laser_link` mount under the unique name
`room_mapper_laser_mount`. This restored the full transform chain.

The current camera view had only one lower-band row with more than 30% valid
registered depth, so floor calibration could never complete. Chosen: after
three failed calibration windows, continue in explicitly reported upper-only
mode. Elevated-object depth protection remains active; floor-bump protection
is unavailable. Considered lowering the validity requirement, but sparse rows
may describe furniture rather than floor and would create an unsafe baseline.

All 18 tests passed on the robot. Final dry-run evidence: `/scan_stable` about
12 Hz, map known 2%, camera and map HTTP endpoints 200, no Hector TF timeout,
and stationary Hector drift over 10 seconds of 0.008 m / 0.23 degrees. A real
object in the upper depth band at about 0.56 m triggered dry-run HOLD/AVOID
commands. No walking was enabled. The dry-run was left running.

### First depth-enabled walking test - 2026-10-11

At the user's request, started the deployed mapper with `_drive:=true` and
default map reset. Sensor preflight passed and floor learning found 30 rows.
Walking produced repeated short depth-dropout/floor-bump HOLD/SEARCH cycles;
map-known fraction rose from 2% to 7%. Paused walking through `/pause`, leaving
the GUI/process running. Final status confirmed PAUSED, depth 0.45 m and
LiDAR 0.48 m. Do not classify all detections as false without inspecting the
scene. Chosen: pause for diagnosis rather than weaken sensor thresholds during
the run. This supersedes the earlier 'real walking untested' checkpoint.

- Should autonomous exploration stop based on map coverage, frontier absence,
  or an operator command/time limit?
- Validate depth thresholds while walking and physically isolate the suspected
  LiDAR body return before replacing the broad 0.50 m filter with a narrower
  geometric mask.

## Integrated navigation, UI, object, and depth update - 2026-10-12

This entry supersedes earlier operational defaults while retaining them above
as history.

### Routing and recovery

Chosen: model the full leg envelope as a 0.30 m radius circle and retain a
0.03 m planner margin. Paths now use approximately 0.20 m waypoint spacing and
0.12 m waypoint tolerance to reduce corner cutting. Blocked autonomous mapping
and selected routes stop first, rotate when the swept footprint is clear, or
reverse briefly when rotation is constrained and rear LiDAR clearance exists.
If neither is safe, the robot holds. Selected routes can be cancelled from the
web UI.

One weak 0.5-second turn burst is no longer enough to invalidate SLAM. The
controller retries and faults after three consecutive bursts with less than
3 degrees heading progress. The 0.25 m / 20 degree pose-jump guard remains.

### Web interface

Chosen: keep world geometry stable but render a moving viewport centered on
the current robot pose. Added wheel/button zoom, drag-to-pan, and a Center
button that restores 100% robot-following view. Click navigation includes the
displayed scale and offset, so zoomed/panned clicks retain correct world
coordinates. Added manual W/A/S/D and touch controls usable while autonomy is
paused, an Objects tab, object actions, and route cancellation.

### Object mapping and focus

YOLO/depth/TF object placement is deployed. Two distinct observations confirm
a landmark. During autonomous mapping, an unconfirmed detection enters
`object_focus`, stops motion, and gathers observations until confirmation, two
distinct misses, or a 15-second timeout. It then replans. Automatic exclusion
discards rather than suppresses the candidate; explicit user removal suppresses
nearby re-detection.

### Camera and fault recovery

The UVC RGB publisher twice remained registered without emitting frames. A
full robot reboot restored RGB and depth. After reboot, the LiDAR driver node
could remain present without scans; `/start_scan` restored `/scan`, after which
Hector and the mapper were restarted. A corrupted/drifting Hector frame was
reset rather than reused.

### Depth policy

Observed native upper-band validity varied around 4-9% in some scenes, making
the former 10% requirement oscillate into FAULT. Chosen: require at least 200
pixels and 2% coverage. Per explicit operator request, depth results at or
below 0.50 m are ignored, including elevated returns, floor bumps, and the
synthetic dropout/too-close result. Values above 0.50 m retain the 0.60 m stop.
LiDAR remains an independent 0.45 m emergency stop. This intentionally leaves
a close elevated-object blind region and is documented as a safety tradeoff.

Post-motion frames still occasionally fell below 2%. Chosen: keep the most
recent valid depth decision for a maximum 1.5-second grace period while LiDAR
remains active. Sustained sparsity, or sparsity before any valid result, still
fails closed. This was preferred to treating arbitrary missing depth as clear.

### Validation and live checkpoint

The deployed suite passed 117 tests. A no-drive live controller exercised
autonomous planning for six samples without recurrence of the sparse-depth
fault. The real controller was then restored with `_drive:=true` and
`_start_paused:=true`; final status was AUTO PAUSED, depth ready in upper-only
mode, LiDAR live, and one mapper process. Physical routing with the new temporal
grace still requires supervised observation after Resume.

## Battery telemetry and pending alarm configuration - 2026-10-12

The robot lost power during post-reboot service restoration and is currently
offline. No motion command was issued during that restoration attempt.

Chosen: add a prominent battery badge to the web header. The controller uses
type-erased subscriptions to `/battery`, `/battery_state`, and `/voltage`, then
decodes standard `BatteryState`, floating-point voltage, or integer millivolt
messages. A native `BatteryState.percentage` takes precedence; otherwise the
percentage is a clamped estimate between the vendor alarm's verified 9.8 V
cutoff and a configurable 12.6 V full default. The endpoint reports stale
readings unavailable after 10 s.
The UI visually distinguishes low, medium, and charging states and exposes
voltage/source in its tooltip.

The operator requested that the audible low-voltage alarm be disabled on the
next reconnect. The hardware/software source is not yet known, so no guessed
board command was added while offline. Reconnect work must identify the actual
battery topic, pack limits, and alarm source, then persistently disable only
the sound while retaining voltage telemetry and the visual low-battery warning.

Two battery unit tests bring the pending robot suite to 119 tests. All nine web
tests and source syntax checks pass locally; robot-side full-suite validation
and deployment remain pending.

### Deployment result

On reconnect, `/voltage` was confirmed as `std_msgs/Float32`. Its first samples
were 10.524 V and later 10.328 V. Both controller launch variants were backed
up and their `battery_low_alarm.launch` includes commented out; the running
alarm node was then stopped through ROS so its shutdown callback switched the
buzzer off. Voltage publishing continued and the alarm did not respawn.

All 119 tests passed on the robot. Hector and one mapper were restored with the
mapper `AUTO PAUSED`. The live battery endpoint reported 10.328 V / 18.9%, and
RGB, depth, LiDAR, SLAM pose, map, and web services were operational.

## Adjustable movement speed - 2026-10-12

The requested fixed speed increase was cancelled before implementation.
Chosen instead: independent web sliders for translation and rotation, each
bounded from 50% to 150% in 5% steps and reset to 100% at mapper startup.
Translation scales the forward/reverse stride; rotation scales the zero-stride
turn rate. Manual and autonomous commands share these settings. Collision
thresholds, the 0.30 m footprint, settling, burst timing, and browser dead-man
remain unchanged. Telemetry displays both active percentages.

The HTTP layer validates both bounds, and changing a slider invalidates the
cached gait command so a held manual direction picks up the new setting. All
122 tests passed on the robot. Live endpoint checks successfully changed and
read back both settings; an active browser then exercised the controls while
autonomy remained paused.

## Visual/depth navigation correction - 2026-10-19

The robot lost power during diagnosis, so every change in this entry is local
and pending robot-side validation.

Four direct causes were identified. First, the configured 0.50 m depth
exclusion discarded exactly the close elevated returns, floor bumps, and
dropout/too-close alarms needed for small-obstacle protection. Second, depth
was collapsed to one scalar, so it could stop translation but could not tell
recovery which side was clear. Third, recovery always selected the wider LiDAR
side and ignored the next route waypoint, explaining a left turn when a
selected door route required right. Fourth, map clicks were converted using
the newest robot pose even though the browser image could have been rendered
against an older robot-centered viewport.

Chosen controller changes: default close-depth exclusion is zero; retain
left/center/right depth clearance; react immediately to new close depth while
using history only to delay clearing; prefer the next route turn when that side
has safe combined clearance; and fall back to combined directional depth and
LiDAR. Chosen web change: stamp each map JPEG with its exact world center and
scale, have the browser return that snapshot with the click, and remove the
navigation confirmation dialog.

Per operator request, manual held commands now bypass map trust, sensor
freshness, collision, burst, settling, and turn-progress gates. Key release,
window blur, and the 0.55 s server dead-man remain because they terminate a
lost command rather than autonomously restricting an actively held command.
The translation and rotation slider maxima are raised to 200%.

Chosen visual SLAM path: add `visual_slam.launch` as an alternative to Hector,
not a simultaneous sidecar. RTAB-Map receives registered RGB-D and LiDAR,
uses visual odometry/loop closure with scan refinement, and publishes a 2-D
grid projected from depth so low obstacles can enter the planner map. The
controller now accepts `PoseWithCovarianceStamped`, configurable map frames,
and Trigger/Empty reset services. The candidate wiring is `/visual_map`,
`/visual_pose`, and `/visual_slam/reset`.

Higher depth emphasis should improve the reported low-obstacle failure because
it restores close live stops and makes low geometry available to the global
planner. It cannot compensate for bad camera extrinsics, missing/reflective
depth, incorrect ground segmentation, motion blur, or visual-odometry loss.
Those are explicit dry-run and supervised hardware validation items.

Validation: 128 tests pass locally with ROS message modules stubbed; Python
syntax and launch XML parse checks pass. RTAB-Map topic names, TF ownership,
camera calibration, resource load, map quality, and physical motion remain
unverified until the robot returns.

### Robot deployment and no-drive validation

PT returned on 2026-10-19. Native RGB and depth each ran near 30 Hz, LiDAR ran
near 12 Hz after `/start_scan`, and visual odometry ran near 3.1 Hz. The full
robot suite passes all 129 tests. No test or validation step commanded motion.

Two integration faults were found live. RTAB-Map initially inherited a stale
private `odom_frame_id` parameter, so both RTAB nodes now use
`clear_params="true"`. Directly synchronizing RGB, depth, odometry, and scan
also starved the graph callback. RTAB-Map now consumes rgbd_odometry's bundled
`odom_rgbd_image`; graph updates then ran near 0.9 Hz and the grid-map service
returned an 80 by 86 map at 0.05 m resolution containing free and occupied
cells. The installed reset service is `/visual_slam/reset`.

RTAB-Map does not publish `localization_pose` while it is in mapping mode. The
controller therefore gained `_pose_type:=tf`, reading the authoritative
`map -> visual_odom -> jethexa/base_link` chain. Stationary RGB/depth skew of
roughly 0.02-0.06 seconds and intermittent scan-time TF extrapolation warnings
remain live-test observations. Measured obstacle placement, map alignment,
five-minute resource observation, click-route behavior, and physical walking
are still required before calling the visual stack motion-validated.

### Initial stationary resource validation

The no-drive stack subsequently ran for more than seven minutes. Visual
odometry consumed about one CPU core/189 MB RSS, RTAB-Map about 16%/221 MB,
and the dry-run mapper about 63%/193 MB. During the mapper's three-minute
stationary sample, TF pose changed about 0.02 m and 0.1 degrees. `/visual_map`
contained 67 free and 79 occupied cells, the map endpoint returned HTTP 200,
and the speed endpoint exposed the requested 50-200% limits. The mapper stayed
AUTO PAUSED and no motion was commanded. Voltage fell to 10.016 V, so all
visual processes were stopped and charging became a prerequisite for motion.

### Stationary resource validation after recharge

A reboot-and-recharge retry completed more than five stationary minutes with
RGB, visual odometry, graph updates, TF, depth, and LiDAR live. RTAB-Map's grid
service contained 71 free and 76 occupied cells. The mapper received the map
topic and served a 9.6 KB rendered JPEG; its displayed coverage rounded below
one percent because the planner reports coverage over its larger fixed grid.
Visual odometry settled near 2.4 Hz and graph updates near 0.65 Hz under the
full mapper load. Approximate process CPU was 94% for visual odometry, 17% for
RTAB-Map, and 66% for the mapper. No controller fault or motion command occurred.

### Measured tall-box alignment - 2026-10-19

Operator reported a box 14.5 inches wide (0.3683 m) and 22 inches tall
(0.5588 m), with distances measured from body center to the nearest face.
All measurements used a paused mapper with drive disabled.

- At the reported 1.00 m placement, a front-face depth patch had median
  0.984 m and nearly 100% valid pixels. The configured camera transform adds
  0.065 m forward offset, giving approximately 1.049 m from body center.
  Occupied map cells corresponding to the face were near 1.041 m ahead.
- At the reported 0.75 m placement, three distinct depth frames each gave
  median 0.692 m (10th/90th percentiles 0.682/0.707 m), approximately 0.757 m
  from body center with the configured offset. Occupied cells transformed
  into the current base frame placed the new face around 0.79-0.80 m ahead.
- The map retained occupied cells around 1.04 m from the previous placement.
  Clearing moved obstacles remains unvalidated. These measurements do not
  validate the configured extrinsics independently or establish low-obstacle
  detection: this box is 0.559 m tall. A shorter object is still required.

Latest voltage sampled during the second placement was 10.069 V. One mapper
remained drive-disabled and AUTO PAUSED, with RTAB-Map running on the separate
`/tmp/room_mapper_box_validation.db` database. No walking was commanded.

### Continuation reachability check - 2026-10-19

Later read-only HTTP requests to the mapper's `/status` and `/battery.json`
endpoints could not connect from the development workstation. No command was
sent to the robot. The tall-box checkpoint remains the last-known state, not a
claim that those processes are still live; process, sensor, and battery state
must be checked again before further validation.

### Dry-run stack restored after SSH recovery - 2026-10-19

SSH connectivity was restored. No mapper or SLAM process was initially
running. RGB and depth were each near 30 Hz; `/scan` had a publisher but no
messages until the documented `/start_scan` service call restored LiDAR near
12 Hz. Battery telemetry was 12.411 V before the visual stack was started.

The deployed controller, planner, web, object-mapping, and visual launch files
matched the repository after normalizing line endings. RTAB-Map was started on
the fresh `/tmp/room_mapper_continue.db` database, followed by exactly one
mapper with `_drive:=false _start_paused:=true _reset_map:=false`. Hector was
not running. Visual odometry, a 0.05 m occupancy grid, map-to-base TF, and RTAB
graph updates near 1 Hz were live. The mapper reported AUTO PAUSED, localized,
depth ready in upper-only mode, and 0.97 m LiDAR clearance. The external web UI
and battery endpoint were reachable; the final battery sample was 12.307 V
(about 89.5%). No movement command or physical motion occurred.

### RTAB-Map stationary-grid liveness correction - 2026-10-19

The restored mapper later entered `FAULT: waiting for fresh SLAM pose and map`.
The occupancy grid was not empty: `/visual_map` contained a valid 39 by 45 grid
with 63 free and 35 occupied cells. During a 16-second sample, the grid emitted
no new messages because the stationary map had not changed, while
`/visual_slam/info` remained live near 0.84 Hz and visual odometry near 4 Hz.
The controller's fixed five-second grid-publication timeout therefore produced
the reported `map inactive` behavior even though RTAB-Map was healthy.

The mapper now defaults to `/visual_slam/info` as the mapping-process heartbeat
when `_map_topic:=/visual_map`. It still requires an occupancy grid to have been
received, a fresh pose, a trusted map, and a heartbeat no more than five seconds
old. If the heartbeat stops, it fails closed. Hector does not configure a
heartbeat and retains the existing `/map` publication-freshness requirement.
Object mapping uses the same liveness decision.

Two regression tests cover a live heartbeat with an unchanged grid and a stale
heartbeat with a recent grid. All 131 tests pass natively on the robot. In the
live dry run, the mapper remained localized and AUTO PAUSED after waiting more
than twice the former timeout, with no new grid publication required. It remains
drive-disabled; no motion command or physical walking occurred.

## Restore Hector pose/map with a temporary depth obstacle layer - 2026-10-19

The first supervised RTAB-Map motion pulse moved the robot forward correctly,
but the operator reported that mapping no longer behaved like the original
LiDAR version: the robot position and room-map creation were not being retained
as expected. The requested architecture is the proven LiDAR mapper plus depth
coverage for small objects close to the ground.

Chosen: restore `hex_map.launch` and Hector as the only authority for pose and
the persistent occupancy map. Registered depth is back-projected with its
camera calibration and timestamped `map -> camera_depth_optical_frame` TF.
Clustered points 0.025-0.50 m above the map floor and 0.15-2.0 m from the camera
become temporary occupied cells in the planner's copy of the Hector grid. They
expire after 2.5 s. The overlay never feeds Hector, so depth cannot move the
robot marker or deform the persistent LiDAR map. RTAB-Map remains available
only as a drive-disabled research experiment.

The implementation adds `depth_mapping.py`, preserves the LiDAR state
separately from the overlay in `map_explore.py`, and reports the live temporary
cell count in `/status`. Five new tests cover projection, height filtering,
expiry, and preservation across Hector updates. All 136 tests pass natively on
the robot.

Live evidence: Hector published `/slam_out_pose` near 12 Hz and `/map` was a
512 by 512 grid at 0.05 m. With one drive-disabled mapper, the status was
localized, showed about 4% known map coverage, and reported live temporary
depth cells. A subsequent directly supervised 50% speed, 0.55 s forward pulse
dead-man stopped normally. Hector reported a change from approximately
`(0.000, 0.006)` to `(0.027, 0.004)` m and about 0.9 degrees. This is SLAM
evidence only until the operator separately confirms what was physically seen.

The native depth floor-profile detector still reports upper-only mode on this
scene. The new registered-depth overlay is independent of that calibration,
but a measured short-object placement and removal/TTL check remain required.
Reflective, transparent, invalid, or out-of-view geometry can still be missed.

The supervising operator then confirmed that the Hector-based pulse moved the
robot correctly and that the map looked substantially better. At the operator's
request, the mapper was restarted with `_drive:=true _start_paused:=true` while
preserving the current Hector frame. Final live checks showed one mapper, one
Hector process, no RTAB process, localized stationary survey, approximately 4%
known map coverage, an updating depth layer, 1.11 m front LiDAR clearance, and
12.265 V (about 88%) battery telemetry. No resume or movement command was sent.

## In-place RGB/UVC recovery validation - 2026-10-19

The registered `/camera/uvc_color` node again stopped emitting RGB frames while
depth continued near 30 Hz. With Hector and exactly one drive-enabled mapper
running and `AUTO PAUSED`, `recover_rgb_camera.sh` stopped only the stale RGB
node, re-authorized the Orbbec `2bc5:0559` USB function, and launched a fresh
RGB node. Kernel logs briefly reported XUSB ring-expansion and URB allocation
errors, but RGB resumed at about 29-31 Hz. Depth, Hector, the mapper, the map,
and the temporary depth layer remained live. Battery voltage after recovery was
12.121 V. No movement command or physical motion occurred.

The recovery itself succeeded, but the script printed a false failure. Its
`rostopic hz | grep -q` validation ran under `set -o pipefail`; after `grep -q`
found the first rate line and closed the pipe, the producer's SIGPIPE status
could make the whole pipeline fail. The replacement check waits up to 30
seconds for the relaunched node, then holds one `rostopic echo` subscription
open for up to 90 seconds for an actual RGB message. This avoids both the
registration race and repeated subscriber churn while allowing for the delayed
USB recovery observed live. The script also sources the JetHexa workspace setup
itself; without that, a non-login SSH invocation could re-authorize USB but fail
to run `rosrun` or the validation commands. The final check directly verifies
the condition needed by downstream consumers. A full reboot remains the
fallback if the in-place recovery produces no frame. The separate vendor-driver
subscription patch remains undeployed and unvalidated.

During correction testing, short validation deadlines twice expired while the
XUSB driver was still reporting ring-expansion and URB allocation errors. RGB
subsequently recovered without a reboot and stabilized around 29-30 Hz; depth
remained around 29-34 Hz, Hector and exactly one drive-enabled mapper stayed
live, the mapper remained `AUTO PAUSED`, and battery voltage was 12.198 V. No
movement command or physical motion occurred. The longer single-subscription
check reflects that measured delayed-recovery behavior.

## Retain and distinguish low depth obstacles - 2026-10-19

The operator reported that the registered-depth obstacle layer works, but its
2.5-second cells disappeared after low objects entered the camera's close-range
blind area. Autonomous planning could then treat the cleared cell as traversable
and approach the object. The default `_depth_map_ttl` is increased to 30
seconds. Repeated observations refresh each cell independently. This retains a
low obstacle across many movement, settling, and replanning cycles while still
allowing moved objects to clear without modifying Hector's persistent map.

The planner now exposes a separate live depth-cell mask to the web renderer.
LiDAR occupancy remains black, depth-only occupied cells render magenta, and a
cell occupied by both sources remains black. This is a display distinction
only: both sources use the same occupied state, footprint inflation, and route
blocking behavior. The page includes the color key. Automated coverage checks
the 30-second expiry boundary, depth-mask expiry, magenta rendering, and LiDAR
color precedence. Physical low-object approach and removal/expiry validation
remain supervised follow-up work.

Deployment validation passed all 138 native tests without publishing movement.
The mapper was restarted with `_drive:=true _start_paused:=true` while retaining
the current Hector frame. Exactly one mapper and one Hector process were live,
with no RTAB-Map process. Live status reported 34 temporary obstacle cells and
the configured 30-second hold. The served map JPEG contained 768 magenta-like
pixels from the live depth layer. Depth remained ready in upper-only mode, the
mapper stayed `AUTO PAUSED`, and battery telemetry was 12.220 V. No movement
command or physical motion occurred. The longer expiry behavior with a placed
low object still requires direct supervised timing and approach validation.

RGB stalled after this deployment. The corrected `recover_rgb_camera.sh`
completed successfully and verified an actual frame before returning. RGB then
held about 28.7-30.4 Hz while depth remained about 26.3-31.6 Hz. Hector and the
single drive-enabled mapper stayed live, the mapper remained `AUTO PAUSED`, the
30-second depth layer continued updating, and battery voltage was 12.214 V. No
movement command or physical motion occurred during recovery or verification.

At the final post-push check, the mapper no longer reported `AUTO PAUSED`; it
was in `object_focus` with a stop command after recording six turn scans and a
SLAM heading near -21.4 degrees. This agent did not issue a resume command. A
`/pause` request was sent immediately.
The controller returned to `SEARCH/survey  AUTO PAUSED` with command `stop` and
exactly one mapper process. By then SLAM had recorded eleven turn scans and a
heading near -8.9 degrees. These are SLAM-reported changes only; no person
reported observing physical motion. The operator later confirmed this was the
first of two times they pressed `RESUME AUTO`. Treat the map frame as requiring
operator inspection before the next autonomous run.

A later check found the mapper outside the paused state again, now in
`SEARCH/go` with command `forward`. SLAM reported pose near `(0.60, -0.01)` m;
an immediate pause returned command `stop`, by which time SLAM reported about
`(0.74, 0.01)` m and -41.6 degrees with 28 turn scans. No physical observer was
present, so these remain SLAM-reported changes rather than confirmed physical
motion. The operator later confirmed pressing `RESUME AUTO` before both
observed resumptions. The mapper was therefore restarted with `_drive:=true`,
`_start_paused:=true`, and `_reset_map:=false`. Final checks showed exactly one
drive-enabled mapper, Hector as the sole SLAM process, `AUTO PAUSED`, and
command `stop`.

The web interface now provides a `RECOVER CAMERA` control for the recurring
registered RGB publisher-without-frames condition. The fixed `/recover-camera`
endpoint requires the mapper to be `AUTO PAUSED`, permits only one recovery at
a time, and runs the repository's `recover_rgb_camera.sh` with a 135-second
limit. The browser disables the button while the request is active and reports
the script's verified success or failure in the telemetry panel. The endpoint
does not accept a command or path from the browser.

The new endpoint was deployed and used to recover the current RGB failure. It
re-authorized USB function `1-2.1.3`, started `/camera/uvc_color`, and verified
a frame. Subsequent measurements reported RGB near 29.7 Hz, native depth near
29.7 Hz, and registered depth near 29.6 Hz. The temporary planner layer resumed
with 55 cells and the 30-second hold. The ROS-sourced native suite passes all
139 tests. Exactly one drive-enabled mapper remains `AUTO PAUSED` with command
`stop`; no movement command was issued during this recovery or validation.

## Empty-scene YOLO no longer delays exploration (2026-10-19)

Autonomous `send()` previously waited for every in-flight CPU YOLO inference
before starting the next bounded gait burst. Since inference takes multiple
seconds on PT, this created a long pause between exploration movements even
when the view contained no object. Exploration now proceeds through an
in-flight inference while the last YOLO result has no detections. If an
inference finds an object, its visible detection causes the next settled
observation to hold motion until depth/TF mapping completes; tentative objects
then retain the existing two-observation, two-miss, and 15-second focus rules.
The 0.65-second post-motion scan-settle interval is unchanged.

Robot-native regression coverage now verifies both branches: an empty-scene
inference permits the next burst, while an in-flight inference with a visible
object still holds motion. All 140 tests pass. Deployment was performed with
autonomy paused; no physical movement was requested for this change.

## Persistent corner blockage escalates to reverse (2026-10-19)

The existing recovery selected reverse immediately when the circular rotation
footprint was occupied, but selected turning without a time limit whenever
rotation was geometrically possible. This could leave the robot repeatedly
turning in a corner while its forward path remained blocked. A spin recovery
that remains front-blocked for 2.5 seconds now escalates to the existing
one-second reverse escape. The reverse still requires both rear and near-rear
LiDAR clearance of at least 0.65 m. It remains disabled when depth reports a
floor bump or dropout/too-close condition because the rear has no depth view.
Regression coverage verifies both escalation with clear rear space and refusal
to reverse when rear clearance is insufficient. All 142 native tests pass.

## Translation joins bounded bursts for smoother gait (2026-10-19)

Autonomous translation previously stopped after every one-second gait command
and waited 0.65 seconds before restarting, producing a pronounced stop/start
cadence. When the planner continues requesting the same forward or reverse
command, the controller now renews the translation window without issuing a
gait stop, up to a three-second continuous limit. It then performs the existing
0.65-second stationary interval for clean SLAM scans and YOLO/depth/TF
observations. Rotation remains limited to 0.50-second bursts so measured turn
progress is still checked after each burst. Sensor, pose, map, obstacle, web
pause, and route logic continue running at the 10 Hz controller rate and can
still issue an immediate stop.

Regression coverage verifies seamless renewal without another gait command and
the mandatory stop at the three-second limit. All 143 native tests pass. The
change was deployed with autonomy paused; smoothness still requires supervised
physical observation.

## Continuous path following (2026-10-19)

Active frontier and clicked routes now send continuous gait commands without
the three-second translation stop or half-second turn stop. Direction changes
are applied on the next controller tick. Turn progress is sampled every
half-second, with the existing three-failure SLAM guard. Obstacle and freshness
checks still precede path commands. Recovery remains bounded. YOLO detections
do not start object focus while a route is active; stationary endpoint surveys
remain available for mapping landmarks. This reduces opportunities for object
observations during travel. All 145 native tests pass; physical fluidity has
not been validated by an agent-commanded motion trial.

## Conservative omnidirectional path following (2026-10-20)

Vendor documentation and the official JetHexa source confirm that the six-leg
gait controller accepts a body-relative translation direction in radians: 0
is forward, pi/2 is left strafe, pi is reverse, and 3*pi/2 (equivalent to
-pi/2) is right strafe. The previous mapper exposed only forward, reverse, and
in-place rotation, so diagonal planner segments became turn-then-forward
sequences despite the hardware's holonomic gait capability.

References: the vendor's [standard motion control lesson](https://docs.hiwonder.com/projects/JetHexa/en/latest/docs/7_Standard_Motion_Control_Lesson.html),
[left/right example](https://github.com/Hiwonder/JetHexa/blob/jetson_nano/jethexa_tutorial/scripts/simple_control_05_move_left_right.py),
and [diagonal example](https://github.com/Hiwonder/JetHexa/blob/jetson_nano/jethexa_tutorial/scripts/simple_control_06_diagonally.py).

Chosen: make arbitrary-direction translation a controller command. Active
routes quantize heading error in 5 degree increments and crab-steer without a
stop up to 45 degrees left or right. Larger errors retain the calibrated
zero-stride turn and its half-second heading-progress sampling. Each crab
command also checks the LiDAR swept-body clearance in its actual travel
direction. The limit is intentionally conservative because registered/native
depth face forward and cannot guarantee blind-side low-obstacle detection.

Manual control exposes full lateral movement: A/D and on-screen buttons strafe
left/right; Q/E and the left/right arrow keys rotate. Manual motion retains the
existing explicit warning, browser release/blur handling, and 0.55-second
server dead-man, but still bypasses autonomous obstacle gates and requires
direct supervision.

Five regression cases cover diagonal command selection, the 45-degree turn
boundary, directional LiDAR clearance, vendor direction values, and manual
strafe dispatch. The suite now contains 150 tests. This Windows host lacks ROS,
and noninteractive SSH authentication to PT was unavailable, so robot-native
execution, deployment, and physical motion validation are still pending.

## Longer frontier routes and nonblocking surveys - 2026-10-24

The operator clarified that autonomous modes walk for only a few seconds, then
can remain stopped for roughly 20 seconds. Manual control is acceptable and is
not changed. The controller already had continuous path commands, but frontier
planning selected the first reachable frontier only 0.5 m away, the endpoint
survey required six seconds/five scans, and a tentative object could enter a
15-second blocking `object_focus`. Together these produced the reported cadence
even though individual path segments no longer used gait bursts.

Chosen: search the connected known-free region once and select a high-information
frontier normally 1.5-3.0 m away, retaining closer/farther fallback choices when
the known map cannot supply that band. Endpoint surveys now require two seconds
and three settled scans. YOLO still admits captures only while stationary and
settled, but synchronized RGB/depth, intrinsics, timestamped TF, and the motion
generation are snapshotted before inference. In default nonblocking mode, that
immutable observation may commit after a new route begins. Blocking focus is
disabled by default and remains reversible with `_object_focus_enabled:=true`.

LiDAR/depth fusion, obstacle distances, route footprint, recovery, turn-progress
checks, manual control, and the rule that object tracks never alter occupancy
geometry are unchanged. Robot deployment and physical smoothness validation
remain pending.

## Classroom-oriented YOLO profile with automatic rollback - 2026-10-24

COCO provides useful chair, book, backpack, laptop, keyboard, and dining-table
classes, but has no desk, podium, projector, printer, or blackboard/whiteboard
class. The official Objects365 vocabulary covers desk, chair, stool,
blackboard/whiteboard, projector, printer, school supplies, and many additional
indoor objects. Ultralytics publishes a 2.5-million-parameter YOLO26n Objects365
checkpoint (`yolo26n-objv1-150.pt`), making it a better ready-made classroom
candidate than simply increasing the size of the existing COCO model.
Objects365 still has no podium/lectern class. The external vocabulary and custom
checkpoint support deliberately leave that final class available for a later
room-specific fine-tune; podium and lectern are already classroom-priority
names when such a model is supplied.

Chosen: `prepare_yolo_model.py` exports that checkpoint to a static 640-pixel,
opset-12 ONNX file on a workstation and writes an ordered `.names` sidecar.
The robot continues to use its small OpenCV-DNN runner and does not install
PyTorch/Ultralytics. Startup performs a warm-up inference; an absent or
incompatible preferred model, label mismatch, or requested CUDA failure falls
back to CPU and then to the retained `yolov5n.onnx`. Artifacts are gitignored,
and the exporter refuses to overwrite them unless `--force` is explicit.

Classroom classes use a 0.30 admission threshold while other classes retain
0.45. Class-aware NMS fixes the previous behavior where an overlapping class
could suppress a desk/chair detection. Three distinct settled captures rather
than two confirm a landmark, and pending tracks live for five minutes to permit
confirmation at later route endpoints. All classes remain enabled unless the
operator sets `_object_classes`, so the broader model capability is preserved.

References: [Ultralytics Objects365 models and vocabulary](https://docs.ultralytics.com/datasets/detect/objects365/),
[Ultralytics ONNX export options](https://docs.ultralytics.com/modes/export/),
and [Jetson deployment guidance](https://docs.ultralytics.com/guides/nvidia-jetson/).
The repository has 160 tests. The 49 ROS-free tests pass directly, the 111
controller tests pass under the checked-in import-only ROS message shim, and
Python compilation passes on the Windows host. Native ROS tests, target inference
timing, detection quality, no-drive behavior, and supervised motion remain
pending on PT.

## Remove fixed-grid map completion percentage - 2026-10-24

The mapper reported the fraction of known cells in its configured 25.6 m
planning grid as a map-known percentage. Because the room boundary and true
total area are not known in advance, this number changes with the arbitrary
grid extent and is not a valid completion measure.

Chosen: remove the percentage from web status, autonomous planner logs, and the
bounded navigation-validation JSON. Remove the unused `ExploreMap.coverage()`
calculation and the validation script's `/map` subscription. Frontier selection,
known-free routing, occupancy rendering, and all LiDAR/depth behavior remain
unchanged. Historical percentages in earlier decision records remain only as
records of what prior builds displayed, not claims of room completion.

## Reproducible workstation release gate - 2026-10-24

The earlier workstation result used ad-hoc import-only ROS message shims, so a
fresh maintainer could run only the 49 ROS-free tests without reconstructing
that environment. The detector's startup fallback policy was also covered by
decoder tests and planned target checks, but not by direct unit regressions.

Chosen: retain `python3 -m unittest discover -v` as the robot-native gate and
add `host_test_runner.py` for no-ROS workstations. Its shims satisfy imports and
the simple message constructors used by tests; they do not start ROS or connect
to hardware. Four new tests cover a missing preferred model falling back to
the retained model, CUDA warm-up retrying the preferred model on CPU, an
incompatible preferred model rolling back after warm-up, and both models
missing disabling detection cleanly. The suite now has 160 tests: 49 run
directly without ROS and all 160 pass through the workstation shim runner.
Python compilation also passes. Native ROS execution, target OpenCV inference,
sensor behavior, and supervised motion remain robot-only validation gates.

## Conditional object-detector follow-ups recorded - 2026-10-25

The operator reports that the previously tested object-mapping revision placed
landmarks nearly perfectly and produced neither duplicate landmarks nor false
detections. Missed objects and inference delay were the observed problems. The
robot is currently unavailable, so no detector, projection, tracking, or survey
change has been selected or implemented from this report.

Chosen: preserve the current map projection, association, and confirmation
behavior while the pending Objects365/nonblocking revision awaits robot testing.
If those tests still reproduce missed detections or unacceptable delay, possible
evidence-driven follow-ups include: benchmark preferred and fallback models on
labeled robot-camera images; calibrate per-class thresholds; fine-tune a small
model on classroom images and missing classes; compare CPU, CUDA FP16, and
compatible TensorRT FP16 execution; select the sharpest settled survey frame;
bound queued inference work to the newest useful observation; use a selective
high-resolution or tiled second pass for otherwise empty views; improve endpoint
camera coverage; or narrow the production vocabulary before lowering selected
thresholds.

These are optional investigation paths, not requirements or approved
architecture changes. A larger model or unconditional high-resolution pass may
increase the existing delay, and lower thresholds may undo the observed lack of
false detections. Future comparisons must report recognition quality and
end-to-end latency separately from the already successful landmark placement.

## Deploy offline-tested routing/object revision - 2026-10-25

The 160-test revision was deployed to PT with a fresh Hector frame and one
drive-enabled mapper started with `_start_paused:=true`. The first native run
found one Python 3.6-only test incompatibility: `unittest.mock` call objects on
PT do not expose `.args` as on the workstation. The assertion now uses the
portable tuple form, and a repository `.gitattributes` policy forces LF text
exports so Windows-generated release archives keep robot shell scripts
executable. All 160 tests then passed both on the host and natively on PT.

The initial robot state had no `/dev/lidar` and no camera frames, with repeated
USB enumeration error `-71`. The documented RGB recovery could not find the
camera USB function. PT was rebooted while mapper and SLAM were stopped; after
boot and `/start_scan`, LiDAR ran near 12 Hz, Hector pose near 10 Hz, RGB near
29-30 Hz, native depth near 31-36 Hz, and registered depth near 29-31 Hz.
Exactly one mapper was left `AUTO PAUSED` with command `stop`, Hector was the
only SLAM process, the registered-depth overlay was live, and battery telemetry
was about 11.90 V / 75%. No motion command or physical movement occurred.

The preferred 365-label YOLO26 ONNX/sidecar pair was prepared at 640 pixels and
opset 12, checksum-verified, and installed without replacing `yolov5n.onnx`.
OpenCV 4.5.5 fails its blank warm-up forward pass with a DNN shape assertion,
so the designed startup rollback selects YOLOv5n. The fallback measured about
8-12.4 seconds per stationary inference. Results finishing near 12 seconds
correctly exceeded the processing-age guard and were shown but not mapped.
Objects365 recognition is therefore not active; physical motion, detector
quality, and endpoint timing remain pending supervised tests.

## Make Objects365 export compatible with target OpenCV - 2026-10-25

PT's OpenCV 4.5.5 loaded the simplified YOLO26 graph but failed its final
forward pass. Layer probing isolated the failure to the final box-scale
multiply: ONNX broadcasts `[1,4,8400] * [1,8400]`, while this OpenCV version
mishandles the rank difference. Lowering opset did not help, and disabling
simplification failed earlier on a broadcast Add.

Chosen: keep the official default grid output and opset 12, but have
`prepare_yolo_model.py` materialize the scale constant as `[1,4,8400]`. This
removes the unsupported broadcast and adds only about 100 KB. Randomized ONNX
Runtime comparison produced bit-identical output before and after rewriting.
`validate_yolo_model.py` now exercises the exact lightweight target runner and
can probe individual OpenCV layers. Three regressions cover the rewrite shape,
nonmatching shapes, and numeric label ordering; the suite now has 163 tests.

The patched artifact passed PT OpenCV warm-up and blank inference, then the
paused mapper reported `yolo26n-objv1-150.onnx (cpu)` with 5.8-6.9-second live
inference. Repeated stationary captures mapped six tracks and confirmed two
after three observations while LiDAR, RGB, and depth rates stayed live. This
validates model loading and the mapping pipeline, not recognition accuracy.
No movement command or physical motion occurred.

## Validate initial omnidirectional movement cases - 2026-10-25

With Hector as the only SLAM stack, exactly one drive-enabled mapper, autonomy
initially paused, and translation/rotation set to 50%, four directly supervised
manual dead-man pulses were performed. The operator confirmed that A strafed
left correctly without noticeable yaw, D strafed right without noticeable
forward motion or yaw, and Q/E rotated in place without lateral translation.
These are physical observations, separate from controller and Hector telemetry.

A known-free clicked target approximately 0.47 m away at a 31-degree bearing
was then requested; the planner selected a safe endpoint near `(0.35, 0.25)` m.
The operator confirmed continuous, entirely correct movement that matched the
map, satisfying the run sheet's 20-45-degree diagonal-route check. During later
route activity the operator intentionally moved both translation and rotation
sliders to 200%, explaining the observed slider changes. The active route was
subsequently cancelled and the mapper was left `AUTO PAUSED` with command
`stop`. No additional movement is authorized by this record.

Chosen: mark the left/right strafe, Q/E in-place rotation, and 20-45-degree
clicked-route checks complete. Keep the beyond-45-degree turn-first/SLAM-latch
test and diagonal LiDAR-obstacle gate test pending. These results do not validate
manual collision protection (manual movement bypasses autonomous obstacle
gates), low/reflective/transparent obstacles, or the upper-only depth system as
fully safe. The existing 163-test host and robot-native results are unchanged;
no code changed and tests were not rerun for this documentation-only update.

## Add an idempotent production startup launcher - 2026-10-25

Routine startup previously required several manual SSH commands and made it
easy to omit LiDAR recovery, use the wrong ROS workspace, or accidentally
start a duplicate mapper. The production `start_room_mapper.sh` launcher now
checks the ROS master, restores `/scan` when necessary, refuses to coexist
with visual SLAM, starts Hector only when absent, and starts exactly one mapper
with drive enabled but autonomy paused. It verifies the web status contains
`AUTO PAUSED` and command `stop`; failed mapper verification stops the mapper
it just launched. A live Hector map is preserved by default, while
`--fresh-map` is the explicit reset path. Runtime logs stay outside the
repository in `~/.room_mapper_logs/`.

The Windows `start_room_mapper.cmd` wrapper runs that launcher over SSH and
opens the dashboard only after verification succeeds. It stores no password
and never resumes autonomy or issues a motion command.

### Recover an unresponsive Hector stack during startup - 2026-10-26

The launcher previously treated the exit status of `rosnode ping -c 1` as
proof that a node was live. On PT's ROS Melodic installation that command
returns zero even when its output says the node is unknown, so an absent Hector
was misclassified as running and startup timed out waiting for
`/slam_out_pose`. Its diagnostic then incorrectly pointed to the launcher's
Hector log even though the launcher had not started the nonexistent process.

Chosen: define node liveness by the real XML-RPC reply text rather than the
unreliable command status, and require both a responsive Hector node and a
fresh pose message before preserving its map. If pose output is absent, stop
the owning `hex_map.launch` (or a manually started Hector node), wait for it to
exit, and start the checked-in production stack with a fresh map. Apply the
same recovery to an orphaned `hex_map.launch` whose Hector node is gone.
Shutdown first uses SIGINT, then explicitly stops only the four nodes owned by
`hex_map.launch` and escalates only the exact matching launch process if it
remains wedged. This recovery issues no gait command; the mapper still starts
drive-enabled, stopped, and `AUTO PAUSED`.

The fix was deployed and exercised against a deliberately started Hector node
that responded to ping but produced no pose because it lacked the production
TF stack. The launcher removed it, started `hex_map.launch`, received live
`/slam_out_pose` and `/map`, and started exactly one mapper `AUTO PAUSED` with
command `stop`. Re-running the launcher preserved the single stopped mapper.
All 180 tests pass on the host and natively on PT. This was startup and sensor
evidence only; no motion command or physical movement occurred.

## Implement the approved reliability plan - 2026-10-25

The three approved reliability priorities were implemented as separately
reviewable commits in their required order. `a201e37` extends registered-depth
projection with clustered valid-ray free evidence and clears a temporary
planner cell only after two consecutive clear observations. Current occupied
evidence vetoes clearing; invalid, occluded, out-of-view, and behind-surface
geometry cannot clear. The timestamped camera origin defines a protected
0.60 m near field, and the 30 s TTL remains the fallback. Clearing changes only
the temporary overlay, never Hector occupancy or native-depth collision state.

`5d82570` splits endpoint snapshot admission from inference. Every eligible
survey admits at most one immutable synchronized RGB/depth/intrinsics/TF/map-
generation observation, with at most 1.0 s acquisition grace. A single worker
runs inference while retaining only the newest pending endpoint snapshot;
captured, processed, replaced, and pending counts are reported. Map reset,
SLAM invalidation, shutdown, stale TF/result age, and repeated timestamps retain
explicit rejection paths. Three observations remain required, and default
exploration never waits for inference. The opt-in legacy focus workflow keeps
queued recapture support.

`6cd0253` removes the default scale from world-to-screen conversion and routes
path, robot, object, requested-goal, and adjusted-goal positions through the
active viewport transform. Marker glyph sizes remain fixed in pixels.

The host suite increased from 163 to 176 tests and passes through
`host_test_runner.py`; production modules compile. Synthetic coverage includes
removed/occluded/invalid depth sequences, protected near-field cells, LiDAR
preservation, route reopening, a blocked slow detector across later endpoints,
queue replacement/invalidation, and exact overlay positions at 25/50/100 px/m
with pan. These results are repository-only. PT remains on the earlier
163-test build; native tests, target performance, no-drive live evidence, and
physical validation are pending.

## Deploy and optimize the reliability revision - 2026-10-25

The reliability commits were deployed with `_drive:=false` and
`_start_paused:=true`. The first target benchmark averaged 0.347 s for a
synthetic 480x640 registered-depth projection. Under the live stack this
saturated a core and prevented successful image-time depth-map TF lookups, so
the no-drive gate failed before any motion was considered.

Chosen: preserve the exact occupied/free evidence and distinct-ray thresholds,
but encode signed row/column/ray tuples as one-dimensional integer keys before
deduplication. PT's older NumPy handles this substantially faster than
`unique(axis=0)`. Commit `bd3aee0` adds a signed-cell/distinct-ray regression.
All 177 tests pass on the host and natively on PT. The same target benchmark
then averaged 0.085 s (0.080-0.100 s across five runs).

The repeated no-drive run kept LiDAR near 12.1 Hz, `/map` near 1.2 Hz,
`/slam_out_pose` near 8.1 Hz, RGB near 30 Hz, native depth around 20-30 Hz, and
registered depth around 30-32 Hz. The preferred CPU model completed a
stationary inference in 6.61 s; snapshot status reported one captured and one
processed observation. The planner layer produced 23-26 temporary cells and
reported successful clears. Map endpoints returned HTTP 200 with correct
25/50/100 px/m and pan headers. Battery was 12.44 V / 94%.

Hector's current TF cadence means the strict 0.5 s image-time lookup can still
report transient misses between successful depth projections. The tolerance
was not relaxed without motion evidence. Measured low-object clearing,
near-field retention, multiple endpoint captures while inference is busy,
visual landmark alignment, detector quality, and all motion remain pending.
Exactly one drive-disabled mapper was left `AUTO PAUSED`; no gait command or
physical motion occurred.

## Replace fixed rear cutoff with a swept path - 2026-10-25

The operator reported that the 0.65 m rear-clearance requirement left the robot
stuck despite visible room. Autonomy was paused before diagnosis. The live scan
placed the limiting return about 0.60 m away at -150 degrees: only 0.516 m
rearward but 0.298 m lateral. The central rear corridor measured 0.688-0.771 m.
The old minimum over the entire 120-240 degree sector therefore treated a
corner return as though it were directly behind the robot.

Chosen: calculate how far the robot center can move backward before any LiDAR
point enters the circular 0.45 m emergency envelope. Require that swept-path
distance to exceed the predicted reverse travel at the active translation
speed plus 0.02 m. Shorten recovery from 1.0 s to one complete 0.5 s gait cycle,
then stop and reassess. A directly rear obstacle still blocks; a corner point
outside the swept circle no longer creates a false fixed-distance veto.
Floor-bump and depth-dropout alarms continue to prohibit autonomous reverse.

Three regressions cover corner geometry, speed-scaled path admission versus a
short direct path, and retention of the depth-dropout prohibition. All 180 host
tests pass and production Python compiles. Robot-native and physical validation
remain pending; the robot stayed paused and no motion was commanded.

The exact revision then passed all 180 tests natively on PT. One drive-enabled
mapper was restored `AUTO PAUSED` with command `stop`, preserving Hector's map.
The live scan produced 0.134 m of swept reverse travel before the 0.45 m
envelope. The speed-scaled requirement was 0.060 m at the reset 100% setting
and would be 0.100 m at 200%, so the observed corner geometry now passes. Native
depth recalibrated in upper-only mode and the earlier dropout alarm was no
longer present. These are software and no-motion sensor results; the new 0.5 s
reverse recovery remains pending direct supervised physical validation.

## Add opt-in TensorRT FP16 object inference with CPU rollback - 2026-10-26

OpenCV 4.5.5 on PT has no CUDA backend, but the installed TensorRT 8.2.1 and
PyCUDA 2019.1 stack can execute a device-specific engine. Chosen: retain CPU as
the default; add an explicit `tensorrt_fp16` selector, an isolated target-side
engine builder, checksum metadata tying the engine to the exact ONNX, and a
same-frame CPU/GPU benchmark. TensorRT and PyCUDA imports occur only on the GPU
path. Engine/checksum/load/warm-up failure retries the preferred ONNX on CPU,
then the retained YOLOv5n model. A CUDA failure during later inference
permanently replaces the detector with CPU for that mapper process and retries
the captured frame. Normal startup without the selector is the rollback path.

PT built `models/gpu_trial/yolo26n-objv1-150-fp16.engine` in 639.453 s without
overwriting either ONNX model. With the mapper, Hector, camera, and LiDAR
stopped at the operator's request, three saved non-classroom images produced a
1.010 s CPU median and 0.400 s TensorRT FP16 median across nine samples per
backend (worst 1.036 s and 0.410 s respectively). The backends returned the
same 11 detections; minimum matched box IoU was 0.979 and maximum confidence
difference was 0.023. One blank-frame TensorRT warm-up was 1.923 s. This proves
standalone acceleration and close numeric parity on those frames only. Labeled
classroom quality, empty-scene coverage, memory/thermal behavior, automatic
runtime fallback on PT, and paused drive-disabled full-stack sensor rates remain
gates before ordinary use. No movement was commanded.
All 185 repository tests pass through the host shim and natively on PT. A
drive-disabled, map/depth-disabled mapper reported the preferred model on
`tensorrt_fp16` and shut down cleanly. A second startup referencing the valid
engine through a path without its required metadata automatically reported the
preferred ONNX on CPU. Both remained `AUTO PAUSED` with command `stop`. The
full-stack sensor-rate/memory/thermal gate remains pending.

Later that day the operator requested live GPU testing. The production launcher
preserved Hector's map and started one drive-enabled mapper `AUTO PAUSED` with
command `stop` and `tensorrt_fp16` active. The Astra depth workers had remained
stopped after the isolated benchmark, so they were relaunched without restarting
Hector. A fresh paused survey then processed one synchronized snapshot in 3.07 s,
producing two tentative mapped detections and no confirmed landmarks. The
post-inference rate sample was LiDAR 12.07 Hz, pose 12.19 Hz, RGB 29.79 Hz,
native depth 30.02 Hz, and registered depth 30.28 Hz. Available memory was about
613 MB with about 1.0 GB swap in use and low temperatures. This is a single
paused full-stack pipeline check, not a labeled-quality, soak, thermal-load, or
physical-motion validation. No motion was commanded.

Clarification after live testing: the unchanged reliability policy admits one
YOLO snapshot per ready stationary endpoint. The observed counters remaining at
one captured/one processed frame while paused therefore indicate correct
endpoint deduplication, not a stalled TensorRT worker. `_object_hz` paces queued
work and legacy focus recaptures; it is not a continuous detector frequency.
Any later continuous preview/test mode must keep display-only repetitions from
being counted as distinct landmark-confirmation observations.

## Vectorize YOLO prediction filtering - 2026-10-26

The full-stack TensorRT path remained much slower than its isolated benchmark:
recent paused inference took 2.64-3.47 s even though PT was already in MAXN and
`jetson_clocks` showed CPU, GPU, and memory clocks locked at their maximums.
Clock tuning therefore had no remaining headroom. CPU load was high while the
decoder selected a class and applied thresholds in Python for each of 8,400
Objects365 predictions.

Chosen: vectorize class argmax, confidence computation, class-specific
thresholds, and allowed-class filtering with NumPy. Preserve ordered box
conversion and class-aware NMS, and do not change the model, input resolution,
confidence policy, landmark confirmation, or endpoint admission. A new
regression covers allowed classes and priority thresholds. All 186 tests pass
through the Windows host shim and natively on PT.

With Hector and the complete RGB/depth/LiDAR stack live, three controlled
paused TensorRT mapper restarts measured 1.12, 0.50, and 0.47 s inference, a
0.50 s median. A later admitted endpoint completed in 0.22 s. The post-change
rate sample was LiDAR 12.08 Hz, pose 12.11 Hz, RGB 29.83 Hz, native depth 30.03
Hz, and registered depth 29.80 Hz. CPU was about 33 C and GPU about 29 C.
Exactly one mapper was left `AUTO PAUSED` with command `stop`; Hector's map was
preserved and no gait command was issued. The operator later confirmed manually
repositioning the robot, which explains the changing Hector pose and additional
settled endpoint captures; physical stillness was not independently observed.
This validates a short paused pipeline run, not labeled classroom accuracy,
long thermal soak, or commanded physical motion.

## Strengthen autonomous landmark validation - 2026-10-26

The operator prioritized avoiding false landmarks over early recall, allowed
repeated observations from one stationary viewpoint when confidence is strong,
gave common classroom items higher priority, kept unusual and movable objects
eligible, and requested that confirmed objects persist for the mapping session.

Chosen: acquire a bounded burst of at most five distinct synchronized
RGB/registered-depth/TF snapshots during the existing one-second endpoint
grace. Route departure never waits for inference, and the FIFO inference queue
holds at most five pending snapshots. Expected classroom classes confirm from
three qualifying detections in the latest four observations, with 0.50 minimum
per-frame confidence and 0.65 median. Other model classes confirm from four in
five, with 0.60 minimum and 0.75 median. Both tiers require pairwise projected
position consistency and same-view box overlap; large classroom fixtures have
a wider position tolerance. Depth must provide at least 24 samples, 15 percent
central coverage, median absolute deviation no greater than 0.12 m, and at
least 60 percent inliers. Two consecutive misses within the same endpoint burst
remove a pending candidate. No one-frame confirmation exists.

All model classes remain labelable and movable objects are not excluded.
Confirmed tracks persist until map reset or SLAM-loss clearing; only pending
tracks age out. Confirmation computes the stored coordinate only from its
qualifying evidence and freezes that session landmark against later drift. The
UI disables Navigate for pending objects and the controller
also rejects a forged/stale pending-object navigation request. Distinct sensor
timestamps are enforced so a frozen pair cannot satisfy the burst. All 198 host
tests pass and production modules compile. Robot-native, no-drive live pipeline,
and labeled-scene detector-quality validation remain separate gates until the
deployment record is appended.

The first no-drive deployment acquired only two frames because inference began
during the one-second burst and competed with the controller timer. The worker
now defers inference until endpoint acquisition closes; this does not lengthen
the grace or delay route departure. A regression covers that ordering. The
revised suite contains 199 tests.

The exact revision then passed all 199 tests natively on PT. A paused endpoint
acquired and processed five distinct frames with an empty queue afterward. Four
consistent `sneakers` observations reached only 0.596 confidence and correctly
remained pending under the 0.60 other-tier minimum; a 0.359 `bench` observation
also remained pending. This validates enforcement of the conservative gates in
one unlabeled live view, not detector classification quality.

One drive-enabled TensorRT mapper was left `AUTO PAUSED` with command `stop`,
and Hector was the only SLAM stack. Twenty-message samples measured scan/pose
at 12.04/12.05 Hz and RGB/native-depth/registered-depth at
29.77/29.83/29.89 Hz. Available RAM was 892 MB, CPU/GPU temperatures were
34.0/30.5 C, and deployed runtime hashes matched the workstation. The
production launcher initially false-failed by reading the first paused status
before its stop publication and cleaned up the mapper; the identical mapper
command was then started under Bash and explicitly verified paused/stopped.
No gait command or physical motion occurred.

## Separate live preview from landmark validation - 2026-10-26

The operator reported that detections were not visible on the map and that
camera boxes appeared to freeze. Live evidence showed the detector had drained
its queue normally: the map intentionally rendered confirmed tracks only, and
the five-frame endpoint burst left its final camera detections displayed
indefinitely. These were presentation/scheduling issues, not a TensorRT crash.

Chosen: preserve every conservative confidence, depth, box, and map-position
gate. Render pending tracks as hollow amber, non-navigable map markers and add
the tracker's exact current failure reason to the Objects tab. After the
validation burst finishes, allow only one latest display-only preview snapshot
at a time while the robot is paused and settled. Preview results never enter
the tracker. Clear boxes immediately when motion starts, reject a result from a
changed motion generation for display, and hide any overlay older than one
second. Confirmed landmarks remain solid and session-persistent.

Four regressions cover pending marker rendering, box expiry/motion clearing,
preview isolation, and latest-only preview queueing; validation-reason checks
were added to existing confidence and box-consistency tests. A fifth regression
ensures transient preview sync retries retain the last completed status. All 204 host tests
pass and production Python compiles. The exact revision then passed all 204
tests natively on PT with the mapper stopped. After deployment, the paused
TensorRT preview reported 0 detections in 0.29-0.68 s, with 20/19 captured and
processed frames growing to 34/33 in six seconds and no backlog. The track list
stayed empty, confirming display-only frames do not enter validation. Under
continuous preview, rates were scan/pose 12.06/12.05 Hz and RGB/native-depth/
registered-depth 29.63/30.10/30.12 Hz; available RAM was 862 MB and CPU/GPU
temperatures were 35/31 C. One drive-enabled TensorRT mapper remains paused
with command stop and Hector is the only SLAM stack. The browser served the
pending-marker explanation. No motion was commanded. Labeled-scene detector
quality and visual inspection of marker/expiry behavior remain pending.

## Add dynamic depth/LiDAR fused occupancy downstream of Hector - 2026-10-26

The operator determined that a strictly temporary depth layer loses genuine
low obstacles, while persistent Hector hits can retain moved people and other
dynamic objects. The required behavior is a visual/depth-aware dynamic map
without changing the now-correct LiDAR localization and mapping path.

Chosen: keep Hector's raw `/map`, scan input, pose, and update parameters
unchanged. Maintain a separate session-persistent fused planner/display layer.
Six repeated registered-depth hits may promote magenta depth occupancy to
black only during settled observations paired to LiDAR within 0.35 seconds.
Four consecutive paired observations must independently ray-trace a cell free
in both depth and LiDAR before a promoted cell is removed or a Hector-black
cell is suppressed downstream. Current occupied evidence from either sensor
immediately vetoes clearing and restores suppression; occupied endpoints also
protect their eight neighboring 10 cm cells against projection quantization.
Invalid, missing, stale, moving, occluded, or unsynchronized data is not free
evidence. The existing 0.60 m depth clear-protection radius remains unchanged.

"Persistent" means the current mapping session: promoted and suppressed cells
reset with `CLEAR MAP` or mapper restart. A suppressed Hector cell is never
written back into Hector and can reappear immediately from either sensor.
Unconfirmed depth cells retain their two-observation depth-only clear rule and
30 s TTL. The web renderer colors only unconfirmed depth cells magenta;
persistent fused occupancy is black and jointly confirmed free space is white.

`lidar_mapping.py` projects settled timestamped scan endpoints and clustered
distinct-ray free evidence into the same 10 cm world grid. All 211 host tests
pass and production modules compile. Synthetic coverage includes finite hits,
no-return rays, promotion, TTL survival, single-sensor rejection, neighbor
veto, joint clearing, raw-Hector preservation, immediate reappearance, reset,
and map colors. Robot-native, paused live fusion, measured moved-object, and
physical-motion validation remain pending.

The exact commit `878267e` then passed all 211 tests natively on PT. A paused
drive-disabled full-stack run promoted 25 current-scene depth cells; those 25
remained after the previous 30 s TTL, and zero Hector cells were suppressed.
Six-second samples measured scan/pose at 12.17/12.33 Hz and RGB/native-depth/
registered-depth at 30.0/29.67/29.5 Hz. Available memory was 741 MB and the
sampled temperature was about 32 C. Logs contained no fusion-projection, TF,
thread, or traceback errors. Runtime hashes matched the workstation files.
One drive-enabled TensorRT mapper was restored `AUTO PAUSED` with command
`stop`, preserving Hector's live map. No gait command or physical movement
occurred. Promotion/clearing against a deliberately placed and removed object,
raw-map comparison during that trial, and physical route behavior remain
pending.

## Keep promoted depth cells out of the temporary render mask - 2026-10-26

The first live moving observation showed promotion counters increasing while
the operator saw no magenta cells turn black. The fused planner did contain
persistent occupancy, but each later depth frame passed the same hit through
the legacy temporary-overlay updater before the promotion tier ran. Because an
already-promoted cell was not removed again, it re-entered the temporary mask
and the web renderer painted magenta over its black persistent state.

Chosen: after every fused observation, remove every persistent depth cell from
the temporary obstacle and temporary-clear dictionaries. Persistent occupancy
continues to block planning and remains eligible only for joint depth/LiDAR
clearing. Cap its promotion counter at the configured threshold. A regression
now sends an additional occupied frame after promotion and requires that the
cell remain absent from the magenta mask while staying occupied/black.

## Add ten centimetres of planner leg clearance - 2026-10-26

The operator observed the leg envelope clipping nearby objects even though
the robot's centerline motion was correct. Chosen: retain the measured 0.30 m
circular body/leg footprint and increase only the planner's outside margin
from 0.03 m to 0.13 m. Planned paths and clicked/object goals therefore require
0.43 m center-to-mapped-obstacle clearance by default.

This does not change Hector, the 0.45 m LiDAR emergency envelope, the 0.60 m
native-depth stop, manual-drive bypass behavior, or recovery geometry. The
larger inflation can make narrow passages unreachable; that is preferable to
planning paths whose nominal clearance lets the legs clip objects. Supervised
route validation around measured obstacles remains required.

## Allow slower Hector TF only while settled - 2026-10-26

After a fresh map reset, external TF lookup was healthy but Hector's latest
`map -> jethexa/base_link` transform repeatedly preceded registered depth by
about 0.6 seconds. The fixed 0.5 s cache limit therefore rejected every depth
projection and prevented the newly requested promotion behavior.

Chosen: allow up to 1.0 s TF age only when the mapper is stopped and its settle
interval has elapsed. Moving registered-depth projection retains the strict
0.5 s maximum. Promotion and joint clearing already require settled,
synchronized sensor observations, so they cannot use the relaxed path during
motion. The settled limit is configurable with
`_depth_map_settled_tf_max_age:=1.0`; values outside 0.5-2.0 s are rejected.

Commits `732ac55`, `e7cee65`, and `d3ea8bb` each passed the 211-test native PT
suite before restart. The final paused mapper reported 5 temporary depth cells,
9 persistent depth cells, and 1 jointly cleared Hector cell with live depth
projection restored. The map image visibly contained black persistent cells
beside remaining magenta cells. Exactly one drive-enabled mapper was left
`AUTO PAUSED` with command `stop`; no physical movement was commanded during
these deployments. Measured promotion/removal and supervised 0.43 m route
clearance remain pending.

## Promote low obstacles sooner and invalidate active paths - 2026-10-26

The operator reported that the robot continued toward the table and chair legs
currently in front of it. Lowering the persistence threshold alone would not
correct that behavior: temporary magenta occupancy already blocks new plans,
but a continuous route was not checked again after its initial map snapshot.

Chosen: reduce the default promotion requirement from six to three settled,
LiDAR-paired depth observations. At the nominal 2 Hz fusion rate this takes
about 1.5 seconds. Also sample the next 0.80 m of every active route at half-map-
cell spacing against the latest fused planner map. New occupancy, unknown map,
or decreasing obstacle clearance below the clearance already available at the
robot causes an immediate stop and return to planning. Allowing clearance that
does not decrease lets the robot escape when it starts closer than the nominal
0.43 m planning radius.

This changes neither raw Hector mapping nor LiDAR integration. Temporary
magenta cells remain planner obstacles before promotion, and the 0.30 m body
radius plus 0.13 m margin remains unchanged. Host tests cover mid-route fused
obstacle invalidation and movement away from pre-existing close occupancy;
robot-native and directly supervised table/chair-leg validation remain pending.

Commit `f13f296` passed all 214 tests on the Windows host and natively on PT.
It was deployed without clearing Hector's map, and exactly one drive-enabled
mapper was restored `AUTO PAUSED` with command `stop`. Hector remained the only
SLAM stack. A paused live check reported 3 temporary and 28 persistent depth
cells with no fusion/TF errors in the current log. No movement command or
physical movement occurred during deployment; the table/chair-leg route still
requires direct supervised validation.

## Bound stale magenta occupancy and expose invalid-map recovery - 2026-10-26

The robot stopped indefinitely in the reported scene. Live status showed the
immediate cause was a latched Hector pose-jump fault, not obstacle proximity;
the map-frame shift also made depth cells appear inconsistent with the camera.
Logs additionally showed repeated active-route invalidation while changing
magenta observations caused rapid stop/replan loops.

Chosen: retain immediate planner blocking and the two-positive-view clear rule,
but reduce the fallback lifetime of unconfirmed depth cells to 5 seconds.
Repeated current hits continue refreshing a real obstacle, while a transient
or motion-misregistered hit can no longer block planning for half a minute.
Three settled LiDAR-paired hits still promote occupancy to session-persistent
black, so the shorter temporary lifetime does not weaken confirmed obstacles.

The 0.25 m / 20 degree SLAM jump latch remains unchanged. `RESUME` now refuses
an invalid map, keeps the robot stopped, and explicitly directs the operator to
`CLEAR MAP`; clearing sets the displayed reason to a fresh-map survey. This
avoids the previous misleading `Resumed` message while navigation remained
correctly faulted.

All 215 host tests pass, including the invalid-map resume regression and the
new default-expiry boundary. Robot-native validation, deployment, and directly
supervised motion remain pending.

## Allow rolling object confirmation at one stopped endpoint - 2026-11-01

The operator reported that detected objects remained pending and confirmed the
intended behavior: an object may become confirmed while the robot remains
stopped at a single endpoint. The exact pending reason was not visible in the
Objects tab. The deployed policy admitted one five-frame validation burst and
then made every later stationary result display-only; it also deleted a pending
track after two adjacent same-view misses. On the measured 5.8-6.9 s CPU path,
the 12 s result-age limit could discard most of the five-frame queue before it
contributed evidence.

Chosen: require three qualifying hits within the latest eight fresh stationary
validation observations for both tiers. Non-priority classes retain their 0.60
per-hit/0.75 median confidence and tighter box/position thresholds. After the
bounded endpoint burst, admit only one latest synchronized snapshot at a time,
but allow that fresh settled snapshot to update validation. Distinct sensor
timestamps, trusted SLAM, image-time TF, depth quality, and all geometry gates
remain mandatory. Misses occupy the rolling window rather than deleting a
candidate after two frames; the existing pending-track age limit handles stale
candidates. Increase the immutable-snapshot processing horizon to 45 s so the
bounded queue can drain on CPU, and render the exact failure as a dedicated
`WHY PENDING` line.

All 216 host tests pass, including three hits separated by four misses, same-
endpoint continuation confirmation, timestamp deduplication, poor-depth
rejection, and UI exposure. Robot-native validation, deployment, and paused
labeled-scene confirmation remain pending. The robot was unreachable during
this work, so this is unit-test evidence only and no motion was commanded.

Deployment follow-up: the robot came online with no mapper or SLAM process and
recorded revision `7c0c9df`. The full intervening file set through `3b85e0c` was
backed up and reconciled. All 216 tests passed natively with the mapper stopped.
The production launcher then created a fresh Hector frame and exactly one
drive-enabled TensorRT mapper `AUTO PAUSED` on command `stop`; RTAB-Map was
absent. Scan/pose measured about 12.04/12.08 Hz, with RGB/native/registered depth
about 29.73/29.75/29.68 Hz. Empty-scene stationary processing advanced to 65
captured and 65 processed snapshots, zero replacements, and 0.28-0.62 s
inference. The web page served `WHY PENDING`. No detection was present, so a
paused labeled-object promotion check remains pending. No motion was commanded.

The first labeled live check then showed a stationary backlit backpack mapped
six times with about 1 cm position standard deviation and confidence between
0.334 and 0.359. It remained pending solely because the expected-class policy
required 0.50 per hit and 0.65 median, despite expected-class detector admission
at 0.30. A simultaneous `sneakers` track remained below its other-class gate.

Chosen follow-up: align expected-class confirmation with the deployed detector
by requiring 0.30 per hit and 0.33 median, still with three hits in eight fresh
observations and all existing depth, TF, box-overlap, and projected-position
checks. Preserve the other-class 0.60 per-hit/0.75 median policy. This addresses
the measured backpack failure without allowing the weak other-class result to
confirm. Robot-native validation and deployment remain pending.

Deployment follow-up: commit `f603ecf` passed all 217 host and robot-native
tests. Hector's live map was preserved and one TensorRT mapper restarted
`AUTO PAUSED` on command `stop`. The first post-restart frame was strongly
backlit with a shoe partly occluding the backpack; the model emitted only
`sneakers` and `leather shoes`, so the new expected-class threshold could not be
exercised. The other-class tracks correctly remained pending. Repeat with the
shoe removed and the backpack front lit. No motion was commanded.

The operator then requested that the backpack not be used and presented a
`luggage` object. The live track accumulated 25 mapped observations with about
2 mm position standard deviation and confidence up to 0.538, but the exact
Objects365 label was absent from the expected-class list and therefore inherited
the unrelated-class 0.60/0.75 policy.

Chosen: add exact label `luggage` plus COCO fallback label `suitcase` to the
expected-object tier. This is a semantic policy correction, not a global
threshold relaxation; all other classes retain their existing gate. Host/native
validation and deployment remain pending.

Deployment follow-up: commit `ecc4b60` passed all 217 host and robot-native
tests and was deployed while preserving the live Hector frame. With exactly one
TensorRT mapper `AUTO PAUSED` on command `stop`, the `luggage` track advanced
from 1/3 pending to confirmed after three qualifying observations. Its confirmed
coordinate was approximately `(0.659, 0.240)` m, maximum confidence 0.439, and
position standard deviation about 0.0011 m. The queue showed 31 captured / 30
processed / 0 replaced and 0.31 s inference. No motion was commanded. This is
direct stationary pipeline evidence for one scene, not broad detector-quality
validation.

## Deduplicate outlets, scope the low threshold, and retain clear evidence - 2026-11-01

The operator reported three live stationary failures: one physical power outlet
appeared as two nearby map objects, a person's leg confirmed as a chair, and a
removed persistent depth obstacle sometimes remained even while visible. Live
state showed two pending `power outlet` tracks only about 1.6 cm apart, a
confirmed chair with roughly 0.459-0.506 confidence, 47 persistent depth cells,
and no jointly cleared cells.

Chosen: deduplicate same-frame `power outlet` projections within 0.10 m before
tracking, retaining only the highest-confidence detection. The frame still
contributes at most one hit, so detector duplication cannot accelerate
confirmation. For other labels, map proximity must also have at least 0.50 box
IoU before same-frame deduplication. Canonicalize the detector synonyms
`backpack`, `suitcase`, and `luggage` to one `luggage` map label.

Restore general expected-class confirmation to 0.50 per hit and 0.55 median.
Retain 0.30/0.33 only for luggage because that class was directly validated at
the stopped endpoint. Preserve the 0.60/0.75 other-class gate and all depth,
TF, timestamp, box, and position requirements. The detector admission threshold
does not change; a weak chair can be displayed or pending but cannot confirm.

For persistent occupancy, retain four positive settled free observations from
both depth and LiDAR and the immediate 3x3 occupied-neighbor veto. Accept a free
cell when one sensor traverses it exactly and the other traverses its 3x3
neighborhood, matching the existing 10 cm grid-disagreement protection. Keep
partial positive evidence for at most 5 s across missing paired observations;
missing data never increments the count. Any occupied hit resets the evidence.
Raw Hector remains untouched.

All 223 host tests pass, including outlet deduplication without double-counting,
the observed 0.459 chair rejection, class-specific luggage confirmation,
one-cell paired-free alignment, one missing pair, evidence expiry, and occupied
reset. Robot-native validation, paused deployment, and measured removed-object
validation remain pending. No motion was commanded.

Deployment follow-up: commit `63d88cb` passed all 223 tests natively on PT and
was deployed with matching production-file hashes. The existing Hector frame
was preserved and exactly one drive-enabled TensorRT mapper restarted
`AUTO PAUSED` on command `stop`; RTAB-Map was absent. The paused fused layer
reported 34 persistent cells, one joint-free cell, and zero partial clear
candidates in the current view. No post-restart object was detected, so the
three labeled/measured scene checks remain pending. No motion was commanded.

Clearing diagnostic follow-up: after the operator physically repositioned the
paused robot and removed the luggage, six settled observations retained 57
persistent cells. Each reported 3-4 jointly free cells but zero persistent
clear candidates. The operator confirmed the approximately 8-degree pose change
was physical motion, not drift, so the Hector frame must not be discarded on
that basis. Add read-only fusion counters for total depth/LiDAR free cells and
persistent-cell overlap with each free set, pre-veto joint agreement, and the
occupied guard. This does not change fusion decisions; it identifies the exact
gate preventing removal before any further safety-policy change. All 223 host
tests pass; robot-native validation and paused diagnostic deployment are pending.

Live diagnostic follow-up showed 39 persistent cells immediately after mapper
restart. Depth marked all 39 currently occupied, LiDAR marked 11 free, and 9
had paired agreement before the occupied guard. A registered-depth projection
sample showed 39 occupied cells at the 0.025 m height minimum and 36 even at
0.15 m; the dominant band was the real background wall around 0.7-0.9 m plus
near furniture, not floor leakage.

Root cause: when an object is removed close to a wall, both sensors can traverse
the old foreground cell exactly, but the newly visible wall endpoint lands in
the adjacent 10 cm cell. The blanket 3x3 endpoint guard therefore vetoes the old
cell forever. Chosen: exact free evidence from both sensors may override an
adjacent occupied endpoint after the existing four-observation requirement. An
occupied endpoint in the exact cell still wins immediately. If either sensor's
free evidence is only in a neighboring cell, the complete 3x3 occupied guard
still applies. The adjacent wall cell remains occupied and planner inflation is
unchanged. All 224 host tests pass; robot-native validation, paused deployment,
and a controlled stationary promote/remove check remain pending.

Deployment follow-up: commit `9410ba4` passed all 224 tests natively on PT and
was deployed with the existing Hector frame, exactly one TensorRT mapper
`AUTO PAUSED`, and command `stop`. Live status showed zero exact-free overlap
with the 39-40 persistent depth cells in the current view; every one remained
protected by current depth endpoints, consistent with the visible wall and
furniture. Three stale Hector-black cells received exact joint-free evidence
and were suppressed downstream without modifying raw Hector. A controlled
stationary promote/remove test remains pending. No autonomy test or motion was
commanded.

## Remove confirmed objects only after visible clear-view YOLO misses - 2026-11-02

The operator requested that mapped objects disappear when the robot looks at
their location and YOLO no longer detects them. Chosen: store the confirmed
landmark's full 3-D map coordinate and evaluate absence only in fresh,
synchronized, settled observations. The point must project within a 10 percent
inset on every image edge, and registered depth around that projection must be
valid and reach the expected range. A nearer return treats the landmark as
possibly occluded; invalid depth, missing TF, and edge/out-of-view geometry add
no evidence. A matching same-class YOLO box resets absence even if that box
lacks sufficient depth quality to update its map coordinate.

Five distinct eligible misses remove a confirmed landmark, with the sequence
continuing across stopped endpoints and resetting on detection. Non-eligible
views pause rather than reset the sequence. Pending candidates retain their
rolling confirmation and age behavior. Renamed landmarks use the same rule.
Automatic removal deliberately does not populate manual suppression, allowing
a returned or moved object to form a fresh track; explicit user removal keeps
its existing suppression behavior.

All 228 host tests pass and production Python compiles. Robot-native, paused
scene, and deployment validation remain pending; no robot connection or motion
was used for this change.

Deployment follow-up: all 228 tests passed natively on PT with the mapper
stopped and the ROS environment sourced. Commit `eefe879` runtime files matched
the workstation hashes; the prior files are recoverably stored in
`~/room_mapper/backup_pre_eefe879/`. The production launcher preserved the live
Hector frame and restored exactly one drive-enabled TensorRT mapper
`AUTO PAUSED` with command `stop`. Live object JSON contained the new `z` and
`absence_misses` fields and one track confirmed after restart. LiDAR/pose were
about 12.05/11.97 Hz, while RGB/native/registered depth were about
29.85/29.54/29.87-30.05 Hz. Camera and map endpoints returned HTTP 200 and the
battery was about 91%. This is native-test, deployment, and paused pipeline
evidence only; the controlled five-miss, occlusion, reset, and rediscovery scene
checks remain pending. No motion was commanded or physically observed.

## Extend clear-view removal to pending candidates - 2026-11-02

The operator requested observation-based removal for pending objects while
retaining the timer when the candidate is not observable. Chosen: apply the
same five eligible clear-view misses to pending and confirmed tracks, but keep
this absence counter separate from pending confirmation-window misses. Only a
central-image projection with registered depth reaching the saved 3-D position
advances absence. Out-of-view, edge, invalid-depth, and nearer-occluded frames
pause that counter, while the existing 300 s pending age fallback continues
from the last matched observation.

A same-class YOLO box at the projected location resets clear-view absence and
refreshes the pending age timer even when depth quality is insufficient for a
new mapped observation. Automatic removal remains non-suppressing so later
rediscovery is allowed. All 231 host tests pass and production Python compiles;
robot-native validation and deployment remain pending. PT continues running
the previous confirmed-object-only deployment.

Deployment follow-up: all 231 tests passed natively on PT with the mapper
stopped and ROS sourced. Commit `a271bae` files matched workstation hashes; the
prior deployment is recoverably stored in
`~/room_mapper/backup_pre_a271bae/`. The production launcher preserved the live
Hector frame and restored exactly one drive-enabled TensorRT mapper
`AUTO PAUSED` with command `stop`. A live pending track reported two
confirmation-window misses but zero absence misses, directly confirming the
new counter separation in the running pipeline. LiDAR/pose measured about
12.14/12.05 Hz and RGB/native/registered depth about
29.60/28.49/29.83-30.42 Hz. Camera/map endpoints returned HTTP 200 and battery
was about 90%. Controlled five-miss removal, occlusion hold, age fallback, and
rediscovery checks remain pending. No motion was commanded or physically
observed.

## Count central YOLO absence through registered-depth holes - 2026-11-02

The operator reported that stale person and skateboard markers directly ahead
were not removed. Live TF/intrinsics projected them to approximately
`(146,174)` and `(217,327)` in a 640x480 image, both inside the configured
10-percent inset. Their 9x9 registered-depth patches contained zero valid
pixels, so the deployed visibility rule never advanced absence. The person
track was also refreshed by a different same-class box overlapping its old
pixel direction despite a different range.

Chosen: a central in-frame YOLO miss with invalid local depth counts toward
semantic marker removal. A valid nearer return still proves possible occlusion
and pauses the counter; out-of-view tracks retain the age timer. This does not
alter or clear planner occupancy, and automatic removal remains
non-suppressing. An overlapping same-class box with sampled depth must agree
with the saved optical depth within the larger of 0.25 m or 25%; a materially
different-depth instance cannot refresh the stale track. All 232 host and
robot-native tests pass and production Python compiles. Commit `89bc4aa` is
deployed with a recoverable backup at `~/room_mapper/backup_pre_89bc4aa/`.
The launcher preserved Hector and restored exactly one TensorRT mapper
`AUTO PAUSED` with command `stop`. The reported near-field person and
skateboard session markers were gone after restart; controlled live five-miss
validation remains pending. No motion was commanded or physically observed.

## Record downloadable RGB + YOLO video on the robot - 2026-11-02

The operator requested website controls to start and stop recording the RGB
feed on the robot and download the result. Chosen: a dedicated background
writer samples the latest camera image at 640x480 and 10 FPS and draws only
fresh YOLO boxes, labels, confidence, and sampled depth. It deliberately does
not reuse the full browser-camera renderer, because that would burn LiDAR,
depth-health, and pause-state presentation into the video.

Each recording receives a timestamped filename in `recordings/`. MP4V/MP4 is
attempted first for compact, browser-friendly output; MJPEG/AVI is the fallback
for legacy target OpenCV builds. Stop releases the container before it becomes
downloadable, shutdown also closes an active writer, and the newest completed
file is rediscovered after mapper restart. The HTTP server streams the fixed
completed path rather than accepting a client-selected filesystem path.

Concurrent starts, unavailable RGB, and less than 256 MB free are rejected.
Files are retained instead of silently overwriting the previous recording;
storage cleanup remains an explicit operator action. The default FPS and
directory are configurable. All 235 host tests pass and production Python
compiles. Robot-native codec validation, a paused short-clip download check,
and deployment remain pending.

Deployment follow-up: commit `1ec981b` passed all 235 tests natively and was
deployed with matching hashes after backup to
`~/room_mapper/backup_pre_1ec981b/`. The target selected MP4V/MP4. A real web
start/stop produced a 640x480, 10 FPS file with 104 readable frames and a valid
first frame; the HTTP download's SHA-256 exactly matched the robot-side file.
An extracted frame showed the clean RGB scene without the live LiDAR/depth or
pause overlay. The launcher preserved Hector and restored exactly one TensorRT
mapper `AUTO PAUSED` with command `stop`. The root filesystem had about 3.8 GB
free before this short recording, so retained videos require operator storage
management. No motion was commanded or physically observed.

## Run YOLO preview during motion without mapping from it - 2026-11-02

The operator requested object detection while the robot is moving. Chosen:
admit RGB-only moving snapshots through the same bounded single-worker queue
and existing detector cadence. Moving inference is presentation-only for the
live camera and annotated recording. It deliberately omits registered depth,
image-time TF, and validation metadata, and its processing branch returns
before every tracker, confirmation, and absence-removal operation.

Every moving snapshot carries the current motion generation. Its result is
shown only if that generation still matches, so inference that finishes after
a stop or state change is discarded. Motion transition still clears the prior
stationary overlay; the web renderer now permits subsequent fresh moving boxes
until their existing one-second TTL expires. Admission requires fresh,
timestamp-distinct RGB and allows only one queued moving snapshot; a newer
frame replaces that waiting slot, so a slow detector cannot create an
unbounded motion backlog or hold active paths.

Stationary synchronized RGB/depth/TF observations remain the sole source of
object-map evidence. All 239 host tests pass and production Python compiles.
Robot-native validation and paused deployment remain pending. No physical
motion was used for this host candidate; a labeled moving-scene check requires
direct operator supervision.

Deployment follow-up: commit `80317b7` passed all 239 tests natively with the
mapper stopped and was deployed with matching hashes after backup to
`~/room_mapper/backup_pre_80317b7/`. The launcher preserved Hector and restored
exactly one drive-enabled TensorRT mapper `AUTO PAUSED` with command `stop`.
The paused pipeline processed fresh stationary detections normally. This does
not validate recognition cadence or overlay continuity during physical motion;
that check remains directly supervised. No motion was commanded or physically
observed during deployment.

## Retain confirmed static furniture landmarks for the mapping session - 2026-11-02

The operator requested that objects which do not typically move, such as
furniture, remain permanently on the map. Chosen: add a configurable static
class set to the semantic tracker. Once a static-class track satisfies the
unchanged confirmation policy, eligible YOLO misses no longer increment its
absence counter or remove it. Pending candidates receive no exemption and keep
both observation-based and age expiry, preventing a single false chair or desk
from becoming permanent.

The defaults follow the deployed Objects365 vocabulary and cover chair,
cabinet/shelf, desk, bench, dining/coffee/side table, stool, couch, bed,
blackboard/whiteboard, sink, oven, refrigerator, toilet, power outlet, clock,
podium, and lectern. The list is overridable with `_object_static_classes`.
Confirmed static records expose `static_landmark: true` and the web UI labels
them `STATIC`.

Permanence is scoped to the current mapping session, consistent with the rest
of the semantic map. Manual Remove, Clear Map, mapper restart, and invalid SLAM
frame cleanup remain authoritative. A physically moved static object therefore
requires explicit semantic-marker removal; this policy does not retain or
alter planner occupancy, Hector, or depth fusion. All 242 host tests pass and
production Python compiles. All 242 tests also pass natively on PT. Commit
`1e857cb` was deployed after a remote file backup; exactly one drive-enabled
mapper was restored `AUTO PAUSED` with command `stop`, and Hector remained the
only SLAM stack. Deployment preflight found autonomy active, so it was paused
before the mapper was stopped; no deployment motion was commanded. The
post-restart scene contained no mapped detections, leaving the live
confirmed-static-object retention check pending.

## Automatically reset an invalid map after a pose jump - 2026-11-02

The live autonomous run stopped repeatedly despite a physically clear path.
Telemetry first showed false close-depth/replanning cycles, then Hector jumped
from roughly `(1.3, -0.2)` to `(6.2, -2.0)` m and the controller correctly
latched its map untrusted. The user directed that a detected pose jump reset
the map automatically.

Chosen: crossing the existing 0.25 m / 20 degree discontinuity threshold stops
motion and queues one reset for the serialized controller loop. The service
call is never made directly from the pose subscriber. Recovery clears Hector,
the local/fused planner including depth cells, routes, queued object evidence,
and semantic landmarks because none can survive a coordinate-frame reset. It
then applies the existing five-second pose guard and fresh pose/map gates.
Autonomy is restored only when it was active at the jump; a paused or manual
session stays paused, and manual Clear Map continues to pause unconditionally.

The pending request is consumed before the service call. A failed reset thus
leaves the robot paused and the map untrusted instead of retrying forever.
This changes recovery policy but not the pose thresholds or collision limits.
All 245 host tests pass and production Python compiles. All 245 tests also pass
natively on PT. Commit `52f177e` was deployed after a recoverable file backup
and explicit fresh-map startup. Predeployment telemetry unexpectedly showed the
old invalid-frame mapper active, so it was paused before any process or file
change. The deployed mapper then remained paused for a synthetic 1.00 m pose
jump: exactly one automatic reset ran, the pose returned to approximately
`(0,0)`, temporary and persistent depth cells remained zero, and status said
`remaining paused` with command `stop`. Exactly one mapper and Hector are
running; no RTAB-Map process exists. No physical motion was commanded during
deployment. Conditional resume of an active session remains pending direct
supervision.

## Retain every depth obstacle for at least ten seconds - 2026-11-02

The operator reported that depth planner cells disappeared too quickly and the
robot then forgot genuine obstacles. We agreed that the policy applies to both
temporary and promoted depth cells, every occupied hit restarts the timer,
removal after the timer still requires the existing consecutive clear evidence,
and map reset/restart remains an immediate exception.

Chosen: store the latest depth-occupied time separately from temporary TTL
state. A production default `_depth_map_minimum_hold:=10` blocks both temporary
two-clear removal and persistent four-joint-clear removal until ten seconds
after the latest hit. Evidence observed during the hold is discarded rather
than banked. With a positive minimum hold, time alone no longer expires a
temporary cell; an out-of-view or invalid observation therefore retains the
obstacle until it is positively disproven. Clear Map, mapper restart, and
automatic pose-jump reset clear timestamps and cells together.

The legacy time-expiry behavior remains available only to direct library users
that explicitly pass a zero minimum hold; production parameter validation
requires 1-120 seconds. This favors collision conservatism over rapid removal
of false positives and does not change Hector's raw map. All 247 host tests
pass and production Python compiles. Robot-native validation, deployment, and
a supervised measured-obstacle timing check remain pending.

Deployment follow-up: commit `81a3c28` passed all 247 tests natively and was
deployed with matching hashes after backup to `backup_pre_81a3c28`. The prior
session was already stopped on insufficient upper depth and had an implausible
SLAM frame, so deployment used an explicit fresh-map startup. Exactly one
TensorRT mapper is paused with Hector only. Live telemetry reports the 10 s
minimum hold and positive-clear requirement. No motion was commanded; measured
latest-hit/clear timing remains pending.

## Use calibrated lower-floor depth when the upper image is sparse - 2026-11-02

After the hold deployment, 286 consecutive native-depth frames contained zero
valid pixels in both the normal and widened upper image. RGB showed a normal
classroom view under dark tables, while valid depth occupied only the lower
floor region (source rows about 285-469). Paused status misleadingly retained
its previous ready result because collision evaluation intentionally returns
early while paused; autonomy would fault on resume.

Chosen: reduce per-row floor-calibration admission from 30% to 10% central
coverage, while keeping multi-frame consistency, the 70% per-row frame rule,
and the minimum usable-row count. If the upper band is sparse but this floor
profile exists and has current valid/dropout evidence, use lower-floor bump and
dropout sensing together with LiDAR and the retained fused planner. Do not use
stale scalar depth or label arbitrary zeros clear. Complete lower-floor loss
still produces the conservative 0.30 m dropout stop; without a usable floor
profile, sustained upper sparsity still faults after the 1.5 s grace.

This removes a false fault mode but cannot guarantee detection of elevated,
dark, reflective, transparent, or invalid geometry outside the LiDAR plane.
All 250 host tests pass and production Python compiles. Robot-native validation,
paused deployment, and supervised physical checks remain pending.

Deployment follow-up: all 250 tests passed natively and commit `d03e7a6` was
deployed after backup to `backup_pre_d03e7a6`, preserving the fresh Hector
frame. The production mapper learned 41 usable floor rows. A separate read-only
evaluation over live native-depth frames learned 38 rows and returned infinite
clear range with health `ready (lower-floor + LiDAR; upper sparse)` and source
`lower-floor + LiDAR`. Exactly one TensorRT mapper is `AUTO PAUSED` on command
`stop`, with Hector as the only SLAM stack. No motion was commanded. Directly
supervised travel, floor-bump, full-dropout, and elevated-object checks remain
pending.

## Stop to verify a close novel object and reset turn-progress SLAM loss - 2026-11-02

The operator approved an autonomous frontier-only stop when moving YOLO sees a
possible new object. The stopped view must provide quality registered depth
inside 3.0 m. If its projected location matches a pending or confirmed track
that existed before the stop, resume without a full burst. Otherwise capture
five distinct settled synchronized RGB/depth/TF frames even if the first later
creates a pending track. Bound the hold to 15 seconds; slow frozen snapshots
may finish asynchronously using capture-time TF. Failed or already-known
class/image-third candidates receive a 20-second cooldown. Manual control and
clicked/object routes are deliberately excluded.

During the same live session, repeated weak turn progress produced `SLAM map
invalid; automatic reset failed or is unavailable`. The reset service was
present; the turn-loss paths marked the map untrusted without setting the
one-shot reset request used by pose jumps. Chosen: route both turn-progress
invalidations through the same automatic reset scheduler and retain the actual
exception text only when the service call itself fails. This avoids both an
unreset invalid frame and a misleading fault, without changing the three-turn,
3-degree loss threshold or adding reset retries. All 253 host tests pass and
production Python compiles. Native validation and paused deployment remain
pending.

Deployment follow-up: all 253 tests passed natively after sourcing the robot's
ROS workspace. Commit `3e4c185` was deployed with matching hashes after backup
to `backup_pre_3e4c185`. Because the predeployment mapper was stopped on the
known-invalid frame, startup explicitly reset Hector. Exactly one TensorRT
mapper is AUTO PAUSED with command `stop`, pose returned near the fresh origin,
and Hector is the only SLAM stack. Live synchronized object processing and the
depth planner are active. No physical motion was commanded; supervised novel,
far, already-mapped, timeout, and active turn-loss cases remain pending.
## Resurvey frontiers disconnected only by retained depth occupancy - 2026-11-09

The live mapper remained in `SEARCH/plan` with command `stop` and no fault.
Status reported `No reachable frontier`, 218 temporary and 89 persistent depth
cells. Depth and LiDAR collision ranges were outside their stop envelopes,
Hector and the stationary survey were healthy, and exactly one mapper was
running. Replaying the current raw 512 x 512 Hector map through the planner
produced a 15-waypoint frontier route, proving that the downstream fused depth
layer—not frontier exhaustion—disconnected the robot's reachable region.

Chosen: keep all fused occupancy authoritative for travel. When fused planning
fails, probe `slam_state` only to classify the failure; never drive that probe's
route. If Hector still has a reachable frontier and the 0.35 m circular
rotation footprint is clear, perform one zero-stride turn, stop, wait for the
normal settled survey, and replan. This presents the forward registered-depth
camera with a new direction so positive depth/LiDAR evidence can clear stale
cells. Stop after eight attempts, or immediately when rotation is unsafe. A
normal fused route resets the attempt count; map reset also clears it.

Considered: ignoring depth cells, expiring them by time, or clearing the layer
wholesale. Rejected because the live camera showed nearby furniture and bags,
and the retained cells may represent real low geometry invisible to Hector.
The bounded resurvey preserves the 10 s minimum hold, positive-clear policy,
0.43 m route clearance, and all collision thresholds. Commit `0816ea5` passes
all 257 tests on the host and natively on PT. The changed files were backed up
under `backup_pre_0816ea5` and deployed with matching hashes while preserving
the live Hector frame. Exactly one TensorRT mapper is `AUTO PAUSED` with
command `stop`, and Hector is the only SLAM stack. Scan/pose measured about
12.1/10.2 Hz, all camera streams remained around 28-33 Hz, and voltage was live
near 1 Hz. No deployment motion was commanded; supervised resurvey turning,
positive clearing, and fused-route reopening initially remained pending.

Supervised follow-up on 2026-11-09: the controller reopened a fused route in
the reproduced scene, entered `SEARCH/go`, and issued spin and forward commands
with the existing collision gates active. The supervising operator physically
observed the robot, reported that it worked properly, and explicitly marked the
test successful. Treat this as operator-confirmed physical validation, distinct
from unit-test success and SLAM telemetry.

## Improve large-room scan matching and preserve clicked goals - 2026-11-09

The operator reported two issues: localization is less reliable in large open
rooms, and map-click routes stop shortly after starting. Live inspection found
that `/odom/filtered` has no publisher. The IMU nodes advertise `/imu/raw` and
`/imu/filtered`, but neither topic produced a sample during a 12-second rate
check. Enabling either as a Hector prior without valid frames would create a
false or conflicting transform source.

Chosen large-room changes: keep continuous raw scans so Hector can estimate
translation, but set Hector's own minimum range to 0.50 m to reject the
installed robot's measured 0.34-0.40 m moving leg/body returns. Increase scan
matching from two to three multiresolution levels for more coarse capture range
when stable structure is distant, and reduce the scan subscriber queue from
five to one so a delayed gait-distorted scan cannot backlog behind current
geometry. These settings do not alter the controller's raw-scan 0.45 m
emergency stop or planner inflation.

The clicked-route cause was deterministic: when `path_prefix_clear()` failed
or directional LiDAR clearance fell below the stop envelope, `user_go` cleared
its path and changed to generic `plan`, abandoning the click. Chosen: replan a
fused-path invalidation to the same requested point, preserve `user_go` through
bounded directional-LiDAR recovery, and pause with an explicit no-known-free-
detour message only if replanning actually fails. Unknown or occupied cells
remain forbidden. Commit `c2f45df` passes all 261 tests on the host and
natively on PT. The changed files were backed up under `backup_pre_c2f45df`
and deployed with matching hashes. Hector was restarted on a fresh frame; live
parameters verified minimum range 0.5 m, three multiresolution levels, and one
queued scan. Scan/pose were about 12.1/12.3 Hz, camera streams about 29-31 Hz,
and ten-second stationary drift was under 1 mm / about 0.04 degrees. Exactly
one TensorRT mapper is `AUTO PAUSED` with command `stop`, Hector is the only
SLAM stack, and no deployment motion was commanded. Supervised large-room and
clicked-route physical validation remain pending.

## Reject sparse lower-depth obstacle inference - 2026-11-09

The robot repeatedly stopped in open space with `floor-bump` at about 0.30 m
while LiDAR reported roughly 2.5-3.0 m clearance. Direct image measurements
showed only about 5% valid pixels in the lower native-depth band. A handful of
near returns were therefore satisfying the old floor-bump count even though
the frame was too sparse to support a floor-shape decision. Sparse registered
depth could also create retained planner cells from isolated noise.

Chosen behavior: when the upper band is healthy and lower-floor validity is
between the existing 2% usable threshold and a new 10% inference threshold,
skip only lower-floor bump/dropout inference and retain upper-depth plus LiDAR
collision protection. Zero or below-2% lower coverage remains conservative and
still produces the 0.30 m dropout stop. Registered-depth frames below 10% valid
coverage provide no planner observation, so they neither add noise cells nor
clear retained obstacles without positive evidence.

All 263 native tests pass, including new regressions for 5% lower-floor noise,
sparse registered-depth planner admission, and the unchanged complete-depth-
loss stop. The changed deployed files were backed up under
`backup_pre_sparse_depth_fix_20261109`. The mapper was restarted on a fresh map
in `AUTO PAUSED`, then resumed under direct supervision. Telemetry showed a
0.42 m autonomous translation with depth clearance above 2.6 m and LiDAR near
3.0 m; it then stopped because the enclosed mapped room had no reachable
frontier, not because of a depth alarm. Treat this as controller/SLAM telemetry;
operator visual confirmation of physical travel remains separate.

## Make live-map taps independent of image refresh timing - 2026-11-09

The map-click HTTP endpoint and point planner were verified live: a direct
request entered `SEARCH/user_go`, selected a reachable adjusted goal, and issued
a motion command with the normal collision gates active. The remaining failure
was in the browser gesture path. The map JPEG refreshes every 800 ms; the old UI
cleared `mapView.rendered` during every load and depended on a later synthesized
`click` event. A press coinciding with a refresh could therefore be discarded as
having no coordinates, or a touch/pointer sequence could fail to synthesize the
expected click.

Chosen behavior: preload each refreshed image and atomically swap the image and
its coordinate transform. Capture the displayed transform and image point on
pointer-down, distinguish a drag using the existing five-pixel threshold, and
submit navigation directly on pointer-up. Pointer cancellation never navigates.
This preserves pan/zoom behavior and ensures a tap is interpreted against the
exact image the operator pressed. All 17 web tests and all 263 native tests pass.
The deployed files were backed up under `backup_pre_map_click_fix_20261109`.

## Align object association with confirmation geometry - 2026-11-16

An offline audit of unreliable object marking found a deterministic policy
mismatch. The tracker searched up to `_object_merge_distance:=0.65` m for an
existing same-class track, but confirmation rejects expected-class positions
more than 0.25 m apart and other-class positions more than 0.20 m apart (with
separate configured tolerances for large objects). Observations could therefore
be merged into a track that was structurally unable to confirm. Once a track
confirmed, a newly visible neighboring instance could refresh that frozen
landmark instead of creating its own candidate. Manual removal used the same
wide radius and could suppress a nearby distinct instance.

Chosen: cap association and removal suppression at the same class-specific
position tolerance used by confirmation. Keep `_object_merge_distance` as the
outer configurable cap and retain the larger configured tolerance for large
objects. Observations too far apart to confirm as one object now form separate
tracks. Confidence, repeated-frame, box-overlap, synchronization, settled-
motion, image-time TF, and depth-quality requirements remain unchanged.

The audit also found that robust depth was always back-projected through the
YOLO box center, even when every valid depth pixel used by the fallback lay to
one side of a center hole. Chosen: preserve the central crop, median depth, and
all quality gates, but use the centroid of coherent median-depth inlier pixels
as the projection ray. Normalize only clear equivalent model labels (`tv` /
`monitor`, board, shelf/cabinet, trash-bin, and existing luggage variants) to
the established semantic policy class. Surface per-inference counts for boxes
rejected by missing depth, poor depth quality, or unavailable image-time TF.

All 269 Windows-host tests pass with warnings treated as errors, including new
regressions for offset depth surfaces, nearby same-class candidates, confirmed-
track stealing, suppression radius, label aliases, and rejection reporting.
Production Python compiles. PT was unavailable, so robot-native, labeled-scene,
and deployment validation remain pending; no motion or external state change
occurred.

Deployment follow-up: all 269 tests passed natively under Python 3 with
warnings treated as errors. The initial `python` invocation selected Python 2
and failed before collection on `types.SimpleNamespace`; the production
launcher and successful validation both use `/usr/bin/python3`. The previous
eight files were backed up under `backup_pre_f15327d`, and deployed hashes
match commit `f15327d`. After the documented post-reboot `/start_scan` recovery,
LiDAR returned near 12 Hz. The safe launcher started a fresh Hector frame and
exactly one TensorRT mapper `AUTO PAUSED` with command `stop`; RTAB-Map is not
running and no motion was commanded. Scan/pose measured about 12.0/10.9-12.0
Hz, RGB/native/registered depth about 27-31 Hz, and battery telemetry reported
12.62 V / 100%.

The stationary live pipeline processed 32 of 33 snapshots with no replacements
and reported two detections, zero mapped, with the explicit new reason `2
insufficient registered depth`. Treat this as deployment and diagnostic-path
evidence only. A labeled depth-offset object, two nearby same-class objects,
and preferred/fallback alias continuity remain pending controlled scene checks.

## Bound never-confirmed depth noise without weakening promoted cells - 2026-11-16

The operator reported many depth cells that no longer matched the visible
scene. Read-only live inspection while paused found 96 temporary and 73
persistent cells. The depth-free/LiDAR-free counters were 38/305, but only one
persistent cell overlapped depth-free evidence and 29 were guarded by current
endpoints. Live RGB and the rendered map showed genuine chair casters and
people mixed with the magenta layer, so wholesale clearing was unsafe.

Root cause for the growing temporary tier: a single clustered frame adds a
cell immediately, while the positive production minimum hold disabled all time
expiry. If that hit never repeats enough to promote and the exact low-height
column is not later ray-cleared, the noise cell survives for the mapping
session. Chosen: preserve immediate blocking and the 10 s hold, but expire only
never-promoted cells 60 s after their latest hit. Every hit restarts the limit;
promotion remains three settled LiDAR-paired observations and promoted cells
still require four positive joint-free observations. Also separate occupied
endpoint range from free-ray surface range: a valid farther measured surface
may prove the nearer 2.0 m ray free but cannot create occupancy beyond 2.0 m.

All 272 Windows-host and robot-native tests pass with warnings treated as
errors. Commit `6f07812` is deployed with matching runtime hashes and an exact
pre-change backup at `backup_pre_6f07812`. The initially preserved Hector frame
drifted 0.065 m / 3.69 degrees and changed 43 raw cells during a stationary
15-second check, so it was discarded under the existing invalid-map rule. The
fresh frame varied 0.018 m / 0.61 degrees and changed zero raw cells over the
same interval. One TensorRT mapper remains `AUTO PAUSED`/stop with Hector only.
The temporary tier fell from 4 to 2 cells in the final delayed sample while
current repeated geometry promoted normally. No motion was commanded. A
controlled 60-second transient and promoted-retention check remains pending.

## Do not erase the map for ineffective turns or one pose outlier - 2026-11-16

The operator reported repeated map resets without a visible pose jump. The live
robot was unexpectedly autonomous and issuing translation during diagnosis, so
it was paused immediately. ROS logs identified multiple resets whose recorded
reason was `repeated turns made insufficient heading progress`; another reset
followed a marginal single-message 0.26 m / 4 degree threshold crossing.

Turn-progress failure is ambiguous: the robot may be blocked or the gait may
not produce rotation, and there is no independent physical-yaw sensor proving
that Hector failed. Chosen: retain the three-burst/3-degree detection, but stop
and pause autonomy with the current map, fused occupancy, route, and landmarks
intact. It no longer marks SLAM untrusted or calls the reset service.

For the actual 0.25 m / 20 degree discontinuity guard, require two consecutive
threshold-crossing poses that agree with one another within half of each jump
threshold. The first candidate is withheld from control and mapping state. A
return to the accepted pose cancels it; a persistent discontinuity still uses
the existing serialized one-shot reset. All 274 host and robot-native tests
pass under warnings treated as errors. Commit `371279a` is deployed with a
matching runtime hash after backup to `backup_pre_371279a`. Hector's existing
map was preserved; one TensorRT mapper remains `AUTO PAUSED`/stop with Hector
only, and no deployment motion was commanded. Supervised physical turn-stall
and persistent real-jump validation remain pending.

## Require fresh cumulative evidence before pausing a turn - 2026-11-16

After deployment of the map-retaining turn response, the operator observed
multiple pauses while the robot continued rotating normally and the Hector map
remained stable. The detector still judged every 0.5-second burst separately:
three sub-3-degree windows paused even when their combined rotation was real,
and a delayed pose callback could make physical motion appear to be zero.

Chosen: classify a window only after at least two new Hector pose callbacks and
only while the latest pose is recent. Missing evidence does not increment the
stall counter; the existing 2.5-second SLAM freshness gate remains responsible
for stopping motion if pose updates actually disappear. Accumulate the three
weak windows from their first heading and pause only when their total remains
below 3 degrees. This retains detection of a genuinely ineffective gait while
allowing slow continuous rotation. Direction changes, manual control, map
reset, and a successful 3-degree turn clear the pending evidence.

All 277 Windows-host unit tests pass with warnings treated as errors, including
regressions for slow cumulative rotation and missing fresh pose evidence.
Robot-native testing, deployment, and supervised motion validation remain
pending.

## Default the production launcher to TensorRT with CPU fallback - 2026-11-16

The production robot already runs the validated device-specific TensorRT FP16
engine, but the safe launcher still selected CPU unless an option was supplied.
This caused a routine paused restart to silently return to slower CPU inference.

Chosen: make `tensorrt_fp16` the safe-launcher default. Preserve the existing
startup and runtime exception paths that permanently rebuild the preferred
detector on CPU, and retain the COCO YOLOv5n model as the final model fallback.
An operator can still request CPU explicitly with `--yolo-backend cpu`.

Deployment follow-up: all 277 tests passed natively on PT. Turn-progress commit
`38d0614` and launcher-default commit `f04602d` were deployed after recoverable
backups. A no-option safe launch reported `tensorrt_fp16`, preserved the running
Hector process, and left exactly one mapper `AUTO PAUSED` with command `stop`.
No physical motion was commanded; supervised moving validation remains pending.

## Reduce unused depth CPU work instead of adding an unvalidated GPU path - 2026-11-16

Live sampling showed the Astra nodelet manager using about 58% of one core,
with the mapper and Hector each near one full core and all four CPU cores around
75-100% busy. Outside TensorRT inference bursts the GPU was idle, but the
installed OpenCV 4.5.5 exposes no CUDA modules and ROS Melodic's standard
`depth_image_proc` graph has no GPU switch. A custom CUDA registration pipeline
would add synchronization, memory, and safety-validation risk on a 4 GB system
already using swap.

The production mapper consumes only `/camera/depth/image_raw`,
`/camera/depth_registered/image_raw`, and registered camera info. Both published
point clouds had no subscribers. Chosen: keep the current CPU driver but patch
the Halley launch to use its supported 640x480@15 depth mode rather than 30 Hz,
and do not load unused rectification, metric, software-registration, or point-
cloud nodelets. Mapper collision/planner limits remain 15/10/2 Hz.

A reversible paused live trial kept required depth topics near 15.4-15.7 Hz and
depth health primary; nodelet-manager CPU fell to 32-35%. The corrected patch
was then applied with a recoverable vendor backup. After a camera-stack restart,
only the driver nodelet loaded, both streams held near 15.5-15.8 Hz, synchronized
inference resumed, depth remained primary, and nodelet-manager CPU measured
about 16%. All 280 host and robot-native tests pass. One TensorRT mapper was
left `AUTO PAUSED`/`stop`, Hector and its map were preserved, and no motion was
commanded. Full-reboot persistence and supervised motion remain pending.

## Resurvey a route-less map when the live rotation footprint is clear - 2026-11-16

Live autonomy held at `No reachable frontier` despite a visually clear path
and 3.00 m current LiDAR clearance. The raw Hector diagnostic found 506 frontier
cells but only six connected walkable cells: the robot cell had 0.439 m map
clearance against the 0.43 m planner requirement, leaving the known-free region
pinched off by inflated occupancy. The existing bounded resurvey applied only
when raw Hector already had a route that fused depth disconnected.

Chosen: when any frontier plan fails, permit the same zero-stride resurvey turn
if current LiDAR and depth show the 0.35 m circular rotation footprint clear.
Keep the existing eight-attempt bound, settle after every turn, and replan only
from normal fused state. If the footprint is occupied, hold. This gathers new
views without reducing route clearance or driving a raw-only path.

All 279 Windows-host tests pass, including clear-footprint rotation and
occupied-footprint hold regressions. All 279 tests also pass natively on PT.
Commit `0ee8135` is deployed with matching controller/test hashes after backup
to `backup_pre_0ee8135`. The safe TensorRT restart preserved Hector and left one
mapper `AUTO PAUSED`/stop; no deployment motion was commanded. Supervised
physical validation remains pending.

## Build CUDA registration beside, not in place of, safety depth - 2026-11-21

The operator asked for an actual CUDA depth port after the CPU-only camera
reduction. PT has CUDA 10.2 and an `sm_53` Jetson Nano GPU, although `nvcc` is
not in the default shell path. Inspection found no GPU stage to toggle in the
existing ROS graph, but also found that the deployed
`depth_registration=false` configuration does not produce an RGB-registered
image: `/camera/depth_registered/image_raw` is the driver's `32FC1` conversion
of the native depth frame and carries depth-frame calibration.

The Astra hardware registration mode cannot provide a simultaneous independent
native stream. A brief mapper-stopped dynamic check changed the depth image to
the RGB optical frame and RGB-family intrinsics at about 15.5-15.8 Hz, then the
setting was restored to false. Replacing production with that one-stream mode
would remove the denser native collision source and is rejected.

Chosen: add a separate catkin/CUDA candidate. It consumes native `16UC1`, live
depth and raw-RGB intrinsics, and factory right-to-left extrinsics from the
Astra service. The kernel inverts the rigid transform, applies raw-RGB
distortion, and uses an atomic nearest-surface z-buffer. It preserves the depth
timestamp and publishes `16UC1` in the RGB frame only under the explicit
`/camera/depth_registered_cuda` namespace. No production topic or mapper
parameter changes by default.

All 283 host tests pass. The package built successfully on PT and an isolated
stationary run sustained about 15.6-15.9 Hz with 0.44-0.57 ms kernel reports,
about 36 MB RSS, about 5.4% CPU, and roughly 2,500 processed frames. A
conservative GPU hole-fill pass that requires two four-neighbours agreeing
within 50 mm measured 0.68-0.79 ms and increased candidate valid coverage from
about 52.9% to 53.6%, versus about 69.9% for the native alias. A final
same-stamp diagnostic against that unregistered alias produced a 12 mm
joint-pixel median, 421 mm p95, and 0.57 valid-mask IoU; this confirms the
streams differ geometrically but is not a registration acceptance test. The
trial node was stopped, the mapper was not running, and no motion was commanded.

Adoption remains gated on equivalent-scene hardware-reference capture,
labeled RGB/depth edge alignment, valid-mask and millimetre-error thresholds,
foreground/hole behavior, TensorRT contention, soak/thermal data, failure
injection, and separate directly supervised safety/motion validation. Native
depth remains mandatory and the current driver path remains rollback.

## Benchmark equivalent CPU and CUDA registration work - 2026-11-21

Comparing the CUDA node with the deployed `/camera/depth_registered` topic
would be misleading because that topic is only a native-depth float conversion
when `depth_registration=false`; it does not perform the same RGB projection.
Chosen: add a persistent-buffer, single-core `-O3` CPU implementation of the
same factory-extrinsic inversion, raw-RGB distortion, nearest-depth z-buffer,
and conservative hole-fill policy. A one-shot node captures one live 640x480
native frame, warms both implementations, measures them sequentially on that
same frame, and checks output parity. CUDA end-to-end timing includes
calibration/input copies, z-buffer clear, kernels, output copy, and stream
synchronization; kernel timing is reported separately.

Three independent runs used 10 warmups and 100 measured iterations each. CPU
medians were 29.6071, 29.3034, and 29.0879 ms. CUDA end-to-end medians were
1.6596, 1.6460, and 1.6758 ms, while CUDA kernel medians were 0.7120, 0.7042,
and 0.7102 ms. End-to-end speedup was 17.8396x, 17.8030x, and 17.3579x; CPU to
kernel-only speedup was about 41x. Every run produced identical CPU/CUDA valid
masks and depths: IoU 1.000, median error 0 mm, and p95 error 0 mm.

This establishes algorithmic speed and parity on the sampled stationary
frames, not production safety. The benchmark publishes no image, the mapper
was stopped, and no motion was commanded. Hardware-reference alignment,
TensorRT contention, soak/failure behavior, and directly supervised safety
checks remain adoption gates.

## Default to CUDA for faster geometric obstacle insertion - 2026-11-21

The operator clarified that the intended speedup concerns unlabeled collision
geometry such as walls, chair legs, and boxes appearing in the fused planner
map, not YOLO semantic labels. CUDA registration alone removes the equivalent
29 ms single-core projection cost, but the mapper still throttled geometric
planner projection to 2 Hz, allowing nearly 0.5 s of scheduling delay before a
new accepted frame could add a blocking cell.

Chosen: make `/camera/depth_registered_cuda/image_raw` and its matching camera
info the `room_mapper.py` defaults, start and verify the CUDA registrar from the
safe launcher, and fail closed when its image or calibration stream is absent.
Retain `--registered-depth-backend driver` as an explicit, visible rollback;
do not silently change geometry sources. Native `/camera/depth/image_raw`
remains independent and continues to drive the immediate 0.60 m collision stop.

Raise only the geometric planner projection rate from 2 Hz to 5 Hz. A first
accepted observation already creates a temporary route-blocking cell, so this
reduces the scheduler interval to about 0.2 s without weakening evidence,
clearance, hold, or promotion policies. Three settled LiDAR-paired observations
still control session promotion, not initial route blocking.

All 288 Windows-host and robot-native tests pass. Robot-side launcher syntax
passes and the CUDA package rebuilt successfully against ROS Melodic/CUDA 10.2,
with the target's pre-existing clock-skew warnings. A no-option safe launch
started fresh Hector and exactly one CUDA-default mapper `AUTO PAUSED` with
command `stop`. CUDA depth ran near 15.65-15.69 Hz, native collision sensing was
`PRIMARY`, the fused planner layer was active, and TensorRT inference reported
0.20-0.43 s. No motion was commanded. Labeled geometric alignment,
TensorRT-contention soak, failure injection, and directly supervised obstacle
motion validation remain pending. Reflective, transparent, invalid, and
out-of-view geometry remains outside any depth guarantee.

Runtime follow-up: autonomous control now requests `stop` and enters `FAULT`
when registered planner depth is absent or older than one second. This prevents
a CUDA process failure from silently leaving autonomy on a stale fused map;
native collision sensing remains independent, and paused/manual behavior is
unchanged.

## Clean the deployment and expose operator-facing stop reasons - 2026-11-22

The robot project accumulated 73 MB across 127 top-level files and 41
directories. Most removable content was deployment history: approximately 30
`backup_pre_*` directories, loose `.bak`/`.pre_*` revisions, root logs,
diagnostic JSON, old map snapshots, and Python caches. Chosen: use GitHub as
the code recovery source, remove those artifacts, preserve the required model
fallbacks/engine and all operator recordings, and mirror the maintained layout.
Tests now live in `tests/`, offline utilities in `tools/`, and historical
plans/images in `docs/`. The result is 58 MB, including 49 MB of models and
7 MB of recordings.

The operator clarified that website "errors" means concrete reasons the robot
does not behave as expected, especially why autonomous mapping is stopped.
Chosen: publish one prioritized, stable diagnosis code and plain-language
summary derived from a controller-owned snapshot. Pause, registered-depth,
LiDAR/depth freshness, map trust, pose/map freshness, startup guard, floor
learning, depth health, object verification, route availability, and active
motion remain distinct. Remove developer-only scan counters, detector model
paths/backends, and object-worker queue counts from the page.

As a low-risk encapsulation pass, diagnosis became a ROS-independent module.
The larger follow-up moved recording lifecycle out of the HTTP server and the
static dashboard out of Python request handling. The central `RoomMapper`
retains ownership of safety/control state instead of distributing mutable
motion state through mixins. The launcher now validates every required runtime
module before startup.

The first safe launch exposed that its `command ('stop',)` proof had been
embedded in the removed scan-counter line. The launcher failed closed and
stopped the mapper. Chosen follow-up: add an explicit `Command: stop` runtime
field and validate that stable contract. Commits `2415f9a` and `56f1f50` pass
all 293 host and robot-native tests. Production compilation and Bash syntax
checks pass. The final no-option launch preserved one Hector process, ran one
CUDA registrar, started exactly one mapper `AUTO PAUSED`/stop, and had no
RTAB-Map process. Deployed hashes matched the workstation; recording metadata
remained readable. No motion was commanded or physically observed.

## Split the RoomMapper controller by runtime domain - 2026-11-22

`room_mapper.py` exceeded 3,000 lines because initialization, sensor callbacks,
semantic mapping, motion safety, and web control all shared one class body.
Chosen: retain one `RoomMapper` state owner and its existing method API, but
attach implementations from focused runtime modules. This avoids distributing
mutable safety state across independently initialized objects while making each
domain reviewable and diagnosable in isolation.

The composition root is now 392 lines. `mapper_setup.py` owns construction and
ROS wiring; `mapper_sensors.py` owns sensor/SLAM ingestion and fused-depth
updates; `mapper_objects.py` owns capture and semantic verification;
`mapper_motion.py` owns command gating, planning, and recovery; and
`mapper_web_control.py` owns operator commands and status. Shared state names
live in `mapper_constants.py`. Detector startup and CPU/TensorRT fallback remain
in the facade because they are one lifecycle and have dedicated rollback tests.

The launcher validates all extracted modules before starting and retains the
CUDA registered-depth image/camera-info defaults, 5 Hz planner projection,
native collision depth, TensorRT default, and explicit rollback flags. A new
architecture regression caps the facade at 500 lines and checks representative
method ownership. All 294 host and robot-native tests pass, production Python
compiles, and both shell scripts pass Bash syntax checks. A no-option launcher
run preserved healthy Hector/CUDA processes and verified CUDA image and camera
info before starting exactly one mapper `AUTO PAUSED`/stop. The live mapper
uses the CUDA topics, 5.0 Hz fused-depth projection, and TensorRT FP16; native
and CUDA depth measured about 15.6/15.8 Hz. One Hector and one CUDA registrar
were present, with no RTAB-Map. Deployed hashes match commit `f0abd25`, models
and recordings remain, and no movement was commanded. No safety thresholds or
motion policy changed.

## Back out only over a just-traversed footprint after a floor bump - 2026-11-23

The operator reported that floor-bump handling often left the robot stopped
despite visible escape space. In the live example, the camera showed a chair's
low horizontal base directly ahead and native depth consistently reported
0.33-0.34 m, so the floor-bump detector was correct. Rear swept LiDAR clearance
was about 4.53 m against a 0.10 m speed-scaled requirement. Recovery was denied
only because the existing policy treated floor bump and complete depth dropout
identically; the dashboard then misleadingly described the clear rear sweep as
too short.

Chosen: keep complete depth dropout as an unconditional reverse veto. For a
floor bump only, permit the existing 0.5 s reverse when rear swept LiDAR is
clear and the controller observed clear straight-forward motion within 1.5 s,
the pose moved no more than 0.12 m from that proof, and heading changed no more
than 5 degrees. This is a backtrack through body space occupied moments ago,
not general permission to reverse using LiDAR alone. Crab travel, stale proof,
turning, insufficient rear sweep, and dropout still hold position.

Inspection also found that the reverse duration began when recovery was
selected, before the normal 0.65 s stop/settle gate, so the 0.5 s interval could
expire without any reverse gait. The duration now begins only when the back
command actually starts. Operator status distinguishes short rear sweep,
dropout veto, missing footprint proof, and other unavailable recovery. All 299
host and robot-native tests pass. Commit `213ca8b` is deployed with matching
runtime hashes. The safe launcher preserved Hector and CUDA registration and
left one mapper `AUTO PAUSED` with `Command: stop`; no motion was commanded.
Physically observed floor-bump recovery remains pending direct supervision.

## Expose native depth as a dashboard view - 2026-11-23

The operator requested a way to inspect the depth camera instead of RGB from
the existing website, including a distance legend. Chosen: keep RGB/YOLO as the
default and add a display-only DEPTH toggle backed by the same native stream
used for immediate collision sensing. Render 0.2-4.0 m with nearest-neighbor
scaling, near returns red, far returns blue, and invalid/no-return pixels black.
Draw the metre scale into the JPEG so it remains aligned and visible on narrow
clients. Do not switch object detection, registered planner geometry, or video
recording away from their existing inputs. All 299 host and robot-native tests
pass. Commit `39e8260` is deployed with matching hashes. Live RGB and depth
JPEGs were fresh, and the depth image visibly included current colorized
geometry, invalid black regions, and the metre legend. One mapper remains
`AUTO PAUSED` with command `stop`; no motion was commanded.

## Use verified zero-stride turns to seek valid depth - 2026-11-23

After an operator-supervised resume, autonomy failed closed on sustained
`insufficient valid depth in upper band` although the operator reported ample
physical room and status showed 3.00 m forward LiDAR clearance. Remaining
stopped is conservative but cannot change the camera viewpoint that caused the
invalid structured-light return.

Chosen: allow at most eight zero-stride resurvey turns. Do not infer clearance
from invalid depth. Before every burst, require the live 360-degree LiDAR
nearest return outside the 0.30 m circular rotation footprint and require every
fused-planner cell intersecting that circle to be known `FREE`. Unknown cells,
raw Hector occupancy, and temporary or persistent registered-depth occupancy
all veto motion. After each burst, stop, satisfy the existing stationary
scan/pose gate, and re-evaluate native depth. Recovered depth returns through
the normal settled replan path; loss of footprint clearance or eight failed
views enters `FAULT` with command stop. Translation is never allowed during
this recovery.

All 306 host and robot-native tests pass, including known-free/unknown/occupied
footprint, bounded-turn admission, unsafe hold, and recovered-depth regressions.
Commit `fa0bd50` is deployed with matching hashes.

## Blend aligned registered depth over RGB with variable opacity - 2026-11-23

The operator requested a depth-map overlay on the RGB dashboard view with
variable opacity. Directly blending the native collision image would be
geometrically wrong because it retains the depth optical frame. Chosen: use the
CUDA registered-depth stream, which is projected into the raw RGB frame, for a
third `OVERLAY` display mode. Blend only valid registered pixels over RGB,
retain RGB through invalid holes, keep the 0.2-4.0 m color legend, and accept a
validated 0-100% browser opacity control. The standalone DEPTH view remains the
native collision stream. The overlay is presentation-only and does not alter
YOLO, collision sensing, planner occupancy, or RGB recording. All 306 host and
robot-native tests pass; paused live 0%, 45%, and 100% frames verified the
blend and legend.

## Correct diameter-as-radius footprint calibration - 2026-11-23

The operator clarified that the complete leg-to-leg span is approximately one
third of a metre. The prior `body_radius = 0.30 m` interpretation therefore
treated an approximate diameter as a radius and inflated mapped obstacles to
0.43 m center clearance. That could make open space unreachable and could veto
otherwise safe in-place resurvey turns.

Chosen: model the measured span conservatively as a `0.17 m` physical radius
and retain the existing `0.13 m` outside planner margin, producing `0.30 m`
mapped center clearance. In-place turns use the physical radius plus their
existing `0.05 m` sweep margin, or `0.22 m`. Keep the independently validated
LiDAR emergency stop at `0.45 m` rather than deriving it from the corrected
body radius. Native depth stop remains `0.60 m`. This calibration supersedes
the 2026-10-12 and 2026-10-26 diameter-as-radius decisions. Supervised turn
admission is validated below; the occupied/unknown-footprint veto remains.

The combined recovery, overlay, and corrected-footprint build passes all 306
tests on the Windows host and natively on PT. Commit `fa0bd50` is deployed with
matching runtime/test hashes. A safe restart preserved Hector and the CUDA
registrar and left exactly one mapper `AUTO PAUSED` with command `stop`; no
RTAB-Map node was present. The RGB, native-depth, and registered overlay JPEGs
were live. Overlay frames at 0%, 45%, and 100% showed the intended blend while
retaining RGB through invalid holes and the on-image distance legend. No motion
was commanded during deployment; supervised recovery-turn motion remains
pending.

With the operator directly supervising, resume reproduced the sparse-depth
condition and admitted the guarded recovery. Controller status counted eight
bounded turns with registered-depth coverage about 5.1-8.7%, then stopped as
configured because no valid view was found. The operator physically confirmed
that the robot rotated. Hector-reported x/y stayed within about 0.02 m; that is
SLAM telemetry, not physical translation proof. The mapper was explicitly
returned to `AUTO PAUSED` with command `stop` and remains depth-invalid in the
current view. The separate occupied/unknown-footprint live veto check remains
pending.

## Refine full leg-span estimate to 0.40 metres - 2026-11-23

The operator refined the earlier approximate one-third-metre estimate: the
complete leg-to-leg diameter is closer to `0.40 m`. Chosen: use a conservative
`0.20 m` physical radius, retain the `0.13 m` outside planning margin for
`0.33 m` mapped center clearance, and use the physical radius plus the existing
`0.05 m` turn margin for a `0.25 m` circular rotation envelope. The independent
`0.45 m` LiDAR emergency stop and `0.60 m` native-depth stop remain unchanged.
This supersedes only the `0.17 m`/`0.22 m` calibration values above; the guarded
recovery policy and its validation evidence are otherwise unchanged.

All 306 host and robot-native tests pass at commit `ce5168b`. The runtime and
calibration-test hashes match the workstation. A safe restart preserved Hector
and CUDA registration and left exactly one mapper `AUTO PAUSED` with command
`stop`; no deployment motion was commanded.

## Refine full leg-span estimate to 0.50 metres - 2026-11-23

The operator further refined the complete leg-to-leg diameter estimate to
approximately `0.50 m`. Chosen: use a `0.25 m` physical radius, retain the
`0.13 m` outside planner margin for `0.38 m` mapped center clearance, and use
the existing `0.05 m` turn margin for a `0.30 m` circular rotation envelope.
The independent `0.45 m` LiDAR emergency stop and `0.60 m` native-depth stop
remain unchanged. This supersedes the preceding `0.20 m`/`0.25 m` calibration
values without changing the guarded recovery policy.

All 306 host and robot-native tests pass at commit `fa0bd50`. Runtime and
calibration-test hashes match. A safe restart preserved Hector and CUDA
registration and left exactly one mapper `AUTO PAUSED` with command `stop`;
no deployment motion was commanded.

## Correct the shared registered-depth projection, not only its overlay - 2026-11-23

The operator reported that the CUDA registered-depth overlay was displaced up
and right relative to raw RGB. This is potentially geometric rather than
cosmetic: the same registered image and RGB intrinsics feed YOLO depth lookup
and low-obstacle projection into the fused planner. Shifting only the web
render would conceal a planner/object association bias.

A paused diagnostic capture synchronized raw RGB and CUDA registered depth to
within 11.1 ms and retained the visible displacement. Chosen: apply
a bounded `pixel_offset_x=-12` and `pixel_offset_y=+10` to the RGB projection
principal point inside the CUDA registration node, moving the published depth
left and down. Output camera information remains the true RGB calibration;
the corrected depth pixels are intended to land at those RGB coordinates.
Native collision depth is independent and unchanged. The production launch
exposes both offsets for later labeled calibration, and
`tools/capture_rgb_registered_pair.py` provides repeatable synchronized input.

All 307 host and robot-native tests pass. The target CUDA package builds with
the existing clock-skew/dependency warnings and deployed source hashes match.
A corrected post-deployment capture paired RGB and registered depth within
14.0 ms; paused inspection of the live overlay no longer showed the reported
uniform up/right displacement. Restarting the already-stalled vendor camera
graph required the documented reboot fallback after its nodelet manager had
zero loaded nodelets. The clean boot restored RGB, native depth, and LiDAR and
created a fresh Hector map. Exactly one mapper is `AUTO PAUSED` with command
`stop`, CUDA registration is active with `-12/+10`, RTAB-Map is absent, and no
motion was commanded. A labeled low obstacle must still be checked against the
fused map before these offsets are treated as final calibration.

## Expand registered depth about the RGB optical centre - 2026-11-25

The operator clarified that the remaining CUDA registered-depth error is not a
uniform translation. Geometry in the lower-left is displaced up/right, while
geometry in the lower-right is displaced up/left. Both errors point toward the
image centre, so another constant principal-point shift cannot align the frame.

Chosen repository candidate: restore the residual pixel offsets to zero and
scale projected RGB coordinates about the true RGB principal point by adjusting
the projection focal lengths. Production candidate defaults are
`pixel_scale_x=1.05` and `pixel_scale_y=1.05`, bounded to `[0.8, 1.2]`. The 5%
initial value is provisional: at representative lower-frame coordinates it
produces about the same 10-12 pixel correction magnitude as the earlier
observation, but sends the two horizontal sides in opposite outward directions.
Bounded pixel offsets remain available only to fit any later measured residual
translation. Published camera information remains the unmodified RGB
calibration because corrected depth pixels target that RGB pixel grid.

The correction remains in the shared registered stream, so the dashboard,
semantic depth lookup, and fused planner receive identical geometry. Native
collision depth is unchanged. Synthetic host coverage verifies that the optical
centre remains fixed, lower-left pixels move left/down, and lower-right pixels
move right/down. An offline least-squares fitter derives x/y scale, residual
offset, and fit RMSE from measured pixel correspondences; synthetic points
recover known calibration exactly. The robot is unavailable, so target
compilation, native tests, timestamp-matched edge fitting, labeled planner
alignment, and all motion checks remain pending. Do not describe 1.05 as a
completed calibration until those paused checks fit and validate it.

## Deploy the centre-scale registered-depth correction - 2026-11-29

Live diagnosis separated sensor health from registration geometry. With the
mapper and SLAM stopped, native depth published steadily near 15.6 Hz and RGB
near 29.7 Hz, so the reported problem was not a dead camera or USB dropout.
The robot was still on revision `4171092` and had never received the committed
centre-scale correction.

Chosen: deploy commit `211f8f6`, rebuild the CUDA registrar, and retain the
bounded `pixel_scale_x=1.05`, `pixel_scale_y=1.05`, and zero residual offsets.
The correction remains upstream of the overlay, semantic association, and
fused planner; native collision depth and its 0.60 m stop remain unchanged.

All 308 tests pass on the Windows host and natively on PT. The CUDA package
build succeeds with the robot's existing clock-skew warnings. A paused
timestamp-matched capture had a 27.2 ms RGB/depth delta, 58.87% valid registered
coverage overall, and 83.15% upper-region coverage. The live overlay closely
followed doorway and cabinet boundaries in the available scene without the
reported opposing inward contraction. Exactly one mapper remains `AUTO PAUSED`
with `Command: stop`, one Hector stack and one CUDA registrar are active, and no
motion was commanded.

This is paused deployment and current-scene alignment evidence, not completed
calibration or physical safety validation. Multi-distance correspondence
fitting, a labeled low-obstacle fused-map check, and directly supervised motion
remain required before closing those run-sheet items.

## Supersede centre scaling with the observed live pixel layout - 2026-11-29

The operator's labeled brown-box inspection disproved the conclusion above:
with 1.05 scaling, the red depth rectangle was still visibly above and right of
the RGB object. The broad doorway/cabinet inspection was insufficient evidence
and the issue was not fixed.

Paused isolation showed healthy native depth near 15.6 Hz. The Astra driver's
hardware-registered depth aligned the box and was effectively identical to the
native 640x480 layout: valid-mask IoU was 0.929, phase shift was approximately
zero, and median joint-pixel depth difference was 1 mm. Calibration inspection
then found that the raw RGB stream advertises `cy=179.98` while the matching
native layout uses `cy=231.11`. Reprojecting through the advertised RGB matrix
pulls low geometry more than 50 pixels upward and toward that false centre.

Chosen: continue applying the factory depth-to-RGB extrinsic, but project the
transformed points through a virtual camera using the live depth intrinsics by
default. Use unit pixel scales and zero offsets. Publish the effective virtual
camera matrix with the registered stream, retain the RGB optical frame, and
keep `projection_intrinsics=rgb` only as an explicit diagnostic rollback. The
native collision stream and 0.60 m stop remain unchanged.

The target package builds with the known clock-skew warnings and all 308 host
and robot-native tests pass. A paused synchronized candidate capture was within
14.8 ms and placed the red return on the brown box, visually matching the
driver reference. This is stationary registration evidence, not labeled fused-
map or supervised motion validation. Reflective, transparent, out-of-view, and
invalid geometry remain limitations.

Commit `93d0413` is deployed. The safe launcher preserved Hector and restored
one CUDA registrar and exactly one mapper in `AUTO PAUSED` with `Command: stop`.
The effective published matrix has `fy=383.57` and `cy=231.11`; a post-launch
pair was synchronized within 4.1 ms and retained the corrected brown-box
alignment. No motion was commanded.

## Fit registered-depth focal scale from two box positions - 2026-11-29

The operator moved the box farther left and showed that the unit-scale virtual
camera above only worked near the original position. A synchronized 12.1 ms
capture measured the far-left box near RGB x=99 but depth x=145; the prior
centre placement was approximately RGB x=311 and depth x=318. The displacement
therefore grows away from the centre and reverses direction across it. The RGB
box height was also about 100 pixels while registered depth covered about 70.

Chosen candidate: retain the depth-intrinsic virtual projection and factory
extrinsic, then apply a two-position affine focal fit: `sx=1.225`, `sy=1.423`,
`ox=-10.0`, and `oy=-5.5`. This is a spatial scaling about the fitted centre,
not a constant translation. It aligned a 9.1 ms far-left capture and a later
intermediate placement.

Forward expansion initially left a regular grid of projection holes. Chosen:
for an empty output pixel, inspect raw projected samples within two pixels and
fill only if at least two are within 50 mm of the nearest sample. Selecting the
nearest coherent cluster prevents farther background from weakening foreground.
The CPU reference implements the identical rule.

The target package builds with known clock-skew warnings and all 308 host and
robot-native tests pass. A 10-frame benchmark had exact CPU/CUDA parity (IoU
1.0, median/p95 error 0 mm); CUDA medians were 3.15 ms end-to-end and 2.15 ms
kernel-only. Native collision depth is unchanged. This is stationary candidate
evidence; committed deployment, right-side/multi-distance alignment, labeled
fused-map behavior, and supervised motion remain pending.

Commit `a08be60` is deployed. The safe launcher preserved Hector and restored
one CUDA registrar and exactly one mapper `AUTO PAUSED` with `Command: stop`.
A post-launch synchronized pair was within 23.7 ms, retained the aligned
intermediate box and clean fill, and measured 76.2% valid registered coverage.
No motion was commanded. Right-side/multi-distance, fused-map, and supervised
motion validation remain pending.

## Add ordered boot Wi-Fi with hotspot fallback - 2026-11-30

The vendor `hw_wifi.service` supported only one station profile before falling
back to `create_ap`. The robot was connected to `GJARIFLAPTOP`, while the new
preferred network is `Iphone`.

Chosen: retain the enabled vendor service and hotspot implementation, but use
the repository-managed `tools/hw_wifi_priority.py` as its `ExecStart`. The
manager reads a root-only credential file, tries `Iphone` first and the prior
station second, then starts the unchanged `HW-66224371` hotspot if both bounded
attempts fail. Passwords remain only in `/etc/Hiwonder` and are excluded from
the public repository. The deployed script compiles, its two-profile
configuration validates, and all 310 host and robot-native tests pass.
Networking was not restarted during deployment, so the live SSH path stayed
intact; ordered connection and hotspot behavior remain to be verified at the
next controlled reboot or service restart.
