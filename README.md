# JetHexa Room Mapper

## Boot Wi-Fi priority

The deployed robot uses `tools/hw_wifi_priority.py` from its existing
`hw_wifi.service`. It reads an ordered, robot-only credential file at
`/etc/Hiwonder/hw_wifi_priority.yaml`, tries each station for a bounded time,
and then starts the vendor `create_ap` hotspot if none connects. Credentials
must never be committed to this repository. As deployed on 2026-11-30, the
preferred station is `Iphone`, the prior station is second, and the existing
`HW-66224371` hotspot remains the last fallback.

## Registered-depth radial alignment correction

The operator moved the same brown box from the image centre to the far left and
proved that the unit-scale pixel-layout correction was also incomplete. At the
centre, depth x=318 corresponded to RGB x=311; at the far-left placement, depth
x=145 corresponded to RGB x=99. The increasing inward displacement is a focal-
scale error about the camera centre, not a uniform shift. The box height also
measured about 70 registered-depth pixels versus about 100 RGB pixels.

The CUDA registrar now keeps the depth-based virtual projection and factory
depth-to-RGB extrinsic, then applies the two-position fit:
`pixel_scale_x=1.225`, `pixel_scale_y=1.423`, `pixel_offset_x=-10.0`, and
`pixel_offset_y=-5.5`. This maps both measured placements and a later
intermediate placement. Focal expansion initially exposed a regular sampling
grid, so the coherent hole fill now checks a two-pixel raw neighborhood and
fills only when at least two samples agree within 50 mm of the nearest return.
Farther background cannot replace nearer foreground.

The target package builds, all 308 host and robot-native tests pass, and a
10-frame CPU/CUDA benchmark remained exact (IoU 1.0; median/p95 error 0 mm).
Median CUDA end-to-end time was 3.15 ms and kernel time 2.15 ms. Paused
synchronized captures verified alignment at far-left and intermediate box
positions and removal of the expansion grid. Native collision depth is
unchanged. Commit `a08be60` is deployed. The safe launcher restored exactly one
mapper `AUTO PAUSED` with `Command: stop`, one CUDA registrar, and Hector as the
only SLAM stack. A 23.7 ms post-launch pair retained the aligned intermediate
box and clean fill with 76.2% valid coverage; no motion was commanded. Labeled
right-side, multi-distance, fused-map, and supervised-motion checks remain.
Depth still cannot guarantee reflective, transparent, out-of-view, or invalid
geometry.

The earlier 1.05 and unit-scale deployments below are superseded and must not
be reported as completed fixes.

## Registered-depth pixel alignment

This section records the superseded uniform-shift attempt.

The operator reported that registered depth appeared above and right of RGB.
A paused timestamp-matched capture paired raw RGB and CUDA registered depth
within 11.1 ms and retained the displacement, ruling out the website's
independent refresh cadence as the sole cause. The CUDA registrar now exposes
bounded projection offsets and the production launch moves the shared stream
12 pixels left and 10 pixels down. This correction occurs before publication,
so the dashboard overlay, YOLO depth association, and planner rays consume the
same geometry; native collision depth remains unchanged. All 307 host and
robot-native tests pass, the target CUDA package builds, and deployed source
hashes match. A fresh paused capture paired the corrected streams within
14.0 ms; the live overlay no longer showed the reported uniform up/right
shift. A labeled low-obstacle/fused-map check remains pending before treating
the offsets as final calibration.

## Sparse-depth recovery turns

Sustained invalid upper depth can now request a bounded zero-stride resurvey
instead of remaining permanently faulted. The controller does not treat missing
depth as clear: before every turn, live 360-degree LiDAR must clear the 0.30 m
rotation envelope and every fused-planner cell intersecting that circle must be
known free. Each turn stops, completes the normal settled scan/pose gate, and
rechecks native depth. Valid depth returns to normal replanning; an unsafe
footprint or eight unsuccessful views holds in `FAULT` without translation.

All 306 host and robot-native tests pass. Commit `fa0bd50` is deployed with
matching runtime hashes. A directly supervised sparse-depth run issued eight
bounded resurvey turns and then stopped because depth remained invalid; the
operator physically confirmed rotation, while SLAM held translation within
about 0.02 m. The robot was returned to `AUTO PAUSED`/stop.

## Live depth-camera view

The dashboard camera card can switch between the existing RGB/YOLO view and a
colorized native collision-depth stream. The depth image uses nearest-neighbor
display scaling so sensor pixels remain discrete, shows 0.2-4.0 m with near
returns in red and far returns in blue, and labels invalid/no-return pixels in
black. An on-image metre scale remains visible at every dashboard size. Video
recording remains RGB plus YOLO annotations regardless of the selected live
view. Commit `39e8260` is deployed; the live RGB and depth JPEGs were verified
with one `AUTO PAUSED` mapper and no commanded motion.

An `OVERLAY` mode blends geometrically RGB-aligned CUDA registered depth over
the live RGB image. A 0-100% opacity slider changes only the web rendering; the
aligned depth legend remains visible, and object detection, collision sensing,
planner geometry, and RGB video recording keep their existing inputs. Live 0%,
45%, and 100% frames were verified on the paused deployment.

## Bounded floor-bump retreat

A forward floor-bump no longer leaves autonomy permanently trapped when it
appears immediately after verified straight-forward travel. The controller may
back up for the existing 0.5 s recovery interval only when the current rear
LiDAR swept path is clear and a fresh (at most 1.5 s old), pose-consistent
forward-footprint proof shows that the robot just occupied the retreat space.
Depth dropout still always prohibits autonomous reverse, and a floor bump
without that proof still holds position. Reverse timing begins only when the
gait command actually starts, after the normal stop/settle gate.

The dashboard now distinguishes insufficient rear clearance, depth-dropout
veto, and missing recent-footprint proof instead of claiming that a numerically
clear rear path is too short. All 299 host and robot-native tests pass. Commit
`213ca8b` is deployed paused with matching runtime hashes. Directly supervised
motion validation is pending.

## Controller architecture

`room_mapper.py` is now a 392-line composition root instead of a 3,000-line
controller. It owns the `RoomMapper` public API and detector lifecycle while
delegating initialization, sensor ingestion, object processing, motion/safety,
and web control to `mapper_setup.py`, `mapper_sensors.py`, `mapper_objects.py`,
`mapper_motion.py`, and `mapper_web_control.py`. Controller state still has one
owner, so the split does not duplicate or synchronize mutable safety state.
`mapper_constants.py` provides the shared controller states.

The safe launcher checks every runtime module before starting ROS, retains CUDA
registered depth and TensorRT FP16 as defaults, and still supports explicit
driver-depth and CPU rollback options. The 294-test host suite passes after the
split. The same 294 tests pass natively on the robot. A no-option launcher run
verified one `AUTO PAUSED`/stop mapper, one Hector stack, one CUDA registrar,
native and CUDA depth near 15.6/15.8 Hz, and no RTAB-Map process. No movement
was commanded.

## Repository cleanup and operator motion diagnosis

The robot deployment now mirrors the maintained repository layout: runtime
modules stay at the project root, regression coverage is under `tests/`,
offline diagnostics and model utilities are under `tools/`, and historical
plans/images are under `docs/`. Historical `backup_*`, loose `.bak`/`.pre_*`,
root logs, diagnostics, snapshots, and caches were removed from the robot.
`models/` and the operator's `recordings/` were preserved.

The dashboard now leads with a stable, operator-facing motion diagnosis such
as `[AUTO_PAUSED]`, `[REGISTERED_DEPTH_STALE]`, `[LIDAR_STALE]`,
`[MAP_UNTRUSTED]`, or `[ROUTE_UNAVAILABLE]`. It retains the safety-critical
`Command: stop` field used by the launcher while omitting scan-integration
counters, detector filenames/backends, and inference-queue internals. Static
dashboard content, video lifecycle, and diagnosis policy are isolated in
`web_dashboard.py`, `video_recording.py`, and `controller_status.py`.

Commits `2415f9a` and `56f1f50` pass all 293 tests on the Windows host and
natively on PT. The first paused deployment correctly failed closed when the
status refactor temporarily removed the launcher's stop-command proof; the
follow-up restored a concise `Command: stop` contract. The final safe launch
left one mapper `AUTO PAUSED`, one Hector stack, one CUDA registrar, and no
RTAB-Map process. Runtime hashes match the committed files, retained recording
metadata is readable, and no movement was commanded or physically observed.

## CUDA depth registration

`cuda_depth_registration/` contains the default ROS Melodic/CUDA 10.2 depth
registrar. It projects the native Astra depth image into the raw RGB pixel grid
with an `sm_53` CUDA kernel and nearest-surface z-buffer. The safe launcher
starts and verifies `/camera/depth_registered_cuda/image_raw` plus matching
camera info, then passes those topics to the mapper. Startup fails closed if
the CUDA stream is unavailable. `--registered-depth-backend driver` explicitly
selects the old driver stream for rollback. During autonomous mapping, planner
depth older than one second stops the robot and enters `FAULT` rather than
continuing on stale fused geometry.

Live inspection found that the currently deployed launch has
`depth_registration=false`. In that mode the driver's so-called registered
topic is a `32FC1` conversion/remap of the native depth stream: it retains the
depth optical frame and depth intrinsics rather than RGB registration. A brief
camera-only check of the vendor hardware-registration mode confirmed that it
uses the RGB optical frame and RGB-family intrinsics, but the device exposes
only one depth mode, so enabling it would remove the independent native stream
required by collision sensing.

The CUDA package builds natively on PT. An equivalent-algorithm benchmark used
the same captured 640x480 native frame for a single-core `-O3` CPU registrar
and the CUDA registrar, with 10 warmups and 100 measured iterations in each of
three runs. Median CPU time was 29.09-29.61 ms; CUDA end-to-end time including
host/device copies was 1.65-1.68 ms, and CUDA kernel time was 0.70-0.71 ms.
That is a 17.36-17.84x end-to-end speedup (about 41x comparing CPU to kernel
time alone). CPU and CUDA outputs matched exactly in all runs: valid-mask IoU
1.000 and median/p95 joint-pixel error 0 mm.

An isolated no-mapper live run sustained
about 15.6-15.9 Hz, used about 36 MB RSS and 5.4% CPU, and reported roughly
0.44-0.57 ms per registration kernel over about 2,500 frames. The final
conservative hole-fill pass raised kernel time to about 0.68-0.79 ms and the
candidate valid fraction from about 52.9% to 53.6% in the live scene (the
unregistered native alias was about 69.9%). The vendor mode
was restored to `depth_registration=false` after the reference check. Native
depth therefore remains independent and continues to supply the immediate
collision check. CUDA registration is now the geometric planner input, and the
planner update rate is 5 Hz instead of 2 Hz, reducing its scheduling interval
from as much as 0.5 s to about 0.2 s. This is intended to insert walls, chair
legs, boxes, and similar geometry sooner; it is separate from YOLO semantic
recognition. Directly supervised motion, labeled alignment, failure injection,
and soak/thermal validation remain pending.

## Depth pipeline CPU reduction

The Halley camera vendor launch can be patched with
`patches/halley_depth_cpu_reduction.patch`. It selects the driver's supported
640x480@15 depth mode instead of 30 Hz and does not load RGB rectification,
depth rectification/metric conversion, software registration, or point-cloud
nodelets that have no consumers in production. The mapper continues consuming
native and registered raw depth at its existing 15/10 Hz callback limits and
now projects CUDA-registered planner depth at 5 Hz.

The patch is deployed on PT with a recoverable vendor-file backup. After a
camera-stack restart, only the Astra driver nodelet was loaded, both required
depth topics remained near 15.5-15.8 Hz, depth collision sensing stayed
primary, and nodelet-manager CPU measured about 16% (down from about 58%; the
reversible pre-deployment trial measured 32-35%). This is a CPU optimization
rather than a GPU port; the installed OpenCV has no CUDA modules. All 280 host
and robot-native tests pass. Full-reboot persistence and supervised motion/
depth-stop validation remain pending.

## Clear-footprint route resurvey

When the current map has no reachable route, autonomy no longer holds forever
solely because the raw Hector frontier probe also fails. If live LiDAR and
depth show the 0.30 m in-place rotation footprint is clear, the robot may make
one of the existing eight bounded zero-stride resurvey turns, settle, and
replan from new sensor evidence. An occupied rotation footprint still prohibits
the turn, and no raw-only route is ever driven. All 279 host and robot-native
tests pass. Commit `0ee8135` is deployed with matching controller/test hashes;
Hector was preserved and one TensorRT mapper remains `AUTO PAUSED`/stop. No
deployment motion was commanded; supervised motion validation is pending.

## False autonomous-turn pause correction

Live ROS history showed that several reported resets were not pose-jump resets:
three ineffective turn bursts were routed through the same destructive Hector
reset path. Turn progress can fail because the robot is blocked or a gait does
not produce rotation; that alone does not prove the coordinate frame is bad.
The first correction retained Hector, fused occupancy, routes, and landmarks,
but exposed the same detector as repeated false pauses. Turn validation now
requires at least two new, recent Hector poses and measures cumulative heading
change across the three 0.5-second bursts. Slow real rotation therefore clears
the stall condition, while three evidence-backed bursts totaling less than 3
degrees still pause safely.

The 0.25 m / 20 degree pose-discontinuity guard remains. A threshold crossing
must now appear in two consistent consecutive pose messages before the existing
automatic reset runs. A single transient sample is ignored if pose returns to
the accepted frame. The confirmation count is configurable with
`_pose_jump_confirmations:=2` (2-5).

All 277 host and robot-native tests pass with warnings as errors. Turn fix
commit `38d0614` and TensorRT-default follow-up `f04602d` are deployed with
matching runtime files. A no-option safe launch selected `tensorrt_fp16`,
preserved Hector, and left exactly one mapper `AUTO PAUSED` with command
`stop`; no deployment motion was commanded. Directly supervised moving
validation remains pending; unit tests do not command physical motion.

## Object landmark association and depth-ray correction (deployed; scene check pending)

The object mapper now limits same-class track association to the same
class-specific position tolerance required for confirmation. The former 0.65 m
merge radius could combine two nearby chairs or other same-class objects even
though observations 0.20-0.25 m apart could not confirm as one landmark. A
confirmed landmark could likewise absorb a later neighbor, and manual removal
could suppress that neighbor. Large-object tolerances remain class-specific.

Depth placement now back-projects through the representative pixels of the
coherent registered-depth surface instead of assigning that depth to the
geometric center of the YOLO box. This reduces lateral placement error when
the box center is a depth hole or background. Equivalent preferred/fallback
labels for TVs, boards, shelves/cabinets, trash bins, and luggage share one
canonical map class. Status now distinguishes insufficient depth, unreliable
depth, and missing image-time TF when a visible box cannot be mapped. No
confidence, repeated-observation, synchronization, TF, or settled-motion gate
was relaxed. All 269 host and robot-native tests pass with warnings enabled as
errors, and production Python compiles. Commit `f15327d` is deployed with
matching file hashes after backup to `backup_pre_f15327d`. A fresh Hector frame
and exactly one TensorRT mapper are live `AUTO PAUSED` on command `stop`; no
motion was commanded. Live inference reported two visible detections and
explicitly classified both as unmapped because registered depth was
insufficient. This validates the diagnostic path, not detector or placement
quality; the labeled depth-offset and nearby-same-class scene checks remain
pending.

## Close-object verification and turn-loss recovery (deployed; motion check pending)

During autonomous frontier travel only, a moving YOLO detection can request a
stop for a possible new object. After the robot settles, registered depth must
place the candidate inside `_novel_object_range:=3.0` m. A candidate that
matches a pending or confirmed landmark resumes immediately; a novel candidate
captures `_novel_object_frames:=5` distinct synchronized RGB/depth/TF frames.
The hold is bounded by `_novel_object_timeout:=15` seconds, and failed or
already-known class/direction views receive a `_novel_object_cooldown:=20`
second cooldown. Manual control and clicked routes never enter this workflow.
Slow frozen observations may finish asynchronously after the bounded hold.

Three consecutive turns with insufficient heading progress now use the same
one-shot automatic Hector reset already used for pose jumps. A genuine reset
service exception is retained and shown in the fault text; the previous generic
"failed or unavailable" message no longer masks a reset that was never queued.
All 253 tests pass on the workstation and natively on the robot. Commit
`3e4c185` is deployed with matching file hashes after a fresh Hector reset.
Exactly one TensorRT mapper is AUTO PAUSED with command `stop`, Hector is the
only SLAM stack, and no physical motion was commanded. The close-object and
active turn-loss paths remain pending direct supervised validation.

## Sparse-upper depth fallback (deployed; motion check pending)

The live classroom view can contain zero structured-light returns throughout
the upper 55% while still providing current floor depth in the lower image.
Floor calibration now admits rows with at least 10% valid central samples,
while retaining its multi-frame/row requirements. When that calibrated lower
floor remains valid, upper-band sparsity uses lower-floor bump/dropout sensing,
LiDAR, and the fused planner instead of entering an insufficient-upper-depth
fault. Status reports `lower-floor + LiDAR; upper sparse`.

This does not treat arbitrary depth loss as clear. Missing lower-floor returns
still produce the existing 0.30 m dropout stop, and a scene without a usable
floor model still faults after the 1.5 s grace. Elevated geometry invisible to
both sparse depth and the LiDAR scan plane remains a limitation. All 250 tests
pass on the host and robot. Commit `d03e7a6` is deployed with one paused mapper.
The live scene learned 38-41 usable floor rows and a read-only evaluation
reported `ready (lower-floor + LiDAR; upper sparse)` with no fault. Physical
motion and obstacle/dropout checks remain pending direct supervision.

## Bounded unconfirmed depth obstacles (deployed)

Every registered-depth obstacle cell now receives a hard 10-second minimum
hold beginning at its most recent occupied observation. A repeated hit restarts
the timer. Neither temporary depth-only clearing nor joint depth/LiDAR clearing
may remove a temporary or promoted cell during the hold, and free observations
inside the hold do not pre-accumulate toward later removal.

After the hold, confirmed/promoted cells still require the consecutive
positive-clear policy. A cell that never repeats enough to earn promotion may
age out 60 seconds after its latest hit, preventing one-frame depth noise from
accumulating forever. Repeated hits restart both timers, and promotion makes the
cell session-persistent. `CLEAR MAP`, mapper restart, and automatic pose-jump
reset remain immediate exceptions. Defaults are `_depth_map_minimum_hold:=10`
and `_depth_map_unconfirmed_max_age:=60`.

Commit `6f07812` passes all 272 host and robot-native tests under warnings as
errors. It is deployed with one TensorRT mapper `AUTO PAUSED` and Hector only.
A drifting predeployment Hector frame was cleared; the fresh frame changed zero
raw map cells during a 15 s stationary check. The paused temporary tier fell
from 4 to 2 cells in the final sample while current repeated scene geometry
promoted normally. No motion was commanded.

## Automatic pose-jump map recovery (deployed)

A pose discontinuity beyond the existing 0.25 m / 20 degree guard now stops
the robot and schedules one automatic Hector reset. The reset also clears the
planner copy, depth obstacles, routes, and semantic landmarks because all are
tied to the discarded coordinate frame. An autonomous run resumes only after
the existing five-second pose guard and fresh pose/map checks pass. A session
that was already paused remains paused.

The reset is deliberately one-shot. If the configured SLAM reset service
fails, the robot stays paused with an invalid-map fault instead of retrying in
a loop. Manual `CLEAR MAP` retains its existing always-pause behavior. All 245
tests pass on the host and robot. Commit `52f177e` is deployed. A paused
synthetic 1.00 m jump invoked one reset, returned Hector to approximately
`(0,0)`, cleared the fused depth layer, and correctly remained paused. Active
conditional resume still requires a directly supervised motion test.

## Static landmark retention (deployed)

Confirmed furniture and fixed fixtures now remain on the object map for the
entire mapping session even when later YOLO observations miss them. Static
landmarks do not accumulate absence misses and are labeled `STATIC` in the
Objects tab. Pending candidates still use normal five-miss/age expiry, so one
false furniture detection cannot become permanent before confirmation.

The default static classes are chair, desk and table variants, cabinet/shelf,
bench, stool, couch, bed, blackboard/whiteboard, sink, oven, refrigerator,
toilet, power outlet, clock, podium, and lectern. Override the list with
`_object_static_classes`. “Permanent” means the current mapping session:
manual `REMOVE`, `CLEAR MAP`, mapper restart, and SLAM-frame invalidation still
clear these landmarks. If furniture is physically moved, the old marker must
therefore be removed explicitly. All 242 tests pass on both the host and robot.
The revision was deployed paused on 2026-11-02 with exactly one drive-enabled
mapper, command `stop`, and Hector as the only SLAM stack. A live confirmed
static-landmark retention check remains pending because the post-restart scene
contained no mapped detections.

## Moving YOLO preview (deployed; supervised motion check pending)

YOLO now continues at the existing bounded detector cadence while translation
or rotation is commanded. Moving captures contain fresh RGB only and are
strictly display-only: they can draw boxes in the live camera and recorded
video, but never sample registered depth, create or refresh map tracks,
confirm objects, or contribute landmark-absence removal evidence. A result is
shown only while its captured motion generation is still current, so a late
moving result cannot appear after the robot stops or changes motion state.

Only one latest moving snapshot may be queued, and stale RGB is rejected.
Starting motion still clears the old stationary overlay immediately; fresh
moving detections may then replace it and retain the existing one-second
display TTL. Stationary synchronized RGB/depth/TF observations remain the only
source of object-map evidence. All 239 host and robot-native tests pass. Commit
`80317b7` is deployed with one TensorRT mapper `AUTO PAUSED` on command `stop`
and Hector preserved. Direct moving-scene validation still requires operator
supervision; no motion was commanded during deployment.

## RGB + YOLO video recording (deployed)

The dashboard camera card now has `START RECORDING`, `STOP RECORDING`, and
`DOWNLOAD VIDEO` controls. Recording runs on the robot at 640x480 and 10 FPS,
using a dedicated renderer containing only the RGB image and fresh YOLO
boxes/labels; LiDAR/depth text, pause banners, map content, and other dashboard
overlays are excluded. Videos are timestamped under `recordings/`, with MP4
preferred and MJPEG AVI used when MP4 encoding is unavailable. Completed files
remain on the robot and the download button serves the newest one.

Start is rejected if RGB is unavailable, another recording is active, or less
than 256 MB remains. Stop finalizes the container before enabling download, and
mapper shutdown also closes an active writer. The recording rate and directory
can be changed with `_video_recording_fps` (1-30) and
`_video_recording_dir`. All 235 host and robot-native tests pass. Commit
`1ec981b` is deployed; a real paused recording produced a readable 640x480,
10 FPS MP4 with 104 frames, and the website download matched its robot-side
SHA-256 hash. No motion was commanded.

## Depth-hole object-removal correction (deployed; controlled scene check pending)

Live diagnosis of a stale person and skateboard found both saved 3-D points
well inside the camera image, but their current 9x9 registered-depth patches
contained zero valid pixels. That made every YOLO miss unknown and left the
tracks on the 300 s timer. The stale person was also refreshed by a different
same-class detection overlapping its projected pixel at a materially different
depth.

A central in-frame YOLO miss now advances semantic absence when the local depth
patch is invalid; valid nearer depth still classifies the view as blocked and
pauses removal. This affects object markers only, never planner occupancy, and
automatic removal still permits rediscovery. A same-class overlapping box with
a sampled depth differing by more than 0.25 m or 25% no longer refreshes the
saved landmark. Out-of-view and positively occluded tracks retain the age
fallback. All 232 host and robot-native tests pass. Commit `89bc4aa` is
deployed with one TensorRT mapper `AUTO PAUSED` and stopped; the restart
cleared the reported near-field person and skateboard session markers. A
controlled five-miss live reproduction remains pending.

## Pending-object clear-view removal (deployed; scene validation pending)

The same five-observation visibility rule now applies to pending candidates as
well as confirmed landmarks. Confirmation-window misses and clear-view absence
misses use separate counters. A central-image view advances removal when
registered depth reaches the saved 3-D position or when that local depth patch
is invalid and YOLO has no matching box. A matching same-class box resets the
absence count and refreshes the pending age timer even when its depth is not
good enough to remap. Out-of-view, image-edge, and valid nearer-occluded
observations add no absence evidence; pending tracks in those conditions still
expire through the existing 300 s age fallback measured from their last
matched observation. Automatic removal remains non-suppressing, so the object
may be detected again later.

All 231 host and robot-native tests pass, including pending clear-view removal,
detection reset, unmapped-box timer refresh, out-of-view/occluded timer
fallback, and separation from confirmation evidence. Commit `a271bae` is
deployed with matching hashes and a recoverable pre-deployment backup. Hector's
existing frame was preserved and exactly one TensorRT mapper is `AUTO PAUSED`
with command `stop`. Live JSON showed a pending track with two confirmation
misses and zero absence misses, directly confirming the counters remain
separate. LiDAR/pose measured about 12.14/12.05 Hz and RGB/native/registered
depth about 29.60/28.49/29.83-30.42 Hz. Controlled five-miss removal,
occlusion hold, age fallback, and rediscovery scene checks remain pending. No
motion was commanded or observed.

## Visibility-aware stale object removal (deployed; scene validation pending)

Confirmed object landmarks now retain their full 3-D map position. During a
fresh synchronized stationary YOLO observation, a missing landmark accumulates
absence evidence when that point projects inside the central 80% of the RGB
image and registered depth reaches the expected range. The later depth-hole
correction also counts a central miss when the local registered-depth patch is
invalid. Image-edge views, stale/missing TF, and a valid nearer occluding
surface do not count either way. A matching YOLO box or mapped detection resets
the absence counter, including when depth quality is insufficient to remap that
box.

Five consecutive eligible misses remove the confirmed landmark. The count may
continue across stopped endpoints, but non-eligible observations merely pause
it. Pending candidates retain their existing rolling confirmation and age
behavior. Renamed landmarks follow the same removal policy. Automatic removal
does not add manual suppression, so a returned or moved object can be detected
and mapped again later. Manual `REMOVE` retains its existing suppression
semantics. Defaults are configurable with `_object_removal_misses:=5`,
`_object_removal_image_margin:=0.10`, and
`_object_removal_occlusion_margin:=0.15`.

All 228 host and robot-native tests pass, including projection/inset gating,
closer-depth occlusion, invalid-depth rejection, miss reset, renamed-landmark
removal, rediscovery, and the complete synchronized snapshot pipeline. Commit
`eefe879` is deployed with byte-matching runtime files. Hector's existing frame
was preserved and exactly one TensorRT mapper is `AUTO PAUSED` with command
`stop`. Live object JSON includes the new `z` and `absence_misses` fields; one
track confirmed through the normal pipeline after restart. LiDAR/pose measured
about 12.05/11.97 Hz and RGB/native/registered depth about
29.85/29.54/29.87-30.05 Hz. Camera and map endpoints returned HTTP 200. This is
deployment and no-motion pipeline evidence, not validation of five-miss
removal in a controlled labeled scene. No motion was commanded or observed.

## Object deduplication and persistent-depth clearing (deployed; scene checks pending)

The current candidate addresses three live stationary-map failures. Two
`power outlet` detections projected only about 1.6 cm apart; same-frame outlet
projections within 0.10 m now contribute only the highest-confidence map
observation, so they cannot create two tracks or count twice toward
confirmation. Detector synonyms `backpack`, `suitcase`, and `luggage` also use
one canonical `luggage` map label.

The general expected-class confirmation policy is restored to 0.50 minimum
confidence and 0.55 median after a 0.459-confidence false `chair` confirmed on
a person's leg. The successfully measured luggage case alone retains the
0.30/0.33 policy. Other classes remain at 0.60/0.75. Detector admission is
unchanged, so weak boxes may still be displayed or remain pending, but they do
not become confirmed map landmarks.

Persistent-depth removal still requires four settled observations with free
rays from both depth and LiDAR. An occupied return in the exact cell always
vetoes clearing. An adjacent occupied endpoint also vetoes one-cell-tolerant
agreement, but no longer overrides exact free evidence from both sensors; this
allows a removed object immediately in front of a newly visible wall to clear.
The two free projections may differ by one 0.10 m grid cell, and partial
positive evidence survives brief missing pairs for at most 5 s. This prevents
quantization and a single dropped pair from resetting every clearing attempt;
missing data never counts as free. Raw Hector occupancy remains unchanged.
The adjacent-background fix at commit `9410ba4` has 224 passing tests on the
host and natively on PT. It is deployed with one TensorRT mapper `AUTO PAUSED`
on command `stop` and Hector as the only SLAM stack. In the current scene, exact
free overlap with persistent depth cells was zero; all 39-40 current persistent
cells remained protected by live depth endpoints, matching the visible wall and
furniture. Three stale Hector-black cells accumulated exact joint-free evidence
and were suppressed only in the downstream fused map. A controlled stationary
promote/remove test remains pending. No autonomy test or motion was commanded.

## Rolling stopped-endpoint object confirmation (deployed; labeled check pending)

The current repository candidate lets fresh synchronized observations continue
validating an object while the robot remains settled at the same endpoint.
Expected classroom and other model classes both require three qualifying hits
within the latest eight validation observations. Expected classes normally
require 0.50 per hit and a 0.55 median; the measured luggage class uses
0.30/0.33. The other-class 0.60/0.75 confidence and tighter geometry gates
remain unchanged.
Unique RGB/depth timestamps, settled
motion, trusted SLAM, image-time TF, depth quality, and geometric consistency
are still required. Intermittent misses remain in the rolling window instead of
deleting a pending candidate after two frames; normal track age still removes
abandoned candidates.

Only one post-burst snapshot can be pending, preventing a slow detector from
building an unbounded backlog. The immutable-snapshot result horizon is 45 s so
the measured 5.8-6.9 s CPU fallback can drain a five-frame burst. The Objects
tab now presents a dedicated `WHY PENDING` line. All 216 host tests pass.
All 216 tests also pass natively on PT. Commit `3b85e0c` is deployed with one
TensorRT mapper `AUTO PAUSED` on command `stop`, Hector as the only SLAM stack,
and no commanded motion. A paused empty-scene check advanced 65 captured and 65
processed snapshots with zero replacements; inference was 0.28-0.62 s. Scan
and pose were about 12 Hz and all three camera streams about 30 Hz. A paused
labeled-object promotion check is still pending.

The expected-class threshold follow-up at commit `f603ecf` is also deployed and
passes all 217 host and robot-native tests. It retains the live Hector frame and
one paused TensorRT mapper. In the first post-restart view, strong doorway
backlighting and a foreground shoe caused the model to emit only `sneakers` and
`leather shoes`; the backpack was no longer detected. Those other-class tracks
correctly remained pending. A better-lit/unoccluded backpack confirmation check
remains pending; no motion was commanded.

The exact Objects365 `luggage` label and COCO fallback `suitcase` label are
included in the expected-object tier in the current follow-up. This is a class
policy correction rather than a global relaxation: unrelated labels keep the
strict 0.60/0.75 other-class confidence policy.

Commit `ecc4b60` is deployed and passes all 217 tests on both host and PT. In a
paused live check, `luggage` advanced from 1/3 pending to confirmed after three
qualifying observations without moving the robot. The confirmed coordinate was
about `(0.659, 0.240)` m, maximum confidence 0.439, and position standard
deviation about 0.0011 m. The queue reported 31 captured / 30 processed with no
replacements and 0.31 s inference. This is stationary pipeline confirmation,
not detector-quality evidence across varied scenes.

Autonomous room mapping for the Hiwonder JetHexa:

`YDLIDAR G4 -> Hector pose/map + RGB-D obstacle layer -> frontier planner -> JetHexa controller`

The deployed system also provides native-depth collision sensing, RGB/YOLO
object mapping, click-to-navigate, manual driving, recovery behaviors, and an
offline web dashboard at `http://192.168.137.223:8000`.

## Dynamic depth/LiDAR occupancy fusion (deployed; measured-object gate pending)

The planner and web map now maintain a session-persistent fused occupancy
layer downstream of Hector. Three settled registered-depth observations promote
an unconfirmed magenta cell to persistent black occupancy, but only while a
timestamp-aligned settled LiDAR scan is also available. Four consecutive
observations in which both valid depth rays and distinct LiDAR rays traverse a
cell can remove a promoted obstacle or suppress stale Hector occupancy in the
fused planner/display map. A current occupied endpoint in the cell immediately
vetoes clearing and restores a suppressed cell. Neighboring endpoints protect
10 cm grid-tolerant agreement, while exact free traversal from both sensors may
clear the preceding cell before an adjacent background surface.

Hector's `/map`, scan input, pose, and update policy are unchanged. Suppression
is a downstream fused-map decision and never writes into Hector. Persistent
depth cells and Hector suppressions last only for the current mapping session
and reset with `CLEAR MAP` or mapper restart. Missing, stale, moving, invalid,
occluded, or unsynchronized observations cannot promote or jointly clear a
cell. The defaults are configurable with
`_depth_map_promotion_observations:=3`,
`_depth_map_joint_clear_observations:=4`, and
`_depth_lidar_sync_tolerance:=0.35`. Settled projection accepts Hector TF up to
`_depth_map_settled_tf_max_age:=1.0` second old; moving projection retains the
strict 0.5-second limit.

Active routes continuously recheck the next 0.80 m against this fused planner
map, stopping and replanning if new low-obstacle occupancy blocks the path.

All 215 host tests pass; the previous 214-test revision passed robot-native.
Coverage includes synthetic LiDAR ray
projection, promotion, one-sensor rejection, occupied-neighbor veto,
moved-object clearing, reappearance, reset, and map-color cases. In a paused
drive-disabled live check, 25 cells promoted and remained after the old 30 s
TTL while no Hector cells were suppressed. Sensor rates remained about 12 Hz
for scan/pose and 30 Hz for RGB/native/registered depth. The exact revision is
now running drive-enabled but `AUTO PAUSED` with command `stop`; no motion was
commanded. The latest paused deployment reported 3 temporary and 28 persistent
depth cells at commit `f13f296`. Measured-object clearing and directly
supervised physical-motion validation remain pending.

## Reliability and object-validation behavior (2026-10-26)

The repository now implements the three approved reliability priorities, but
the robot still runs the earlier 163-test build. Do not treat these changes as
deployed or physically validated yet.

- Registered-depth projection now emits occupied and positively observed-free
  cells. A temporary magenta obstacle clears only after two consecutive valid
  clear observations. Any current low-surface evidence wins, missing/invalid/
  occluded views fall back to the 5 s TTL, and cells within 0.60 m of the
  timestamped camera origin are never ray-cleared. Hector occupancy and native
  depth collision decisions are untouched. The defaults are configurable with
  `_depth_map_clear_observations:=2` and
  `_depth_map_protected_range:=0.60`.
- Each ready stationary endpoint captures a bounded burst of up to five
  distinct synchronized RGB/depth/intrinsics/TF snapshots before route
  departure. Acquisition may add at most `_object_snapshot_grace:=1.0`
  seconds; it never waits for inference. The asynchronous queue is bounded to
  five pending snapshots and discards its oldest entry on overflow. The worker
  begins inference only after that endpoint's acquisition window closes.
  Status reports captured, processed, replaced, and pending counts.
- Objects, paths, robot pose, and requested/adjusted goals now share the exact
  active pan/zoom transform. Marker glyph sizes remain readable in pixels.

All 176 host tests pass, including synthetic removed/occluded/invalid depth,
slow-detector queueing, map-reset invalidation, and 50%/100%/200% panned map
views. Robot-native, no-drive, sensor-timing, and supervised motion gates in
`RUN_SHEET.txt` remain pending.

## Smooth routing and classroom detection update (deployed; partially motion-validated)

The repository now attacks the observed move-for-seconds/wait-for-about-20-
seconds cadence at its two causes. Frontier selection considers reachable
information gain and normally chooses a 1.5-3.0 m route rather than the first
0.5 m frontier. Endpoint survey defaults are reduced from six seconds/five
scans to two seconds/three scans. A synchronized RGB/depth/TF snapshot is still
captured only while stopped and settled, but slow YOLO inference may finish and
commit that snapshot after the next safe route has begun. Tentative objects no
longer enter the 15-second blocking focus phase by default. Set
`_object_focus_enabled:=true` to restore the old workflow.

Object detection now prefers `models/yolo26n-objv1-150.onnx` with its matching
`.names` file and validates it with a blank warm-up inference. This official
Objects365 vocabulary includes desk, chair, stool, whiteboard/blackboard,
projector, printer, laptop, books, backpacks, and many other classroom objects.
It does not include a podium/lectern class; the same sidecar-label pipeline
accepts a later room-specific fine-tuned checkpoint, and those class names are
already configured for the classroom confidence threshold.
Classroom classes use a 0.30 confidence threshold; all other supported classes
remain enabled at 0.45. Three distinct settled captures now confirm a landmark,
and class-aware NMS prevents overlapping desk/chair boxes from suppressing one
another. If the preferred model is absent, incompatible, or its selected CUDA
backend fails, startup automatically falls back to CPU and then to the retained
`models/yolov5n.onnx` model. Existing model files are never overwritten.

YOLO is endpoint-triggered, not a continuous video detector. Each ready
stationary survey admits one bounded five-frame synchronized RGB/depth/TF
burst. Only distinct sensor timestamps count. After that burst, remaining
paused at the same endpoint runs latest-frame display-only preview inference;
those preview frames never enter landmark validation. Another validation burst
is admitted only at a new survey endpoint.
Consequently, `_object_hz` limits queued processing and legacy focus recapture
frequency—it is not a continuous-preview frame rate. This prevents duplicate
frames from consuming inference resources or being treated as additional
mapping observations. A future continuous preview/test mode must keep repeated
display-only detections separate from landmark-confirmation observations.

### TensorRT acceleration with automatic CPU fallback

TensorRT FP16 is the production launcher default. CPU remains the automatic
rollback path. On PT, build the device-specific FP16 engine in the isolated,
gitignored trial directory:

```bash
cd ~/room_mapper
python3 tools/prepare_tensorrt_engine.py models/yolo26n-objv1-150.onnx \
  --output models/gpu_trial/yolo26n-objv1-150-fp16.engine
```

The engine metadata binds it to the exact ONNX checksum. The safe launcher now
selects `tensorrt_fp16` without an option. Engine load, checksum, warm-up, or
later CUDA execution failure permanently switches that mapper process to the
same model on CPU; the retained YOLOv5n model remains the final model fallback.
Use `./start_room_mapper.sh --yolo-backend cpu` only for an explicit CPU start.

Use `tools/benchmark_yolo_backends.py` on fixed saved frames before enabling the
mapper. With all ROS perception processes stopped, the initial PT trial on
three non-classroom reference images measured 1.010 s CPU versus 0.400 s
TensorRT FP16 median inference (nine samples each). All 11 detections matched;
minimum box IoU was 0.979 and maximum confidence difference was 0.023. This is
standalone performance/parity evidence, not classroom detector-quality or
full-stack sensor-rate validation.

Prepare the preferred model on a workstation (not the robot), then copy both
output files into `/home/hiwonder/room_mapper/models/`:

```bash
python3 -m pip install ultralytics
python3 tools/prepare_yolo_model.py
```

The exporter materializes a final broadcast constant so the generated model
runs on PT's legacy OpenCV 4.5.5 DNN implementation without changing ONNX
Runtime output. Use `tools/validate_yolo_model.py` on the target before activation.

The full update was deployed on 2026-10-25 and all 163 tests pass both through
the workstation shim runner and natively on PT. The patched Objects365 model is
active on CPU; no-drive inference measured about 5.8-6.9 s. Repeated stationary
captures exercised synchronized mapping and three-observation confirmation.
Directly supervised 50% manual strafe/rotation and a short 31-degree clicked
route were subsequently confirmed physically correct by the operator. Tests of
the beyond-45-degree turn-first behavior, diagonal obstacle gate, and detector
quality remain pending. LiDAR/depth fusion and collision thresholds were not
changed.

The UI, planner logs, and navigation-validation report intentionally do not
show a map-completion percentage. The occupancy grid covers a configured
working area rather than a known room boundary, so its known-cell fraction is
not a meaningful measure of room completion. Exploration continues to use
reachable frontiers and known-free space directly.

## Hector/depth hybrid deployed and motion-checked (2026-10-19)

Hector is again authoritative for robot pose and the persistent LiDAR room map.
Registered depth is projected through timestamped TF into a temporary planner
layer for geometry 0.025-0.50 m above the floor and 0.15-2.0 m from the camera.
Depth cells have a 10 s minimum hold from their latest hit. Never-confirmed
cells have a 60 s maximum age from the latest hit; promoted cells still require
positive synchronized depth/LiDAR clear evidence.
The depth layer does not feed Hector and therefore cannot move the robot marker
or distort the LiDAR map.

The hybrid passed all 138 robot-native tests. During a supervised 50% speed,
0.55 s forward pulse, Hector reported a coherent change from approximately
`(0.000, 0.006)` to `(0.027, 0.004)` m and about 0.9 degrees. The dead-man stop,
LiDAR map, and depth planner layer remained active. Physical confirmation of
this latest pulse is still required from the supervising operator.

- Close depth results are no longer discarded at 0.50 m. Native depth retains
  left/center/right clearance and reacts to a new close return immediately.
- Obstacle recovery prefers the next route waypoint when that side is clear;
  otherwise it uses combined directional depth and LiDAR clearance.
- Click navigation is converted using the exact center/scale of the rendered
  map image, eliminating the race caused by a moving robot-centered viewport.
  The navigation confirmation dialog is removed.
- Manual keyboard/touch motion bypasses autonomous sensor, map, collision,
  burst, and settle gates. Key release, browser blur, and the 0.55 s dead-man
  still stop motion. Use manual mode only with direct sight of the robot.
- Translation and rotation slider maxima are raised from 150% to 200%.
- `visual_slam.launch` remains available only for experiments. Its first motion
  run did not preserve the expected LiDAR mapping behavior, so it is not the
  production localization or mapping path.

These are not claims of physically safe behavior. Keep the first motion run
paused until camera alignment, ground segmentation, CPU load, and measured
low-obstacle placement have been checked under direct supervision.

The dashboard includes a battery badge in the page header. It accepts
`sensor_msgs/BatteryState` and common numeric voltage topics, estimates charge
from verified 9.8 V alarm cutoff / 12.6 V full defaults, and visibly marks low,
medium, charging, stale, and unavailable telemetry.

## Current deployed behavior (2026-10-19)

- Hector consumes raw `/scan` continuously. `/scan_stable` is diagnostic only.
- Large-room scan matching uses three multiresolution levels, a one-scan
  subscriber queue, and a 0.50 m Hector-only minimum range that excludes the
  installed robot's verified 0.34-0.40 m moving leg/body returns. The
  controller still consumes the unfiltered raw scan for its 0.45 m emergency
  envelope. `/odom/filtered` currently has no publisher and the advertised IMU
  streams produced no samples during validation, so neither is used as an
  unverified Hector pose prior.
- If the fused depth layer disconnects every frontier while Hector still has a
  reachable raw-map frontier, autonomy does not drive the raw-only route.
  Instead it performs at most eight zero-stride resurvey turns, each gated by
  the 0.35 m rotation footprint and followed by a settled depth/LiDAR
  observation. Positive clear evidence may reopen the fused route; otherwise
  the robot holds position. A genuinely exhausted Hector map does not trigger
  these turns. The reproduced fused-frontier stall, bounded recovery, route
  reopening, and subsequent physical behavior were validated under direct
  operator supervision on 2026-11-09.
- Active paths use continuous translation and turning without timed observation
  stops. Heading progress is checked during turns. Recovery retains bounded
  motion; stationary surveys at route endpoints require three scans over two seconds.
- Routing models the estimated approximately 0.50 m full leg span as a 0.25 m
  radius circle. The planner adds a 0.13 m leg-clearance margin, so mapped
  obstacles require 0.38 m center clearance.
- Paths use approximately 0.20 m waypoint spacing and a 0.12 m arrival
  tolerance to reduce corner cutting.
- A blocked autonomous route may rotate toward an open side or reverse when
  rotation is constrained and rear LiDAR swept-path clearance is available.
  Reverse recovery lasts one 0.5 s gait cycle, then reassesses; required travel
  clearance scales with translation speed while retaining the 0.45 m circular
  LiDAR envelope and a 0.02 m margin. This applies to mapping and clicked/object
  routes. Cancel Route stops and pauses a route.
- Clicked/object routes retain their requested target when a newly fused depth
  obstacle invalidates the current path or directional LiDAR blocks travel.
  They replan or perform bounded recovery toward the same goal; only a genuine
  lack of a reachable known-free detour pauses the selected route. They never
  fall through into ordinary frontier exploration.
- If the front remains blocked after 2.5 seconds of turning, corner recovery
  escalates to the same guarded reverse escape when rear LiDAR is clear.
- Turn progress is evaluated only with at least two new, recent Hector poses.
  Three turn bursts totaling less than 3 degrees pause autonomy and retain the
  map; slow cumulative rotation does not falsely count as a stall.
- Pose updates larger than 0.25 m or 20 degrees still invalidate the map.
- The web map follows the robot by default. It supports wheel/button zoom,
  drag-to-pan, and a Center button that restores 100% robot-centered view.
  Click navigation uses the displayed pan/zoom transform.
- Manual W/A/S/D, arrow-key, and button controls work while autonomy is paused
  in the last deployed revision.
  A 0.55 s browser dead-man stops motion when commands stop arriving.
- Independent translation and rotation sliders adjust both manual and
  autonomous gait commands from 50% to 200%. They start at 100% after a mapper
  restart and do not alter collision distances, footprint, or dead-man timing.
- Detected objects are listed in the Objects tab. Pending objects may be
  renamed or removed but cannot be navigation targets. They appear as hollow
  amber map markers with the current validation reason; confirmed landmarks
  are solid. Both tiers require three qualifying hits in the latest eight fresh
  stationary observations. Expected classes require 0.50 per hit and a 0.55
  median, except measured luggage at 0.30/0.33; other classes require
  0.60/0.75 with tighter geometry. Depth quality and geometric gates apply
  before a detection contributes map evidence. Pending misses remain in the
  rolling window and abandoned pending candidates expire by age.
- Confirmed landmarks freeze their validated 3-D coordinate. For non-static
  classes, five consecutive eligible clear-view YOLO misses remove one
  automatically; configured static furniture/fixtures ignore absence removal.
  Automatic removal permits rediscovery, while manual removal suppresses the
  same class/location for the mapping session.
- Continued stopped-endpoint inference uses a single latest-frame queue slot
  and remains validation-eligible. Starting motion clears the old stationary
  boxes immediately; fresh moving-preview boxes are display-only and expire
  after one second without a new result.
- During stationary surveys, tentative objects remain nonblocking by default.
  The legacy `object_focus` behavior is opt-in; when enabled, motion stops until
  the object is confirmed, missed twice, or the 15-second limit expires.
- YOLO moving-preview inference and detections do not interrupt active paths.
  Object mapping still uses only stationary observations at stops; depth and
  LiDAR still block obstacles.
- RGB failure does not disable depth/LiDAR-protected manual driving. On this
  robot a stalled RGB/UVC stream has required a full robot reboot.

## Depth and LiDAR policy

Native `/camera/depth/image_raw` is used for collision sensing. Registered
depth plus `/camera/depth_registered/camera_info` supplies low-object planner
cells and also projects YOLO detections into the map.

- The upper depth band is accepted with at least 200 valid pixels and at least
  2% coverage. Less coverage causes `FAULT: insufficient valid depth in upper
  band` only when there is no recent valid decision. Brief post-motion sparse
  frames reuse the last valid depth decision for at most 1.5 seconds while
  LiDAR remains active; sustained sparsity still fails closed.
- Close-depth exclusion is disabled (`_depth_ignore_at_or_below:=0.0`). Upper
  returns, floor bumps, and the synthetic dropout/too-close result remain stop
  inputs, and valid depth still uses the 0.60 m stop threshold.
- LiDAR remains an independent fallback and stops at 0.45 m with the 0.30 m
  body radius. Depth still cannot guarantee detection of reflective,
  transparent, out-of-view, or invalid geometry. Change
  `_depth_ignore_at_or_below` only with physical testing.
- If floor calibration fails three times, the controller continues in clearly
  reported `upper-only` mode; floor-bump detection is then unavailable.
- The registered-depth planner layer is independent of that per-row floor
  calibration. It rejects points below 0.025 m as floor and above 0.50 m and
  keeps only clustered cells. Unconfirmed observations render magenta and use
  a 10 s minimum hold from the latest hit. Cells that never earn promotion
  age out after 60 s without another hit. Repeated settled observations with
  synchronized LiDAR promote them to session-persistent black cells. Only
  repeated positive free rays from both sensors can clear persistent fused occupancy. This can
  render stale Hector occupancy white downstream without changing `/map`.

## Web interface

The dashboard contains live RGB, a robot-centered SLAM map, telemetry,
pause/resume, camera recovery, route cancellation, map clearing, and manual
drive controls.

## Omnidirectional motion update (deployed; initial physical validation complete)

The repository controller now uses JetHexa's body-relative travel direction
instead of reducing every route segment to turn-then-forward motion. Route
following crab-steers continuously in 5 degree increments up to 45 degrees
left or right; larger errors retain the measured in-place turn and heading
progress guard. Directional swept-body LiDAR clearance is checked before a
crab command. The 45 degree limit deliberately keeps autonomous translation
near the forward depth camera's view rather than claiming blind-side low-object
coverage.

The paused manual drive pad exposes full left/right strafe, with Q/E and the
left/right arrow keys reserved for rotation. Manual driving still bypasses
autonomous obstacle gates and therefore requires direct sight, key-release/
browser-blur stop handling, and the 0.55 second server dead-man.

This revision is deployed and included in the 163-test native pass. On
2026-10-25 the operator confirmed correct left/right strafe without noticeable
yaw or forward motion, correct in-place Q/E rotation without lateral motion,
and continuous travel on a short known-free clicked route about 31 degrees from
the current heading. The operator also confirmed that physical movement matched
the map. Beyond-45-degree turn-first and diagonal obstacle-gate trials remain
pending. The Objects tab shows confirmed and pending landmarks. Map and object
routes always use known-free, footprint-inflated planner space and remain
subject to live sensor stops.

`CLEAR MAP` stops and pauses the robot, resets Hector and the planner, clears
object landmarks, and starts a fresh stationary survey. Hector's installed
`/reset_map` callback performs the reset but returns empty/default Trigger
fields, so `success=False` alone is not evidence of failure.

## Startup

The robot is `hiwonder@192.168.137.223`; the project is
`/home/hiwonder/room_mapper`. Do not store the SSH password in this project.

For the normal production startup, run the launcher on the robot:

```bash
cd ~/room_mapper
./start_room_mapper.sh
```

It restores `/scan` when necessary, starts Hector if it is not already live,
and starts exactly one drive-enabled mapper with autonomy paused. If Hector is
already live, its current map is preserved; pass `--fresh-map` to deliberately
reset it. A Hector node that responds but does not publish `/slam_out_pose`, or
a stale `hex_map.launch` without a live Hector node, is stopped and restarted
with a fresh map. The launcher refuses to run alongside visual SLAM, verifies
`AUTO PAUSED` and command `stop`, and writes logs to
`~/.room_mapper_logs/`. It never resumes autonomous motion. CUDA registration
is the default geometric depth backend. For an explicit temporary rollback to
the legacy driver stream, use:

```bash
./start_room_mapper.sh --registered-depth-backend driver
```

From a Windows checkout, double-click `start_room_mapper.cmd` to run the same
launcher over SSH and open the web dashboard. SSH may prompt for the robot
password if key authentication is not configured; the password is not stored.

The equivalent manual sequence is retained below for troubleshooting.

```bash
# LiDAR (after reboot, /start_scan may also be required)
roslaunch jethexa_peripherals lidar.launch publish_tf:=false

# Hector and the TF bridges
roslaunch ~/room_mapper/hex_map.launch

# Safe dry run
cd ~/room_mapper
python3 room_mapper.py

# Real controller, initially paused
python3 room_mapper.py _drive:=true _start_paused:=true
```

### Non-production RTAB-Map experiment

`visual_slam.launch` replaces `hex_map.launch`; never run the two together. It
is retained for research comparison but failed the expected mapping behavior
during its first supervised motion pulse. Do not use it for autonomous motion.
Start LiDAR with `publish_tf:=false`, then use:

```bash
roslaunch ~/room_mapper/visual_slam.launch

cd ~/room_mapper
python3 room_mapper.py \
  _drive:=false _start_paused:=true \
  _map_topic:=/visual_map \
  _pose_type:=tf \
  _map_frame:=map \
  _pose_frame:=jethexa/base_link \
  _reset_service:=/visual_slam/reset \
  _reset_service_type:=empty
```

Before any supervised drive test, verify `/visual_map`, `/visual_slam/info`, and
`/visual_slam/odom`, confirm the TF chain
`map -> visual_odom -> jethexa/base_link`, and place several known low obstacles
in view while checking that they appear occupied in `/visual_map`.

RTAB-Map's `localization_pose` output is inactive while building a map. The
mapper therefore uses `_pose_type:=tf` to read the live map-to-base transform.
RTAB-Map also publishes `/visual_map` only when the grid changes, so the mapper
uses `/visual_slam/info` as its default five-second liveness heartbeat whenever
`_map_topic:=/visual_map`. Hector retains the original `/map` freshness check.

After reboot, if `/scan` has a publisher but no messages:

```bash
rosservice call /start_scan '{}'
```

The robot publishes `std_msgs/Float32` voltage on `/voltage`. The vendor alarm
cutoff is 9.8 V and the configured full-pack reference is 12.6 V. The dedicated
`battery_low_alarm` launch includes are disabled in both controller launch
variants; `/voltage` and the website's visual low-battery warning remain active.
Recoverable `.pre_room_mapper_alarm_disable_20261012` backups sit beside both
edited launch files.

Use `_reset_map:=false` only for deliberate continuation of a still-valid map.
A reboot or Hector restart creates a fresh in-memory map.

## Fault recovery

- `insufficient valid depth in upper band`: verify depth frame rate and valid
  coverage. A live publisher alone does not prove usable depth pixels.
- RGB publisher present but no frames: while autonomy is paused, press
  `RECOVER CAMERA` on the web interface, or run `./recover_rgb_camera.sh`, and
  verify `/camera/rgb/image_raw`. The recovery restarts only
  the RGB node and USB function while preserving depth, Hector, and the mapper.
  If it produces no frame, reboot the robot, then restore LiDAR, Hector, and
  the mapper; call `/start_scan` if needed.
- `SLAM LOST` or stationary pose drift: stop the mapper, reset/restart Hector,
  and start a fresh map. Do not continue routing on the invalid grid.
- TF timeout: verify
  `jethexa/base_link -> jethexa/body_link -> body_link -> laser_link` and do not
  create a second parent for `laser_link`.

## Files and validation

- `room_mapper.py`: small ROS composition root and detector lifecycle.
- `mapper_setup.py`: parameter loading, state construction, ROS wiring, and timers.
- `mapper_sensors.py`: RGB/depth/LiDAR ingestion, depth fusion, and SLAM pose handling.
- `mapper_objects.py`: capture, inference, semantic tracking, and object verification.
- `mapper_motion.py`: motion commands, safety gates, planning, and recovery.
- `mapper_web_control.py`: operator commands and runtime status snapshots.
- `mapper_constants.py`: shared controller-state names.
- `map_explore.py`: 10 cm planning grid, inflation, frontiers, point routes.
- `map_web.py`: dashboard, map transforms, manual/object/navigation APIs.
- `object_mapping.py`: YOLO decoding, TF projection, landmark tracking.
- `controller_status.py`: operator-facing motion diagnosis and stable status codes.
- `video_recording.py`: recording lifecycle, codec, storage, and worker isolation.
- `tools/`: offline diagnostics, validation, model preparation, and benchmarks.
- `tests/`: host and robot-native regression tests.
- `docs/`: historical plans, validation notes, and captured map images.
- `depth_mapping.py`: registered-depth projection for temporary planner cells.
- `lidar_mapping.py`: settled LiDAR occupied/free ray projection for fusion.
- `hex_map.launch`: Hector and required TF bridges.
- `visual_slam.launch`: experimental RTAB-Map RGB-D/LiDAR replacement for Hector.
- `RUN_SHEET.txt`: operator checklist.
- `HANDOFF.md`: current deployment state for the next maintainer.
- `DECISIONS.md`: chronological architecture and validation log.

The repository suite contains 294 tests and does not publish physical movement
during test execution. On a workstation without ROS, the import-only shim
runner exercises the same suite without creating a ROS node or hardware link:

```bash
python tools/host_test_runner.py
```

To repeat the target-native regression suite against the robot's ROS message
types and OpenCV build:

```bash
cd ~/room_mapper
python3 -m unittest discover -s tests -t . -v
```

All 204 tests pass through the host shim and natively on PT. The paused live
preview validation results are recorded in `HANDOFF.md` and `RUN_SHEET.txt`.
A drive-disabled,
map/depth-disabled mapper startup reported the preferred model on
`tensorrt_fp16`; a second startup with missing engine metadata automatically
reported the same model on `cpu`. The current production mapper was later
restarted explicitly on `tensorrt_fp16` and remains `AUTO PAUSED` with command
`stop`. After restoring the Astra depth stack, one full-stack stationary GPU
snapshot completed in 3.07 s with two tentative mapped detections. LiDAR,
Hector pose, RGB, native depth, and registered depth remained near 12, 12, 30,
30, and 30 Hz respectively in the post-inference sample. The deployed decoder
now vectorizes class selection and threshold filtering across all 8,400
Objects365 predictions. Three paused full-stack TensorRT restarts measured
1.12, 0.50, and 0.47 s (0.50 s median), versus 2.64-3.47 s immediately before
the change; post-change LiDAR, pose, RGB, native depth, and registered depth
remained near 12, 12, 30, 30, and 30 Hz. This is paused pipeline evidence, not
a detector-quality or motion validation. The preferred
Objects365 ONNX and retained YOLOv5n remain unchanged. The earlier
reliability deployment reduced worst-case synthetic registered-
depth projection from 0.347 s to 0.085 s mean on PT; successful live updates
add and clear temporary cells, although strict image-time TF lookup can report
transient misses between Hector updates. This deployment used no physical
movement; measured-object and supervised-motion validation remain separate and
pending.
