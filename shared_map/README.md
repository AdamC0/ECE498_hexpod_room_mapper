# JetHexa shared-map sidecar

This directory is intentionally separate from both robots' original mapping
implementations. Each robot keeps its own ROS master, local `/map`, localization,
planner, and collision checks. The agent only reads `/map`, uploads compressed
occupancy evidence, and publishes the result on `/shared_map`. It has no motion
publishers and does not replace `/map`. Once alignment is accepted, its
validated local-map-to-shared-map matrix is included in `/shared_map/status`.
The safety-gated deployment does not alter either production TF tree.

The same coordinator provides a read-only dashboard at
`http://172.20.10.12:8765/`. The dashboard and map API are intentionally open
to devices that can reach TCP 8765; no login or shared token is required. It
displays fusion freshness, each robot's local revision and alignment state,
and a zoomable cached occupancy-grid preview. It has no motion, goal, planner,
reset, or map-editing controls.

Each agent also reads the robot base pose from its existing local TF tree and
uploads that pose every two seconds. After a robot's map alignment is accepted,
the coordinator transforms the pose into the shared frame and the dashboard
draws a labeled heading marker over the map. An unaligned robot gets no marker,
and a marker whose pose is more than 15 seconds old is visibly faded. This pose
path is display-only and publishes no TF or control command.

Robot 1 (`172.20.10.12`) hosts the coordinator on TCP 8765. Both
agents send only changed grids. Robot 1 is the global-frame anchor. Robot 2 is
included only after automatic overlap registration passes the configured score,
overlap, and ambiguity gates, or after a measured transform is entered in
`config/coordinator.yaml`. Unknown cells never count as free, and free evidence
cannot immediately erase occupied evidence.

The systemd units reference only the copied projects:

- `/home/hiwonder/room_mapper_shared`
- `/home/hiwonder/dashboard_shared`

The originals remain untouched. Loss of the coordinator or Wi-Fi only makes
`/shared_map` stale; the independent local stacks continue operating.

Resource controls intentionally protect the production stacks: agents are
capped at 5% of one CPU and run at nice level 10; the coordinator is capped at
20% and nice level 15. Grids upload only when changed and at most every five
seconds. Registration and fusion run in a background worker, so HTTP status and
uploads do not wait for map matching. Failed automatic alignment is retried no
more than once every five minutes.

Alignment runs in a separate worker from fusion. A slow or rejected Robot 2
registration therefore cannot delay Robot 1 anchor-map publication or later
changed-map updates. For read-only diagnostics, an individual compressed grid
is available from `/v1/robot_map?robot_id=<id>`; it is never used as a planner
or control endpoint.

The agent publishes no TF. The accepted affine matrix stays in the status JSON
until a controlled alignment test demonstrates that adding a shared-frame TF is
safe for both existing trees.

Validation commands:

```bash
python3 -m unittest discover -s shared_map/tests -v
curl http://127.0.0.1:8765/v1/status
rostopic echo -n 1 /shared_map/status
rostopic echo -n 1 /shared_map/info
```

Do not feed `/shared_map` into either planner until stationary overlap alignment,
map-reset, network-loss, and supervised motion tests have passed.

## What is deliberately not enabled

- `/shared_map` is not remapped onto `/map`.
- Neither planner subscribes to `/shared_map`.
- No shared frontier assignment is sent to either controller yet.
- The sidecars have no velocity, gait, navigation-goal, pause, resume, or map-
  reset interfaces.
- Automatic registration does not accept sparse or ambiguous geometry.

These restrictions keep both robots independently operational while the shared
map is validated as display-only evidence.
