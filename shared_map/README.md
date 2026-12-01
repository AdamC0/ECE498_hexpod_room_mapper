# JetHexa shared-map sidecar

This directory is intentionally separate from both robots' original mapping
implementations. Each robot keeps its own ROS master, local `/map`, localization,
planner, and collision checks. The agent only reads `/map`, uploads compressed
occupancy evidence, and publishes the result on `/shared_map`. It has no motion
publishers and does not replace `/map`. Once alignment is accepted, its
validated local-map-to-shared-map matrix is included in `/shared_map/status`.
The safety-gated deployment does not alter either production TF tree.

The same coordinator provides a read-only dashboard at
`http://172.20.10.12:8765/`. Enter the token stored in
`shared_map/config/shared_token`; the browser keeps it only in session storage.
The dashboard displays fusion freshness, each robot's local revision and
alignment state, and a zoomable cached occupancy-grid preview. It has no
motion, goal, planner, reset, or map-editing controls. API and map-image
requests remain token authenticated.

Robot 1 (`172.20.10.12`) hosts the authenticated coordinator on TCP 8765. Both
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
20% and nice level 15. Grids upload only when changed and at most every 30
seconds. Registration and fusion run in a background worker, so HTTP status and
uploads do not wait for map matching. Failed automatic alignment is retried no
more than once every five minutes.

The agent publishes no TF. The accepted affine matrix stays in the status JSON
until a controlled alignment test demonstrates that adding a shared-frame TF is
safe for both existing trees.

Validation commands:

```bash
python3 -m unittest discover -s shared_map/tests -v
curl -H "X-Shared-Map-Token: $(cat shared_map/config/shared_token)" \
  http://127.0.0.1:8765/v1/status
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
