# Shared-map deployment

The original robot projects remain in place and are not edited:

- Robot 1: `/home/hiwonder/room_mapper`
- Robot 2: `/home/hiwonder/dashboard`

The integration is deployed only into full copies:

- Robot 1: `/home/hiwonder/room_mapper_shared/shared_map`
- Robot 2: `/home/hiwonder/dashboard_shared/shared_map`

Robot 1 hosts the coordinator at `172.20.10.12:8765`. Both robots run a
read-only ROS agent that subscribes to the local `/map`, uploads compressed
revisions, and publishes `/shared_map` and `/shared_map/status`. Validated
alignment matrices are carried in the status message without changing either
production TF tree. No component publishes motion, goals, or safety state, and
`/map` is never replaced.

The coordinator also serves a read-only shared-map dashboard at
`http://172.20.10.12:8765/`. The dashboard and map API intentionally require no
login or shared token and are available to devices that can reach TCP 8765. It
exposes no motion or planner controls. It reports input freshness and alignment
state so an excluded `unaligned` map cannot be mistaken for fused evidence.

The dashboard overlays a labeled heading marker for each robot whose local TF
pose is available and whose map has an accepted shared-frame transform. Agents
upload poses every two seconds; the coordinator performs the same validated
local-to-shared transform used for map fusion. Unaligned robots are not drawn,
and poses older than 15 seconds are faded. Pose sharing remains display-only:
it publishes no TF, velocity, goal, or planner input.

The Wi-Fi profiles, addresses, usernames, and passwords are outside this
integration and must not be changed.

## Services

Robot 1:

```bash
sudo systemctl status shared-map-coordinator shared-map-agent-robot1
```

Robot 2:

```bash
sudo systemctl status shared-map-agent-robot2
```

## Safety gate

`/shared_map` is display and coordination evidence only. It must not be wired
to either planner until controlled stationary overlap, reset, stale-map,
network-partition, load, and directly supervised motion validation pass.

## Deployed state — 2026-11-30

The integration is committed on branch `shared-map-integration`. The original
local repository remains on clean `main`, and neither original robot project
contains the integration files.

The first live prototype correctly delivered a synthetic fused map and a
validated transform to both independent ROS masters, but synchronous matching
consumed too much CPU under the production stacks. That version was stopped.
The deployed revision moves registration/fusion to a background worker, limits
unchanged-map transmission, polls metadata before downloading a full grid, and
adds systemd protection:

- coordinator: nice 15, maximum 20% of one CPU;
- each agent: nice 10, maximum 5% of one CPU;
- changed-map upload: at most once per five seconds;
- failed alignment retry: at most once per five minutes.

Alignment runs separately from fusion, so an expensive or rejected
registration cannot delay anchor-map publication. The coordinator also exposes
each compressed input grid through the read-only `/v1/robot_map` diagnostic
endpoint for alignment analysis.

Eight shared-map tests pass on the workstation and natively on both robots.
They cover protocol integrity,
signed occupancy values, conservative fusion, automatic overlap alignment,
insufficient-geometry rejection, nonblocking uploads, absence of motion
interfaces, and separation of `/map` from `/shared_map`. The existing 310-test
room-mapper host suite also passes.

The corrected services use direct Python startup with fixed ROS paths and are
enabled on both robots. A live read-only sample with both production mapping
stacks active measured approximately 3.7% CPU for the coordinator, 2.8% for
Robot 1's agent, and 1.4% for Robot 2's agent. The coordinator reported shared
revision 10 and fresh revisions from both robots. Robot 2 remained `unaligned`
because its current map did not meet the overlap-confidence gate; its cells
were therefore excluded rather than guessed into the anchor map.

ROS node inspection on each robot showed only `/shared_map`,
`/shared_map/status`, and `/rosout` publications, with `/map` as the sole
subscription. No motion was commanded by the shared layer. During the final
passive audit, Robot 1's original controller independently reported active
translation and Robot 2's original dashboard independently reported RTAB-Map
mapping. Those were external production-controller states, not shared-layer
commands or physical-motion validation.

Both robots remained on SSID `Iphone` at their existing addresses. No Wi-Fi
profile, IP address, username, or password was changed. Controlled real-map
overlap alignment, reset/reconnection behavior, and directly supervised motion
remain validation gates before the shared map may influence planning.

A later read-only sample with both original mapping stacks confirmed shared
revision 14 from Robot 1 local revision 7 and Robot 2 local revision 5. Both
agents published the same 513 x 513, 0.05 m anchor grid. Robot 2 still did not
pass the overlap gate and remained excluded as `unaligned`. At that sample the
coordinator/Robot 1 agent/Robot 2 agent used approximately 2.9%/2.4%/0.8% CPU.
Robot 1's original controller was `AUTO PAUSED` with `Command: stop`; Robot 2's
original RTAB-Map mapping session was active. No shared-layer motion command was
available or issued.

The read-only web dashboard was deployed at commit `1f71db7`. Eleven
shared-map tests pass on the workstation and natively on both robots, including
the public dashboard shell, status/map endpoints, PNG rendering, and absence
of web motion interfaces. The existing 310-test host-shim suite also passes.
After restarting only the three shared-map services, the page and PNG endpoint
returned HTTP 200. Both ROS masters received the
same 513 x 513, 0.05 m `/shared_map`, while the original Robot 1 mapper and
Robot 2 RTAB-Map processes remained running.

That fresh session automatically accepted Robot 2 with score 0.765 and 1,287
overlap cells, producing shared revision 1. This is algorithmic overlap
evidence only, not a measured physical-frame validation. The shared grid
therefore remains display-only and must not feed either planner until the
controlled validation gates above pass. No motion was commanded during this
deployment.

## Rollback

The shared layer can be removed from runtime without touching either mapper:

Robot 1:

```bash
sudo systemctl disable --now shared-map-agent-robot1 shared-map-coordinator
```

Robot 2:

```bash
sudo systemctl disable --now shared-map-agent-robot2
```

This leaves both copied directories and both original projects intact.
