# Shared-map deployment

The original robot projects remain in place and are not edited:

- Robot 1: `/home/hiwonder/room_mapper`
- Robot 2: `/home/hiwonder/dashboard`

The integration is deployed only into full copies:

- Robot 1: `/home/hiwonder/room_mapper_shared/shared_map`
- Robot 2: `/home/hiwonder/dashboard_shared/shared_map`

Robot 1 hosts the coordinator at `172.20.10.12:8765`. Both robots run a
read-only ROS agent that subscribes to the local `/map`, uploads compressed
revisions, publishes `/shared_map` and `/shared_map/status`, and broadcasts a
validated `shared_map -> map` transform. No component publishes motion, goals,
or safety state, and `/map` is never replaced.

The Wi-Fi profiles, addresses, usernames, and passwords are outside this
integration and must not be changed. The shared-map token is generated on the
robots, mode 600, and is not stored in Git.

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
