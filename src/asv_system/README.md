# asv_system

The feature manager: every capability runs only while a task holds a lease on it (D-022); plus
the `FeatureNode` base class, health reporting and the event log that every layer uses.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| sim-verified (unit + in-process ROS integration) | 0 | T-009, T-010, T-011 | Python | System (own process, respawn) |

## Purpose

About 40 features are planned (`docs/architecture/FEATURES.md`, registry
`asv_bringup/config/features.yaml`). Running them all at once would overload the Orin Nano and
leave many live failure sources nobody is using. Here a task asks for what it needs, the
manager activates exactly that (dependencies first, health-checked, within budgets), and stops
it when the task is done. Full design, rules and alternatives: `docs/architecture/FEATURES.md`.

## Nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `core/registry.py` | core module | Loads and validates the registry; dependency closure (`any_of`), profiles (boat/bench/sim, C-007), budgets, skill needs. `python3 -m asv_system.core.registry FILE` validates without ROS |
| `core/manager.py` | core module | `FeatureManagerCore`: leases (ttl, renew, release, expiry), boot and preload, dependency-ordered activation, health gate, linger, restarts, snapshot. ROS-free, driven by a `Driver` |
| `feature_manager` | node (`/system/feature_manager`) | Wraps the core: services, `/system/features`, events, health input |
| `ros/lifecycle_driver.py` | module | The core's `Driver` over `get_state` / `change_state` services and the ROS graph |
| `ros/feature_node.py` | base class | `FeatureNode`: setup/start/stop/teardown hooks, `active_subscription` / `active_timer` (exist only while ACTIVE), `report()` health, `events` |
| `ros/feature_client.py` | library | `FeatureClient.use([...], holder)` / `use_skill(name)`: context managers that acquire, renew in the background and release |
| `ros/events.py` | library | `EventLog`: one call per decision, to `/system/events` and the node's log |
| `features` | CLI | `status`, `hold NAME...`, `skill NAME` |
| `demo_feature` | node | A sensor and a consumer feature for the demo and the integration test |

## Interfaces

Services (all `asv_interfaces/srv`): `/system/features/acquire` (`AcquireFeatures`),
`/system/features/renew` (`RenewLease`), `/system/features/release` (`ReleaseFeatures`).

| Topic | Type | QoS | Notes |
| --- | --- | --- | --- |
| `/system/features` | `FeatureStateArray` | reliable, transient local, depth 1 | on change and at 1 Hz |
| `/system/health` | `Health` | reliable, depth 50 | from every FeatureNode; input of the manager and the supervisor |
| `/system/events` | `Event` | reliable, transient local, depth 200 | manager and every node using `EventLog` |

## Parameters and config

`config/feature_manager.yaml`: `registry_file` ("" = asv_bringup's), `profile` (`boat` |
`bench` | `sim`; default bench), `tick_hz` 4, `publish_hz` 1. Registry defaults:
`activate_timeout_s` 5, `linger_s` 3, `lease_ttl_s` 3, `max_restarts` 2; budgets GPU 5000 MB,
CPU 5 cores (GUESS until measured on the Jetson).

## Bring-up

1. `colcon build --packages-select asv_interfaces asv_system asv_bringup && source install/setup.bash`
2. `ros2 launch asv_bringup system.launch.py profile:=sim demo:=true`
   Exit check: the log says `[system.booted] boot done`.
3. `ros2 run asv_system features status`
   Exit check: `demo_sensor` and `demo_consumer` are IDLE; drivers not started show FAILED
   "... not running".
4. `ros2 run asv_system features hold demo_consumer` in a second terminal.
   Exit check: both demo features ACTIVE with holder `cli#N`; `ros2 topic hz /demo/value`
   about 10 Hz.
5. Ctrl+C the hold. Exit check: within ~3 s both are IDLE again and `/demo/value` stops.

## Exit criteria

- [x] Core: 22 unit tests (dependency order, any_of preference, linger, expiry, profiles, budgets, refusals, restarts, registry validation, the repo registry)
- [x] ROS: 4 integration tests with real lifecycle nodes (idle means silent, lease renew, expiry of a crashed holder, refusal reasons, a plain node vanishing); 5 runs in a row pass
- [ ] Jetson: steps 2-5 above; activation latency of a configured feature measured (< 50 ms expected)
- [ ] First real feature (actuator gate or a detector) built on `FeatureNode`

## Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| `features status`: "no message on /system/features" | Manager not running, or a different `ROS_DOMAIN_ID` / RMW (D-016: Cyclone everywhere). |
| A feature stays UNAVAILABLE | Its `reason` says: planned, disabled, or below the profile (boat needs bench-verified). |
| Acquire refused "X is not running" | The node is not launched. Feature nodes start (unconfigured) from their layer's launch file. |
| Acquire refused "no health report" | The node is not a `FeatureNode` or does not publish `/system/health` after activation (contract in FEATURES.md section 4). |
| Features stop while a task still runs | The task stopped renewing (blocked executor). Run skills with a multi-threaded executor; `lease.lost` tells the task. |
| Acquire hangs then times out | Called from a single-threaded executor's callback (it waits for its own thread). |

## Design decisions

- **Leases with a time to live, not "start/stop" calls.** A stop call is never sent by a skill
  that crashed; a lease that is not renewed ends by itself. Refcounting falls out: a feature
  runs while any lease's closure contains it. Alternative "start/stop with a counter" leaks on
  every crash.
- **Configure at boot, activate on demand.** Heavy setup (models, sockets) happens once at
  start, so activation takes milliseconds and a task never waits seconds for a detector.
  `unload_when_idle` exists for GPU memory that cannot stay reserved.
- **Health-gated activation.** "Activated" is the node's claim; a health report is evidence. A
  node that never reports is refused rather than trusted.
- **Profiles in the manager.** C-007's proven-only rule used to live only in `boat.launch.py`;
  feature nodes are now launched idle, so the rule must hold where activation happens.
- **Python for the manager.** It is not on the control path (transitions are rare, latency in
  ms is fine) and the ROS-free core is easy to test. Feature nodes on the control path are C++.
- Alternatives for the overall design: `docs/architecture/FEATURES.md` section 9.

## Links

- Design: `docs/architecture/FEATURES.md`
- Registry: `src/asv_bringup/config/features.yaml`
- Plan, decisions and status: `PROJECT_MEMORY.md` (D-022, T-009..T-011)
