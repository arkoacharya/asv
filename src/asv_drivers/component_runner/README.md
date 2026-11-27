# component_runner

Runs one ROS 2 component per process on a multi-threaded executor; respawn-safe.

| Status | Phase | Language |
| --- | --- | --- |
| sim-verified | 1 | C++ |

Exists because a generic component container comes back empty after a respawn (E-002). Used for the Luxonis OAK driver; use it for any vendor component that must survive a crash.

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/oak_d_lr.md (Recovery)`.
Plan and status: `PROJECT_MEMORY.md`.
