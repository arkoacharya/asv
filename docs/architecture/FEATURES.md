# Features: how a capability is built, registered, and run only when a task needs it

Decision D-022 (2026-12-21). Code: `src/asv_system`. Registry: `src/asv_bringup/config/features.yaml`.
Interfaces: `asv_interfaces` `FeatureState(Array)`, `Health`, `SystemHealth`, `Event`,
`AcquireFeatures` / `RenewLease` / `ReleaseFeatures`.

---

## 1. The idea in one paragraph

Every capability of the boat (a detector, the tracker, station keeping, the marina model) is a
**feature**: one or more ROS 2 managed (lifecycle) nodes, listed in one registry file with what
they need. A feature is **active only while a task holds a lease on it**, directly or through a
feature that needs it. A task (a skill run by the mission executive) asks the **feature
manager** for the features it needs; the manager activates them and their dependencies in
order, checks that each reports healthy, and returns a lease. The task renews the lease while
it works and releases it when it ends; the manager stops what nobody needs anymore. A feature
no task asks for never runs: no subscriptions, no timers, no CPU, nothing that can misbehave.

```text
   mission executive / skill                 feature manager (/system/feature_manager)
   ─────────────────────────                 ────────────────────────────────────────────
   use(['path_following','tracker'],  ──►   closure: localization, camera, detector_*,
       holder='pass_gates')                   camera_ranging, tracker, hold_fast, path_following
                                              budget check (GPU, CPU) ─ profile check (C-007)
                                              configure/activate in dependency order
                                              wait for Health OK from each node
                                     ◄──    lease 'pass_gates#7' (ttl 3 s)
   ... skill runs, client renews every 1 s ...
   leaves the block (done / failed / raised) ─► release; after linger_s: deactivate,
                                              dependants first; boot features stay up
```

## 2. Kinds of features

| Kind | `activation` | `managed` | Who starts the nodes | Examples |
| --- | --- | --- | --- | --- |
| Boot, plain | `boot` | `false` | its launch file; the manager only watches that the nodes run | the existing drivers (VN-200, UM982, OAK-D, Pixhawk link) |
| Boot, managed | `boot` | `true` | launch file starts them unconfigured; the manager configures and activates them at start and keeps them up | actuator gate, supervisor, localization, geofence |
| On demand | `on_demand` | `true` | launch file starts them unconfigured; the manager **configures them at start** (heavy setup done once: models loaded), **activates them only under a lease** | detectors, tracker, hold_fast, path_following, marina model, pump |

`unload_when_idle: true` (GPU-heavy features: segmentation, VLM) cleans the node up when idle,
freeing memory; it is configured when a lease asks, which costs its load time. Prefetch it
(section 5).

## 3. The lifecycle of an on-demand feature

```text
 launch ──► UNCONFIGURED ──configure (boot: setup())──► INACTIVE / IDLE ──activate (lease: start())──► ACTIVE
                ▲                                         ▲   │                                         │
                └──────── cleanup (unload_when_idle) ─────┘   └────────── deactivate (no lease + linger_s) ┘
```

States shown on `/system/features` and in `features status`:

| State | Meaning |
| --- | --- |
| UNAVAILABLE | may not run here: `planned`, `enabled: false`, or its status is below the profile's (boat needs bench-verified) |
| STOPPED | managed nodes unconfigured, or plain nodes not running |
| IDLE | configured, inactive: ready in milliseconds, using no CPU |
| STARTING / STOPPING | in transition |
| ACTIVE | running for someone (`holders` lists who) |
| FAILED | a node refused a transition, vanished, or reports FAILED; restarted up to `max_restarts` while needed |

## 4. Writing a feature node

Python (C++ base follows with the first C++ feature, control):

```python
from asv_system.ros.feature_node import FeatureNode, DEGRADED, OK

class BlobDetector(FeatureNode):
    def setup(self):                 # configure: once at boot (or when a lease asks, if unloaded)
        self.thresh = self.declare_parameter('threshold', 0.4).value
        self.pub = self.create_publisher(DetectionArray, '/perception/blobs', 10)

    def start(self):                 # activate: only when a task needs blobs
        self.active_subscription(Image, '/oak/rgb/image_rect', self.on_image, 1)
        self.active_timer(0.5, self.watch_input)

    def watch_input(self):
        if self.image_age() > 1.0:
            self.report(DEGRADED, 'no camera image for 1 s')
        else:
            self.report(OK, 'detecting')
```

The base class guarantees: entities made with `active_subscription` / `active_timer` exist
only while ACTIVE; health is OK on activation and published every second while active; a
hook that raises fails its transition with the exception text as the reason.

Every feature node, in any language, must:

1. be a lifecycle node named as in the registry (`/layer/node`, pitfall 21);
2. do heavy one-time work in configure, and nothing that consumes inputs or produces outputs
   until activate;
3. publish `asv_interfaces/Health` on `/system/health` on activation and at least every 1 s
   while active (the manager does not trust a node that stays silent);
4. stop all callbacks on deactivate (an idle feature is silent);
5. read inputs through a StreamCache with a max age and report DEGRADED or FAILED when they are
   stale (conventions section 7).

## 5. How a task uses features

Skills and their features are listed in the registry (`skills:`): `requires` are acquired in
one lease (all or nothing); each `optional` feature in its own best-effort lease, so a missing
optional one never stops the skill.

```python
features = FeatureClient(node, registry=load(default_registry()))

def execute(goal):                               # action server thread (multi-threaded executor)
    try:
        with features.use_skill('pass_gates', profile='boat') as lease:
            ring = 'ring_obstacles' in lease.active
            ...                                  # the skill's work; lease.lost says if it was lost
    except FeatureUnavailable as e:
        return fall_back_one_tier(str(e))        # F-23: retry or lower tier, never nothing
```

- **Prefetch:** the executive may acquire the next task's features a few seconds early as
  holder `executive:prefetch`, so the skill starts on features that are already ACTIVE.
- **Leases expire:** the client renews every ttl/3; a crashed holder stops renewing and its
  features stop after `lease_ttl_s + linger_s`.
- **Refusals name the reason:** "tracker: status planned is below bench-verified (profile
  boat)", "over budget with segmentation: gpu_mb 5200 > 5000", "/perception/blob_detector:
  activate refused". The executive logs it as an event and falls back.
- Never call `acquire` from a callback of a single-threaded executor: it waits for a response
  that the same thread would have to deliver.

## 6. Rules the manager enforces

| Rule | Why |
| --- | --- |
| Dependencies are activated first, stopped last; an `any_of` keeps the option already running | a consumer never starts without its input; diversity (two detectors) without double load |
| Profile `boat` activates only bench-verified or better (C-007 at run time) | a mission file cannot wake an unproven feature on the real boat |
| Resource budgets (GPU MB, CPU cores) are checked before activation | two GPU models that do not fit together are refused with a reason, not discovered as an out-of-memory crash on the water |
| `linger_s` before stopping | consecutive skills (gate -> channel) reuse a running tracker |
| Health must arrive after activation, FAILED triggers restarts (max_restarts) | a silent or failing feature is not trusted |
| Boot features are never stopped by a lease ending | safety, localization and drivers are always on |
| Every decision is an Event on `/system/events` | the post-run report and the console show what ran, for whom, and why |

The manager does not move the boat and is not a safety layer: motion features still pass
through the actuator gate and the supervisor (D-015).

## 7. Operating it

```bash
ros2 launch asv_bringup system.launch.py profile:=bench          # manager (also in boat/sim launch)
ros2 run asv_system features status                               # every feature: state, health, holders, reason
ros2 run asv_system features hold detector_classical              # hold a feature from a terminal (bench test)
ros2 run asv_system features skill pass_gates --profile boat      # what a skill needs and whether it can run
ros2 topic echo /system/events                                    # what happened and why
python3 -m asv_system.core.registry src/asv_bringup/config/features.yaml --profile boat   # no ROS
```

## 8. Adding a feature (checklist)

1. Add it to `features.yaml` with its plan ID, `status: planned`, the node names it will have,
   `requires`, and GUESS resources. CI validates the file (`tools/check_repo.py`).
2. Name it in the `skills:` that need it.
3. Build the nodes on `FeatureNode` (ROS-free core + thin node, conventions section 2).
4. Raise `status` as it climbs the ladder; profile `boat` uses it from `bench-verified`.
5. Measure its resources on the Jetson and replace the GUESS.

## 9. Alternatives considered (D-022)

| Option | For | Against | Verdict |
| --- | --- | --- | --- |
| Everything always running; skills just read topics | simplest; no activation latency | CPU/GPU contention on the Orin Nano (two models), heat (F-35), every node a live failure source all run long, estimators of other tasks publishing confusing outputs | rejected |
| Start and stop processes per task (`ros2 launch` on demand) | real isolation | seconds per start (TensorRT load, DDS discovery), respawn races (E-002), no idle state | rejected |
| An `enabled` parameter in each node | easy | no standard states, no dependency order, no proof a node obeyed, no visibility | rejected |
| **Lifecycle nodes + a lease-based manager (chosen)** | standard ROS 2 managed nodes (as Nav2's lifecycle manager); heavy setup once, activation in ms; dependency order; refcounted leases that expire; health-gated; one place that shows what runs and why | one more node; feature nodes must follow the contract | **chosen** |
| Behaviour tree activates nodes itself | no manager | every tree re-implements dependency order, sharing between tasks and expiry; nothing stops a feature if the tree crashes | rejected: the tree asks, the manager decides |
