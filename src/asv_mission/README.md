# asv_mission

Behaviour-tree executive, tier trees, run-start gate, time-budget manager.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 7 | T-701..T-703 | C++ (BehaviorTree.CPP v4) | Mission |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Runs the competition: which task, in which order, when to give up. BehaviorTree.CPP v4 with
Groot2 for live monitoring (D-014).

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `mission_executive` | node | Loads `trees/*.xml`; custom BT nodes wrap the skill actions |
| `tier trees` | XML | Task order by points and risk; lower tiers skipped when time runs out |
| `run-start gate` | BT node | Starts only with health OK and the operator start |
| `TaskAttempt heartbeat` | BT node | Publishes which task is being attempted |
| `time_budget_manager` | component | Deadlines per task; abandons a task in time to finish the run |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/safety/supervisor/mode` | asv_interfaces/SystemHealth |  |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/mission/status` | asv_interfaces/MissionStatus | 2 Hz: state, task, BT node, elapsed vs budget, task states (was `/mission/state`, C-017) |

Serves (the contract with the operator console, C-017; the console resolves the mission file):

| Name | Type | Notes |
| --- | --- | --- |
| `/mission/run` | action asv_interfaces/RunMission | One run; feedback = MissionStatus; cancel = abort -> SafeHold |
| `/mission/abort` | std_srvs/Trigger | Abort a run started by someone else (no goal handle) |
| `/mission/release_run_start` | std_srvs/Trigger | Bench release of a goal held in WAITING_RUN_START |

## Parameters and config
- Task queue and run length from `asv_bringup/config/day/`.
- Mission files (`asv_bringup/config/missions/*.yaml`) name a tree in `trees/` and typed
  blackboard parameters; the console sends their values as `param_names` / `param_values`.
  Trees named there so far: `run_a.xml`, `run_b.xml`, `run_c.xml`, `semis.xml`,
  `station_keep.xml`, `square_path.xml`.

## Exit criteria

- [ ] Full timed mock runs with randomized layouts, in simulation then on water

## Notes
_None._

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-701..T-703)
