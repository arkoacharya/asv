# asv_tools

Config check, ArduPilot param guard, preflight, system ID, log replay, dataset export.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 0+ (grows every phase) | T-006, T-202, T-305, T-411, T-509 | Python | Offline / pre-run |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

The engineering tools that keep the boat honest (rx26 rules, C-007).

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `check_config` | CLI | Validates every config file: declared parameters, tagged hull numbers; lists every GUESS |
| `param_guard` | CLI + node | Compares Pixhawk parameters with the ArduPilot baseline; blocks arming on mismatch (Phase 2) |
| `preflight` | CLI | Pre-run checklist: sensors fresh, clock synced, health OK, params match |
| `sysid` | CLI | Bollard, coast-down and step tests -> M and D (Phase 4) |
| `replay` | CLI | Log replay harness and metrics; fixtures under `test/fixtures` (Phase 3/5) |
| `dataset_export` | CLI | Frames from MCAP for labelling (Phase 5) |

## Interfaces (planned)

Subscribes:

_None yet._

Publishes:

_None yet._

## Parameters and config
_To be defined when implemented._

## Exit criteria

- [ ] Each tool has unit tests and is used in a documented procedure

## Notes
- Uses `asv_common.tagged` for hull numbers.

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-006, T-202, T-305, T-411, T-509)
