# asv_comms

Reporter (heartbeat + task reports to the organisers), shore-link bridge config.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 7 | T-704, T-705 | Python | Comms and logging |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Talks to the organisers' reporting system (protocol spec: Q-003) and the shore station.
Link problems never block autonomy.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `reporter` | node | Protocol adapter. **Heartbeat = latest-wins slot** (only the newest is sent); **reports = FIFO with receipts and dedupe** (resent until acknowledged, never duplicated) |
| `config/zenoh_bridge.json5` | config | `zenoh-bridge-ros2dds` allowlist: only listed topics cross the Wi-Fi link |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/mission/state, /world/*, /odometry/global` |  | Report content |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/comms/status` | asv_interfaces (TBD) | Link state, queue length, last receipt |

## Parameters and config
- Endpoint, team id: `asv_bringup/config/day/`.

## Exit criteria

- [ ] Replay of a mission produces the expected report sequence
- [ ] Link dropped and restored: no report lost, none duplicated

## Notes
_None._

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-704, T-705)
