# safety_mcu_bridge

Link to the safety microcontroller: e-stop chain state, battery, mode light, Jetson heartbeat.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 1 (link), 2 (used by supervisor) | T-106 | C++ | Drivers |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

The e-stop chain is **hardware** and cuts thruster power with the Jetson off or crashed. This
bridge only **reports** it (physical and wireless e-stop state, thruster power present) and
the battery (voltage, current), sends the Jetson heartbeat to the MCU, and sets the mode
light from the supervisor's mode. Firmware and the serial protocol: `firmware/safety_mcu/`.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `safety_mcu_bridge` | component `asv::SafetyMcuBridge` | Framed serial protocol with CRC; publishes state; heartbeat out; mode light in |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/safety/supervisor/mode` | asv_interfaces/SystemHealth | Sets the mode light |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/safety_mcu/state` | asv_interfaces/SafetyMcuState (new) | e-stops, thruster power, MCU uptime, link |
| `/battery` | sensor_msgs/BatteryState | Voltage, current |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray | `safety_mcu: link / estop / battery` |

## Parameters and config

- `port` (`/dev/asv/safety_mcu`), `heartbeat_hz`, battery thresholds (tagged values, C-007).
- Light colours/patterns: check against the final 2027 handbook (Q-002).

## Exit criteria

- [ ] Protocol unit tests (framing, CRC, resync) against a simulated MCU
- [ ] Each e-stop shows in `/safety_mcu/state` within 100 ms; link unplugged -> diagnostics ERROR within 1 s
- [ ] Battery voltage within 0.1 V of a multimeter

## Notes
- MCU choice and wiring are open: see `firmware/safety_mcu/README.md`.

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-106)
