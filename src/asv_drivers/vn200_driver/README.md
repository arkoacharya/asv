# vn200_driver

VectorNav VN-200 driver: attitude (incl. its yaw, not trusted), rates, acceleration at 200 Hz;
magnetometer (compensated + raw) at 50 Hz; INS/GNSS cross-check; pressure, temperature; health.

| Status | Phase | Language |
| --- | --- | --- |
| sim-verified (hardware pending) | 1 | C++ (+ Python simulator) |

Component `asv::Vn200Driver`, bench tool `vn200_probe` (no ROS), simulator `tools/vn200_sim.py`. Lower-envelope timestamps, REP-103 frames, verified configuration (D-008).

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/vn200.md`.
Plan and status: `PROJECT_MEMORY.md`.
