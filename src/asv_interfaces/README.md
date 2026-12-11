# asv_interfaces

Every custom message, service and action of the stack.

| Status | Phase | Language |
| --- | --- | --- |
| implemented | 1+ | C++ / IDL |

Messages so far: `InertialStatus` (VN-200), `CameraStatus` + `StreamStatus` (OAK-D LR), `GnssHeading` + `GnssStatus` (UM982, T-103), `AutopilotStatus` (Pixhawk link, T-105), `MissionStatus` + `TaskStatus` and the action `RunMission` (the contract between the operator console, T-112, and the mission executive, T-701; C-017). New ones are added here, never in a feature package (conventions section 1); each skeleton README lists the messages it will need.

Full bring-up steps, topics, troubleshooting and design decisions: `docs/architecture/ARCHITECTURE.md (Custom interfaces)`.
Plan and status: `PROJECT_MEMORY.md`.
