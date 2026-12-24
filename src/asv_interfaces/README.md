# asv_interfaces

Every custom message, service and action of the stack.

| Status | Phase | Language |
| --- | --- | --- |
| implemented | 1+ | C++ / IDL |

Messages so far: `InertialStatus` (VN-200), `CameraStatus` + `StreamStatus` (OAK-D LR), `GnssHeading` + `GnssStatus` (UM982, T-103), `AutopilotStatus` (Pixhawk link, T-105), `MissionStatus` + `TaskStatus` and the action `RunMission` (the contract between the operator console, T-112, and the mission executive, T-701; C-017).

**v1 contracts (T-008, 2026-12-21).** System: `FeatureState`, `FeatureStateArray`, `Health`,
`SystemHealth`, `Event`, and the services `AcquireFeatures`, `RenewLease`, `ReleaseFeatures`
(the feature framework, D-022, `docs/architecture/FEATURES.md`). Layers: `Reference` (guidance
-> control, odom frame, heading and wave-filter modes), `ControlStatus`, `TrackedObject` and
`TrackedObjectArray` (tracker, odom frame, class belief, light state).

**Hold and path (F-01, F-41, branch `feat/F-01-hold-heading-lock`, 2026-12-24).** `ControlCommand`
(controller -> gate: normalized surge/sway/yaw in our signs, sway left +, yaw CCW +; only
`asv_control/core/omnix.py` converts to ArduPilot's, C-021), `GuidanceStatus` (with the hold
point `target`, the held axes, heading error, excursions and time outside: T-413), actions
`HoldPosition` (independent `hold_position` / `hold_heading`) and `FollowPath`; `Reference` gains
`position_mode` (HOLD / TRACK / FREE) and `HEADING_LOCKED`; `ControlStatus` gains lock, observer
and shadow fields. Rule: once on `main`,
fields are only added, never renamed or retyped; a breaking change is a new message with a new
name. Still to define with their features: detections, gates, channel, marina, skill actions,
`SetDatum`. New ones are added here, never in a feature package (conventions section 1); each skeleton README lists the messages it will need.

Full bring-up steps, topics, troubleshooting and design decisions: `docs/architecture/ARCHITECTURE.md (Custom interfaces)`.
Plan and status: `PROJECT_MEMORY.md`.
