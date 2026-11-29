# asv_description

URDF/xacro of the boat; sensor mountings come from `asv_bringup/config/boat/extrinsics.yaml`.

| Status | Phase | Language |
| --- | --- | --- |
| implemented | 1 | xacro |

`asv.urdf.xacro`: hull box, `vn200_link`, `vn200_gnss` (VN-200 antenna), UM982 antennas `gnss_main` (ANT1) / `gnss_aux` (ANT2) when the extrinsics list them (T-103, C-016), OAK-D LR via `oak_d_lr.urdf.xacro`. The URDF owns every sensor frame; drivers publish no static TF. To add: Mid-360 upside down (T-104, C-004).

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/vn200.md, docs/sensors/oak_d_lr.md`.
Plan and status: `PROJECT_MEMORY.md`.
