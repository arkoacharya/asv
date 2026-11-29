# Missions

One YAML file per mission the operator console can run (`asv_console`, Missions view). The
console validates the file, renders its parameters as controls, runs the preflight, and sends
the mission executive (T-701) one `RunMission` goal with everything resolved. Adding a
mission or a mission parameter is an edit here: no code changes, no rebuild with
`--symlink-install` (a new file needs one `colcon build`).

```yaml
mission:
  id: run_b_speed            # = the file name
  title: "Run B: speed run (Task 3)"
  kind: competition          # competition | practice | test | bench
  description: >
    One paragraph: what the run does and how it falls back.
  tree: run_b.xml            # behaviour tree in asv_mission/trees/ (BehaviorTree.CPP v4, D-014)
  course: sim_lake.yaml      # in asv_bringup/config/course/: geofence and task hints
  budget_s: 240              # time the run may take (time-budget manager, T-702)
  sequence: [B1 look, B2 plan, ...]   # phases, for the console's timeline
  tasks:                     # what is attempted and at which tier (qualification and scoring)
    - {id: T3, name: Emergency response sprint, tier: disruptive, skill: SpeedLoop}
  requires: [estop, gnss, heading, imu, camera, time]   # status tiles that must be green
  checklist:                 # ticked by the operator before every run
    - Wireless e-stop tested
  params:                    # blackboard inputs the operator may change for one run
    cruise_speed_mps: {type: double, default: 1.6, min: 0.5, max: 2.5, step: 0.1, unit: m/s,
                       group: Speed, description: Speed on the straights}
    commit_m: {type: double, default: 7.0, min: 4, max: 12, unit: m, description: ...}
    unknown_colour: {type: choice, choices: [cw, ccw, more_water], default: more_water}
  record: {auto: true, preset: full}   # record while RUNNING (presets: asv_console/config/record_presets.yaml)
```

Types: `double`, `integer`, `bool`, `string`, `choice`. Ranges are enforced by the console
before anything is sent; the executive checks again. `requires` names the console's status
tiles: estop, autopilot, gate, gnss, heading, imu, camera, time, loc, mission, rec, battery,
jetson. A failing requirement blocks the start in competition mode; in practice mode the
operator may start anyway with a written reason, which goes into the run file and the audit
log.

Missions here follow `claude/mission-plan.md` (Runs A, B, C and the semi-final composition)
plus test missions for Phases 4 and 6 (station keeping, square path, shadow dry run).
