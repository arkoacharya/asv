"""asv_console_sim: the operator console against a simulated boat. No ROS needed.

    python3 -m asv_console.sim_main                 # from src/asv_console, or installed:
    ros2 run asv_console console_sim
    # then open http://localhost:8090

Runs anywhere Python 3 with numpy, OpenCV and PyYAML runs (a laptop on the shore, CI), with
the same views, verdicts, safety rules and mission flow as the boat. Use it to learn the
console, to rehearse the competition procedure, and to try a new panel or mission file.

Faults to practise on (also from the page: System > Simulator):
    --fault gnss_heading   heading NARROW_FLOAT (invalid, C-005)
    --fault clock          host clock 35 ms off (chrony without PPS)
    --fault camera         camera silent
"""
import argparse
import os
import signal
import sys
import threading
from typing import Any, Dict, List

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                      # src/asv_console (source) or site-packages


def _first_existing(*paths: str) -> str:
    for p in paths:
        if p and os.path.exists(p):
            return p
    return paths[0] if paths else ''


def share_dir(package: str) -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(package)
    except Exception:
        return ''


def web_dir() -> str:
    """The page: beside this module (source tree, symlink install), else the installed share."""
    return _first_existing(os.path.join(HERE, 'web', 'index.html'),
                           os.path.join(share_dir('asv_console'), 'web', 'index.html')).rsplit(os.sep, 1)[0]


def default_paths() -> Dict[str, Any]:
    """Source tree first (edits take effect without a build), then the installed share."""
    src_root = os.path.dirname(PKG)               # src/
    console_cfg = _first_existing(os.path.join(PKG, 'config'), os.path.join(share_dir('asv_console'), 'config'))
    bringup_cfg = _first_existing(os.path.join(src_root, 'asv_bringup', 'config'),
                                  os.path.join(share_dir('asv_bringup'), 'config'))
    trees = _first_existing(os.path.join(src_root, 'asv_mission', 'trees'),
                            os.path.join(share_dir('asv_mission'), 'trees'))
    return {'console_cfg': console_cfg, 'bringup_cfg': bringup_cfg, 'trees': trees}


def build_config(paths: Dict[str, Any], sim: bool) -> Dict[str, Any]:
    c = paths['console_cfg']
    b = paths['bringup_cfg']
    cfg = {
        'panels_file': os.path.join(c, 'panels.yaml'),
        'profiles_file': os.path.join(c, 'profiles.yaml'),
        'processes_file': os.path.join(c, 'processes_sim.yaml' if sim else 'processes.yaml'),
        'record_presets_file': os.path.join(c, 'record_presets.yaml'),
        'mission_dirs': [os.path.join(b, 'missions')],
        'course_dirs': [os.path.join(b, 'course')],
        'tree_dirs': [paths['trees']],
        'features_file': os.path.join(b, 'features.yaml'),
    }
    try:
        with open(os.path.join(c, 'console.yaml'), encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
        params = next(iter(raw.values())).get('ros__parameters', {}) if raw else {}
        for k, v in params.items():
            if k not in cfg and v not in ('', []):
                cfg[k] = v
    except (OSError, StopIteration, AttributeError):
        pass
    return cfg


def main(argv: List[str] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--data-dir', default='~/asv_data/console_sim')
    ap.add_argument('--course', default='', help='course file for the simulated world (default: sim_lake.yaml)')
    ap.add_argument('--fault', action='append', default=[], help='inject a fault at start')
    ap.add_argument('--competition', action='store_true', help='start in competition mode')
    args = ap.parse_args(argv)

    sys.path.insert(0, PKG)
    from asv_console.core.app import App
    from asv_console.core.server import ConsoleServer
    from asv_console.core.sim import SimBackend

    paths = default_paths()
    cfg = build_config(paths, sim=True)
    cfg.update(port=args.port, host=args.host, data_dir=args.data_dir,
               bag_dir=os.path.join(args.data_dir, 'bags'), video_dir=os.path.join(args.data_dir, 'videos'),
               vehicle_dir=os.path.join(args.data_dir, 'vehicle'),       # never the boat's own active mapping
               title='ASV console (simulator)',
               boat_name='ASV sim', competition_mode=args.competition)
    course = args.course or os.path.join(paths['bringup_cfg'], 'course', 'sim_lake.yaml')
    backend = SimBackend(course)
    for f in args.fault:
        backend.fault(f, True)
    app = App(cfg, backend, web_dir())
    server = ConsoleServer(app, web_dir(), args.host, args.port)
    app.start()
    server.start()
    print(f'operator console (simulator) on http://localhost:{server.port}', flush=True)
    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *a: done.set())
    signal.signal(signal.SIGTERM, lambda *a: done.set())
    done.wait()
    server.stop()
    app.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
