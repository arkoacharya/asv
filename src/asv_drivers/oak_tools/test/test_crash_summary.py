"""scripts/oak_crash_summary.py: crash dumps and launch logs -> what crashed, how long it ran."""
import io
import json
import os
import sys
import tarfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', '..', 'scripts'))

import oak_crash_summary as cs  # noqa: E402

DUMP = {"crashReports": [{"processor": 0, "crashedThreadId": 7,
                          "errorSource": "Internal error occured. Please report.",
                          "errorSourceInfo": {"assertContext": {"fileName": "/work/src/camera/ae.cpp",
                                                                "functionName": "setRegion", "line": 211},
                                              "trapContext": {"trapName": ""}, "errorId": 3},
                          "threadCallstack": [{"threadId": 3, "threadName": "xlink"},
                                              {"threadId": 7, "threadName": "isp_ctrl"}]}],
        "depthaiCommitHash": "abcdef0123456789", "deviceId": "194430100191645A00"}

# Lines from Apon's H.265 run on the Jetson, 2026-12-11 23:13 (E-018)
LOG = """[component_runner-2] [INFO] [1797009218.026631703] [oak]: Driver ready!
[component_runner-2] [2026-12-11 23:13:42.184] [depthai] [error] Communication exception - possible device error/misconfiguration. Original message 'Couldn't read data from stream: '__x_1_out' (X_LINK_ERROR)'
[component_runner-2] [2026-12-11 23:13:42.184] [depthai] [error] Communication exception - possible device error/misconfiguration. Original message 'Couldn't read data from stream: '__x_4_depth' (X_LINK_ERROR)'
[component_runner-2] [2026-12-11 23:13:50.069] [depthai] [error] Device with id 194430100191645A00 has crashed. Crash dump logs are stored in: /x.tar.gz - please report to developers.
[camera_monitor-3] [WARN] [1797009232.782194133] [oak_monitor]: oak: streams stale, restarting the driver (restart 1)
[component_runner-2] [INFO] [1797009253.609191856] [oak]: Driver ready!
""".splitlines()


def test_dump_summary(tmp_path):
    p = tmp_path / 'crash_dump_2026-12-11_23_13_50.tar.gz'
    data = json.dumps(DUMP).encode()
    with tarfile.open(p, 'w:gz') as t:
        info = tarfile.TarInfo('crash_dump.json')
        info.size = len(data)
        t.addfile(info, io.BytesIO(data))
    rows = cs.summarize_dump(str(p))
    assert rows[0]['where'] == '/work/src/camera/ae.cpp:211 setRegion'
    assert rows[0]['thread'] == 'isp_ctrl' and rows[0]['commit'].startswith('abcdef')
    assert cs.dump_time(str(p)) == '2026-12-11 23:13:50'
    (tmp_path / 'odd.json').write_text('{"something": 1}')
    assert cs.summarize_dump(str(tmp_path / 'odd.json'))[0]['unknown_layout'] == ['something']
    assert cs.report_dumps(str(tmp_path)) == 2


def test_log_timeline():
    a = cs.analyse_log(LOG)
    assert a['ready'] == 2 and a['link_errors'] == 1 and a['crashes'] == 1 and a['watchdog_restarts'] == 1
    # the timestamp formats differ (ROS epoch vs depthai local time); compare in the local zone
    import time as _t
    err = _t.mktime(_t.strptime('2026-12-11 23:13:42', '%Y-%m-%d %H:%M:%S')) + 0.184
    assert abs(a['uptimes_s'][0] - (err - 1797009218.03)) < 0.5
    assert a['uptimes_s'][1] is None and abs(a['outages_s'][0] - (1797009253.61 - err)) < 0.5
