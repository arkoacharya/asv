"""devices.holders against a fake /proc tree and a real open file."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pixhawk_tools import devices  # noqa: E402


def fake_proc(tmp_path, pid, name, cmdline, target):
    d = tmp_path / 'proc' / str(pid)
    (d / 'fd').mkdir(parents=True)
    (d / 'comm').write_text(name + '\n')
    (d / 'cmdline').write_bytes(cmdline.replace(' ', '\x00').encode())
    os.symlink(target, d / 'fd' / '3')


def test_holders_follow_the_udev_symlink(tmp_path):
    dev = tmp_path / 'ttyACM0'
    dev.write_text('')
    link = tmp_path / 'pixhawk'
    os.symlink(dev, link)
    fake_proc(tmp_path, 100, 'mavros_node', '/opt/ros/jazzy/lib/mavros/mavros_node --ros-args', str(dev))
    fake_proc(tmp_path, 200, 'bash', 'bash', str(tmp_path / 'other'))
    h = devices.holders(str(link), proc=str(tmp_path / 'proc'), skip_pid=-1)
    assert [x.pid for x in h] == [100] and h[0].is_mavros
    fake_proc(tmp_path, 300, 'python3', 'python3 my_tool.py', str(dev))
    h = devices.holders(str(link), proc=str(tmp_path / 'proc'), skip_pid=-1)
    assert sorted(x.pid for x in h) == [100, 300] and not all(x.is_mavros for x in h)


def test_missing_device_has_no_holders(tmp_path):
    assert devices.holders(str(tmp_path / 'nothing')) == []
    assert devices.resolve(str(tmp_path / 'nothing')) is None


def test_real_open_file_is_seen(tmp_path):
    f = tmp_path / 'dev'
    f.write_text('')
    with open(f) as fh:  # noqa: F841 (held open on purpose)
        h = devices.holders(str(f), skip_pid=-1)
        assert any(x.pid == os.getpid() for x in h)
