"""Run from the source tree too: sibling packages' sources first on the path, own domain."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(os.path.dirname(HERE))
for pkg in ('asv_control', 'asv_guidance', 'asv_sim', 'asv_system', 'asv_common'):
    path = os.path.join(SRC, pkg)
    if path not in sys.path:
        sys.path.insert(0, path)
os.environ.setdefault('ROS_DOMAIN_ID', str(100 + os.getpid() % 100))
