"""Can this process receive full-size raw camera frames over ROS without losing most of them?

A 1920x1200 bgr8 frame is 6.9 MB. DDS sends it as hundreds of UDP fragments; with the
camera's best-effort QoS, one fragment lost means the whole frame is lost. Measured in the
sandbox, normal user, 30 Hz publisher, plain rclpy subscriber (T-110, 2026-12-11):

    Fast DDS, defaults                                     3-7 of 30 frames/s
    Cyclone DDS, defaults, OS limit 208 KB (Ubuntu)        1.8
    Cyclone + repo config, OS limit still 208 KB           0.5
    Cyclone + repo config + OS limit 32 MB                 30.1  (all)

So both the OS limit (net.core.rmem_max) and the Cyclone config are needed;
scripts/setup_dds_host.sh sets both. This module only reports; it changes nothing.
"""
from typing import Mapping, Optional

NEED_RMEM_BYTES = 16 * 1024 * 1024      # >= 2 full frames of headroom; the setup script sets 32 MB
FIX = 'Fix once: sudo ./scripts/setup_dds_host.sh, open a new terminal, restart the camera and the viewer.'


def read_rmem_max(path: str = '/proc/sys/net/core/rmem_max') -> Optional[int]:
    try:
        with open(path) as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


def raw_image_warning(rmw: str, env: Mapping[str, str], rmem_max: Optional[int]) -> str:
    """'' when the setup is right (or unknown), else one sentence for the operator."""
    rmw = (rmw or '').lower()
    if 'fastrtps' in rmw or 'fastdds' in rmw:
        return ('ROS 2 is using Fast DDS here, which delivered only 3-7 of 30 full-size raw frames per '
                'second in tests, so the feed and the MP4 miss frames. ' + FIX)
    if 'cyclonedds' not in rmw:
        return ''                        # zenoh or another middleware: no measurement, no claim
    if rmem_max is not None and rmem_max < NEED_RMEM_BYTES:
        return ('The OS socket buffer limit is %d KB; Cyclone DDS needs at least %d MB for full-size raw '
                'frames (tested: 1.8 of 30 frames/s without it). %s'
                % (rmem_max // 1024, NEED_RMEM_BYTES // (1024 * 1024), FIX))
    if not env.get('CYCLONEDDS_URI'):
        return ('Cyclone DDS runs without the repo buffer config (CYCLONEDDS_URI is not set), so large raw '
                'frames are lost. ' + FIX)
    return ''
