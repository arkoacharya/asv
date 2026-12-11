from asv_viewer.core import transport as t

URI = {'CYCLONEDDS_URI': 'file:///etc/asv/cyclonedds.xml'}
BIG, UBUNTU_DEFAULT = 32 * 1024 * 1024, 212992


def test_cyclone_set_up_is_quiet():
    assert t.raw_image_warning('rmw_cyclonedds_cpp', URI, BIG) == ''
    assert t.raw_image_warning('rmw_cyclonedds_cpp', URI, None) == ''     # limit unreadable: no claim


def test_fast_dds_warns_whatever_the_buffers():
    w = t.raw_image_warning('rmw_fastrtps_cpp', URI, BIG)
    assert 'Fast DDS' in w and 'setup_dds_host.sh' in w
    assert 'Fast DDS' in t.raw_image_warning('rmw_fastrtps_dynamic_cpp', {}, None)


def test_cyclone_with_small_os_limit_says_the_numbers():
    w = t.raw_image_warning('rmw_cyclonedds_cpp', URI, UBUNTU_DEFAULT)
    assert '208 KB' in w and '16 MB' in w and 'setup_dds_host.sh' in w


def test_cyclone_without_config():
    w = t.raw_image_warning('rmw_cyclonedds_cpp', {}, BIG)
    assert 'CYCLONEDDS_URI' in w
    assert t.raw_image_warning('rmw_cyclonedds_cpp', {'CYCLONEDDS_URI': ''}, BIG) != ''


def test_other_middleware_no_claim():
    assert t.raw_image_warning('rmw_zenoh_cpp', {}, UBUNTU_DEFAULT) == ''
    assert t.raw_image_warning('', {}, None) == ''


def test_read_rmem_max(tmp_path):
    f = tmp_path / 'rmem'
    f.write_text('33554432\n')
    assert t.read_rmem_max(str(f)) == BIG
    assert t.read_rmem_max(str(tmp_path / 'missing')) is None
    f.write_text('junk')
    assert t.read_rmem_max(str(f)) is None
