import re

from robot_console.map_bag_record import record_command


def test_recording_disables_compression():
    cmd = record_command('/tmp/bag', 1024)
    assert cmd[cmd.index('--compression-mode') + 1] == 'none'


def test_exclusion_matches_only_the_configured_topics():
    cmd = record_command('/tmp/bag with spaces', 1024)
    pattern = cmd[cmd.index('--exclude-regex')+1]
    assert re.search(pattern, '/Laser_map')
    assert re.search(pattern, '/Laser_map_record')
    assert not re.search(pattern, '/Laser_map_other')
    assert re.search(pattern, '/sensor_viewer')
    assert re.search(pattern, '/sensor_viewer_record')
    assert not re.search(pattern, '/sensor_viewer_other')
    assert re.search(pattern, '/cloud_registered')
    assert not re.search(pattern, '/cloud_registered_body')
    assert re.search(pattern, '/obstacle/layer_view')
    assert re.search(pattern, '/obstacle/layer_observation')
    assert not re.search(pattern, '/obstacle/layers')
    assert not re.search(pattern, '/obstacle/layer_view_other')
    assert not re.search(pattern, '/usb_cam/image_raw')
    assert '--all-topics' in cmd
    assert cmd[cmd.index('--output')+1] == '/tmp/bag with spaces'
