from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from traffic_signal_recognizer.runtime_environment import default_python, overlay_environment


def test_adjacent_venv_and_overlay_without_global_environment_changes(tmp_path, monkeypatch):
    python = tmp_path/'src/yolo_detector/yolo_detector/.venv/bin/python'
    python.parent.mkdir(parents=True)
    python.touch()
    overlay = python.parent.parent/'ros_overlay/opt/ros/jazzy'
    site = overlay/f'lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages'
    site.mkdir(parents=True)
    monkeypatch.setenv('PYTHONPATH', '/existing/python')
    monkeypatch.setenv('LD_LIBRARY_PATH', '/existing/lib')
    assert default_python(str(tmp_path/'install/yolo_detector')) == str(python)
    assert default_python(str(tmp_path/'install')) == str(python)
    env = overlay_environment(str(python))
    assert env['PYTHONPATH'] == str(site)+':/existing/python'
    assert env['LD_LIBRARY_PATH'] == str(overlay/'lib')+':/existing/lib'
    import os
    assert os.environ['PYTHONPATH'] == '/existing/python'


def test_missing_adjacent_environment_uses_current_python(tmp_path):
    assert default_python(str(tmp_path/'install/yolo_detector')) == sys.executable
    assert overlay_environment(str(tmp_path/'missing/bin/python')) == {}


def test_launch_both_nodes_use_runtime_and_signal_gate(monkeypatch, tmp_path):
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    path = Path(__file__).resolve().parents[1]/'launch/traffic_signal_perception.launch.py'
    spec = importlib.util.spec_from_file_location('signal_runtime_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    captured = []
    monkeypatch.setattr(module, 'Node', lambda **kwargs: captured.append(kwargs))
    monkeypatch.setattr(module, 'overlay_environment', lambda _: {'PYTHONPATH': '/signal/overlay'})
    context = LaunchContext()
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            action.execute(context)
    assert len(captured) == 2
    for node in captured:
        assert node['prefix'][0].perform(context) == default_python(module.get_package_prefix('yolo_detector'))
        assert node['additional_env'] == {'PYTHONPATH': '/signal/overlay'}
    yolo = next(n for n in captured if n['package']=='yolo_detector')
    params = yolo['parameters'][0]
    assert params['enabled_topic'].perform(context) == '/recog_flag'
    assert params['start_enabled'] is False and params['enabled_value'] == 1
    assert params['native_resolution'] is True
    assert params['model_path'].perform(context).endswith('tc2026_best_yolov8.pt')
