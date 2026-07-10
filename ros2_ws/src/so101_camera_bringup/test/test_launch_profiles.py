import importlib.util
from pathlib import Path


def _load_launch_module():
    launch_path = Path(__file__).parents[1] / "launch" / "cameras.launch.py"
    spec = importlib.util.spec_from_file_location("cameras_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_expected_profiles_are_available():
    module = _load_launch_module()

    assert set(module.CAMERA_PROFILES) == {"alice"}


def test_camera_topics_use_alice_namespace_only():
    module = _load_launch_module()

    cameras = {camera["name"] for camera in module.CAMERA_PROFILES["alice"]["cameras"]}

    assert cameras == {"alice"}
