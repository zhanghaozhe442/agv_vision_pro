"""Resolve resources in the source package and a normal colcon installation."""

import os
from pathlib import Path


def package_share():
    source = Path(__file__).resolve().parents[1]
    if (source / 'package.xml').is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('agv_vision'))


def yolo_model_path():
    return os.environ.get('AGV_YOLO_MODEL', str(package_share() / 'models/best.onnx'))


def snapshot_dir():
    # Resolve lazily when saving; importing a task never writes into the package.
    return Path(os.environ.get('AGV_SNAPSHOT_DIR', '.')).expanduser().resolve()
