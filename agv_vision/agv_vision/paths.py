"""Resolve resources in the source package and a normal colcon installation."""

import os
from pathlib import Path


def package_share():
    source = Path(__file__).resolve().parents[1]
    if (source / 'package.xml').is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('agv_vision'))


IS_JETSON = Path('/etc/nv_tegra_release').is_file()


def material_engine_path(source_dir=None):
    """同一份近距六色模型供单工位、预热和主流程使用。"""
    package = Path(__file__).resolve().parent
    if source_dir is not None and (Path(source_dir) / 'agv_vision/tasks').is_dir():
        package = Path(source_dir) / 'agv_vision'
    return str(package / 'tasks/data/close_range_finetune/best_close_range_v2.engine')


def yolo_model_path(source_dir=None):
    # NX 缺失引擎时由加载器明确报错，避免旧环境变量切回 CPU 或旧模型。
    if IS_JETSON:
        return material_engine_path(source_dir)
    root = Path(source_dir) if source_dir is not None else package_share()
    return os.environ.get('AGV_YOLO_MODEL') or str(root / 'models/best.onnx')


def obstacle_model_path(source_dir=None):
    """单类黑圆柱使用独立权重，NX 上优先用用户编译的同名引擎。"""
    root = Path(source_dir) if source_dir is not None else package_share()
    model = root / 'models/black_cylinder_yolo26n.onnx'
    engine = model.with_suffix('.engine')
    return str(engine if IS_JETSON and engine.is_file() else model)


def snapshot_dir():
    # Resolve lazily when saving; importing a task never writes into the package.
    return Path(os.environ.get('AGV_SNAPSHOT_DIR', '.')).expanduser().resolve()
