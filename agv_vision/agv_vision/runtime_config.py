"""统一运行参数加载器：所有节点、launch 与独立脚本共用 config/agv_runtime.yaml。"""

import math
from pathlib import Path
import yaml


_FALLBACK_CONFIG = {
    'camera': {
        'main_camera_res': 1920,
        'roi_reference_res': 640,
        'intrinsics': {},
    },
    'ring_shift': {
        'process_3_to_1_dy_mm': -300.0,
        'storage_3_to_1_dx_mm': -300.0,
        'shift_ratio': 0.7,
        'shift_time_ds': 0,
        'shift_speed_mm_s': 500.0,
        'shift_equal_spacing_confirmed': True,
        'shift_missing_frames': 10,
        'shift_missing_sec': 1.0,
    },
    'ring_vision': {
        'ring_digit_backend': 'cnn',
        'ring_digit_model_dir': '',
        'ring_confirm_readings': 3,
        'ring_change_readings': 5,
        'ring_cache_sec': 3.0,
        'ring_digit_interval_sec': 0.1,
    },
    'startup_gate': {
        'require_screen_start': True,
        'require_mcu_heartbeat': False,
        'mcu_heartbeat_timeout_sec': 2.0,
        'mcu_ready_confirm_count': 3,
    },
    'task': {
        'task_code': '412+321+214+312',
        'tested_stack_roi': [0, 0, 640, 480],
        'tested_action_timeout_sec': 0.0,
        'nav_timeout_sec': 0.0,
        'qr_scan_timeout_sec': 6.0,
        'qr_min_consecutive': 2,
        'qr_search_step_mm': 50,
        'qr_search_max': 10,
    },
    'ring_place_grab': {
        'DEADZONE': [10.0, 10.0],
    },
    'turntable_vision': {
        'MAXSIZE': 3.0,
        'roi': [0, 96, 640, 384],
    },
    'detection_filter': {
        'confirm_frames': 2,
        'lost_frames': 3,
        'jump_mm': 80.0,
    },
    'material_vision': {
        'detector_mode': 'yolo',
        'hsv_min_area': 800,
        'hsv_max_area': 80000,
        'hsv_ranges': {
            'red': [[[0, 80, 80], [10, 255, 255]], [[156, 80, 80], [180, 255, 255]]],
            'yellow': [[[15, 80, 80], [35, 255, 255]]],
            'blue': [[[95, 165, 56], [115, 255, 255]]],
            'green': [[[35, 50, 50], [85, 255, 255]]],
            'black': [[[0, 0, 0], [180, 120, 90]]],
            'lightblue': [[[95, 127, 198], [125, 255, 255]]],
        },
        'hsv_morph': {
            'red': {'open': 2, 'close': 2, 'kernel': 5},
            'yellow': {'open': 2, 'close': 2, 'kernel': 5},
            'blue': {'open': 2, 'close': 2, 'kernel': 5},
            'green': {'open': 2, 'close': 2, 'kernel': 5},
            'black': {'open': 3, 'close': 3, 'kernel': 5},
            'lightblue': {'open': 2, 'close': 2, 'kernel': 5},
        },
    },
}


def find_runtime_config_path(base_dir=None):
    """查找 config/agv_runtime.yaml，优先源码目录，其次已安装 share 目录。"""
    candidates = []
    if base_dir is not None:
        candidates.append(Path(base_dir) / 'config' / 'agv_runtime.yaml')
    candidates.append(Path(__file__).resolve().parents[1] / 'config' / 'agv_runtime.yaml')
    for path in candidates:
        if path.is_file():
            return path
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('agv_vision')) / 'config' / 'agv_runtime.yaml'
        if installed.is_file():
            return installed
    except (ImportError, LookupError):
        pass
    return None


def load_runtime_config(base_dir=None):
    """加载合并后的运行配置字典。"""
    merged = {section: dict(values) for section, values in _FALLBACK_CONFIG.items()}
    path = find_runtime_config_path(base_dir=base_dir)
    if path is None:
        return merged
    with path.open('r', encoding='utf-8') as handle:
        loaded = yaml.safe_load(handle) or {}
    if not isinstance(loaded, dict):
        return merged
    for section, defaults in merged.items():
        section_data = loaded.get(section)
        if isinstance(section_data, dict):
            defaults.update(section_data)
    return merged


def get_section(section, keys=None, base_dir=None):
    """返回指定配置段的字典副本，可选过滤字段列表。"""
    data = load_runtime_config(base_dir=base_dir).get(section, {})
    if keys is None:
        return dict(data)
    return {key: data[key] for key in keys if key in data}


def ring_deadzone_size(override=None):
    """读取粗加工和暂存区的对中死区全宽、全高（像素）。"""
    size = get_section('ring_place_grab')['DEADZONE'] if override is None else override
    if (not isinstance(size, (list, tuple)) or len(size) != 2
            or any(type(value) not in (int, float) or not math.isfinite(value) or value <= 0
                   for value in size)):
        raise ValueError('ring_place_grab.DEADZONE 必须是两个有限正数 (px)')
    return tuple(size)
