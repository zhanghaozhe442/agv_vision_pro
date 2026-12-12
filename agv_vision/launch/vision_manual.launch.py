"""一键启动手动按键推进任务状态机（源码模式，无需 colcon 安装）。

启动内容：
  1. serial_bridge_node      - STM32 串口桥接 (执行机械臂/抓取动作)
  2. camera_node             - 主摄像头图像
  3. task_manager_node_manual - 手动按键任务状态机 (按回车推进地点)

自动查找 conda 的 project 或 py38 环境，启动前检查模型与 ROS Python 依赖。
可用 python_executable:=/环境路径/bin/python3 覆盖解释器。

用法：
  ros2 launch launch/vision_manual.launch.py
  ros2 launch launch/vision_manual.launch.py serial_port:=/dev/ttyUSB0 task_code:=412+321+214+312
"""

import os
from pathlib import Path
import json
import shutil
import subprocess
import sys

_LAUNCH_ROOT = str(Path(__file__).resolve().parents[1])
if _LAUNCH_ROOT not in sys.path:
    sys.path.insert(0, _LAUNCH_ROOT)

from agv_vision.camera_modes import MAIN_CAMERA_SIZES
from agv_vision.runtime_config import load_runtime_config
from agv_vision.imu_launch import imu_arguments, imu_bridge_parameters, imu_nodes

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(text):
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')


def _resolve_python(configured=''):
    """优先使用当前视觉环境，其次在常用位置查找 project 和 py38。"""
    if configured:
        found = shutil.which(os.path.expanduser(configured))
        if found:
            return found
        raise RuntimeError('找不到指定的 Python: ' + configured)
    candidates = []
    environment_names = ('project', 'py38')
    active = os.environ.get('CONDA_PREFIX', '')
    if active and Path(active).name in environment_names:
        candidates.append(Path(active) / 'bin/python3')
    env_dirs = []
    conda_exe = os.environ.get('CONDA_EXE', '')
    if conda_exe:
        env_dirs.append(Path(conda_exe).parent.parent / 'envs')
    env_dirs.extend(Path.home() / root / 'envs'
                    for root in ('miniconda3', 'anaconda3', 'miniforge3', 'mambaforge', '.conda'))
    candidates.extend(directory / name / 'bin/python3'
                      for name in environment_names for directory in env_dirs)
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    return sys.executable


def _check_python_runtime(executable, models, cwd=None):
    probe = '''
import json
from pathlib import Path
import sys

import cv2
import cv_bridge
import numpy
import rclpy
import serial

for model in sys.argv[1:]:
    path = Path(model)
    if not path.is_file():
        raise FileNotFoundError(f'找不到视觉模型: {path.resolve()}')
    if path.suffix.lower() == '.engine':
        import tensorrt
        if tuple(int(part) for part in cv2.__version__.split('.')[:2]) < (4, 5):
            raise RuntimeError(f'TensorRT 视觉节点需要 OpenCV >= 4.5，当前 {cv2.__version__}')
    else:
        try:
            cv2.dnn.readNetFromONNX(str(path))
        except cv2.error as error:
            raise RuntimeError(f'OpenCV {cv2.__version__} 无法加载 ONNX 模型 {path.resolve()}') from error
print(json.dumps({'python': sys.executable, 'opencv': cv2.__version__}))
'''
    try:
        result = subprocess.run([executable, '-c', probe, *map(str, models)], cwd=cwd, check=True,
                                capture_output=True, text=True, timeout=15)
        return json.loads(result.stdout.strip().splitlines()[-1])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError) as error:
        details = getattr(error, 'stderr', '') or str(error)
        raise RuntimeError('视觉 Python 环境检查失败: ' + executable + '\n' + details) from error


def _launch_setup(context):
    source_dir = Path(
        LaunchConfiguration('source_dir').perform(context)
    ).expanduser().resolve()
    cfg = load_runtime_config(source_dir)
    serial_port = LaunchConfiguration('serial_port').perform(context)
    baud_rate = int(LaunchConfiguration('baud_rate').perform(context))
    imu_params = imu_bridge_parameters(context, source_dir)
    imu_args = []
    for key, value in imu_params.items():
        text = str(value).lower() if isinstance(value, bool) else str(value)
        imu_args.extend(['-p', f'{key}:={text}'])
    camera_index = int(LaunchConfiguration('main_camera_index').perform(context))
    resolution_override = LaunchConfiguration('main_camera_res').perform(context)
    main_camera_res = int(resolution_override) if resolution_override else cfg['camera']['main_camera_res']
    if type(main_camera_res) is not int or main_camera_res not in MAIN_CAMERA_SIZES:
        raise ValueError(f'camera.main_camera_res 必须是 {tuple(MAIN_CAMERA_SIZES)} 中的整数')
    qr_camera_index = int(LaunchConfiguration('qr_camera_index').perform(context))
    use_qr_camera = _as_bool(
        LaunchConfiguration('use_qr_camera').perform(context))
    enable_obstacles = _as_bool(LaunchConfiguration('enable_obstacle_mapping').perform(context))
    use_qr_camera = use_qr_camera or enable_obstacles
    enable_qr_scan = _as_bool(
        LaunchConfiguration('enable_qr_scan').perform(context))
    task_code = LaunchConfiguration('task_code').perform(context).strip()
    task_code_args = ['-p', f'task_code:={task_code}'] if task_code else []
    model_path = LaunchConfiguration('tested_model_path', default=os.environ.get('AGV_YOLO_MODEL', '')).perform(context)
    model_args = ['-p', f'tested_model_path:={json.dumps(model_path)}'] if model_path else []
    obstacle_config_arg = LaunchConfiguration('obstacle_config').perform(context).strip()
    obstacle_config = str(Path(obstacle_config_arg).expanduser().resolve()
                          if obstacle_config_arg else source_dir / 'config' / 'obstacle_mapping.yaml')
    obstacle_model = LaunchConfiguration('obstacle_model_path').perform(context).strip()
    if obstacle_model:
        obstacle_model = str(Path(obstacle_model).expanduser().resolve())
    obstacle_area = int(LaunchConfiguration('obstacle_start_area').perform(context))
    obstacle_params = {'start_area': obstacle_area}
    if obstacle_model:
        obstacle_params['model_path'] = obstacle_model
    obstacle_args = ['--params-file', obstacle_config, '-p', f'start_area:={obstacle_area}']
    if obstacle_model:
        obstacle_args.extend(['-p', f'model_path:={json.dumps(obstacle_model)}'])
    ring_defaults = dict(cfg['ring_vision'])
    ring_defaults.update(cfg['ring_shift'])
    ring_params = {}
    ring_args = []
    for name, default in ring_defaults.items():
        value = LaunchConfiguration(name, default=str(default)).perform(context)
        typed = _as_bool(value) if isinstance(default, bool) else type(default)(value)
        ring_params[name] = typed
        if value:
            ring_args.extend(['-p', f'{name}:={json.dumps(value) if name == "ring_digit_model_dir" else value}'])
    gate_cfg = cfg['startup_gate']
    heartbeat_params = {
        key: (_as_bool(LaunchConfiguration(key, default=str(default).lower()).perform(context))
              if isinstance(default, bool)
              else type(default)(LaunchConfiguration(key, default=str(default)).perform(context)))
        for key, default in gate_cfg.items()
    }
    heartbeat_args = []
    for key, value in heartbeat_params.items():
        heartbeat_args.extend(['-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}'])
    nav_timeout = float(LaunchConfiguration('nav_timeout_sec').perform(context))
    skip_qr_wait = _as_bool(LaunchConfiguration('skip_qr_wait').perform(context))

    package_dir = source_dir / 'agv_vision'
    manual_script = package_dir / 'task_manager_node_manual.py'
    source_mode = manual_script.is_file()
    models = []
    if cfg['material_vision']['detector_mode'].strip().lower() != 'hsv':
        models.append(model_path or source_dir / 'models' / 'best.onnx')
    if enable_obstacles:
        if obstacle_model:
            models.append(obstacle_model)
        elif not obstacle_config_arg:
            models.append(source_dir / 'models' / 'black_cylinder_yolo26n.onnx')
    python_executable = _resolve_python(LaunchConfiguration('python_executable').perform(context))
    runtime = _check_python_runtime(python_executable, models, cwd=source_dir if source_mode else None)
    python_bin = Path(python_executable).parent
    runtime_env = {'PATH': str(python_bin) + os.pathsep + os.environ.get('PATH', '')}
    if (python_bin.parent / 'conda-meta').is_dir():
        runtime_env.update(CONDA_PREFIX=str(python_bin.parent), CONDA_DEFAULT_ENV=python_bin.parent.name)

    actions = [LogInfo(msg=f"[视觉运行环境] Python: {runtime['python']}, OpenCV: {runtime['opencv']}")]

    if source_mode:
        pythonpath = str(source_dir)
        if os.environ.get('PYTHONPATH'):
            pythonpath += os.pathsep + os.environ['PYTHONPATH']
        common = {
            'output': 'screen',
            'cwd': str(source_dir),
            'additional_env': {**runtime_env, 'PYTHONPATH': pythonpath},
        }
        actions.extend([
            ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(package_dir / 'serial_bridge_node.py'),
                    '--ros-args',
                    '-p', f'serial_port:={serial_port}',
                    '-p', f'baud_rate:={baud_rate}',
                    '-p', 'auto_connect:=true',
                    *imu_args,
                    *heartbeat_args,
                ],
                **common,
            ),
            ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(package_dir / 'camera_node.py'),
                    '--ros-args',
                    '-p', f'main_camera_index:={camera_index}',
                    '-p', f'main_camera_res:={main_camera_res}',
                    '-p', f'qr_camera_index:={qr_camera_index}',
                    '-p', f'use_qr_camera:={str(use_qr_camera).lower()}',
                    '-p', f'keep_qr_camera_open:={str(enable_obstacles).lower()}',
                    '-p', 'frame_width:=640',
                    '-p', 'frame_height:=480',
                ],
                **common,
            ),
            *([ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(package_dir / 'qr_scan_node.py'),
                ],
                **common,
            )] if use_qr_camera and enable_qr_scan else []),
            *([ExecuteProcess(
                cmd=[python_executable, '-u', str(package_dir / 'obstacle_map_node.py'),
                     '--ros-args', *obstacle_args],
                **common,
            )] if enable_obstacles else []),
            ExecuteProcess(
                cmd=[
                    python_executable, '-u',
                    str(manual_script),
                    '--ros-args',
                    *task_code_args,
                    *model_args,
                    *heartbeat_args,
                    *ring_args,
                    '-p', f'main_camera_res:={main_camera_res}',
                    '-p', f'enable_qr_scan:={str(enable_qr_scan).lower()}',
                    '-p', f'nav_timeout_sec:={nav_timeout}',
                    '-p', f'skip_qr_wait:={str(skip_qr_wait).lower()}',

                ],
                **common,
            ),
        ])
    else:
        actions.extend([
            Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='serial_bridge_node',
                name='serial_bridge_node',
                parameters=[{
                    'serial_port': serial_port,
                    'baud_rate': baud_rate,
                    'auto_connect': True,
                    **imu_params,
                    **heartbeat_params,
                }],
                output='screen',
            ),
            Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='camera_node',
                name='camera_node',
                parameters=[{
                    'main_camera_index': camera_index,
                    'main_camera_res': main_camera_res,
                    'qr_camera_index': qr_camera_index,
                    'use_qr_camera': use_qr_camera,
                    'keep_qr_camera_open': enable_obstacles,
                    'frame_width': 640,
                    'frame_height': 480,
                }],
                output='screen',
            ),
            *([Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='qr_scan_node',
                name='qr_scan_node',
                output='screen',
            )] if use_qr_camera and enable_qr_scan else []),
            *([Node(
                package='agv_vision',
                executable='obstacle_map_node',
                prefix=[python_executable],
                additional_env=runtime_env,
                name='obstacle_map_node',
                parameters=[obstacle_config, obstacle_params],
                output='screen',
            )] if enable_obstacles else []),
            Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='task_manager_node_manual',
                name='task_manager_node_manual',
                parameters=[{
                    **({'task_code': task_code} if task_code else {}),
                    **({'tested_model_path': model_path} if model_path else {}),
                    **ring_params,
                    **heartbeat_params,
                    'main_camera_res': main_camera_res,
                    'enable_qr_scan': enable_qr_scan,
                    'nav_timeout_sec': nav_timeout,
                    'skip_qr_wait': skip_qr_wait,
                }],
                output='screen',
            ),
        ])

    if _as_bool(LaunchConfiguration('enable_web_preview').perform(context)):
        if source_mode:
            actions.append(ExecuteProcess(
                cmd=[python_executable, '-u', '-m', 'agv_vision.web_preview'],
                **common,
            ))
        else:
            actions.append(Node(
                package='agv_vision',
                prefix=[python_executable],
                additional_env=runtime_env,
                executable='web_preview',
                output='screen',
            ))

    if not Path(serial_port).exists():
        actions.append(LogInfo(
            msg=f'[警告] 串口不存在: {serial_port}，'
                '串口桥会保持 disconnected，等待串口或配置 require_serial_bridge:=false'))
    else:
        actions.append(LogInfo(
            msg=f'[信息] 使用串口: {serial_port}, 波特率: {baud_rate}'))

    actions.extend(imu_nodes(context, source_dir, serial_port))
    return actions


def generate_launch_description():
    default_source = str(Path(__file__).resolve().parents[1])
    cfg = load_runtime_config(default_source)
    rv, rs, sg, tk = cfg['ring_vision'], cfg['ring_shift'], cfg['startup_gate'], cfg['task']
    def _arg_str(v):
        return str(v).lower() if isinstance(v, bool) else str(v)

    return LaunchDescription([
        *imu_arguments(),
        DeclareLaunchArgument(
            'python_executable', default_value='',
            description='节点 Python；留空自动查找 project 或 py38，并检查模型兼容性'),
        DeclareLaunchArgument('tested_model_path', default_value=os.environ.get('AGV_YOLO_MODEL', ''),
                             description='YOLO .onnx或NX .engine模型；留空使用节点默认值'),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='STM32 串口设备路径'),
        DeclareLaunchArgument(
            'baud_rate', default_value='115200',
            description='STM32 串口波特率'),
        DeclareLaunchArgument(
            'main_camera_index', default_value='0',
            description='主摄像头索引'),
        DeclareLaunchArgument(
            'main_camera_res', default_value='',
            choices=['', *(str(width) for width in MAIN_CAMERA_SIZES)],
            description='主相机与作业标定分辨率宽度，留空时使用配置文件 camera.main_camera_res'),
        DeclareLaunchArgument('enable_web_preview', default_value='true',
                             description='随主流程启动 8080 端口的网页预览'),
        DeclareLaunchArgument(
            'qr_camera_index', default_value='1',
            description='独立扫码摄像头索引（use_qr_camera:=true 时生效）'),
        DeclareLaunchArgument(
            'use_qr_camera', default_value='false',
            description='是否打开独立扫码摄像头（true=用副相机+qr_scan_node，false=用主相机直接扫码）'),
        DeclareLaunchArgument(
            'enable_qr_scan', default_value='true',
            description='是否在二维码区启用实时扫码（false 时沿用固定 task_code）'),
        DeclareLaunchArgument('enable_obstacle_mapping', default_value='false',
                             description='开启扫码相机障碍检测，并在扫码后保留相机'),
        DeclareLaunchArgument('obstacle_config', default_value='',
                             description='障碍相机标定、场地坐标与检测参数；默认 config/obstacle_mapping.yaml'),
        DeclareLaunchArgument('obstacle_model_path', default_value='',
                             description='单类圆柱模型 .onnx 或 .engine；默认包内 ONNX'),
        DeclareLaunchArgument('obstacle_start_area', default_value='1',
                             description='障碍地图定位参考的启停区编号，1 或 2'),
        DeclareLaunchArgument(
            'task_code', default_value='',
            description='备用/固定任务码；留空使用 config/agv_runtime.yaml 中的默认值'),
        DeclareLaunchArgument(
            'nav_timeout_sec', default_value=_arg_str(tk['nav_timeout_sec']),
            description='导航等待到位超时（秒，默认 0.0 表示不超时，无限等待手动按键）'),
        DeclareLaunchArgument(
            'skip_qr_wait', default_value='false',
            description='是否直接跳过二维码区阶段直奔原料区'),
        DeclareLaunchArgument(
            'source_dir', default_value=default_source,
            description='agv_vision 源码根目录'),
        DeclareLaunchArgument('ring_digit_backend', default_value=_arg_str(rv['ring_digit_backend']), description='环号识别cnn或ocr'),
        DeclareLaunchArgument('ring_digit_model_dir', default_value=_arg_str(rv['ring_digit_model_dir']), description='环号模型目录；空为所选后端默认模型'),
        DeclareLaunchArgument('ring_confirm_readings', default_value=_arg_str(rv['ring_confirm_readings']), description='首次编号确认所需独立识别次数'),
        DeclareLaunchArgument('ring_change_readings', default_value=_arg_str(rv['ring_change_readings']), description='已确认环号改号所需证据数'),
        DeclareLaunchArgument('ring_cache_sec', default_value=_arg_str(rv['ring_cache_sec']), description='无同号有效证据后的身份缓存秒数'),
        DeclareLaunchArgument('ring_digit_interval_sec', default_value=_arg_str(rv['ring_digit_interval_sec']), description='后台环内ROI识别采样间隔秒数'),
        DeclareLaunchArgument('process_3_to_1_dy_mm', default_value=_arg_str(rs['process_3_to_1_dy_mm']), description='实测粗加工3到1场地Y位移，0未配置'),
        DeclareLaunchArgument('storage_3_to_1_dx_mm', default_value=_arg_str(rs['storage_3_to_1_dx_mm']), description='实测暂存3到1场地X位移，0未配置'),
        DeclareLaunchArgument('shift_ratio', default_value=_arg_str(rs['shift_ratio']), description='环间粗移比例，0到1，不含0'),
        DeclareLaunchArgument('shift_time_ds', default_value=_arg_str(rs['shift_time_ds']), description='3到1粗移期望时长，0按shift_speed_mm_s或固件默认速度'),
        DeclareLaunchArgument('shift_speed_mm_s', default_value=_arg_str(rs['shift_speed_mm_s']), description='0x23粗移期望速度(mm/s)，time_ds=0时换算'),
        DeclareLaunchArgument('shift_equal_spacing_confirmed', default_value=_arg_str(rs['shift_equal_spacing_confirmed']), description='已实测等距，允许相邻工位半距粗移'),
        DeclareLaunchArgument('shift_missing_frames', default_value=_arg_str(rs['shift_missing_frames']), description='目标环连续缺失帧数达到后才发0x23（消抖）'),
        DeclareLaunchArgument('shift_missing_sec', default_value=_arg_str(rs['shift_missing_sec']), description='目标环连续缺失秒数达到后才发0x23（缓冲）'),
        DeclareLaunchArgument('require_screen_start', default_value=_arg_str(sg['require_screen_start']), description='等待屏幕启动回包45 FF FF 45后放行完整流程'),
        DeclareLaunchArgument('require_mcu_heartbeat', default_value=_arg_str(sg['require_mcu_heartbeat']), description='可选：额外以0x25限制任务；状态接收始终开启'),
        DeclareLaunchArgument('mcu_heartbeat_timeout_sec', default_value=_arg_str(sg['mcu_heartbeat_timeout_sec']), description='MCU周期状态有效时限秒数'),
        DeclareLaunchArgument('mcu_ready_confirm_count', default_value=_arg_str(sg['mcu_ready_confirm_count']), description='连续独立READY心跳确认次数'),
        OpaqueFunction(function=_launch_setup),
    ])
