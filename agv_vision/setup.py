from glob import glob
from pathlib import Path

from setuptools import find_packages, setup


package_name = 'agv_vision'
data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ('share/' + package_name + '/config', glob('config/*.yaml')),
    ('share/' + package_name + '/stm32_debug',
     glob('stm32_debug/*.py') + glob('stm32_debug/*.json') +
     ['stm32_debug/LICENSE', 'stm32_debug/requirements.txt', 'stm32_debug/README.md']),
    ('share/' + package_name + '/stm32_debug/simulation',
     glob('stm32_debug/simulation/*.py') + glob('stm32_debug/simulation/*.c')),
]
for directory in sorted(Path('models').rglob('*')):
    if directory.is_dir():
        files = sorted(str(path) for path in directory.iterdir() if path.is_file())
        if files:
            data_files.append(('share/' + package_name + '/' + str(directory), files))
data_files.append(('share/' + package_name + '/models',
                   glob('models/*.onnx') + glob('models/black_cylinder_yolo26n.engine')))

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=('test', 'test.*')),
    package_data={package_name: ['web_preview.html', 'task_qr_basis.npz'],
                  'agv_vision.tasks': ['data/close_range_finetune/best_close_range_v2.engine']},
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=False,
    tests_require=['pytest'],
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='AGV智能搬运视觉系统',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = agv_vision.camera_node:main',
            'qr_scan_node = agv_vision.qr_scan_node:main',
            'obstacle_map_node = agv_vision.obstacle_map_node:main',
            'serial_bridge_node = agv_vision.serial_bridge_node:main',
            'task_manager_node_manual = agv_vision.task_manager_node_manual:main',
            'ring_process_cached_test = agv_vision.tasks.ring_place_grab:cached_main',
            'web_preview = agv_vision.web_preview:main',
            'stm32_debug = agv_vision.stm32_debug:main',
            'hsv_tuner = agv_vision.hsv_tuner:main',
        ],
    },
)
