"""Start the STM32 debug panel installed with agv_vision."""

import argparse
import os
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description='启动 STM32 USART1 调试面板')
    parser.add_argument('panel', nargs='?', default='debug',
                        choices=('debug', 'mission', 'action'),
                        help='通用调参 / 跑点与全流程 / 四状态机调参')
    parser.add_argument('--transport', choices=('ble', 'spp', 'usb'), default='ble',
                        help='BLE GATT / 蓝牙串口或 115200 USB / 460800 USB')
    parser.add_argument('--python', default=sys.executable,
                        help='装有面板依赖的 Python 解释器')
    parser.add_argument('--simulate', action='store_true', help='打开跑点面板的离线仿真')
    args = parser.parse_args()
    if args.simulate and args.panel != 'mission':
        parser.error('--simulate 需要选择 mission')

    scripts = {'debug': 'dbg_panel.py', 'mission': 'mission_panel.py', 'action': 'action_tuner.py'}
    source = Path(__file__).resolve().parents[1] / 'stm32_debug'
    if not source.is_dir():
        from ament_index_python.packages import get_package_share_directory
        source = Path(get_package_share_directory('agv_vision')) / 'stm32_debug'

    python = os.path.expanduser(args.python)
    command = [python, str(source / scripts[args.panel])]
    if args.simulate:
        command.append('--simulate')
    elif args.transport == 'ble':
        command.append('--ble')
    elif args.transport == 'spp':
        command.append('--bt04')
    try:
        os.execvp(python, command)
    except OSError as error:
        parser.exit(1, f'无法启动面板：{error}\n')


if __name__ == '__main__':
    main()
