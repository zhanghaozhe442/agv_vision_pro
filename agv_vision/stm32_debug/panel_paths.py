"""Writable paths and optional STM32 source checkout for the desktop panels."""

import os
from pathlib import Path


def log_directory():
    state_home = os.environ.get('XDG_STATE_HOME')
    base = Path(state_home).expanduser() if state_home else Path.home() / '.local' / 'state'
    return base / 'agv_vision' / 'stm32_debug'


def firmware_root(*, required=False):
    configured = os.environ.get('AGV_STM32_ROOT')
    if configured:
        root = Path(configured).expanduser().resolve()
        if (root / 'USER/dbg_link.c').is_file() and (root / 'RCSLIB').is_dir():
            return root
    if required:
        raise OSError('请将 AGV_STM32_ROOT 指向含 USER/dbg_link.c 和 RCSLIB 的 STM32 工程')
    return None
