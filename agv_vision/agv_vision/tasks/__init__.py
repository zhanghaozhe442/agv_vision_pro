"""Reusable task steps; importing a module does not open hardware."""

import importlib
from pathlib import Path
import sys


def load_modules(directory=''):
    """Load packaged task steps or an explicitly supplied legacy script directory."""
    if directory:
        folder = Path(directory).expanduser().resolve()
        names = ('merge_turntable_loop_seq', 'test_ring_place_grab',
                 'test_ring_place', 'test_stack_place')
        if not all((folder / (name + '.py')).is_file() for name in names):
            raise RuntimeError('任务脚本目录不完整: ' + str(folder))
        sys.path.insert(0, str(folder))
        return tuple(importlib.import_module(name) for name in names)
    return tuple(importlib.import_module('agv_vision.tasks.' + name) for name in
                 ('turntable_grab', 'ring_place_grab', 'ring_place', 'stack_place'))
