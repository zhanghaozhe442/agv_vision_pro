"""Reusable task steps; importing a module does not open hardware."""

import importlib
from pathlib import Path
import sys

from agv_vision.task_code import parse_task_code


def parse_order_args(parser, argv, *, select_batch=False, default=None):
    """四个工位共用二维码规则，保留完整指令码供日志与状态机核对。"""
    order_help = '第一批颜色+环位+第二批颜色+环位，例如 412+321+214+312'
    if default is not None:
        order_help += ' (默认 %(default)s)'
    else:
        order_help += ' (执行任务时必填)'
    parser.add_argument('--order', metavar='AAA+BBB+CCC+DDD', default=default, help=order_help)
    if select_batch:
        parser.add_argument('--batch', type=int, choices=(1, 2), default=1,
                            help='选择任务批次，默认第 1 批')
    args = parser.parse_args(argv)
    if args.order is None and getattr(args, 'preview_only', False):
        return args, None
    parsed = parse_task_code(args.order)
    if parsed is None:
        parser.error('请用 --order 指定四组三位数字，例如 412+321+214+312')
    if not parsed['parse_ok']:
        parser.error('--order 无效，' + parsed['error'])
    args.order = parsed['code']
    return args, parsed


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
