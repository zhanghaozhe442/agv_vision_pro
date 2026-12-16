"""比赛任务码的唯一解析规则：四组三位 ASCII 数字，用三个 + 连接。"""

import re


def parse_task_code(raw_data):
    if not isinstance(raw_data, str):
        return None
    code = raw_data.strip()
    if re.fullmatch(r'[0-9]{3}(?:\+[0-9]{3}){3}', code) is None:
        return None
    groups = code.split('+')
    keys = ('batch1_colors', 'batch1_positions', 'batch2_colors', 'batch2_positions')
    result = {'raw': raw_data, 'code': code, 'parse_ok': False, 'error': ''}
    result.update((key, [int(digit) for digit in group]) for key, group in zip(keys, groups))
    first, second = result['batch1_colors'], result['batch2_colors']
    if any(color not in range(1, 7) for color in first + second):
        result['error'] = 'color IDs must be 1..6'
    elif any(sorted(result[key]) != [1, 2, 3] for key in ('batch1_positions', 'batch2_positions')):
        result['error'] = 'each position group must be a permutation of 1/2/3'
    elif len(set(first)) != 3 or len(set(second)) != 3:
        result['error'] = 'each batch must contain 3 distinct colors'
    elif set(first) != set(second):
        result['error'] = 'both batches must contain the same 3 colors'
    else:
        result['parse_ok'] = True
    return result
