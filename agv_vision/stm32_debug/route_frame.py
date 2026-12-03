"""旧路线转到当前实测坐标：XY取反，yaw、轴顺序和启用状态不变。"""
import copy

OLD_FRAME = 'field_x_up_y_left_initial_body_center'
CURRENT_FRAME = 'field_xy_reversed_initial_body_center'


def negative(value):
    return -value if value else 0


def current_route(config):
    config = copy.deepcopy(config)
    if config.get('frame') != OLD_FRAME:
        return config
    for point in config.get('points', []) + config.get('departures', []):
        point['target'][:2] = [negative(value) for value in point['target'][:2]]
        for key in ('begin', 'end'):
            if key in point:
                point[key] = [negative(value) for value in point[key]]
    for rect in config.get('rectangles', []):
        x_min, x_max, y_min, y_max = rect['bounds']
        rect['bounds'] = [negative(value) for value in (x_max, x_min, y_max, y_min)]
    config['frame'] = CURRENT_FRAME
    config.setdefault('estimate_notes', []).append('XY已从旧路线整体取反；扫码点为负X，yaw保持原值。')
    return config
