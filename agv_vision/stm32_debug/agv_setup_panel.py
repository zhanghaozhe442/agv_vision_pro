"""现场实测配置与操作入口。协议事务等板子确认后回读，不按固定延时猜状态。"""
import copy
import json
import math
import os
import re
import shutil
import time
from collections import deque
from pathlib import Path
from PyQt5 import QtWidgets as W, QtCore
from route_table_editor import RouteTableEditor
from route_frame import CURRENT_FRAME, current_route
from panel_paths import firmware_root

POINTS = [
    ('qr_point', '1 扫码区', 0, 0), ('qr_exit', '2 扫码退出', 0, 0),
    ('material_1', '3 原料①', 0, 1), ('process_1', '4 粗加工①', 180, 1),
    ('to_storage_1', '5 去暂存①过渡', 0, 0), ('storage_1', '6 暂存①', 90, 1),
    ('to_material_2', '7 去原料②过渡', 0, 1), ('material_2', '8 原料②', 0, 0),
    ('process_2', '9 粗加工②', 180, 1), ('to_storage_2', '10 去暂存②过渡', 0, 0),
    ('storage_2', '11 暂存②码垛', 90, 1), ('to_start', '12 返程过渡', 0, 1),
    ('start_point', '13 返回所选启停区', 0, 0),
]
RECTS = ['中心可行外框', '左上中心禁区', '右上中心禁区', '左下中心禁区', '右下中心禁区']
STATIONS = ['扫码区', '原料①', '粗加工①', '暂存①', '原料②', '粗加工②', '暂存②码垛', '返回起点']


def blank_config():
    return dict(schema=1, start_area=1, profile_flags=[0,1,1], boundary_mode='center_safe_lines', frame=CURRENT_FRAME, source='onsite_localization',
                points=[dict(name=n, target=[0, 0, yaw], begin=[0, 0], end=[0, 0], order=order, ready=0)
                        for n, _, yaw, order in POINTS],
                rectangles=[dict(bounds=[0, 0, 0, 0], ready=0) for _ in RECTS],
                departures=[dict(name='raw_exit_%d'%i,target=[0,0,0],order=1,ready=0) for i in (1,2)],
                settings=dict(field_body_length_mm=300, field_body_width_mm=300, field_margin_mm=0,
                              field_edge_margin_mm=0, field_lookahead_s=0.3, field_reverse_x=0, field_reverse_y=0, field_edge_tolerance_mm=5))


def validate_config(config):
    config = current_route(config)
    config.setdefault('start_area',1)
    config.setdefault('profile_flags',[0,1,1])
    if type(config['start_area']) is not int or config['start_area'] not in (1,2):
        raise ValueError('启停区必须是1或2')
    if len(config['profile_flags'])!=3 or any(type(v) is not int or v not in (0,1) for v in config['profile_flags']):
        raise ValueError('区域保护标志无效')
    config.setdefault('departures',blank_config()['departures'])
    if len(config['departures']) != 2:raise ValueError('需要两个可选原料出发点')
    for i,p in enumerate(config['departures'],1):
        if p['name']!='raw_exit_%d'%i or p['order'] not in (0,1) or p['ready'] not in (0,1):raise ValueError('原料出发点参数无效')
        if len(p['target'])!=3 or not all(math.isfinite(float(x)) and abs(x)<=50000 for x in p['target']):raise ValueError('原料出发点坐标无效')
    config.setdefault('settings', {}).setdefault('field_edge_tolerance_mm', 5)
    # 旧JSON的转向锚点不再参与控制，已采集目标坐标原样保留。
    for point in config.get('points', []):
        ready=point.get('ready',0)
        if type(ready) is not int or not 0 <= ready <= 7:raise ValueError('目标启用字段无效')
        point['begin']=[0,0];point['end']=[0,0];point['ready']=ready & 1
    if config.get('boundary_mode') != 'center_safe_lines':
        config['legacy_rectangles']=copy.deepcopy(config.get('rectangles',[]))
        config['rectangles']=[dict(bounds=b,ready=1) for b in [
            [-2100,0,0,2100],[-1850,-1100,250,1000],[-1850,-1100,1100,1850],
            [-1000,-250,250,1000],[-1000,-250,1100,1850]]]
        config['boundary_mode']='center_safe_lines'
        config['source']='onsite_seeded_estimate'
        config.setdefault('estimate_notes',[]).append('旧边界另存legacy_rectangles；已改为规则初版中心安全线，需实测。')
    config['settings']['field_margin_mm']=0
    config['settings']['field_edge_margin_mm']=0

    if config.get('schema') != 1 or config.get('frame') != blank_config()['frame']:
        raise ValueError('配置版本或坐标系不符')
    if config.get('source') not in ('onsite_localization', 'onsite_seeded_estimate'):
        raise ValueError('坐标来源不符')
    if config.get('source') == 'onsite_seeded_estimate' and not config.get('estimate_notes'):
        raise ValueError('估算路线必须附带估算说明')
    if len(config['points']) != 13 or len(config['rectangles']) != 5:
        raise ValueError('需要13个目标与5组边界')
    for p, (name, _, _, _) in zip(config['points'], POINTS):
        if p['name'] != name or (type(p['order']) is not int or p['order'] not in (0, 1)) or type(p['ready']) is not int or not 0 <= p['ready'] <= 7:
            raise ValueError('跑点名称、轴顺序或确认位错误')
        for key, count in [('target', 3), ('begin', 2), ('end', 2)]:
            if len(p[key]) != count or any(not math.isfinite(float(x)) or abs(float(x)) > 50000 for x in p[key]):
                raise ValueError('坐标有非有限数值或超量程')
    for b in config['rectangles']:
        a = b['bounds']
        if len(a) != 4 or any(not math.isfinite(float(x)) or abs(float(x)) > 50000 for x in a):
            raise ValueError('边界值错误')
        if b['ready'] not in (0, 1) or (b['ready'] and not (a[0] < a[1] and a[2] < a[3])):
            raise ValueError('已确认的边界必须满足最小值小于最大值')
    if set(config.get('settings', {})) != set(blank_config()['settings']):
        raise ValueError('缺少保护参数或旧文件兼容字段')
    for name, value in config['settings'].items():
        if not math.isfinite(float(value)) or not 0 <= float(value) <= 1000:
            raise ValueError('安全参数无效')
        if name == 'field_edge_tolerance_mm' and not 0 <= value <= 10:
            raise ValueError('外边界容差范围0~10mm')
        if name == 'field_lookahead_s' and not .05 <= value <= 2:
            raise ValueError('运动前瞻范围0.05~2秒')
        if name.startswith('field_reverse_') and value not in (0,1):
            raise ValueError('反向参数只能为0或1')
        if name in ('field_body_length_mm', 'field_body_width_mm', 'field_lookahead_s') and float(value) <= 0:
            raise ValueError('车体尺寸/前瞻必须大于0')
    return copy.deepcopy(config)


def _write_area1_source(config, filename):
    """只写实测导航文件，不触碰动作、定位驱动或PID；保留一份原文件备份。"""
    config = validate_config(config)
    path = Path(filename)
    text = path.read_text(encoding='utf-8')
    def replace(pattern, value):
        nonlocal text
        text, count = re.subn(pattern, lambda _: value, text, count=1, flags=re.S)
        if count != 1:
            raise ValueError('源码结构不符，停止写入：' + pattern)
    f = lambda values: ', '.join(format(float(v), '.9g') + 'f' if '.' in format(float(v), '.9g') or 'e' in format(float(v), '.9g') else format(float(v), '.9g') + '.0f' for v in values)
    for p in config['points']+config['departures']:
        n = p['name']
        replace(r'volatile Action_Pose ' + n + r'\s*=\s*\{[^}]*\};',
                'volatile Action_Pose %s = {%s};' % (n, f(p['target'])))
        replace(r'volatile AgvNav_Setting ' + n + r'_route\s*=\s*\{.*?\};',
                'volatile AgvNav_Setting %s_route = {NAV_%s, %dU};' %
                (n, 'XY' if p['order'] == 0 else 'YX', p['ready'] & 1))
    def rect(b):
        return '{%s, %dU}' % (f(b['bounds']), b['ready'])
    replace(r'volatile AgvField_Rect field_outer\s*=\s*\{[^}]*\};',
            'volatile AgvField_Rect field_outer = %s;' % rect(config['rectangles'][0]))
    replace(r'volatile AgvField_Rect field_blocks\[4\]\s*=\s*\{.*?\};',
            'volatile AgvField_Rect field_blocks[4] =\n{\n' + ',\n'.join('    ' + rect(b) for b in config['rectangles'][1:]) + '\n};')
    for name, value in config['settings'].items():
        if name.startswith('field_reverse_'):
            replace(r'volatile uint8_t ' + name + r'\s*=\s*[^;]+;',
                    'volatile uint8_t %s = %dU;' % (name, int(value)))
        else:
            replace(r'volatile float ' + name + r'\s*=\s*[^;]+;',
                    'volatile float %s = %s;' % (name, f([value])))
    backup = path.with_name(path.name + '.before-calibration-' + time.strftime('%Y%m%d-%H%M%S') + '-%d.bak' % time.time_ns())
    shutil.copy2(path, backup)
    temporary = path.with_suffix('.tmp')
    temporary.write_bytes(text.replace('\r\n', '\n').replace('\n', '\r\n').encode('utf-8'))
    os.replace(temporary, path)
    return backup


def write_source(config, filename):
    from route_profile_source import write_profile_source
    return write_profile_source(validate_config(config), filename, _write_area1_source)


class SetupPanel(W.QWidget):
    def __init__(self, host):
        super().__init__()
        self.host = host
        self.cache = {}
        self.config = blank_config()
        self.complete_snapshot = False
        self.queue = deque()
        self.pending = None
        self.fast_snapshot = None
        self.operation_busy = False
        self.config_operation = False
        self.sending = False
        self.generation = 0
        self.done = None
        self.transaction_error = None
        self.deadline = 0
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        layout = W.QVBoxLayout(self)
        self.status = W.QLabel('等待板子数据；XY已按本次实测反号，扫码点X=-1100，起始中心归零')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.nav_reason = W.QLabel('')
        self.nav_reason.setWordWrap(True)
        self.nav_reason.setStyleSheet('color:#b33; font-weight:bold')
        layout.addWidget(self.nav_reason)
        self.skip_vision = W.QCheckBox('跳过视觉（默认开启）：到站直接跳过作业，每次点“下一跑点”继续')
        self.skip_vision.setChecked(True)
        self.skip_vision.toggled.connect(self.change_skip_vision)
        layout.addWidget(self.skip_vision)
        tabs = W.QTabWidget()
        layout.addWidget(tabs)
        controls, calibration, help_page = W.QWidget(), W.QWidget(), W.QTextBrowser()
        tabs.addTab(controls, '启动 / 三件调试 / 全流程')
        tabs.addTab(calibration, '现场采点 / 地图')
        tabs.addTab(help_page, '操作顺序')
        help_page.setPlainText('上电只初始化。收到视觉0x21区域请求才进入对应站；默认逐点放行。\n'
                              '先手推确认坐标方向，再微调目标XY/yaw及中心安全线；规则初值只是估算。\n'
                              '每点只有目标XY/yaw、先X后Y或先Y后X，两段全程纠航向，无需转向点。\n'
                              '四种动作统一调三件：直接点对应动作按钮，每件按视觉ID选槽，完成三槽后停止。\n'
                              '放置接收0x31；抓取、码垛、抓回接收0x33。ID是车上槽1～3，重复槽不重做。\n'
                              '原地三件/原地整站无需采点或地图；已有完整地图时仍检查边界，跑点始终要采集。\n'
                              '放置无需先转180度：相机正对圆环即可；视觉yaw为相对误差，无效时保持本件启动航向。\n'
                              '直接调抓回：点“④ 抓回三件”，不用先做放置。\n'
                              '整站粗加工默认放3个再抓回3个，可选直接抓回阶段；仅用于物料状态对应的调试。\n'
                              '手动39/43只发包，不改本地件数；视觉可能因此推进。\n'
                              'H停止任务并锁机构；软件停止不能代替断电。面板断联看门狗当前关闭。\n'
                              '边界按中心安全线：靠边减速、挡住向外方向；误差越线时允许向内退回，不锁死任务。\n'
                              '应用RAM只对本次上电有效；读取整套后保存JSON；写回源码后需重新编译烧录。\n'
                              '抓取航向固定0度。专用轮速PID和航向PID仅在抓取逼近生效，视觉XY参数另调。\n'
                              '视觉仍需修正：抓回ID为0时按空槽1→2→3存料、放置ID须为车载槽号、维护真实槽位颜色顺序；'
                              '抓取43去重窗3秒和导航超时30秒也会影响加速/逐点调试。')
        grid = W.QGridLayout(controls)
        self.station = W.QComboBox()
        self.station.addItems(STATIONS)
        self.back_phase = W.QCheckBox('粗加工直接进入抓回阶段')
        grid.addWidget(W.QLabel('选择站点'), 0, 0)
        grid.addWidget(self.station, 0, 1)
        grid.addWidget(self.back_phase, 0, 2)
        self.button(grid, '从本站跑点开始', 1, 0, lambda: self.enter_station(1))
        self.button(grid, '原地开放本站视觉', 1, 1, lambda: self.enter_station(2))
        self.button(grid, '下一跑点', 1, 2, self.next_point)
        self.button(grid, '逐点模式', 2, 0, lambda: self.write_one('mis_auto_nav', 0))
        self.button(grid, '本站自动连跑', 2, 1, lambda: self.write_one('mis_auto_nav', 1))
        self.button(grid, '从头重置进度', 2, 2, lambda: self.write_one('mis_reset', 1))
        grid.addWidget(self.batch_controls(), 3, 0, 1, 3)
        self.button(grid, '停止 H', 4, 2, self.stop)
        self.button(grid, '手动发0x39一次', 5, 0, lambda: self.write_one('test_send_resp', 1))
        self.button(grid, '手动发0x43一次', 5, 1, lambda: self.write_one('test_send_resp', 3))
        self.button(grid, '清场地故障（不启动）', 5, 2, lambda: self.write_one('field_clear_fault', 1))
        self.button(grid, '确认实测轴向正确', 6, 0, lambda: self.write_one('field_axes_confirmed', 1))
        self.button(grid, '反转X坐标与运动（需重采）', 7, 0, lambda: self.reverse_axis('field_reverse_x'))
        self.button(grid, '反转Y坐标与运动（需重采）', 7, 1, lambda: self.reverse_axis('field_reverse_y'))
        self.relative_page = self.relative_controls()
        tabs.insertTab(1, self.relative_page, '底盘相对移动')
        grid.setRowStretch(8, 1)

        v = W.QVBoxLayout(calibration)
        note = W.QLabel('双击表格直接改数值；修改只留在面板，点“应用选中行到RAM”后生效。改多行可点“应用所有改动到RAM”。')
        note.setWordWrap(True)
        v.addWidget(note)
        bar = W.QHBoxLayout()
        buttons = [('读取整套板上配置', self.read_all),
                   ('应用选中行到RAM', lambda: self.route_editor.apply_selected()),
                   ('应用所有改动到RAM', lambda: self.route_editor.apply_changes()),
                   ('保存路线JSON', self.save_json), ('加载路线JSON', self.load_json)]
        for label, callback in buttons:
            button = W.QPushButton(label)
            button.clicked.connect(callback)
            bar.addWidget(button)
        v.addLayout(bar)
        bar = W.QHBoxLayout()
        for label, callback in [('写回本工程源码（需编译烧录）', self.save_source),
                                ('应用整套到RAM（加载整套时用）', self.apply_all),
                                ('取消当前配置操作', lambda: self.fail('人工取消配置操作'))]:
            button = W.QPushButton(label)
            button.clicked.connect(callback)
            bar.addWidget(button)
        v.addLayout(bar)
        self.config_progress = W.QLabel('连接后自动读回。日常只改表格，再应用选中行；无需重读整套，也不会重置任务进度。')
        self.config_progress.setWordWrap(True)
        v.addWidget(self.config_progress)
        self.route_editor = RouteTableEditor(self, [p[1] for p in POINTS], RECTS)
        self.table = self.route_editor.points
        self.table.itemSelectionChanged.connect(self.select_row)
        v.addWidget(self.route_editor, 1)

        # 仅保留采集分组选择；坐标统一在表格中编辑。旧方法的缓冲控件隐藏。
        capture = W.QHBoxLayout()
        capture.addWidget(W.QLabel('采集当前定位到选中跑点：'))
        self.kind = W.QComboBox()
        self.kind.addItems(['目标中心XY / yaw'])
        self.kind.currentIndexChanged.connect(self.select_row)
        capture.addWidget(self.kind)
        button = W.QPushButton('采集当前中心XY并应用此组')
        button.clicked.connect(lambda: self.point_command(3))
        capture.addWidget(button)
        capture.addStretch(1)
        v.addLayout(capture)
        self.x, self.y, self.yaw = W.QDoubleSpinBox(self), W.QDoubleSpinBox(self), W.QDoubleSpinBox(self)
        for field in (self.x, self.y, self.yaw):
            field.setRange(-50000, 50000)
            field.setDecimals(6)
            field.hide()
        self.order = W.QComboBox(self)
        self.order.addItems(['先X后Y', '先Y后X'])
        self.order.hide()
        self.rect = W.QComboBox(self)
        self.rect.addItems(RECTS)
        self.rect.currentIndexChanged.connect(self.select_rect)
        self.rect.hide()
        self.bounds = [W.QDoubleSpinBox(self) for _ in range(4)]
        for field in self.bounds:
            field.setRange(-50000, 50000)
            field.hide()
        self.rect_ready = W.QCheckBox(self)
        self.rect_ready.hide()
        self.route_editor.rects.itemSelectionChanged.connect(lambda: self.rect.setCurrentIndex(max(0, self.route_editor.rects.currentRow())))
        self.refresh_table()
        self.table.selectRow(0)

    def button(self, layout, title, row, col, callback):
        b = W.QPushButton(title)
        b.clicked.connect(callback)
        layout.addWidget(b, row, col)

    def batch_controls(self):
        box = W.QGroupBox('四个状态机入口：原地等视觉，每次执行三件')
        layout = W.QGridLayout(box)
        note = W.QLabel('按钮自动完成：mis_reset=1 → 等复位清零 → dbg_skip_align=0 → 设置动作 → 启动。\n'
                        'ID为车载槽1～3，按视觉选槽；抓回ID=0时自动按空槽1→2→3存料。完成三件停止，执行中先按 H 停止。\n'
                        '原地调试无需采点/地图；完整地图存在时沿用边界检查。放置无需先转180°，抓取仍锁陀螺0°。')
        note.setWordWrap(True)
        layout.addWidget(note, 0, 0, 1, 2)
        for kind, name, code in [(1, '① 抓取三件', '0x33'), (2, '② 放置三件', '0x31'),
                                 (3, '③ 码垛三件', '0x33'), (4, '④ 抓回三件', '0x33')]:
            cell = W.QWidget()
            cell_layout = W.QVBoxLayout(cell)
            cell_layout.setContentsMargins(0, 0, 0, 0)
            button = W.QPushButton(name + '（接收 ' + code + '）')
            button.setObjectName('batch_start_%d' % kind)
            button.setToolTip('先复位，再写 mis_debug_action=%d，最后写 mis_debug_visual_start=1；不需要手动赋值。' % kind)
            button.clicked.connect(lambda checked=False, value=kind: self.start_batch(value))
            cell_layout.addWidget(button)
            values = W.QLabel('mis_debug_action=%d；mis_debug_visual_start=1' % kind)
            values.setWordWrap(True)
            cell_layout.addWidget(values)
            layout.addWidget(cell, 1 + (kind - 1) // 2, (kind - 1) % 2)
        return box

    def ident(self, name):
        item = next((x for x in self.host.table.values() if x['name'] == name), None)
        if not item:
            raise ValueError('新固件参数缺失：' + name)
        return item['id']

    def commands(self, values):
        return ['W %d %.9f' % (self.ident(name), float(value)) for name, value in values]

    def queries(self, names):
        return ['Q %d' % self.ident(name) for name in names]

    def relative_controls(self):
        box = W.QGroupBox('底盘相对移动单测（场地坐标；与任务互斥，不发视觉完成信号）')
        grid = W.QGridLayout(box)
        self.relative_inputs = {}
        fields = [('base_rel_dx', 'ΔX mm（上为正）', -5000, 5000, 0),
                  ('base_rel_dy', 'ΔY mm（左为正）', -5000, 5000, 0),
                  ('base_rel_dyaw', 'Δyaw 度（定位正方向）', -180, 180, 0),
                  ('base_rel_speed', '平移速度 mm/s', .1, 3.402823466e38, 50),
                  ('base_rel_turn_speed', '转向速度 rad/s', .01, 1.5, .4),
                  ('base_rel_timeout_s', '超时停车 s', 1, 120, 20)]
        for i, (name, label, lo, hi, initial) in enumerate(fields):
            row, col = divmod(i, 3)
            field = W.QDoubleSpinBox()
            field.setRange(lo, hi)
            field.setDecimals(2)
            field.setValue(initial)
            field.setObjectName(name + '_input')
            self.relative_inputs[name] = field
            grid.addWidget(W.QLabel(label), row * 2, col)
            grid.addWidget(field, row * 2 + 1, col)
        self.relative_unmapped = W.QCheckBox('空地小步单测：地图未采完也可动（≤200mm / ≤90°；请先清空周围）')
        grid.addWidget(self.relative_unmapped, 4, 0, 1, 3)
        start = W.QPushButton('执行相对移动')
        start.setObjectName('base_relative_start')
        start.clicked.connect(lambda: self.start_relative())
        grid.addWidget(start, 5, 0)
        cancel = W.QPushButton('停止本次底盘单测')
        cancel.clicked.connect(lambda: self.write_one('base_rel_cmd', 2))
        grid.addWidget(cancel, 5, 1)
        stop = W.QPushButton('停止全部 H')
        stop.clicked.connect(self.stop)
        grid.addWidget(stop, 5, 2)
        self.relative_status = W.QLabel('等待新固件参数；此处位移是从当前定位加增量。')
        self.relative_status.setWordWrap(True)
        grid.addWidget(self.relative_status, 7, 0, 1, 3)
        for col, (title, axis) in enumerate([('只执行X位移', 'base_rel_dx'), ('只执行Y位移', 'base_rel_dy'), ('只执行相对转角', 'base_rel_dyaw')]):
            button = W.QPushButton(title)
            button.clicked.connect(lambda checked=False, name=axis: self.start_relative(name))
            grid.addWidget(button, 6, col)
        grid.setRowStretch(8, 1)
        return box

    def start_relative(self, axis=None):
        try:
            self.ident('base_rel_cmd')
            if int(self.host.mission_values.get('base_rel_active', 0)):
                self.host.log('底盘单测正在执行，请先停止本次单测')
                return
            values = [(name, field.value() if axis is None or name == axis or name not in ('base_rel_dx', 'base_rel_dy', 'base_rel_dyaw') else 0)
                      for name, field in self.relative_inputs.items()]
            if self.relative_unmapped.isChecked() and self.cache.get('field_guard_enabled', 1):
                dx, dy = values[0][1], values[1][1]
                if math.hypot(dx, dy) > 200 or abs(values[2][1]) > 90 or values[3][1] > 50 or values[4][1] > .5:
                    self.host.log('空地单测上限：合位移200mm、转角90度、50mm/s、0.5rad/s')
                    return
            if not self.begin_operation(): return
            values += [('base_rel_unmapped', int(self.relative_unmapped.isChecked())), ('base_rel_cmd', 1)]
            def submitted():
                self.transact(self.queries(['base_rel_state', 'base_rel_active',
                    'base_rel_target_x', 'base_rel_target_y', 'base_rel_target_yaw']), self.end_operation)
            self.transact(self.commands(values), submitted)
        except ValueError as error:
            self.fail(str(error) + '；需要重新编译烧录新固件')

    def transact(self, commands, done=None):
        if self.pending or self.queue:
            self.host.log('正在处理上一项配置，请等确认完成')
            return
        self.transaction_error = None
        self.queue = deque(commands)
        self.done = done
        self.advance()

    def advance(self):
        self.pending = None
        if not self.queue:
            done, self.done = self.done, None
            if done:
                done()
            return
        self.pending = self.queue.popleft()
        self.deadline = time.monotonic() + (8 if getattr(self.host,'bluetooth_mode',lambda:False)() else 3)
        self.sending = True
        try:
            if self.host.send(self.pending) is False:
                self.fail('串口未连接或发送失败')
        finally:
            self.sending = False

    def fail(self, text):
        self.generation += 1
        if self.config_operation: self.complete_snapshot = False
        self.config_operation = False
        self.operation_busy = False
        self.queue.clear()
        self.fast_snapshot = None
        self.pending = self.done = None
        self.transaction_error = text
        self.route_editor.editable(True)
        self.config_progress.setText('配置已停止：' + text)
        self.host.log('配置未完成：' + text)

    def tick(self):
        mode = self.host.mission_values.get('mis_skip_vision')
        if mode is not None and not self.operation_busy:
            blocked = self.skip_vision.blockSignals(True)
            self.skip_vision.setChecked(bool(mode))
            self.skip_vision.blockSignals(blocked)
        self.navigation_reason()
        if self.cache.get('field_guard_enabled') == 0:
            self.relative_unmapped.setChecked(False)
            self.relative_unmapped.setVisible(False)
        if self.operation_busy and not self.host.link:
            self.fail('串口已断开；请重连后重新读取')
        if self.pending and time.monotonic() > self.deadline:
            self.fail('整套快照回复超时；此次读取未写入板端参数' if self.fast_snapshot is not None else '板子回复超时；请重新读取核对')
        d = self.host.mission_values
        states = {0:'待命', 1:'执行中', 2:'已到位', 3:'已取消', 4:'任务占用/停止未复位',
                  5:'定位无帧或过期', 6:'地图/路径拦截', 7:'参数无效', 8:'超时停车', 9:'已停止'}
        state = d.get('base_rel_state', self.cache.get('base_rel_state'))
        if state is not None:
            get = lambda n: d.get(n, self.cache.get(n, 0))
            self.relative_status.setText('单测：%s | 目标 X %.1f / Y %.1f / yaw %.1f° | 地图故障 %d' % (
                states.get(int(state), str(state)), get('base_rel_target_x'), get('base_rel_target_y'),
                get('base_rel_target_yaw'), int(get('field_fault'))))
        if 'act_step'  not in d:
            self.status.setText('尚未收到任务实时数据；请连接板子并完成参数表加载。\n'
                                '坐标与四个状态机步号显示在窗口顶部；未收到时显示 --。')
            return
        action = {0: '空闲', 1: '抓取', 2: '放置', 3: '码垛', 4: '抓回'}
        waits = {1:'等区域',2:'等下一点',3:'跑点中',4:'等视觉新帧',5:'视觉过期',6:'动作/收尾',7:'本站完成',8:'ID无效',9:'槽已用',10:'停止',11:'区域不符',12:'定位过期',13:'步骤冻结',16:'跑点/地图未就绪'}
        number = lambda name: int(d.get(name, self.cache.get(name, 0)))
        progress = ('三件调试：%s 完成%d/3' % (action.get(number('mis_allowed'), '?'), number('mis_count'))
                    if number('mis_station') == 0 and number('mis_phase') == 2 else
                    '站%d 批%d 已完成%d件' % (number('mis_station'), number('mis_batch'), number('mis_count')))
        self.status.setText('%s | 点%d 阶段%d/轴%d | %s 第%d步 锁槽%d\n'
                            '位置(%.1f, %.1f, %.1f°) → 目标(%.1f, %.1f, %.1f°)\n'
                            '收到区域%d / 0x%02X ID%d | %s | 地图故障%d 命中%d 跑点故障%d | 本件耗时%dms\n抓取锁0°，当前陀螺%.2f°；定位帧龄%dms，视觉帧龄%dms' % (
                                progress, number('mis_nav_point'),
                                number('nav_phase'), number('nav_axis'), action.get(number('act_kind'), '?'), number('act_step'), number('act_slot'),
                                d.get('loc_x', 0), d.get('loc_y', 0), d.get('loc_yaw', 0),
                                d.get('mis_target_x', 0), d.get('mis_target_y', 0), d.get('mis_target_yaw', 0),
                                number('mis_rx_zone'), number('mis_rx_code'), number('mis_rx_slot'), waits.get(number('mis_wait'), '待命'),
                                number('field_fault'), number('field_hit'), number('nav_fault'), number('act_elapsed_ms'),
                                d.get('gyro_yaw', 0), number('mis_loc_age_ms'), number('mis_vision_age_ms')))
        if number('act_kind') == 4 and number('mis_rx_code') == 0x33 and number('mis_rx_slot') == 0:
            self.status.setText(self.status.text() + '\n抓回收到ID=0：本件锁定空槽%d，后续视觉帧不改本件槽号。' % number('act_slot'))

    def on_wire(self, line):
        if self.fast_snapshot is not None and line.startswith(('BEGIN N ', 'NP ', 'NF ', 'ND ', 'NS ', 'OK N ', 'ERR')):
            self.snapshot_wire(line)
            return
        if line.startswith('V '):
            try:
                _, ident, value = line.split()
                item = self.host.table.get(int(ident))
                if item:
                    self.cache[item['name']] = float(value)
            except (ValueError, KeyError):
                return
        if not self.pending:
            return
        if line.startswith('ERR'):
            self.fail(line)
        elif (self.pending.startswith('W ') and line == 'OK W') or (
                self.pending.startswith('Q ') and line.startswith('V ' + self.pending[2:] + ' ')):
            self.advance()

    def begin_operation(self, calibration=False):
        if not self.host.link or not self.host.parameters_loaded:
            self.host.log('参数表尚未加载完成，请先连接并等参数表加载成功。')
            return False
        if self.operation_busy:
            self.host.log('上一项操作尚未确认完成，请稍候')
            return False
        self.operation_busy = True
        self.config_operation = calibration
        if calibration: self.route_editor.editable(False)
        self.operation_started = time.monotonic()
        return True

    def end_operation(self):
        self.operation_busy = False
        self.config_operation = False
        self.route_editor.editable(True)

    def write_one(self, name, value):
        if not self.begin_operation(): return
        try:
            self.transact(self.commands([(name, value)]), self.end_operation)
        except ValueError as e:
            self.fail(str(e))

    def stop(self):
        self.fail('人工停止，取消待发送配置')
        self.host.send('H')

    def reverse_axis(self, name):
        if not self.begin_operation(): return
        def read():
            value = 1 - int(self.cache[name])
            def changed():
                self.complete_snapshot = False
                self.config = blank_config()
                self.refresh_table()
                self.end_operation()
                self.host.log('轴向已修改，板子已停止，旧采点失效；重新读取、确认方向，再现场采集')
            self.transact(self.commands([('mis_stop', 1), (name, value)]), changed)
        try:
            self.transact(self.queries([name]), read)
        except ValueError as e:
            self.fail(str(e))

    def reset_then(self, values):
        if (int(self.host.mission_values.get('act_kind', 0)) or int(self.host.mission_values.get('mis_nav_running', 0)) or
                int(self.host.mission_values.get('base_rel_active', 0))):
            self.host.log('当前动作或跑点正在执行，请先停止H')
            return
        if not self.begin_operation(): return
        deadline = time.monotonic() + 3
        generation = self.generation
        def poll():
            if generation != self.generation: return
            def checked():
                if self.cache.get('mis_reset') == 0:
                    self.transact(self.commands(values), self.end_operation)
                elif time.monotonic() < deadline:
                    QtCore.QTimer.singleShot(30, poll)
                else:
                    self.fail('任务复位没有完成')
            self.transact(self.queries(['mis_reset']), checked)
        self.transact(self.commands([('mis_reset', 1)]), poll)

    def enter_station(self, mode):
        values = [('mis_skip_vision', int(self.skip_vision.isChecked()) if mode == 1 else 0),
                  ('dbg_skip_align', 0), ('mis_debug_grabback', int(self.back_phase.isChecked())),
                  ('mis_debug_station', self.station.currentIndex() + 1), ('mis_debug_enter', mode)]
        try:
            self.reset_then(values)
        except ValueError as e:
            self.fail(str(e))

    def start_batch(self, kind):
        try:
            values = [('mis_debug_action', kind), ('dbg_skip_align', 0),
                      ('mis_debug_visual_start', 1)]
            self.reset_then(values)
        except ValueError as e:
            self.fail(str(e))

    def wait_edit(self, prefix, before, done, deadline=None):
        generation = self.generation
        deadline = deadline or time.monotonic() + 3
        def checked():
            if generation != self.generation: return
            if self.cache.get(prefix + '_seq', 0) == before:
                if time.monotonic() > deadline:
                    self.fail('编辑未被主循环处理')
                else:
                    QtCore.QTimer.singleShot(30, lambda: self.wait_edit(prefix, before, done, deadline) if generation == self.generation else None)
            elif self.cache.get(prefix + '_result') != 1:
                self.fail('固件编辑结果=%s（2运行中，3值无效，4定位过期）' % self.cache.get(prefix + '_result'))
            else:
                done()
        self.transact(self.queries([prefix + '_seq', prefix + '_result']), checked)

    def edit(self, prefix, values, op, read_names, done):
        def sequence_read():
            before = self.cache[prefix + '_seq']
            def submitted():
                self.wait_edit(prefix, before, lambda: self.transact(self.queries(read_names), done))
            self.transact(self.commands(values + [(prefix + '_cmd', op)]), submitted)
        self.transact(self.queries([prefix + '_seq']), sequence_read)

    def point_command(self, op):
        departure = getattr(self, 'departure_editor', None)
        if departure is not None and self.route_editor.tabs.currentWidget() is departure:
            if op == 3:
                if departure.capture(): departure.apply()
            elif op == 2: departure.apply()
            elif op == 1: self.read_all()
            else: self.host.log('请在过渡点表中勾选启用并应用本行')
            return
        if self.route_editor.tabs.currentIndex() != 0:
            self.host.log('请先切到13个跑点表并选中要采集的点')
            return
        if not self.complete_snapshot:
            self.host.log('请先读取整套配置，或加载完整路线JSON')
            return
        if not self.begin_operation(True): return
        row = max(0, self.table.currentRow())
        kind = self.kind.currentIndex()
        p = self.config['points'][row]
        draft_ready = p['ready']
        baseline = self.route_editor.baseline_points[row]
        write_ready = (baseline['ready'] if baseline is not None else 0) if op == 3 else p['ready']
        def received():
            self.point_received(row, kind)
            if op == 3:
                bit = 1 << kind
                p['ready'] = (draft_ready & ~bit) | (int(self.cache['nav_edit_ready']) & bit)
                self.refresh_table(row)
            self.end_operation()
        try:
            values = [('nav_edit_point', row + 1), ('nav_edit_kind', self.kind.currentIndex()),
                      ('nav_edit_order', self.order.currentIndex()), ('nav_edit_ready', write_ready),
                      ('nav_edit_x', self.x.value()), ('nav_edit_y', self.y.value()), ('nav_edit_yaw', self.yaw.value())]
            self.edit('nav_edit', values, op, self.point_names(), received)
        except ValueError as e:
            self.fail(str(e))

    @staticmethod
    def point_names():
        return ['nav_edit_x', 'nav_edit_y', 'nav_edit_yaw', 'nav_edit_order', 'nav_edit_ready']

    def point_received(self, row, kind):
        p = self.config['points'][row]
        key = ['target', 'begin', 'end'][kind]
        p[key] = [self.cache['nav_edit_x'], self.cache['nav_edit_y']] + ([self.cache['nav_edit_yaw']] if kind == 0 else [])
        p['order'] = int(self.cache['nav_edit_order'])
        p['ready'] = int(self.cache['nav_edit_ready'])
        self.route_editor.group_readback(row, kind)
        self.refresh_table(row)
        self.select_row()

    def rect_command(self):
        if not self.begin_operation(True): return
        row = self.rect.currentIndex()
        try:
            values = [('field_edit_index', row + 1), ('field_edit_ready', int(self.rect_ready.isChecked()))]
            values += list(zip(['field_edit_x_min', 'field_edit_x_max', 'field_edit_y_min', 'field_edit_y_max'], [e.value() for e in self.bounds]))
            self.edit('field_edit', values, 2, self.rect_names(), lambda: (self.rect_received(row), self.end_operation()))
        except ValueError as e:
            self.fail(str(e))

    @staticmethod
    def rect_names():
        return ['field_edit_x_min', 'field_edit_x_max', 'field_edit_y_min', 'field_edit_y_max', 'field_edit_ready']

    def rect_received(self, row):
        self.config['rectangles'][row] = dict(bounds=[self.cache[n] for n in self.rect_names()[:4]], ready=int(self.cache['field_edit_ready']))
        self.select_rect()
        self.route_editor.baseline_rects[row] = copy.deepcopy(self.config['rectangles'][row])
        self.route_editor.refresh_aux()

    def read_all(self):
        if not any(item['name'] == 'route_snapshot_version' for item in self.host.table.values()):
            self.host.log('旧固件使用逐项读取；烧录新固件后支持整套快速快照。')
            return self.read_all_legacy()
        if not self.begin_operation(True): return
        self.complete_snapshot = False
        self.fast_snapshot = dict(points={}, rectangles={}, departures={}, settings=None, seq=None, area=None)
        self.pending = 'N'
        self.deadline = time.monotonic() + (8 if getattr(self.host,'bluetooth_mode',lambda:False)() else 3)
        self.config_progress.setText('快速读取：等待板端整套快照（21行）…')
        self.sending = True
        try:
            if self.host.send('N') is False: self.fail('快照请求发送失败')
        finally:
            self.sending = False

    def snapshot_wire(self, line):
        snapshot = self.fast_snapshot
        if snapshot is None: return
        parts = line.split()
        self.deadline = time.monotonic() + (8 if getattr(self.host,'bluetooth_mode',lambda:False)() else 3)
        if time.monotonic()-self.operation_started>30:
            self.fail('路线快照总时间超过30秒，请检查连接');return
        try:
            if line.startswith('BEGIN N '):
                if len(parts) not in (6,7) or parts[:2]!=['BEGIN','N'] or parts[2] not in ('3','4') or parts[4:6]!=['13','5']:
                    raise ValueError('路线快照版本不符，需要N3或N4')
                if (parts[2]=='3' and len(parts)!=6) or (parts[2]=='4' and len(parts)!=7):
                    raise ValueError('区域快照表头长度不符')
                snapshot['area']=int(parts[6]) if parts[2]=='4' else 1
                if snapshot['area'] not in (1,2):raise ValueError('快照启停区无效')
                if snapshot['seq'] is not None: raise ValueError('快照重复表头')
                snapshot['seq'] = int(parts[3])
            elif parts[0] in ('NP', 'NF'):
                if snapshot['seq'] is None: raise ValueError('快照缺少表头')
                point = parts[0] == 'NP'
                if len(parts) != (11 if point else 7): raise ValueError('快照行长度不符')
                index = int(parts[1]) - 1
                rows = snapshot['points' if point else 'rectangles']
                if not 0 <= index < (13 if point else 5) or index in rows: raise ValueError('快照行号重复/越界')
                numbers = [float(x) for x in parts[2:]]
                if not all(math.isfinite(x) for x in numbers): raise ValueError('快照含无效数值')
                if point:
                    rows[index] = dict(name=POINTS[index][0], target=numbers[:3], begin=numbers[3:5],
                                       end=numbers[5:7], order=int(parts[9]), ready=int(parts[10]))
                else:
                    rows[index] = dict(bounds=numbers[:4], ready=int(parts[6]))
                self.config_progress.setText('快速读取：%d / 19 行' % (len(snapshot['points']) + len(snapshot['rectangles'])))
            elif parts[0] == 'ND':
                if len(parts)!=7 or snapshot['seq'] is None:raise ValueError('出发点快照不符')
                index=int(parts[1])-1
                values=[float(x) for x in parts[2:]]
                if index not in (0,1) or index in snapshot['departures'] or not all(math.isfinite(x) for x in values) or values[3] not in (0,1) or values[4] not in (0,1):raise ValueError('出发点快照无效')
                snapshot['departures'][index]=dict(name='raw_exit_%d'%(index+1),target=values[:3],order=int(values[3]),ready=int(values[4]))
            elif parts[0] == 'NS':
                if len(parts) != 16 or snapshot['seq'] is None or snapshot['settings'] is not None:
                    raise ValueError('快照设置行不符')
                numbers = [float(x) for x in parts[1:9]]
                names = ['field_body_length_mm','field_body_width_mm','field_margin_mm','field_edge_margin_mm',
                         'field_lookahead_s','field_reverse_x','field_reverse_y','field_edge_tolerance_mm']
                snapshot['settings'] = dict(zip(names, numbers))
                snapshot['flags'] = [int(x) for x in parts[9:]]
                flags = snapshot['flags']
                if flags[0] not in (0,1) or flags[1] not in (0,1) or flags[5] not in (0,1) or not 0 <= flags[2] <= 6 or not 0 <= flags[3] <= 6 or not 0 <= flags[4] <= 4 or flags[6] not in (0,1):
                    raise ValueError('快照状态越界')
            elif line.startswith('OK N '):
                if len(parts) != 3 or int(parts[2]) != snapshot['seq'] or len(snapshot['points']) != 13 or len(snapshot['rectangles']) != 5 or len(snapshot['departures']) != 2 or snapshot['settings'] is None:
                    raise ValueError('整套快照缺行或结束序号不符')
                config = blank_config()
                config.update(points=[snapshot['points'][i] for i in range(13)],
                              rectangles=[snapshot['rectangles'][i] for i in range(5)],
                              departures=[snapshot['departures'][i] for i in range(2)],settings=snapshot['settings'])
                if snapshot['flags'][5]:
                    config.update(source='onsite_seeded_estimate', estimate_notes=['板端默认含估算点，需现场逐点核对。'])
                    for p in config['points']: p['planning_note'] = '板端调试初值（含估算），待核对'
                config = validate_config(config)
                config['start_area']=snapshot['area']
                config['profile_flags']=[snapshot['flags'][i] for i in (0,1,6)]
                self.config = config
                self.cache['nav_start_area']=snapshot['area']
                self.host.mission_values['nav_start_area']=snapshot['area']
                self.cache.update(config['settings'])
                self.cache.update(zip(['field_axes_confirmed','field_guard_enabled','field_fault','field_hit','nav_fault','route_config_estimated','field_warn_only'], snapshot['flags']))
                self.fast_snapshot = None
                self.pending = None
                self.complete_snapshot = True
                self.route_editor.board_snapshot()
                if hasattr(self,"departure_editor"):self.departure_editor.refresh()
                self.end_operation()
                self.refresh_table(); self.select_row(); self.select_rect()
                elapsed = time.monotonic() - self.operation_started
                self.config_progress.setText('启停区%d整套表已读取：13主点 / 2出发点 / 5边界，耗时 %.2fs。' % (self.config['start_area'],elapsed))
                self.host.log('整套快速读取完成：%.2fs，未修改板端编辑窗口或运行目标。' % elapsed)
            elif line.startswith('ERR'):
                raise ValueError(line)
        except (ValueError, KeyError, TypeError, IndexError) as error:
            self.fail('快照读取未完成：' + str(error))

    def change_skip_vision(self, checked):
        if not self.begin_operation(): return
        try:
            def written():
                self.transact(self.queries(['mis_skip_vision']), self.end_operation)
            self.transact(self.commands([('mis_skip_vision', int(checked))]), written)
        except ValueError as error:
            self.fail(str(error))

    def next_point(self):
        d = self.host.mission_values
        if int(d.get('act_kind', 0)) or int(d.get('base_rel_active', 0)):
            self.host.log('当前动作/底盘单测正在执行，请先停止')
            return
        phase = int(d.get('mis_phase', 0))
        if phase in (0, 4):
            self.reset_then([('mis_skip_vision', int(self.skip_vision.isChecked())),
                             ('mis_auto_nav', 0), ('mis_debug_station', self.station.currentIndex()+1),
                             ('mis_debug_enter', 1), ('mis_next', 1)])
        elif phase == 1 or (phase == 2 and self.skip_vision.isChecked()):
            if not self.begin_operation(): return
            self.transact(self.commands([('mis_skip_vision', int(self.skip_vision.isChecked())),
                                         ('mis_next', 1)]), self.end_operation)
        else:
            self.host.log('本站已进入视觉/结束阶段；要重跑请点“从本站跑点开始”')

    def navigation_reason(self):
        d = self.host.mission_values
        get = lambda name, fallback=0: d.get(name, self.cache.get(name, fallback))
        fault = int(get('field_fault'))
        nav = int(get('nav_fault'))
        guard = self.cache.get('field_guard_enabled', d.get('field_guard_enabled'))
        if guard == 0:
            text = '场地外边界 / 四禁区限制：已关闭；跑点无需地图或边界确认。'
            if nav in (1,4):
                text += ' 当前跑点未启用或参数无效，请核对当前点。'
            if self.nav_reason.text() != text: self.nav_reason.setText(text)
            return
        reasons = {1:'地图/轴向未确认',2:'地图参数无效',3:'中心在外框之外',4:'中心在禁区内',5:'定位无帧/过期',6:'轴向改变，旧点失效'}
        hit = int(get('field_hit'))
        limit = int(get('field_limit'))
        boundary = '外框' if hit == 1 else '禁区%d' % (hit-1) if 2 <= hit <= 5 else '地图/定位'
        text = ''
        if get('field_warn_only',1) and (get('nav_conflict') or limit==3):
            text='中心安全线冲突：仅标注，继续行驶，不触发导航停止。'
        elif nav:
            text = '跑点被拦截：' + {1:'当前目标未启用',2:'中心线地图未就绪',3:boundary+'挡住当前路线，请改目标或轴顺序',4:'跑点参数无效'}.get(nav,str(nav))
        elif limit:
            text = boundary + ('附近减速' if limit == 1 else '挡住本次向外移动')
        elif fault:
            text = '最近边界记录：' + reasons.get(fault,str(fault))
        if fault == 3 and self.complete_snapshot and all(n in d for n in ('loc_x','loc_y')):
            edge = self.config['rectangles'][0]['bounds']
            text += '；中心(%.1f, %.1f)，安全线X[%g,%g] Y[%g,%g]' % (d['loc_x'],d['loc_y'],*edge)
        if self.nav_reason.text() != text: self.nav_reason.setText(text)

    def read_all_legacy(self):
        if not self.begin_operation(True): return
        self.complete_snapshot = False
        tasks = deque([(i, k) for i in range(13) for k in range(3)] + [(i, -1) for i in range(5)])
        generation = self.generation
        self.config_progress.setText('读取整套：先读取整车尺寸和轴向参数…')
        def next_item():
            if generation != self.generation: return
            self.config_progress.setText('读取整套：已完成 %d / 44 组' % (44 - len(tasks)))
            if not tasks:
                self.complete_snapshot = True
                self.route_editor.board_snapshot()
                if hasattr(self,"departure_editor"):self.departure_editor.refresh()
                self.end_operation()
                self.refresh_table()
                self.host.log('整套实测配置已读取，可保存或编辑')
                return
            row, kind = tasks.popleft()
            if kind >= 0:
                self.edit('nav_edit', [('nav_edit_point', row + 1), ('nav_edit_kind', kind)], 1,
                          self.point_names(), lambda: (self.point_received(row, kind), next_item()))
            else:
                self.edit('field_edit', [('field_edit_index', row + 1)], 1,
                          self.rect_names(), lambda: (self.rect_received(row), next_item()))
        try:
            def settings_read():
                self.config['settings'] = {name: self.cache.get(name, 0 if name=='field_edge_tolerance_mm' else self.config['settings'][name]) for name in self.config['settings']}
                next_item()
            self.host._qpending = []
            self.transact(self.queries([n for n in self.config['settings'] if any(i['name']==n for i in self.host.table.values())]), settings_read)
        except ValueError as e:
            self.fail(str(e))

    def apply_all(self):
        self.route_editor.apply_changes(full=True)

    def refresh_table(self, row=None):
        self.route_editor.refresh_points(row)
        if row is None:
            self.route_editor.refresh_aux()
            if hasattr(self,"departure_editor"):self.departure_editor.refresh()

    def select_row(self):
        row = max(0, self.table.currentRow())
        p = self.config['points'][row]
        xy = p[['target', 'begin', 'end'][self.kind.currentIndex()]]
        self.x.setValue(xy[0])
        self.y.setValue(xy[1])
        self.yaw.setValue(p['target'][2])
        self.order.setCurrentIndex(p['order'])

    def select_rect(self):
        b = self.config['rectangles'][self.rect.currentIndex()]
        for editor, value in zip(self.bounds, b['bounds']):
            editor.setValue(value)
        self.rect_ready.setChecked(bool(b['ready']))

    def corner_capture(self, second):
        if time.monotonic() - getattr(self, 'pose_timestamp', 0) > 1 or self.host.mission_values.get('mis_loc_age_ms', 1000) > 500:
            self.host.log('当前定位不新鲜，不能采集边界角点')
            return
        xy = (self.host.mission_values['loc_x'], self.host.mission_values['loc_y'])
        if not second:
            self.corner_a = xy
            self.host.log('角点A已记录；把车体中心放到另一个实测参考点后记录B')
        elif hasattr(self, 'corner_a'):
            x, y = self.corner_a
            for editor, value in zip(self.bounds, [min(x, xy[0]), max(x, xy[0]), min(y, xy[1]), max(y, xy[1])]):
                editor.setValue(value)
            self.rect_ready.setChecked(False)
            self.host.log('两个角点已填入界面；核对边界后勾选实测确认并应用')
        else:
            self.host.log('请先记录角点A')

    def save_json(self):
        if self.route_editor.invalid:
            self.host.log('表格存在无效输入，请修正后再保存')
            return
        if self.operation_busy:
            self.host.log("请等当前板上操作确认完成")
            return
        if not self.complete_snapshot:
            self.host.log('需要先读取完整配置')
            return
        default_name='simulation_route.json' if getattr(self.host,'simulation_mode',False) else 'onsite_route_area%d.json'%self.config.get('start_area',1)
        filename, _ = W.QFileDialog.getSaveFileName(self, '保存现场实测路线', default_name, 'JSON (*.json)')
        if filename:
            Path(filename).write_text(json.dumps(validate_config(self.config), ensure_ascii=False, indent=2), encoding='utf-8')
            self.host.log('已保存实测路线：' + filename)

    def load_json(self):
        if self.operation_busy:
            self.host.log("请等当前板上操作确认完成")
            return
        filename, _ = W.QFileDialog.getOpenFileName(self, '加载现场实测路线', '', 'JSON (*.json)')
        if filename:
            try:
                candidate = validate_config(json.loads(Path(filename).read_text(encoding='utf-8')))
                active=int(self.cache.get('nav_start_area',1))
                if candidate['start_area']!=active:
                    raise ValueError('文件属于启停区%d，请先切换到该区再加载'%candidate['start_area'])
                self.config = candidate
                self.complete_snapshot = True
                self.route_editor.invalid.clear()
                self.refresh_table()
                self.select_row()
                self.select_rect()
                self.host.log('已加载到面板，尚未应用到板子RAM')
                if self.config.get('source') == 'onsite_seeded_estimate':
                    self.config_progress.setText('估算调试路线：保留原测量备份；地图与转向点待实车低速核对。')
                    self.host.log('当前为实测锚点+规则图估算初值，不代表已实测通过。')
            except (ValueError, KeyError, TypeError) as e:
                self.host.log('配置未加载：' + str(e))

    def save_source(self):
        if getattr(self.host,'simulation_mode',False):
            self.host.log('离线仿真配置不写入实车源码；请退出仿真后读取实车配置。')
            return
        if self.route_editor.invalid:
            self.host.log('表格存在无效输入，请修正后再保存')
            return
        if self.operation_busy:
            self.host.log("请等当前板上操作确认完成")
            return
        if not self.complete_snapshot:
            self.host.log('需要先读取完整配置')
            return
        try:
            filename = firmware_root(required=True) / 'USER/agv_navigation.c'
            backup = write_source(self.config, filename)
            self.host.log('已写入本工程实测导航参数，原文件备份：%s；需要重新编译烧录' % backup)
        except (ValueError, KeyError, OSError) as e:
            self.host.log('源码未写入：' + str(e))
