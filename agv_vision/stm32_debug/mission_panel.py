"""跑点与视觉全流程专用面板；复用现有串口、参数确认和路线编辑。"""
import csv
import sys
import time
from datetime import datetime

from PyQt5 import QtCore, QtWidgets as W
from agv_setup_panel import STATIONS
from route_checks import check_route
from agv_observe_panel import KINDS, STEP_TEXT
import dbg_panel
from panel_paths import log_directory


# 与板端 station_zone / station_point 对应，12和13共用一次返程请求。
STATION_ZONES = (1, 2, 3, 4, 2, 3, 4, 0)
POINT_SIGNALS = {
    1: '区域1 → 回0x39 → 0x81任务码 / 0x22搜索（可选）',
    3: '区域2 → 回0x39 → 0x33抓取 ×3',
    4: '启用时先到过渡①；到本点才回0x39 → 0x31放置 ×3，再发0x33抓回 ×3',
    6: '区域4 → 回0x39 → 0x31平面放置 ×3',
    8: '区域2 → 回0x39 → 0x33抓取 ×3',
    9: '启用时先到过渡②；到本点才回0x39 → 0x31放置 ×3，再发0x33抓回 ×3',
    11: '区域4 → 回0x39 → 0x33码垛 ×3',
    12: '区域0 → 返程过渡，自动接点13',
    13: '沿用区域0请求 → 返回当前所选启停区后回0x39',
}
RUN_POINT_IDS = tuple(POINT_SIGNALS)
ACTION_CODES = {1: '0x33', 2: '0x31', 3: '0x33', 4: '0x33'}
WAIT_TEXT = {
    0: '等待启动', 1: '等待区域指令', 2: '等待点击下一跑点', 3: '正在跑点',
    4: '等待视觉新坐标', 5: '视觉坐标已过期', 6: '状态机执行中',
    7: '本站完成，等待视觉请求下一站', 8: '视觉槽号无效', 9: '此槽已经完成',
    10: '已停止', 11: '区域请求与当前站序不符', 12: '全场定位无数据或已过期',
    13: '步骤被人工冻结', 14: '正在按视觉请求小步搜索物块', 15: '原料搜索超时，已停车',
    16: '启动被拒绝，请看下方原因',
}
LOC_RECOVERY_NAMES = (
    'loc_recovery_state', 'loc_recovery_result', 'loc_recovery_count',
    'loc_lost_point', 'loc_lost_phase', 'loc_lost_axis', 'loc_lost_stage', 'loc_gap_ms',
    'loc_lost_x', 'loc_lost_y', 'loc_lost_yaw',
    'loc_received_x', 'loc_received_y', 'loc_received_yaw',
    'loc_resumed_x', 'loc_resumed_y', 'loc_resumed_yaw',
)
TRACE_NAMES = (
    'loc_x', 'loc_y', 'loc_yaw', 'gyro_yaw', 'mis_target_x', 'mis_target_y', 'mis_target_yaw',
    'manual_tx39_count','manual_tx43_count','act_tray_next',
    'mis_station', 'mis_nav_point', 'mis_phase', 'mis_wait', 'mis_nav_running', 'nav_phase', 'nav_axis',
    'nav_fault', 'nav_stage', 'nav_conflict', 'nav_conflict_hit', 'field_warn_only', 'nav_command_x', 'nav_command_y', 'nav_command_yaw', 'field_fault', 'field_guard_enabled', 'mis_skip_vision', 'mis_auto_nav', 'mis_loc_age_ms',
    'mis_rx_code', 'mis_rx_zone', 'mis_rx_slot', 'mis_rx_x', 'mis_rx_y', 'mis_rx_yaw',
    'mis_vision_age_ms', 'act_kind', 'act_step', 'mis_count', 'mis_tx39_count', 'act_tx43_count',
    'mis_nav_speed', 'mis_nav_turn_speed', 'nav_yaw_P', 'nav_yaw_error', 'nav_turn_first', 'nav_turning', 'nav_start_area', 'mis_search_state', 'servo_dbg_state', 'servo_stable',
    'mis_stop', 'mis_next', 'mis_allowed', 'act_wait', 'act_slot', 'hold_case', 'base_rel_active',
    'agv_w0_t','agv_w1_t','agv_w2_t','agv_w3_t','field_limit','field_hit','field_center_mode','nav_simple_version',
    *LOC_RECOVERY_NAMES,
)


class MissionWorkspace(W.QWidget):
    def __init__(self, host):
        super().__init__()
        self.host, self.panel = host, host.setup_panel
        self.trace_file = self.trace_writer = None
        self.trace_session = None
        self.last_trace = 0
        self.speed_dirty = set()
        self.speed_session = None
        self.preflight_session = None
        outer = W.QVBoxLayout(self)
        outer.setContentsMargins(0,0,0,0)
        scroll=W.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(W.QFrame.NoFrame)
        content=W.QWidget()
        layout = W.QVBoxLayout(content)
        self.content_layout=layout
        scroll.setWidget(content)
        outer.addWidget(scroll)
        from start_area_panel import StartAreaSelector
        self.area_selector = StartAreaSelector(host)
        layout.addWidget(self.area_selector)
        self.progress = W.QLabel('连接后显示当前站、跑点和等待原因')
        self.progress.setStyleSheet('font-size:19px;font-weight:bold;color:#167')
        self.progress.setWordWrap(True)
        layout.addWidget(self.progress)
        self.heading = W.QLabel('目标航向 --°    全场定位 yaw --°    陀螺仪 Z --°')
        self.heading.setStyleSheet('font-size:18px;font-weight:bold')
        self.heading.setWordWrap(True)
        layout.addWidget(self.heading)
        recovery_row = W.QHBoxLayout()
        self.loc_recovery = W.QLabel('定位接续等待回传')
        self.loc_recovery.setWordWrap(True)
        recovery_row.addWidget(self.loc_recovery, 1)
        self.reset_loc = W.QPushButton('清定位接续')
        self.reset_loc.setToolTip('按停止 H，重新建立 Action 原点，再点这里清除接续补偿。')
        self.reset_loc.setEnabled(False)
        self.reset_loc.clicked.connect(lambda: self.panel.write_one('loc_recovery_clear', 1))
        recovery_row.addWidget(self.reset_loc)
        layout.addLayout(recovery_row)
        self.visual = W.QLabel('等待视觉数据')
        self.visual.setWordWrap(True)
        layout.addWidget(self.visual)
        self.expected_signal = W.QLabel('连接后显示当前阶段所需的视觉信号')
        self.expected_signal.setWordWrap(True)
        layout.addWidget(self.expected_signal)
        self.guard = W.QLabel('边界使用车体中心安全线；起点中心(0,0)，不再额外扣车身尺寸。')
        layout.addWidget(self.guard)
        self.boundary_mode=W.QComboBox()
        self.boundary_mode.addItems(['边界：只提示冲突，继续行驶（调试默认）','边界：拦截冲突并减速','边界：关闭几何检查', 'ring_shift_id', 'ring_shift_state', 'ring_shift_reason', 'ring_shift_wait_cause', 'ring_shift_wait_ms'])
        self.boundary_mode.setToolTip('提示模式不因外框/禁区停止或减速；H、定位过期和非法参数仍停车。')
        self.boundary_mode.currentIndexChanged.connect(self.apply_boundary_mode)
        layout.addWidget(self.boundary_mode)

        grid = W.QGridLayout()
        self.station = W.QComboBox()
        self.station.addItems(STATIONS)
        grid.addWidget(W.QLabel('选择开始站'), 0, 0)
        grid.addWidget(self.station, 0, 1)
        self.add_button(grid, '① 从所选站逐点试跑（跳过视觉）', 1, 0, self.start_points)
        self.add_button(grid, '② 下一跑点', 1, 1, self.next_point)
        self.add_button(grid, '启动全流程并发0x45', 2, 0, self.start_full_flow)
        self.add_button(grid, '从所选站开始视觉联调', 2, 1, self.start_station_flow)
        layout.addLayout(grid)
        manual=W.QHBoxLayout()
        for title,value in [('手动发0x39（只通知视觉到站）',1),('手动发0x43（只通知视觉本件完成）',3)]:
            button=W.QPushButton(title)
            button.setToolTip('只发信号，不改变下位机当前站序、件数、动作或跑点进度。')
            button.clicked.connect(lambda checked=False,v=value:self.panel.write_one('test_send_resp',v))
            manual.addWidget(button)
        layout.addLayout(manual)
        note = W.QLabel('只调点：点①开始第一点，停车后点②。视觉程序就绪后，点屏幕启动或“启动全流程并发0x45”，无需另行开放视觉。\n'
                        '路线按原编号运行 1 → 3 → 4 → 6 → 8 → 9 → 11 → 12 → 13。点12是返程过渡，视觉模式到点13才发返程0x39。')
        note.setWordWrap(True)
        layout.addWidget(note)
        speed = W.QGroupBox('跑点速度（输入后点应用；右侧是板上实际值）')
        speed_bar = W.QHBoxLayout(speed)
        self.speed_fields = {}
        for name, title, minimum, maximum, initial in (
                ('mis_nav_speed', '平移 mm/s', .1, 3.402823466e38, 500),
                ('mis_nav_turn_speed', '转向 rad/s（0不限）', 0, 3.402823466e38, 2.0),
                ('nav_yaw_P', '纠航向P', .1, 30, 6)):
            field = W.QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setDecimals(2)
            field.setValue(initial)
            field.valueChanged.connect(lambda value, n=name: self.speed_dirty.add(n))
            self.speed_fields[name] = field
            speed_bar.addWidget(W.QLabel(title))
            speed_bar.addWidget(field)
        self.turn_first = W.QCheckBox('先转后走')
        self.turn_first.setChecked(True)
        self.turn_first.setToolTip('勾选：每个新目标航向先原地转到位再平移；取消：边走边转。停车后点应用速度。')
        self.turn_first.toggled.connect(lambda checked: self.speed_dirty.add('nav_turn_first'))
        speed_bar.addWidget(self.turn_first)
        button = W.QPushButton('应用速度')
        button.clicked.connect(self.apply_speed)
        speed_bar.addWidget(button)
        self.speed_actual = W.QLabel('板上：未读取')
        speed_bar.addWidget(self.speed_actual)
        layout.addWidget(speed)

        extra = W.QGroupBox('单独验证四个状态机 / 手动发信号（展开使用）')
        extra.setCheckable(True)
        extra.setChecked(False)
        extra_layout = W.QVBoxLayout(extra)
        extra_body = W.QWidget()
        extra_body_layout = W.QVBoxLayout(extra_body)
        actions = W.QHBoxLayout()
        for kind in range(1, 5):
            button = W.QPushButton('%s三件' % KINDS[kind])
            button.clicked.connect(lambda checked=False, k=kind: self.start_batch(k))
            actions.addWidget(button)
        extra_body_layout.addWidget(W.QLabel('原地等待视觉：放置接收0x31，其余接收0x33；槽号取视觉ID，完成三件后停。'))
        extra_body_layout.addLayout(actions)
        extra_layout.addWidget(extra_body)
        extra_body.hide()
        extra.toggled.connect(extra_body.setVisible)
        layout.addWidget(extra)
        self.record = W.QCheckBox('自动记录本次跑点坐标、两种航向、步骤和视觉数据')
        self.record.setChecked(True)
        layout.addWidget(self.record)
        self.record_path = W.QLabel('记录位置：' + str(log_directory() / 'mission'))
        self.record_path.setWordWrap(True)
        self.record_path.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.record_path)
        layout.addStretch(1)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)

    @staticmethod
    def add_button(grid, title, row, column, callback):
        button = W.QPushButton(title)
        tips={
            '①':'清任务进度，从所选站的第一个点开始；跳过视觉作业。到每一个点都会停车，下一次点②继续。',
            '②':'只放行当前等待的一个跑点，不重置进度。状态机或相对移动占用时不能启动。',
            '启动视觉':'清任务进度，关闭跳过视觉，等待视觉发扫码区0x21；收到请求后本站各点连续跑。',
            '从所选站开始视觉':'清任务进度，从所选站开始连续跑点，到站发39并开放本站状态机；视觉也要在同一阶段。'}
        for prefix,tip in tips.items():
            if title.startswith(prefix):button.setToolTip(tip)
        button.setMinimumHeight(38)
        button.clicked.connect(callback)
        grid.addWidget(button, row, column)
        return button

    def apply_boundary_mode(self):
        if not self.panel.begin_operation():return
        try:
            mode=self.boundary_mode.currentIndex()
            self.panel.transact(self.panel.commands([('field_guard_enabled',int(mode!=2)),
                ('field_warn_only',int(mode==0))]),self.panel.end_operation)
        except ValueError as error:self.panel.fail(str(error))

    def start(self, skip, selected):
        # 先让任务复位完成，再逐条确认模式、速度策略及启动入口。
        if getattr(self.host,'simulation_mode',False):
            controls=self.host.simulation_controls
            if controls.link:
                controls.link.engine.sim_fault(11,self.station.currentIndex()+1 if selected else 1)
        values = [('field_guard_enabled', int(self.boundary_mode.currentIndex()!=2)), ('field_warn_only',int(self.boundary_mode.currentIndex()==0)), ('mis_skip_vision', int(skip)),
                  ('mis_auto_nav', 0 if skip else 1), ('dbg_skip_align', 0),
                  ('mis_debug_grabback', 0)]
        if selected:
            values += [('mis_debug_station', self.station.currentIndex() + 1),
                       ('mis_debug_enter', 1)]
            if skip: values += [('mis_next', 1)]
        try:
            self.panel.reset_then(values)
        except ValueError as error:
            self.panel.fail(str(error))

    def start_points(self):
        self.start(True, True)

    def start_full_flow(self):
        self.panel.write_one('test_send_resp', 4)  # 与屏幕同入口，准备完成后才通知NX。

    def start_station_flow(self):
        self.start(False, True)

    def start_batch(self, kind):
        try:
            self.panel.reset_then([('field_guard_enabled', int(self.boundary_mode.currentIndex()!=2)), ('field_warn_only',int(self.boundary_mode.currentIndex()==0)), ('mis_debug_action', kind),
                                   ('dbg_skip_align', 0), ('mis_debug_visual_start', 1)])
        except ValueError as error:
            self.panel.fail(str(error))

    def next_point(self):
        # 模式由板端回读决定，不因点击“下一点”偷偷切换为跳过视觉。
        if 'mis_skip_vision' not in self.host.mission_values:
            self.host.log('尚未读取当前运行模式，请先连接并等待数据')
            return
        blocked = self.panel.skip_vision.blockSignals(True)
        self.panel.skip_vision.setChecked(bool(self.host.mission_values['mis_skip_vision']))
        self.panel.skip_vision.blockSignals(blocked)
        self.panel.station.setCurrentIndex(self.station.currentIndex())
        self.panel.next_point()

    def apply_speed(self):
        if any(int(self.host.mission_values.get(n, 0)) for n in ('act_kind', 'mis_nav_running', 'base_rel_active')):
            self.host.log('请等停车后再应用跑点速度')
            return
        if not self.panel.begin_operation(): return
        values = [(n, field.value()) for n, field in self.speed_fields.items()]
        values.append(('nav_turn_first', int(self.turn_first.isChecked())))
        def readback():
            def done():
                self.speed_dirty.clear()
                self.panel.end_operation()
            self.panel.transact(self.panel.queries([*self.speed_fields, 'nav_turn_first']), done)
        try:
            self.panel.transact(self.panel.commands(values), readback)
        except ValueError as error:
            self.panel.fail(str(error))

    def tick(self):
        d = self.host.mission_values
        def value(name, digits=1):
            if name not in d: return '--'
            if name=='mis_vision_age_ms' and d[name]>1000000000:return '--'
            return ('%.*f' % (digits, d[name])) if digits else str(int(d[name]))
        station = int(d.get('mis_station', 0))
        station_text = STATIONS[station - 1] if 1 <= station <= 8 else '未进站'
        area=int(d.get('nav_start_area',1))
        station_text='启停区%d | '%area+station_text
        wait = int(d.get('mis_wait', 0))
        phase = int(d.get('mis_phase', 0))
        mode = '--' if 'mis_skip_vision' not in d else '只跑点' if d['mis_skip_vision'] else '视觉联调'
        if station==0 and phase==2 and int(d.get('mis_allowed',0)):
            mode='独立三件调试'
            station_text='原地'+KINDS.get(int(d['mis_allowed']),'作业')
        phase_text = {0:'等待视觉区域请求',1:'跑点',2:'视觉作业',3:'全程结束',4:'已停止'}.get(phase, '未知阶段')
        self.progress.setText('%s | %s | 点%s/13 | %s | %s' %
                              (mode, station_text, value('mis_nav_point', 0), phase_text,
                               '已返回启停区，流程结束' if phase==3 else WAIT_TEXT.get(wait, '等待原因%d' % wait)))
        status_fresh = self.host.link and time.monotonic() - self.host.value_times.get('mis_phase', 0) <= 1
        if not status_fresh:
            self.progress.setText('状态未回传 / 已过期（以下为最后值） | ' + self.progress.text())
        allowed = int(d.get('mis_allowed', 0))
        point = int(d.get('mis_nav_point', 0))
        if not status_fresh:
            signal = '等待板端状态回传'
        elif phase in (3, 4):
            signal = '流程结束' if phase == 3 else '任务已停止'
        elif mode == '只跑点':
            signal = '手动逐点试跑，到位后点「下一跑点」'
        elif phase == 0:
            signal = '启动全流程后，等待 0x21 区域1（扫码区）'
        elif phase == 1:
            if point == 12:
                signal = '点12是返程过渡，区域0已收到。到点13才回0x39'
            else:
                signal = '正在导航，等车回0x39后再发本站作业帧'
        elif wait == 7 and station == 0:
            signal = '独立三件调试已完成'
        elif (wait == 7 or station == 1) and 1 <= station < len(STATION_ZONES):
            signal = '等待 0x21 区域%d（下一站）' % STATION_ZONES[station]
            if station == 1:
                signal = '扫码阶段可发0x81任务码或0x22搜索。扫码后' + signal
        elif allowed in ACTION_CODES:
            signal = '%s %s' % (ACTION_CODES[allowed], KINDS[allowed])
            if allowed == 1:
                signal += '，需要找料时可发0x22小步搜索'
        else:
            signal = '等待任务分派'
        self.expected_signal.setText('当前所需信号  ' + signal)
        nav = {1:'第一轴：平移并保持航向',2:'第二轴：平移并保持航向',3:'复核：X / Y / 航向',4:'已到位',5:'先原地转向，尚未平移'}
        self.heading.setText('最终目标 yaw %s° | 定位 yaw %s° | 陀螺仪 Z %s°（独立符号约定）\n%s / %s' % (
            value('mis_target_yaw'), value('loc_yaw'), value('gyro_yaw'),
            nav.get(int(d.get('nav_phase', 0)), '导航空闲'),
            '第一轴' if not d.get('nav_axis') else '第二轴'))
        state = int(d.get('loc_recovery_state', 0))
        count = int(d.get('loc_recovery_count', 0))
        result = int(d.get('loc_recovery_result', 0))
        status = {0: '正常', 1: '停车等定位', 2: '停车校验恢复帧', 3: '停车待核查'}
        self.reset_loc.setEnabled(bool(status_fresh and d.get('mis_stop') and 'loc_recovery_state' in d))
        if 'loc_recovery_state' not in d:
            self.loc_recovery.setText('定位接续等待回传')
        elif not count:
            self.loc_recovery.setText('定位接续 %s | 尚无断流记录' % status[state])
        else:
            def pose(prefix):
                return '(%s mm, %s mm, %s°)' % (value(prefix + '_x'), value(prefix + '_y'), value(prefix + '_yaw'))

            segment = {3: '到位复核', 5: '转向'}.get(int(d.get('loc_lost_phase', 0)),
                '第一轴' if not d.get('loc_lost_axis') else '第二轴')
            if d.get('loc_lost_stage'):
                segment = '过渡点 / ' + segment
            detail = '定位接续 %s | 第%d次断流 | 跑点%s %s | 保存 %s' % (
                status[state], count, value('loc_lost_point', 0), segment, pose('loc_lost'))
            if result:
                reason = {1: '坐标连续', 2: '归零后接续', 3: '位姿待核查'}[result]
                detail += '\n最近一次 %s | 间隔 %s ms | 模块恢复 %s' % (reason, value('loc_gap_ms', 0), pose('loc_received'))
                if result in (1, 2):
                    detail += ' | 续跑 %s' % pose('loc_resumed')
            self.loc_recovery.setText(detail)
        kind, step = int(d.get('act_kind', 0)), int(d.get('act_step', 0))
        code = '--' if 'mis_rx_code' not in d else '0x%02X' % int(d['mis_rx_code'])
        self.visual.setText('最近命令：%s 区域%s | 视觉目标缓存：槽%s X%s Y%s yaw%s°，帧龄%sms\n作业：%s %s；本站已完成%s件 | 已发39：%s次，43：%s次' % (
            code, value('mis_rx_zone', 0), value('mis_rx_slot', 0), value('mis_rx_x'), value('mis_rx_y'), value('mis_rx_yaw'),
            value('mis_vision_age_ms', 0), KINDS.get(kind, str(kind)), STEP_TEXT.get(kind, {}).get(step, '步骤%d' % step),
            value('mis_count', 0), value('mis_tx39_count', 0), value('act_tx43_count', 0)))
        self.visual.setText(self.visual.text()+' | 手动39：%s次 / 手动43：%s次' %
            (value('manual_tx39_count',0),value('manual_tx43_count',0)))
        if kind == 1 and step == 4 and 'servo_dbg_state' in d:
            approach = {0:'正在逼近',1:'没有视觉坐标，停车',2:'等待全场定位航向回到0°',
                        3:'已对准，等待稳定的新视觉帧',4:'坐标槽号与本件不符，停车等待',5:'视觉坐标过期，停车等待'}
            self.visual.setText(self.visual.text() + '\n抓取逼近：' +
                approach.get(int(d['servo_dbg_state']), str(d['servo_dbg_state'])) +
                '；稳定门槛%s帧' % value('servo_stable', 0))
        guard = d.get('field_guard_enabled', self.panel.cache.get('field_guard_enabled'))
        warning=int(d.get('field_warn_only',self.panel.cache.get('field_warn_only',1)))
        if guard is not None and not self.panel.operation_busy:
            blocked=self.boundary_mode.blockSignals(True)
            self.boundary_mode.setCurrentIndex(2 if not guard else 0 if warning else 1)
            self.boundary_mode.blockSignals(blocked)
        fault=int(d.get('nav_fault',0));limit=int(d.get('field_limit',0))
        conflict=int(d.get('nav_conflict',0));hit=int(d.get('nav_conflict_hit',d.get('field_hit',0)))
        boundary='外框' if hit==1 else '禁区%d'%(hit-1) if 2<=hit<=5 else '地图/定位'
        text='边界：关闭' if guard==0 else '边界：仅提示，不拦截' if warning else '边界：拦截并减速'
        if conflict:text+=' | '+boundary+'与本点路径冲突'+('，继续行驶' if warning else '，已拒绝路线')
        elif limit:text+=' | '+('仅记录当前位置/前瞻冲突' if limit==3 else '附近减速' if limit==1 else '方向被拦截')
        elif warning and int(d.get('field_fault',0)) in (3,4):text+=' | 当前位置/最近记录与安全线冲突，允许继续'
        if fault:text+=' | 导航故障%d'%fault
        if int(d.get('nav_stage',0)):
            text+=' | 正在走原料→粗加工过渡点 X%s Y%s yaw%s'%(value('nav_command_x'),value('nav_command_y'),value('nav_command_yaw'))
        self.guard.setText(text)
        search = int(d.get('mis_search_state', 0))
        if search:
            self.guard.setText(self.guard.text() + ' | 原料搜索：' +
                {1:'移动中',2:'已到位',3:'超时已停车',4:'位移无效或超过100mm',5:'定位过期已停止'}.get(search, str(search)))
        session = self.host.handshake_generation
        if session != self.speed_session:
            self.speed_session = session
            self.speed_dirty.clear()
        if not self.panel.operation_busy:
            for name, field in self.speed_fields.items():
                if name in d and name not in self.speed_dirty:
                    blocked = field.blockSignals(True)
                    field.setValue(d[name])
                    field.blockSignals(blocked)
        if not self.panel.operation_busy and 'nav_turn_first' in d and 'nav_turn_first' not in self.speed_dirty:
            blocked = self.turn_first.blockSignals(True)
            self.turn_first.setChecked(bool(d['nav_turn_first']))
            self.turn_first.blockSignals(blocked)
        self.speed_actual.setText('板上：%s mm/s / %s rad/s / P=%s / %s' % (value('mis_nav_speed', 2), value('mis_nav_turn_speed', 2), value('nav_yaw_P', 2), '先转后走' if d.get('nav_turn_first', 1) else '边走边转'))
        if self.panel.complete_snapshot and self.preflight_session != self.host.handshake_generation:
            self.preflight_session=self.host.handshake_generation
            check_current_route(self.host)
        self.write_trace()
        if hasattr(self,'motion_diagnostics'):self.motion_diagnostics.tick()

    def write_trace(self):
        connected = self.host.ser is not None and self.host.link is not None
        session = self.host.handshake_generation
        if not connected or not self.record.isChecked() or (self.trace_file and self.trace_session != session):
            self.close_trace()
        if not connected or not self.record.isChecked(): return
        now = time.monotonic()
        # 没有新鲜遥测时不把最后值冒充当前车况；断联前的记录保留。
        pose_stamp = self.host.value_times.get('loc_yaw', 0)
        if now - pose_stamp > 1 or now - self.last_trace < .2: return
        try:
            if self.trace_file is None:
                folder = log_directory()
                if getattr(self.host,'simulation_mode',False):folder=folder/'simulation'
                folder=folder/'mission'
                folder.mkdir(parents=True, exist_ok=True)
                path = folder / (datetime.now().strftime('%Y%m%d-%H%M%S-%f') + '.csv')
                self.trace_file = path.open('w', encoding='utf-8-sig', newline='')
                self.trace_writer = csv.writer(self.trace_file)
                self.trace_writer.writerow(['pc_time', *TRACE_NAMES, 'pose_telemetry_age_ms'])
                self.trace_session = session
                self.record_path.setText('跑点记录：' + str(path))
            self.trace_writer.writerow([datetime.now().isoformat(timespec='milliseconds'),
                *(self.host.mission_values.get(n, '') for n in TRACE_NAMES), (now - pose_stamp) * 1000])
            self.trace_file.flush()
            self.last_trace = now
        except OSError as error:
            self.close_trace()
            self.record.setChecked(False)
            self.record_path.setText('跑点记录写入失败：' + str(error))

    def close_trace(self):
        if self.trace_file:
            self.trace_file.close()
        self.trace_file = self.trace_writer = None


def check_current_route(host):
    issues=check_route(host.setup_panel.config, RUN_POINT_IDS)
    if issues:
        for item in issues:host.log('路线预检：'+item['text'])
        host.setup_panel.config_progress.setText('路线预检：%d处几何冲突；提示模式允许继续，详见下方日志。'%len(issues))
    else:host.setup_panel.config_progress.setText('路线预检通过：按中心安全线检查两轴路径；实车转弯余量仍需核验。')


def configure_mission_window(host):
    """专用入口只显示本任务界面；原通用面板继续可独立启动。"""
    panel = host.setup_panel
    host.task_only=True  # 专用面板不创建几百项隐藏通用参数控件。
    blocked = host.tabs.blockSignals(True)
    while host.tabs.count():
        old = host.tabs.widget(0)
        host.tabs.removeTab(0)
        old.hide()
    workspace = MissionWorkspace(host)
    host.mission_workspace = workspace
    host.tabs.addTab(workspace, '运行')
    route = W.QWidget()
    layout = W.QVBoxLayout(route)
    from start_area_panel import StartAreaSelector
    layout.addWidget(StartAreaSelector(host))
    note = W.QLabel('双击表格改坐标和轴顺序 → 应用本行或应用改动 → 等“已应用 / 已回读”后试跑。只改点位，无需整套配置。')
    note.setWordWrap(True)
    layout.addWidget(note)
    bar = W.QHBoxLayout()
    editor = panel.route_editor
    signal_column = editor.points.columnCount()
    editor.points.insertColumn(signal_column)
    editor.points.setHorizontalHeaderItem(signal_column, W.QTableWidgetItem('视觉信号（区域号随0x21发送）'))
    for row in range(editor.points.rowCount()):
        point = row + 1
        editor.points.setRowHidden(row, point not in POINT_SIGNALS)
        if point in POINT_SIGNALS:
            editor.item(editor.points, row, signal_column, POINT_SIGNALS[point], editable=False)
    editor.points.resizeColumnToContents(signal_column)
    editor.tabs.setTabText(0, f'{len(RUN_POINT_IDS)}个运行点（保留原编号）')
    for title, callback in [
            ('读取板上路线', panel.read_all),
            ('应用本行', editor.apply_selected),
            ('应用改动', editor.apply_changes),
            ('检查整条路线', lambda:check_current_route(host)),
            ('保存路线JSON', panel.save_json), ('加载路线JSON', panel.load_json),
            ('写回源码（需编译烧录）', panel.save_source)]:
        button = W.QPushButton(title)
        button.clicked.connect(callback)
        bar.addWidget(button)
    layout.addLayout(bar)
    layout.addWidget(panel.config_progress)
    editor.tabs.setCurrentIndex(0)
    editor.tabs.tabBar().show()  # 跑点目标、中心安全线、保护参数分开编辑。
    layout.addWidget(editor, 1)
    from departure_editor import DepartureEditor
    panel.departure_editor=DepartureEditor(panel)
    editor.tabs.addTab(panel.departure_editor, '原料→粗加工过渡（两轮）')
    capture = W.QHBoxLayout()
    capture.addWidget(W.QLabel('采集当前定位到选中点：'))
    capture.addWidget(panel.kind)
    button = W.QPushButton('采集并应用这一组')
    button.clicked.connect(lambda: panel.point_command(3))
    capture.addWidget(button)
    layout.addLayout(capture)
    host.tabs.addTab(route, '路线改表')
    host.tabs.addTab(host.observe_panel, '视觉记录')
    host.tabs.addTab(host.vision_commands, '视觉命令')
    host.screen_uart4_panel.show()
    host.tabs.addTab(host.screen_uart4_panel, '屏幕UART4记录')
    host.tabs.addTab(panel.relative_page, '相对移动')
    for widget in (host.chk_quiet, host.btn_rst,
                   host.lbl_yaw, host.live_state, host.live_readback):
        widget.hide()
    host.btn_ping.setToolTip('发送P，板端正常收到后返回ACK，用于检查双向通信。')
    host.btn_pull.setText('重拉表 Q')
    host.btn_pull.setToolTip('重新握手、读取参数表并回读路线；不重置板端任务进度。')
    host.btn_ping.show()
    host.btn_pull.show()
    # 页面内没有通用参数行：只轮询任务所需字段，其余实时状态继续走原遥测。
    original_visible = host.visible_parameters
    def task_parameters():
        selected = set(original_visible())
        selected.update(i for i, item in host.table.items() if item['name'] in TRACE_NAMES)
        return list(selected)
    host.visible_parameters = task_parameters
    original_fill = host.fill_params
    def fill_task_parameters():
        original_fill()
        host._qpending = []  # 不后台轮询几百项与本任务无关的机构参数。
    host.fill_params = fill_task_parameters
    host._qpending = []
    host.tabs.setCurrentIndex(0)
    host.tabs.blockSignals(blocked)
    host.update_live_labels()
    host.setWindowTitle('AGV · 跑点与视觉全流程 2026-11-19 整合版')
    host.resize(1450, 900)
    from motion_diagnostics import MotionDiagnostics
    from simulation_panel import SimulationControls
    workspace.motion_diagnostics=MotionDiagnostics(host)
    workspace.motion_diagnostics.timer.stop()  # 与运行页同一100ms快照刷新，避免解释落后于阶段。
    workspace.content_layout.insertWidget(1,workspace.motion_diagnostics)
    host.simulation_controls=SimulationControls(host,workspace)
    host.tabs.addTab(host.simulation_controls,'离线仿真')
    return workspace


def main():
    app = W.QApplication(sys.argv)
    dbg_panel.pg.setConfigOptions(antialias=False)
    window = dbg_panel.Main()
    workspace = configure_mission_window(window)
    app.aboutToQuit.connect(workspace.close_trace)
    window.show()
    if '--simulate' in sys.argv:
        QtCore.QTimer.singleShot(0,window.simulation_controls.enter)
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
