"""机构与四状态机专用入口。通信复用原面板，写入必须ACK后回读。"""
import csv
import json
import math
from pathlib import Path
import re
import shutil
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets as W
import pyqtgraph as pg
import dbg_panel
from agv_observe_panel import KINDS, STEP_TEXT
from agv_setup_panel import STATIONS
from mission_panel import WAIT_TEXT, STATION_ZONES
from action_tuning_data import (HELP, MECHANICS, APPROACH, COMMON, MOTOR_GROUPS,
                                TARGETS, MEASURE_FIELDS, description)

from panel_paths import firmware_root

REFERENCE = json.loads(Path(__file__).with_name('action_metadata.json').read_text(encoding='utf-8'))
FAST = ['act_kind', 'act_step', 'act_slot', 'act_wait', 'mis_wait', 'hold_case',
        'ext.Now_Angle', 'ext.Out_Angle', 'lift.Now_Angle', 'lift.Out_Angle',
        'gimbal_servo.Servo_angle', 'gimbal_tar']
LIVE = FAST + ['mis_count', 'mis_stop', 'mis_allowed', 'mis_nav_running', 'base_rel_active',
              'ext.Now_Speed', 'ext.Out_Current', 'ext.can_current', 'dbg_ext_dist_now',
              'lift.Now_Speed', 'lift.Out_Current', 'lift.can_current', 'dbg_lift_dist_now',
              'tray_tar', 'tray_servo.Servo_angle', 'claw_tar', 'claw_servo.Servo_angle',
              'mis_rx_code', 'mis_rx_slot', 'mis_rx_x', 'mis_rx_y', 'mis_rx_yaw', 'mis_vision_age_ms',
              'act_tx43_count', 'ext_k', 'ext_dir', 'lift_k', 'lift_dir',
              'loc_x', 'loc_y', 'loc_yaw', 'mis_loc_age_ms']
FLOW_FIELDS = ['nav_start_area', 'mis_station', 'mis_phase', 'mis_nav_point', 'mis_auto_nav', 'mis_skip_vision',
               'mis_target_x', 'mis_target_y', 'mis_target_yaw', 'mis_rx_zone',
               'mis_tx39_count', 'manual_tx39_count', 'manual_tx43_count', 'manual_tx45_count',
               'manual_send_state', 'mcu_heartbeat_state']
# 新增启动诊断沿用可见参数的限速查询，不挤占固定遥测通道。
LIVE += [name for name in FLOW_FIELDS if name not in {'manual_tx45_count', 'manual_send_state', 'mcu_heartbeat_state', 'nav_start_area'}]
GUARD = ['act_kind', 'act_step', 'hold_case', 'act_wait', 'mis_nav_running',
         'base_rel_active', 'mis_allowed', 'mis_stop']
SERVO_JOG_GUARD = ['act_kind', 'mis_phase', 'mis_stop', 'mis_nav_running',
                   'base_rel_active', 'mis_pending_station']


def local_catalog():
    """断开时只预览源码初值，不冒充板上实测值。ID仍从本工程枚举解析。"""
    root = firmware_root()
    if root is None:
        return REFERENCE['parameters']
    header = (root / 'USER/dbg_link.h').read_text(encoding='utf-8-sig')
    block = re.search(r'typedef enum\s*\{([^{}]*)\}\s*DbgId;', header, re.S)[1]
    block = re.sub(r'/\*.*?\*/|//[^\n]*', '', block, flags=re.S)
    ids, value = {}, -1
    for part in block.split(','):
        match = re.fullmatch(r'\s*(DBG_\w+)(?:\s*=\s*(\d+))?\s*', part)
        if match:
            value = int(match[2]) if match[2] else value + 1
            ids[match[1]] = value
    result = {}
    source = (root / 'USER/dbg_link.c').read_text(encoding='utf-8-sig')
    for match in re.finditer(r'^\s*(F32RW|F32RO|U8RW|U8RO|U32RO)\s*\(([^\n]+)\),?', source, re.M):
        args = next(csv.reader([match[2]], skipinitialspace=True))
        if len(args) not in (6, 8):
            continue
        ident = int(args[0]) if args[0].isdigit() else ids.get(args[0])
        if ident is None:
            continue
        rw = match[1].endswith('RW')
        result[args[1]] = dict(id=ident, name=args[1], ptr=args[2], rw=rw,
            type='f32' if match[1].startswith('F32') else 'u8',
            min=float(args[3].rstrip('fFuU')) if rw else 0, max=float(args[4].rstrip('fFuU')) if rw else 0,
            unit=args[5] if rw else args[3], scope=(args[6] if rw else args[4]).strip("'"),
            desc=args[7] if rw else args[5])
    return result


def case_comments(kind):
    root = firmware_root()
    if root is None:
        return REFERENCE['steps'][str(kind)]
    name = {1: 'Grab', 2: 'Place', 3: 'Stack', 4: 'Back'}[kind]
    source = (root / 'USER/agv_actions.c').read_text(encoding='utf-8-sig')
    block = source.split('void AgvAction_' + name + '(void)', 1)[1].split('\nvoid ', 1)[0]
    return [(int(m[1]), m[2].strip()) for m in re.finditer(r'case (\d+):\s*/\*\s*(.*?)\*/', block)]


class ParameterCard(dbg_panel.TuningParam):
    def __init__(self, item, workspace, online):
        super().__init__(item, workspace.host, workspace.host.log)
        self.workspace, self.online = workspace, online
        title, help_text = description(item['name'], item['desc'])
        self.layout().itemAt(0).widget().setText(title + ('  ' + item['unit'] if item['unit'] else ''))
        variable = W.QLabel(item['name'])
        variable.setStyleSheet('color:#697786;font-size:12px')
        self.layout().insertWidget(1, variable)
        self.lbl_desc.setText(help_text)
        self.setMinimumWidth(300)
        self.lbl_desc.setStyleSheet("font-size:14px;color:#5a6570")
        self.actual.setStyleSheet("font-size:15px")
        self.ed.setMinimumHeight(38)
        self.ed.setStyleSheet("font-size:18px;font-weight:bold")
        self.layout().itemAt(0).widget().setStyleSheet("font-size:16px;font-weight:bold")
        self.setStyleSheet('ParameterCard{border:1px solid #d9e0e6;border-radius:5px;background:#fff;}')
        for button in self.findChildren(W.QPushButton):
            button.setEnabled(online)
            if button.text() == '写入':
                button.setText('应用并回读')
        default = workspace.host.code.get(item.get('ptr', workspace.host.n2v.get(item['name'], '')))
        if default is not None:
            self.ed.setText(str(default))
        if not online:
            self.actual.setText('源码初值：%s（未读取板子）' % (default if default is not None else '--'))
        draft = workspace.drafts.get(item['name'])
        if draft is not None:
            self.ed.setText(draft)
            self.dirty = True

    def do_write(self):
        self.workspace.apply_values({self.item['name']: self.ed.text()})

    def update_age(self, now, disconnected=False):
        if getattr(self, 'online', True):
            super().update_age(now, disconnected)


class ActionWorkspace(W.QWidget):
    def __init__(self, host):
        super().__init__()
        self.host, self.panel = host, host.setup_panel
        self.catalog = local_catalog()
        self.drafts, self.cards, self.baseline = {}, {}, None
        self.confirmed = {}
        self.last_actual_kind = 0
        self.last_plot = 0
        self.plot_points = 0
        layout = W.QVBoxLayout(self)
        from start_area_panel import StartAreaSelector
        self.area_selector=StartAreaSelector(host)
        layout.addWidget(self.area_selector)
        self.summary = W.QLabel('未连接：可以查看源码参数和每个Case说明；连接后显示实际值。')
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet('font-size:18px;font-weight:bold;color:#176276')
        layout.addWidget(self.summary)
        self.mechanism = W.QLabel('伸缩 -- / 目标 -- mm    升降 -- / 目标 -- mm    云台 -- → --°')
        self.mechanism.setWordWrap(True)
        self.mechanism.setStyleSheet('font-size:17px')
        layout.addWidget(self.mechanism)
        self.close_diagnosis = W.QLabel("闭爪核查：等待新数据")
        self.close_diagnosis.setWordWrap(True)
        self.close_diagnosis.setStyleSheet("color:#8a5300;font-size:15px")
        layout.addWidget(self.close_diagnosis)
        self.close_diagnosis.hide()
        self.visual = W.QLabel('四动作使用相机系毫米坐标；与跑点XY的正负号无关。')
        self.visual.setWordWrap(True)
        layout.addWidget(self.visual)
        flow = W.QHBoxLayout()
        self.flow_start_button = self.button(flow, '启动全流程并发0x45', self.start_visual_flow)
        self.flow_start_button.setToolTip('与屏幕启动同入口；自动开放视觉并发45，等待NX发21。运行中重复点击不重置，停止后先复位。')
        for code, title, wire in [(0x39, '手动发0x39（到站通知）', '39 FF FF 39'),
                                  (0x43, '手动发0x43（本件完成通知）', '43 FF FF 43'),
                                  (0x25, '立即发0x25（真实心跳）', '39 25 ... XOR FF'),
                                  (0x24, '重发0x24（当前粗移状态）', '39 24 ... XOR FF')]:
            button = self.button(flow, title, lambda _, c=code: self.send_visual_response(c))
            button.setToolTip('板端发送 ' + wire + '；只通知视觉，不修改车端点位、步骤或件数。')
        layout.addLayout(flow)
        self.flow_status = W.QLabel('视觉全流程：启动一次后，由视觉0x21区域号推进；当前未连接。')
        self.flow_status.setWordWrap(True)
        self.flow_status.setStyleSheet('color:#176276')
        layout.addWidget(self.flow_status)
        bar = W.QHBoxLayout()
        bar.addWidget(W.QLabel('本次要调：'))
        self.kind = W.QComboBox()
        for kind in (1, 2, 4, 3):
            self.kind.addItem(KINDS[kind], kind)
        bar.addWidget(self.kind)
        self.follow = W.QCheckBox('跟随正在运行的状态机')
        self.follow.setChecked(True)
        bar.addWidget(self.follow)
        self.skip_align = W.QCheckBox('本次只调机构，跳过逼近')
        self.skip_align.setToolTip('仍需视觉新帧和ID启动每件；只跳过底盘逼近，不伪造ID。')
        bar.addWidget(self.skip_align)
        self.freeze_start = W.QCheckBox('到所选Case先暂停')
        self.freeze_start.setChecked(False)
        bar.addWidget(self.freeze_start)
        self.button(bar, '独立三件测试（会重置流程）', self.start_batch)
        self.button(bar, '停止 H（保持当前位置）', self.panel.stop)
        layout.addLayout(bar)
        quick = W.QHBoxLayout()
        self.batch_buttons = {}
        for value, name, code in [(1, '抓取', '33'), (2, '放置', '31'), (4, '抓回', '33'), (3, '码垛', '33')]:
            self.batch_buttons[value] = self.button(quick, name + '三件（0x' + code + '）',
                lambda checked=False, k=value: self.start_kind(k))
        self.reset_button = self.button(quick, '复位进度（不启动）', self.reset_progress)
        self.points_button = self.button(quick, '返回只跑点模式', self.return_points)
        layout.addLayout(quick)
        row = W.QHBoxLayout()
        self.button(row, '请求暂停当前Case（看状态确认）', self.hold_current)
        self.button(row, '到所选Case暂停（不重启流程）', self.hold_selected)
        self.button(row, '继续（取消Case暂停）', lambda: self.apply_values({'hold_case': 0}))
        self.button(row, '回读当前页参数', self.read_visible)
        self.button(row, '应用本页改动', self.apply_dirty)
        self.button(row, '保存已回读参数 JSON', self.save_parameters)
        self.button(row, '加载参数到输入框', self.load_parameters)
        layout.addLayout(row)
        save_row = W.QHBoxLayout()
        self.button(save_row, '将本窗口已确认改动写回源码（需重编烧录）', self.write_confirmed_source)
        save_row.addWidget(W.QLabel('只保存本窗口成功应用并回读的调参项；自动备份原文件。'), 1)
        layout.addLayout(save_row)
        self.notice = W.QLabel('应用只改板上RAM；断电会恢复源码值。参数在对应Case下发时读取：改等待步里的参数不会重发已下发的目标。')
        self.notice.setWordWrap(True)
        self.notice.setStyleSheet('color:#8a5300')
        layout.addWidget(self.notice)
        self.pages = W.QTabWidget()
        layout.addWidget(self.pages, 1)
        mechanics_page = W.QWidget()
        mechanics_layout = W.QVBoxLayout(mechanics_page)
        mechanics_layout.setContentsMargins(2, 2, 2, 2)
        self.case_splitter = W.QSplitter(QtCore.Qt.Horizontal)
        self.case_splitter.setChildrenCollapsible(False)
        self.case_splitter.setHandleWidth(8)
        mechanics_layout.addWidget(self.case_splitter)
        left_widget = W.QWidget()
        left = W.QVBoxLayout(left_widget)
        left.setContentsMargins(2, 2, 5, 2)
        left.addWidget(W.QLabel('选择Case查看右侧参数；中间竖条可拖动。'))
        self.steps = W.QTableWidget(0, 2)
        self.steps.setHorizontalHeaderLabels(['Case', '实际代码步骤 / 等待条件'])
        self.steps.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.steps.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        self.steps.setWordWrap(True)
        self.steps.setTextElideMode(QtCore.Qt.ElideNone)
        self.steps.horizontalHeader().setStretchLastSection(True)
        self.steps.horizontalHeader().sectionResized.connect(lambda: self.steps.resizeRowsToContents())
        self.steps.setColumnWidth(0, 55)
        self.steps.setMinimumWidth(320)
        self.steps.setStyleSheet("QTableWidget{font-size:16px;} QHeaderView::section{font-size:15px;padding:6px;}")
        self.steps.verticalHeader().setMinimumSectionSize(52)
        self.case_splitter.splitterMoved.connect(lambda *args: QtCore.QTimer.singleShot(0, self.steps.resizeRowsToContents))
        left.addWidget(self.steps, 1)
        self.step_detail = W.QLabel('选择Case后在这里查看完整步骤说明。')
        self.step_detail.setWordWrap(True)
        self.step_detail.setMinimumHeight(70)
        self.step_detail.setStyleSheet("font-size:15px")
        self.step_detail.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        left.addWidget(self.step_detail)
        self.case_splitter.addWidget(left_widget)
        self.mechanics_area = self.area()
        from case_servo_panel import CaseServoPanel
        self.mechanics_tabs = W.QTabWidget()
        self.case_servos = CaseServoPanel(self)
        self.mechanics_tabs.addTab(self.case_servos, "所选Case舵机角（直接改）")
        self.mechanics_tabs.addTab(self.mechanics_area, "全部机构参数")
        self.mechanics_tabs.setMinimumWidth(650)
        self.case_splitter.addWidget(self.mechanics_tabs)
        self.case_splitter.setStretchFactor(0, 2)
        self.case_splitter.setStretchFactor(1, 3)
        self.case_splitter.setSizes([560, 900])
        self.pages.addTab(mechanics_page, '①机构步骤 / 回盘放料')
        self.approach_area = self.area()
        self.pages.addTab(self.approach_area, '②逼近终点 / 响应')
        self.build_jog()
        self.motor_area = self.area()
        self.pages.addTab(self.motor_area, '④伸缩升降PID')
        records = self.area()
        records.setWidget(host.observe_panel)
        self.pages.addTab(records, '⑤视觉HEX / 卡步记录')
        self.plot = pg.PlotWidget(title='伸缩 / 升降：实际与目标（mm）')
        self.plot.addLegend()
        self.plot.showGrid(x=True, y=True, alpha=.25)
        self.plot.setLabel('left', '机构位置', units='mm')
        self.plot.setLabel('bottom', '时间', units='s')
        self.lines = {name: self.plot.plot(name=name, pen=pg.mkPen(color, width=2)) for name, color in
                      [('伸缩实际', '#1768b8'), ('伸缩目标', '#76b1e6'), ('升降实际', '#c44e34'), ('升降目标', '#e6ac71')]}
        self.history = {name: [] for name in self.lines}
        self.plot_times = []
        self.pages.addTab(self.plot, '⑥机构曲线')
        help_page = W.QTextBrowser()
        help_page.setHtml('''<h2>今晚建议顺序</h2><ol>
        <li>先调抓取回盘：选抓取，Case9暂停，启动三件后由视觉发送0x33和车载槽号。
        到Case9后检查云台是否实际对准盘；在“点动”页试云台角，再把合适角度写入grab_place_gim。</li>
        <li>回盘高度调grab_lift_pos_mm，收回位置调grab_ext_pos_mm。共用参数会同时影响抓回。</li>
        <li>调放置：先看0x31记录和逼近终点place_tx/ty；底盘停对了而夹爪仍偏，才调place_ext_mm、place_down_mm。</li>
        <li>调抓取响应：先调servo_vmax、servo_kp/kd，再看servo_stable；不要把机构舵机倍率当成底盘速度。</li>
        <li>记录点动起点→伸缩/升降相对点动→把测量填到参数输入框→应用并回读→下一轮验证。</li></ol>
        <h3>暂停与点动</h3><p>Case暂停是执行该Case之前暂停，已经下发的机构目标仍会继续到位。
        点动只在任务停止/空闲，或明确冻结在当前Case时开放。继续前确认机构位置合适；停止H保持当前位置。</p>
        <h3>视觉与角度</h3><p>抓取Case2：servo_target_x/y；放置Case1：place_tx/ty（旧版固定0）；
        抓回Case2：back_tx/ty；码垛Case1：stack_tx/ty。固件全部按相机系mm处理，不接收像素单位的解释。
        旧视觉ZIP含像素版放置路径，实车运行版应沿用此前约定的毫米输出，本面板不改视觉代码。</p>
        <p>云台/料盘/夹爪显示的是软件命令角，不能证明舵机已经物理转到位。
        四动作独立三件入口不跑路线、不自动去下一站；每件等待视觉新帧及车载槽号，完成回0x43。</p>
        <h3>保存</h3><p>应用并回读=写板上RAM；保存JSON=备份已经回读确认的参数；加载JSON仅填输入框，不启动动作。
        断电保存到固件需写回源码并重新编译烧录。新放置目标place_tx/ty需要本次固件。</p>''')
        self.pages.addTab(help_page, '怎么调 / 参数保存')
        self.build_collapsed_tools(layout, flow, quick, save_row, bar, row)
        self.kind.setMinimumWidth(140)
        self.kind.setMaximumWidth(220)
        self.kind.currentIndexChanged.connect(self.rebuild)
        self.steps.itemSelectionChanged.connect(self.select_step)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(150)
        self.rebuild()

    def build_collapsed_tools(self, layout, flow, quick, save_row, bar, actions):
        """常用暂停/改参常驻，启动、视觉通知和文件操作收起，让Case与参数占主区域。"""
        self.tools_toggle = W.QToolButton()
        self.tools_toggle.setText('展开启动 / 视觉发送 / 保存 / 启停区设置')
        self.tools_toggle.setCheckable(True)
        self.tools_toggle.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        self.tools_toggle.setArrowType(QtCore.Qt.RightArrow)
        self.tools_toggle.setMinimumHeight(30)
        self.tools_toggle.setStyleSheet('font-size:14px')
        self.tools_area = self.area()
        self.tools_area.setMaximumHeight(250)
        self.tools_area.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        body = W.QWidget()
        tools = W.QVBoxLayout(body)
        for widget in (self.area_selector, self.visual, self.flow_status, self.notice):
            layout.removeWidget(widget)
            tools.addWidget(widget)
        for source in (flow, quick):
            layout.removeItem(source)
            source.setParent(None)
            grid = W.QGridLayout()
            index = 0
            while source.count():
                item = source.takeAt(0)
                if item.widget():
                    grid.addWidget(item.widget(), index // 3, index % 3)
                    index += 1
            tools.addLayout(grid)
        options = W.QHBoxLayout()
        bar.removeWidget(self.skip_align)
        options.addWidget(self.skip_align)
        options.addStretch(1)
        tools.addLayout(options)
        files = W.QHBoxLayout()
        for index in reversed(range(actions.count())):
            item = actions.itemAt(index)
            button = item.widget()
            if isinstance(button, W.QPushButton) and any(word in button.text() for word in ('JSON', '加载参数')):
                actions.removeWidget(button)
                files.insertWidget(0, button)
        tools.addLayout(files)
        layout.removeItem(save_row)
        save_row.setParent(None)
        tools.addLayout(save_row)
        for label in body.findChildren(W.QLabel): label.setWordWrap(True)
        self.tools_area.setWidget(body)
        self.tools_area.hide()
        def toggle(expanded):
            self.tools_area.setVisible(expanded)
            self.tools_toggle.setText("收起设置（扩大Case / 参数区）" if expanded else "展开启动 / 视觉发送 / 保存 / 启停区设置")
            self.tools_toggle.setArrowType(QtCore.Qt.DownArrow if expanded else QtCore.Qt.RightArrow)
        self.tools_toggle.toggled.connect(toggle)
        layout.insertWidget(0, self.tools_toggle)
        layout.insertWidget(1, self.tools_area)

    @staticmethod
    def button(layout, text, callback):
        button = W.QPushButton(text)
        button.setMinimumHeight(31)
        button.clicked.connect(callback)
        layout.addWidget(button)
        return button

    @staticmethod
    def area():
        area = W.QScrollArea()
        area.setWidgetResizable(True)
        return area

    def selected_kind(self):
        return self.kind.currentData()

    def remember_drafts(self):
        for name, cards in self.cards.items():
            for card in cards:
                if card.dirty:
                    self.drafts[name] = card.ed.text()

    def fill_groups(self, area, groups):
        old = area.widget()
        if old:
            for name, cards in list(self.cards.items()):
                removed = [card for card in cards if old.isAncestorOf(card)]
                for card in removed:
                    registered = self.host.tab.get(card.item["id"], [])
                    if card in registered: registered.remove(card)
                self.cards[name] = [card for card in cards if card not in removed]
                if not self.cards[name]: del self.cards[name]
        page = W.QWidget()
        layout = W.QVBoxLayout(page)
        online_items = {item['name']: item for item in self.host.table.values()}
        for heading, names in groups:
            box = W.QGroupBox()
            grid = W.QGridLayout(box)
            title = W.QLabel(heading)
            title.setWordWrap(True)
            title.setStyleSheet("font-size:16px;font-weight:bold")
            grid.addWidget(title, 0, 0, 1, 2)
            for index, name in enumerate(names):
                item = online_items.get(name) or self.catalog.get(name)
                if item is None:
                    continue
                online = name in online_items and self.host.parameters_loaded
                card = ParameterCard(item, self, online)
                self.cards.setdefault(name, []).append(card)
                if online:
                    self.host.tab.setdefault(item['id'], []).append(card)
                    if name in self.host.mission_values:
                        card.set_value(self.host.mission_values[name])
                        card.last_value_time = self.host.value_times.get(name)
                span = 2 if index == len(names)-1 and index % 2 == 0 else 1
                grid.addWidget(card, index // 2 + 1, index % 2, 1, span)
                card.ed.textEdited.connect(lambda text, n=name, c=card: self.parameter_edited(n, text, c))
                if self.host.parameters_loaded and not online:
                    card.actual.setText('板端缺少本参数：需烧录本次固件')
            grid.setColumnStretch(0, 1)
            grid.setColumnStretch(1, 1)
            layout.addWidget(box)
        layout.addStretch(1)
        old = area.takeWidget()
        area.setWidget(page)
        if old:
            old.deleteLater()

    def parameter_edited(self, name, text, source):
        self.drafts[name] = text
        for card in self.cards.get(name, []):
            if card is not source:
                card.ed.setText(text)
                card.dirty = True

    def rebuild(self):
        self.remember_drafts()
        self.host.tab.clear()
        self.cards = {}
        kind = self.selected_kind()
        self.steps.blockSignals(True)
        comments = case_comments(kind)
        self.steps.setRowCount(len(comments))
        for row, (step, text) in enumerate(comments):
            self.steps.setItem(row, 0, W.QTableWidgetItem(str(step)))
            description_item = W.QTableWidgetItem(text)
            description_item.setToolTip(text)
            self.steps.setItem(row, 1, description_item)
        self.steps.resizeRowsToContents()
        self.steps.blockSignals(False)
        self.fill_groups(self.mechanics_area, MECHANICS[kind] + COMMON)
        self.fill_groups(self.approach_area, APPROACH[kind])
        self.fill_groups(self.motor_area, MOTOR_GROUPS)
        self.measure_field.clear()
        for name, axis, mode in MEASURE_FIELDS[kind]:
            title = description(name)[0]
            self.measure_field.addItem(title + ' · ' + name, (name, axis, mode))
        self.gim_field.clear()
        for name in {1:['grab_place_gim','grab_home_gim'],2:['place_pick_gim','place_place_gim'],3:['stack_pick_gim','stack_place_gim'],4:['back_place_gim','back_home_gim']}[kind]:
            self.gim_field.addItem(description(name)[0] + ' · ' + name, name)
        default = {1: 9, 2: 3, 3: 3, 4: 8}[kind]
        self.steps.selectRow(next(i for i, (step, _) in enumerate(comments) if step == default))
        self.host._qpending = []

    def select_step(self):
        row = self.steps.currentRow()
        if row < 0:
            return
        self.steps.setToolTip('启动勾选暂停后，会停在Case%s执行之前。%s' %
                              (self.steps.item(row, 0).text(), self.steps.item(row, 1).text()))
        self.step_detail.setText('所选Case%s（可作为启动暂停点）：\n%s' %
                                (self.steps.item(row, 0).text(), self.steps.item(row, 1).text()))
        step = int(self.steps.item(row, 0).text())
        self.case_servos.render(self.selected_kind(), step)
        from case_servo_panel import case_parameters
        claw,gimbal=case_parameters(self.selected_kind(),step)
        name=gimbal[0] if gimbal else claw[0] if claw else None
        if name in self.cards:
            QtCore.QTimer.singleShot(0, lambda: self.scroll_to_parameter(name))

    def scroll_to_parameter(self, name):
        if name not in self.cards:
            return
        card = self.cards[name][0]
        y = card.mapTo(self.mechanics_area.widget(), QtCore.QPoint(0, 0)).y()
        self.mechanics_area.verticalScrollBar().setValue(max(0, y - 35))

    def apply_values(self, values):
        items = {item['name']: item for item in self.host.table.values()}
        try:
            parsed = []
            for name, value in values.items():
                item = items.get(name)
                value = float(value)
                if item is None or not item['rw']:
                    raise ValueError('板端缺少可写参数：' + name)
                if not math.isfinite(value) or not item['min'] <= value <= item['max']:
                    raise ValueError(name + '超出允许范围')
                if (item['type'] in ('u8', 'u32') and value != int(value)) or (name.endswith('_dir') and value not in (-1, 1)):
                    raise ValueError(name + '需要填写有效整数方向或枚举值')
                if name in ('ext_k', 'lift_k') and abs(value) < 1e-6:
                    raise ValueError(name + '不能为0')
                parsed.append((name, value))
            if not parsed or not self.panel.begin_operation():
                return
            names = [name for name, _ in parsed]
            def confirmed():
                errors = [name for name, value in parsed if not math.isclose(self.panel.cache.get(name, math.nan), value, rel_tol=1e-5, abs_tol=1e-6)]
                if errors:
                    self.panel.fail('回读值不一致：' + '、'.join(errors))
                    return
                for name, value in parsed:
                    self.confirmed[name] = value
                    self.drafts.pop(name, None)
                    for card in self.cards.get(name, []):
                        card.dirty = False
                        card.set_value(value)
                self.panel.end_operation()
                self.host.log('已应用并回读：' + '、'.join(names) + '（RAM，断电恢复源码值）')
                self.notice.setText('已应用并回读：' + '、'.join(names) + '。已下发的机构目标不自动重发，下轮进入对应Case时使用新值。')
            self.panel.transact(self.panel.commands(parsed) + self.panel.queries(names), confirmed)
            return True
        except (ValueError, TypeError) as error:
            self.host.log(str(error))

    def read_visible(self):
        if not self.panel.begin_operation():
            return
        names = [self.host.table[i]['name'] for i in self.host.visible_parameters() if i in self.host.table]
        self.panel.transact(self.panel.queries(list(dict.fromkeys(names))), self.panel.end_operation)

    def apply_dirty(self):
        page = self.pages.currentWidget()
        dirty = {name: card.ed.text() for name, cards in self.cards.items() for card in cards
                 if page.isAncestorOf(card) and card.dirty}
        if dirty:
            self.apply_values(dirty)
        else:
            self.host.log('当前页没有改动项；修改后点本项“应用并回读”。')

    def start_batch(self):
        step = int(self.steps.item(self.steps.currentRow(), 0).text()) if self.freeze_start.isChecked() else 0
        try:
            self.panel.reset_then([('dbg_skip_align', int(self.skip_align.isChecked())), ('hold_case', step),
                                   ('mis_debug_action', self.selected_kind()), ('mis_debug_visual_start', 1)])
        except ValueError as error:
            self.panel.fail(str(error))

    def start_kind(self, kind):
        self.kind.setCurrentIndex(self.kind.findData(kind))
        self.start_batch()

    def reset_progress(self):
        self.panel.reset_then([('hold_case', 0)])

    def return_points(self):
        self.panel.reset_then([('mis_skip_vision', 1), ('mis_auto_nav', 0),
                               ('dbg_skip_align', 0), ('hold_case', 0)])

    def start_visual_flow(self):
        """板端统一处理启动；这里仅请求4，不能先复位运行中的任务。"""
        if self.panel.operation_busy:
            self.host.log('上一项操作尚未确认完成，请稍候')
            return
        self.send_visual_response(0x45)
        self.skip_align.setChecked(False)
        self.freeze_start.setChecked(False)
        self.follow.setChecked(True)
        self.notice.setText('已请求板端开放视觉并发0x45；无需另点开放按钮。运行中重复启动不重置，停止H后先点复位进度。39/43只通知NX，不修改板端件数。')

    def send_visual_response(self, code):
        entries = {0x39: 1, 0x43: 3, 0x45: 4, 0x25: 5, 0x24: 6}
        self.panel.write_one('test_send_resp', entries[code])

    def hold_selected(self):
        row = self.steps.currentRow()
        if row < 0:
            return
        if self.apply_values({'hold_case': int(self.steps.item(row, 0).text())}):
            self.notice.setText('已请求到所选Case执行前暂停；暂停步号对四个状态机共用。以顶部状态为准，点“继续”会取消暂停，不重置全流程。')

    def visual_flow_text(self):
        d = self.host.mission_values
        station, phase, wait = (int(d.get(n, 0)) for n in ('mis_station', 'mis_phase', 'mis_wait'))
        name = STATIONS[station-1] if 1 <= station <= len(STATIONS) else '未进站'
        independent = station == 0 and phase == 2 and d.get('mis_allowed', 0)
        mode = '独立三件' if independent else '跳过视觉' if d.get('mis_skip_vision') else '视觉联调'
        if phase in (3, 4):
            needed = '全流程结束' if phase == 3 else '已停止'
        elif phase == 0:
            needed = '等待0x21区域1（扫码）'
        elif phase == 1:
            needed = 'STM32跑点中，到站自动发0x39'
        elif wait == 7 and station == 0:
            needed = '独立三件已完成'
        elif (wait == 7 or station == 1) and 1 <= station < len(STATION_ZONES):
            needed = '等待下一站0x21区域%d' % STATION_ZONES[station]
        else:
            kind = int(d.get('mis_allowed', 0))
            needed = ('等待0x31放置' if kind == 2 else '等待0x33' + KINDS.get(kind, '') if kind else '等待任务分配')
        value = lambda n: '--' if n not in self.host.value_times else str(int(d[n]))
        freshness = '' if time.monotonic()-self.host.value_times.get('mis_phase', 0) <= 3 else '【流程状态待回传/过期】'
        return freshness + '%s｜%s｜点%s｜%s｜%s\n最近指令0x%02X 区域%s；板端自动39/43：%s/%s次，手动39/43：%s/%s次' % (
            mode, name, value('mis_nav_point'), WAIT_TEXT.get(wait, str(wait)), needed,
            int(d.get('mis_rx_code', 0)), value('mis_rx_zone'), value('mis_tx39_count'), value('act_tx43_count'),
            value('manual_tx39_count'), value('manual_tx43_count')) + '\n0x45发送次数：%s；启动/发送结果：%s（1入队，5队列忙，6占用/停止未启动）' % (value('manual_tx45_count'), value('manual_send_state'))

    def hold_current(self):
        if not self.panel.begin_operation():
            return
        def checked():
            step = int(self.panel.cache.get('act_step', 0))
            if not self.panel.cache.get('act_kind') or step == 0:
                self.panel.fail('当前没有正在执行的机构Case')
                return
            self.panel.transact(self.panel.commands([('hold_case', step)]) + self.panel.queries(['hold_case']), self.panel.end_operation)
        self.panel.transact(self.panel.queries(['act_kind', 'act_step']), checked)

    def guarded_command(self, command, *, idle_only=False):
        """回读板端状态后再尝试点动。"""
        if not self.panel.begin_operation():
            return

        def checked():
            d = self.panel.cache
            if idle_only:
                # 舵机相对点动走Mech_Dbg。任务占用（含H、Case冻结）时板端会拦截。
                allowed = (d['mis_phase'] in (0, 3) and not d['act_kind'] and
                           not d['mis_stop'] and not d['mis_pending_station'])
                message = '舵机相对点动需任务空闲。按 H 停止后，先点“复位进度（不启动）”。'
            else:
                frozen = d.get('act_kind', 0) and d.get('act_step', 0) > 0 and d.get('hold_case') == d.get('act_step') and not d.get('act_wait')
                idle = not d.get('act_kind') and (d.get('mis_stop') or not d.get('mis_allowed'))
                allowed = frozen or idle
                message = '动作正在运行或等待视觉，先停止H，或确认已暂停在当前Case后再点动'
            if d.get('mis_nav_running') or d.get('base_rel_active') or not allowed:
                self.panel.fail(message)
                return
            self.panel.end_operation()
            if self.host.send(command):
                self.host.log('已发送点动 ' + command + '。请核对位置变化。')

        try:
            self.panel.transact(self.panel.queries(SERVO_JOG_GUARD if idle_only else GUARD), checked)
        except ValueError as error:
            self.panel.fail(str(error))

    def build_jog(self):
        page = W.QWidget()
        layout = W.QVBoxLayout(page)
        note = W.QLabel('相对伸缩、升降从编码器位置计算。伸缩正向为伸出，升降正向为上升。\n'
                        '云台/料盘/夹爪的“当前角”只是软件命令角，需目视确认实际位置。')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.jog_fields = {}
        for axis, title, command in [('ext', '伸缩', 'JD'), ('lift', '升降', 'JK')]:
            box = W.QGroupBox(title + '相对点动（毫米）')
            row = W.QHBoxLayout(box)
            step = W.QDoubleSpinBox()
            step.setRange(.1, 100)
            step.setDecimals(2)
            step.setValue(5)
            step.setSuffix(' mm')
            self.jog_fields[axis] = step
            row.addWidget(step)
            self.button(row, title + ' +（' + ('伸出' if axis == 'ext' else '上升') + '）',
                        lambda _, c=command, e=step: self.guarded_command('%s %.6f' % (c, e.value())))
            self.button(row, title + ' −（' + ('收回' if axis == 'ext' else '下降') + '）',
                        lambda _, c=command, e=step: self.guarded_command('%s %.6f' % (c, -e.value())))
            layout.addWidget(box)
        servo_box = W.QGroupBox('舵机点动')
        servo_grid = W.QGridLayout(servo_box)
        servo_grid.addWidget(W.QLabel('绝对角度'), 0, 1)
        servo_grid.addWidget(W.QLabel('相对步长'), 0, 3)
        for index, (title, code, limit) in enumerate([('云台', 'G', 270), ('料盘', 'T', 270), ('夹爪', 'C', 180)], 1):
            servo_grid.addWidget(W.QLabel(title), index, 0)
            value = W.QDoubleSpinBox()
            value.setRange(0, limit)
            value.setValue(30 if code == 'G' else 0)
            value.setSuffix(' °')
            if code == 'G':
                self.gim_angle = value
            servo_grid.addWidget(value, index, 1)
            absolute = W.QPushButton('转到填写角度')
            absolute.clicked.connect(lambda _, c=code, e=value: self.guarded_command('A%s %.6f' % (c, e.value())))
            servo_grid.addWidget(absolute, index, 2)

            step = W.QDoubleSpinBox()
            step.setObjectName('servo_step_' + code)
            step.setDecimals(2)
            step.setRange(.01, limit)
            step.setValue(5)
            step.setSuffix(' °')
            servo_grid.addWidget(step, index, 3)
            for col, sign, direction in ((4, 1, 'plus'), (5, -1, 'minus')):
                relative = W.QPushButton('相对 +' if sign > 0 else '相对 −')
                relative.setObjectName('servo_jog_%s_%s' % (code, direction))
                relative.clicked.connect(lambda _, c=code, e=step, s=sign:
                    self.guarded_command('J%s %.6f' % (c, s * e.value()), idle_only=True))
                servo_grid.addWidget(relative, index, col)
        note = W.QLabel('相对点动从当前软件角计算。请在任务空闲时操作，按 H 后需先复位进度。')
        note.setWordWrap(True)
        servo_grid.addWidget(note, 4, 0, 1, 6)
        layout.addWidget(servo_box)
        row = W.QHBoxLayout()
        self.gim_field = W.QComboBox()
        row.addWidget(self.gim_field, 1)
        self.button(row, '将试好的云台角填入参数（暂不写板）', self.copy_gimbal)
        layout.addLayout(row)
        row = W.QHBoxLayout()
        self.button(row, '记录现在位置为本步起点', self.record_baseline)
        self.measure_field = W.QComboBox()
        row.addWidget(self.measure_field, 1)
        self.button(row, '将测量填入参数（暂不写板）', self.copy_measurement)
        layout.addLayout(row)
        self.measurement = W.QLabel('尚未记录起点；记录后显示伸缩、升降实际位移差。')
        self.measurement.setWordWrap(True)
        self.measurement.setStyleSheet('font-size:18px;color:#176276')
        layout.addWidget(self.measurement)
        layout.addStretch(1)
        area = self.area()
        area.setWidget(page)
        self.pages.addTab(area, '③机构点动 / 测距离')

    def position(self, axis):
        d = self.host.mission_values
        keys = [axis + '.Now_Angle', axis + '_k', axis + '_dir']
        if not self.host.link or any(time.monotonic() - self.host.value_times.get(n, 0) > 3 for n in keys):
            return None
        return d[keys[0]] * d[keys[1]] * d[keys[2]]

    def record_baseline(self):
        positions = {axis: self.position(axis) for axis in ('ext', 'lift')}
        if None in positions.values():
            self.host.log('位置或标定值未回传/过期，不能记录起点')
            return
        self.baseline = positions
        self.host.log('已记录实际起点：伸缩%.3fmm，升降%.3fmm' % (positions['ext'], positions['lift']))

    def draft_value(self, name, value):
        self.drafts[name] = '%.6g' % value
        for card in self.cards.get(name, []):
            card.ed.setText(self.drafts[name])
            card.dirty = True
        self.notice.setText('已填入 %s = %.6g；尚未写板，请到参数页点“应用并回读”。' % (name, value))

    def copy_gimbal(self):
        self.draft_value(self.gim_field.currentData(), self.gim_angle.value())

    def copy_measurement(self):
        name, axis, mode = self.measure_field.currentData()
        now = self.position(axis)
        if now is None or (mode != 'absolute' and self.baseline is None):
            self.host.log('请先连接并记录起点，再点动测量')
            return
        value = now if mode == 'absolute' else now - self.baseline[axis]
        if mode == 'down':
            value = -value
        self.draft_value(name, value)

    def save_parameters(self):
        names = {name for groups in list(MECHANICS.values()) + list(APPROACH.values()) + [COMMON, MOTOR_GROUPS]
                 for _, fields in groups for name in fields}
        values = {name: self.host.mission_values[name] for name in names if name in self.host.value_times and name in self.host.mission_values}
        if not values:
            self.host.log('还没有板端回读值；源码预览不当作实车参数保存')
            return
        path, _ = W.QFileDialog.getSaveFileName(self, '保存板端已回读参数', '四状态机参数.json', 'JSON (*.json)')
        if path:
            Path(path).write_text(json.dumps(dict(schema=1, parameters=values), ensure_ascii=False, indent=2), encoding='utf-8')
            self.host.log('已保存回读参数：' + path)

    def write_confirmed_source(self):
        """只固化本窗口应用后已回读一致的参数，不保存启动/暂停等控制开关。"""
        allowed = {name for groups in list(MECHANICS.values()) + list(APPROACH.values()) + [COMMON, MOTOR_GROUPS]
                   for _, fields in groups for name in fields}
        values = {name: value for name, value in self.confirmed.items() if name in allowed}
        if not values:
            self.host.log('本窗口还没有成功应用并回读的调参改动')
            return
        try:
            root = firmware_root(required=True)
            paths = [root / 'USER' / name for name in
                     ('agv_actions.c', 'action_localization.c', 'mechanism_control.c')]
            original = {path: path.read_bytes() for path in paths}
        except OSError as error:
            self.host.log('源码未写入：' + str(error))
            return
        changed = dict(original)
        saved, missing = [], []
        for name, value in values.items():
            item = self.catalog.get(name)
            if item is None:
                missing.append(name)
                continue
            pointer = item['ptr'].encode('ascii')
            pattern = rb'(?<![A-Za-z0-9_])(' + re.escape(pointer) + rb'\s*=\s*)[-+0-9.eE]+[fFuU]?'
            matches = [(path, list(re.finditer(pattern, data))) for path, data in changed.items()]
            matches = [(path, found) for path, found in matches if found]
            if len(matches) != 1 or len(matches[0][1]) != 1:
                missing.append(name)
                continue
            path = matches[0][0]
            literal = (('%.9g' % value) + ('f' if item['type'] == 'f32' else 'U')).encode('ascii')
            if item['type'] == 'f32' and b'.' not in literal and b'e' not in literal.lower():
                literal = literal[:-1] + b'.0f'
            changed[path] = re.sub(pattern, lambda match: match[1] + literal, changed[path], count=1)
            saved.append(name)
        stamp = time.strftime('%Y%m%d-%H%M%S') + '-' + str(time.time_ns())
        for path, data in changed.items():
            if data != original[path]:
                backup = path.with_name(path.name + '.before-action-tuning-' + stamp + '.bak')
                shutil.copy2(path, backup)
                path.write_bytes(data)
        self.host.code = self.host.load_code_vals()
        self.host.log('已写回源码：' + '、'.join(saved) + '；需重新编译烧录，原文件已备份。')
        if missing:
            self.host.log('未唯一定位，未写入：' + '、'.join(missing))

    def load_parameters(self):
        path, _ = W.QFileDialog.getOpenFileName(self, '加载到待写输入框', '', 'JSON (*.json)')
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text(encoding='utf-8-sig'))
            if data.get('schema') != 1:
                raise ValueError('参数文件版本不符')
            allowed = {name for groups in list(MECHANICS.values()) + list(APPROACH.values()) + [COMMON, MOTOR_GROUPS]
                       for _, fields in groups for name in fields}
            for name, value in data['parameters'].items():
                if name in allowed and math.isfinite(float(value)):
                    self.draft_value(name, float(value))
            self.notice.setText('参数已填入待写框，尚未下发；切到相应页面核对，再应用本页改动。')
        except (ValueError, KeyError, TypeError, OSError) as error:
            self.host.log('参数未加载：' + str(error))

    def approach_difference_text(self):
        """按所选动作的31/33记录减板端已回读目标；不使用待写输入值。"""
        kind, d = self.selected_kind(), self.host.mission_values
        tx, ty = TARGETS[kind]
        code = 0x31 if kind == 2 else 0x33
        frame = self.host.observe_panel.last_frames.get(code)
        target = lambda name: '--' if name not in self.host.value_times else '%.2f' % d[name]
        text = '%s逼近：目标 X=%s，Y=%s mm（%s / %s）' % (KINDS[kind], target(tx), target(ty), tx, ty)
        if frame is None:
            return text + '\n尚未记录到0x%02X，当前ΔX、ΔY未知。' % code
        text += '\n收到0x%02X：X=%.2f，Y=%.2f mm；槽号%d，记录更新于%.1f秒前' % (
            code, frame['x'], frame['y'], frame['slot'], time.monotonic()-frame['received_at'])
        if tx in self.host.value_times and ty in self.host.value_times:
            text += '\n与目标相差：ΔX=%+.2f mm，ΔY=%+.2f mm（收到值 − 板上目标值，相机系）' % (
                frame['x']-d[tx], frame['y']-d[ty])
        else:
            text += '\n目标参数尚未回读，先回读本动作参数再计算ΔX、ΔY。'
        state = self.host.observe_panel.latest
        if state and state['kind'] == kind and state['xy_limit'] > 0:
            text += '\n板端到位判定：平面综合误差 %.2f / 允许 %.2f mm；该判据经过相机到车体换算。' % (state['xy_mm'], state['xy_limit'])
        return text

    def tick(self):
        d, now = self.host.mission_values, time.monotonic()
        from case_servo_panel import grab_close_status
        self.close_diagnosis.setText(grab_close_status(d, bool(self.host.link) and now-self.host.value_times.get("act_step",0)<=1.5))
        self.close_diagnosis.setVisible(bool(self.host.link) and int(d.get("act_kind",0))==1 and now-self.host.value_times.get("act_step",0)<=1.5)
        if self.host.link and self.host.parameters_loaded:
            self.flow_status.setText(self.visual_flow_text())
            kind = int(d.get('act_kind', 0))
            if self.follow.isChecked() and kind in KINDS and kind and kind != self.last_actual_kind:
                self.kind.setCurrentIndex(self.kind.findData(kind))
            self.last_actual_kind = kind
            fresh = now - self.host.value_times.get('act_step', 0) <= 1.5
            summary = self.host.observe_panel.summary() or ('%s Case%d；完成%d件；等待码%d' %
                      (KINDS.get(kind, '?'), d.get('act_step', 0), d.get('mis_count', 0), d.get('mis_wait', 0)))
            self.summary.setText(('' if fresh else '【状态已过期】') + summary)
            number = lambda n: '--' if n not in d else '%.2f' % d[n]
            self.visual.setText(self.approach_difference_text())
            values = {}
            for axis in ('ext', 'lift'):
                actual = self.position(axis)
                target = d.get(axis + '.Out_Angle', math.nan) * d.get(axis + '_k', math.nan) * d.get(axis + '_dir', math.nan)
                values[axis] = (actual, target)
            fmt = lambda value: '--' if value is None or not math.isfinite(value) else '%.2f' % value
            self.mechanism.setText('伸缩 %s → %s mm，%srpm，电流指令%s ｜ 升降 %s → %s mm，%srpm，电流指令%s\n云台命令角 %s → %s° ｜ 料盘 %s → %s° ｜ 夹爪 %s → %s°' %
                (fmt(values['ext'][0]), fmt(values['ext'][1]), number('ext.Now_Speed'), number('ext.Out_Current'),
                 fmt(values['lift'][0]), fmt(values['lift'][1]), number('lift.Now_Speed'), number('lift.Out_Current'),
                 number('gimbal_servo.Servo_angle'), number('gimbal_tar'), number('tray_servo.Servo_angle'), number('tray_tar'),
                 number('claw_servo.Servo_angle'), number('claw_tar')))
            if self.baseline and all(values[axis][0] is not None for axis in values):
                self.measurement.setText('从记录起点到现在：伸缩 Δ%.3fmm，升降 Δ%.3fmm（下降为负）' %
                                         (values['ext'][0]-self.baseline['ext'], values['lift'][0]-self.baseline['lift']))
            if self.pages.currentWidget() is self.plot and now - self.last_plot >= .1 and fresh:
                self.last_plot = now
                self.plot_times = (self.plot_times + [now])[-500:]
                for name, value in zip(self.lines, [*values['ext'], *values['lift']]):
                    self.history[name] = (self.history[name] + [value if value is not None else math.nan])[-500:]
                    self.lines[name].setData([t-self.plot_times[0] for t in self.plot_times], self.history[name])
        elif not self.host.link:
            self.summary.setText('未连接：当前是源码参数预览；点应用或启动不会操作板子。')
            self.flow_status.setText('屏幕启动和面板0x45均可直接开放完整视觉流程；不要求先连接本面板。')


def configure_action_window(host):
    """四状态机主面板复用完整跑点页；共用一条串口和同一套确认回读事务。"""
    from mission_panel import configure_mission_window
    host.task_only = True
    host.fixed_telemetry = True
    host.telemetry_names = LIVE
    host.fast_telemetry_names = FAST
    blocked = host.tabs.blockSignals(True)
    navigation = configure_mission_window(host)
    host.tabs.setTabText(host.tabs.indexOf(navigation), '跑点与全流程')
    mission_visible = host.visible_parameters
    workspace = ActionWorkspace(host)
    host.action_workspace = workspace
    host.tabs.insertTab(0, workspace, '四状态机与机构调参')
    host.tabs.setCurrentWidget(workspace)
    host.cmb_curve_group.hide()
    original_fill = host.fill_params
    def fill():
        row = workspace.steps.currentRow()
        step = workspace.steps.item(row, 0).text() if row >= 0 else None
        choices = [(box, box.currentData()) for box in (workspace.measure_field, workspace.gim_field)]
        original_fill()
        workspace.rebuild()
        if step is not None:
            for row in range(workspace.steps.rowCount()):
                if workspace.steps.item(row, 0).text() == step:
                    workspace.steps.selectRow(row)
                    break
        for box, value in choices:
            index = box.findData(value)
            if index >= 0:
                box.setCurrentIndex(index)
    host.fill_params = fill
    def visible_parameters():
        if host.tabs.currentWidget() is not workspace:
            return mission_visible()
        visible = [ident for ident, cards in host.tab.items()
                   if any(card.isVisibleTo(workspace) for card in cards)]
        targets = set(TARGETS[workspace.selected_kind()]) | set(FLOW_FIELDS) | {'loc_x', 'loc_y', 'mis_loc_age_ms', 'dbg_err', 'ring_shift_id', 'ring_shift_state', 'ring_shift_reason', 'ring_shift_wait_cause', 'ring_shift_wait_ms'}
        byname = {item['name']: ident for ident, item in host.table.items()}
        return list(set(visible) | {byname[name] for name in targets if name in byname})
    host.visible_parameters = visible_parameters

    # 按可见页面切换遥测；导航页与机构页各自保留高速字段，不增加无线通道上限。
    nav_fast = ['loc_x', 'loc_y', 'loc_yaw', 'gyro_yaw', 'mis_phase', 'mis_wait',
                'mis_nav_point', 'mis_nav_running', 'nav_phase', 'nav_axis', 'nav_turning', 'mis_count']
    nav_live = nav_fast + ['mis_station', 'act_kind', 'act_step', 'act_slot', 'act_wait',
                'mis_target_x', 'mis_target_y', 'mis_target_yaw', 'nav_command_x', 'nav_command_y', 'nav_command_yaw',
                'nav_fault', 'nav_stage', 'nav_conflict', 'nav_conflict_hit', 'field_fault', 'field_hit', 'field_limit',
                'field_guard_enabled', 'field_warn_only', 'mis_loc_age_ms', 'mis_skip_vision', 'mis_auto_nav',
                'mis_nav_speed', 'mis_nav_turn_speed', 'nav_yaw_P', 'nav_yaw_error', 'nav_turn_first', 'nav_start_area',
                'mis_rx_zone', 'mis_rx_code', 'mis_rx_slot', 'mis_rx_x', 'mis_rx_y', 'mis_rx_yaw', 'mis_vision_age_ms',
                'mis_tx39_count', 'act_tx43_count', 'mis_stop', 'mis_allowed', 'base_rel_state', 'base_rel_active', 'hold_case']
    host.navigation_fast_names = nav_fast
    host.navigation_live_names = nav_live
    host.action_navigation_profile = False
    def select_telemetry(index):
        action_page = host.tabs.currentWidget() in (workspace, host.observe_panel, host.vision_commands, host.screen_uart4_panel)
        use_navigation = not action_page
        if use_navigation == host.action_navigation_profile:
            return
        host.action_navigation_profile = use_navigation
        host.telemetry_names = nav_live if use_navigation else LIVE
        host.fast_telemetry_names = nav_fast if use_navigation else FAST
        if host.parameters_loaded:
            host.fill_params()  # 仅重配R/B和控件；不启动、不复位，也不新建串口。
    host.tabs.currentChanged.connect(select_telemetry)
    host.tabs.blockSignals(blocked)
    if host.parameters_loaded:
        host.fill_params()
    W.QApplication.instance().aboutToQuit.connect(navigation.close_trace)
    host.setWindowTitle('AGV · 四状态机调参 / 跑点与全流程')
    screen = host.screen() or W.QApplication.primaryScreen()
    bounds = screen.availableGeometry() if screen else None
    if bounds and bounds.width() >= 1100 and bounds.height() >= 700:
        host.resize(min(1550, bounds.width()-24), min(980, bounds.height()-40))
    else:
        host.resize(1550, 980)
    return workspace


def main():
    app = W.QApplication(sys.argv)
    font_id = QtGui.QFontDatabase.addApplicationFont('C:/Windows/Fonts/msyh.ttc')
    families = QtGui.QFontDatabase.applicationFontFamilies(font_id)
    app.setFont(QtGui.QFont(families[0] if families else 'Microsoft YaHei', 10))
    pg.setConfigOptions(antialias=False)
    host = dbg_panel.Main()
    configure_action_window(host)
    host.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
