"""调试口触发板端真实视觉发送；0x23测试与仅发通知明确分开。"""
import math
from PyQt5 import QtCore, QtWidgets as W

STATUS_NAMES = (
    'mcu_heartbeat_state', 'mcu_boot_id', 'mcu_heartbeat_sequence', 'mcu_heartbeat_tx_count',
    'ring_shift_wait_cause', 'ring_shift_wait_ms', 'ring_shift_id', 'ring_shift_state', 'ring_shift_reason', 'ring_shift_reject_id',
    'ring_shift_reject_reason', 'ring_shift_target_x', 'ring_shift_target_y',
    'manual_send_state', 'manual_tx45_count', 'ring_shift_tx_count', 'ring_shift_max_mm',
)


class VisionCommandPanel(W.QWidget):
    def __init__(self, host):
        super().__init__(host)
        self.host, self.panel = host, host.setup_panel
        self.buttons = {}
        layout = W.QVBoxLayout(self)
        note = W.QLabel('通过调试口请求STM32，从视觉串口发送完整协议帧。0x45先切换板端到完整视觉流程，再通知NX启动；'
                        '0x25使用真实状态和递增序号。下方0x23测试会实际移动底盘。')
        note.setWordWrap(True)
        layout.addWidget(note)

        group = W.QGroupBox('板端 → NX：正常反馈 / 通知')
        grid = W.QGridLayout(group)
        for index, (code, title, value, tip) in enumerate([
            (0x39, '发0x39 到位通知', 1, '只通知NX到站，不改变下位机跑点进度。'),
            (0x43, '发0x43 单件完成', 3, '只通知NX单件完成，不增加板端件数。'),
            (0x45, '启动全流程并发0x45', 4, '自动开放视觉命令并发送45 FF FF 45；运行中不重置，停止后先复位。'),
            (0x25, '立即发0x25 真实心跳', 5, '使用当前真实state、boot_id和sequence；不伪造READY，不清零序号。'),
            (0x24, '重发0x24 当前粗移状态', 6, '重发当前请求状态，不伪造DONE；还没有粗移记录时不发送。'),
        ]):
            button = W.QPushButton(title)
            button.setMinimumHeight(40)
            button.setToolTip(tip)
            button.clicked.connect(lambda checked=False, v=value: self.send_notification(v))
            grid.addWidget(button, index // 3, index % 3)
            self.buttons[code] = button
        layout.addWidget(group)

        group = W.QGroupBox('模拟NX → 板端：0x23环间粗移测试（会移动）')
        grid = W.QGridLayout(group)
        self.fields = {}
        for column, (name, title, minimum, maximum, initial) in enumerate([
            ('ring_shift_test_dx', '场地 ΔX mm：上负 / 下正', -2000, 2000, 0),
            ('ring_shift_test_dy', '场地 ΔY mm：左负 / 右正', -2000, 2000, 0),
            ('ring_shift_test_time', '期望时长 ×0.1秒（30=3秒）', 0, 255, 30),
            ('ring_shift_test_id', '请求号（下一次动作需换号）', 1, 255, 1),
        ]):
            field = W.QSpinBox()
            field.setRange(minimum, maximum)
            field.setValue(initial)
            grid.addWidget(W.QLabel(title), 0, column)
            grid.addWidget(field, 1, column)
            self.fields[name] = field
        self.shift_button = W.QPushButton('提交一次0x23粗移请求')
        self.shift_button.setMinimumHeight(40)
        self.shift_button.clicked.connect(self.send_shift)
        grid.addWidget(self.shift_button, 2, 0, 1, 4)
        text = W.QLabel('先进入真实粗加工或暂存站视觉阶段，独立三件不接纳23。粗加工仅填ΔY，暂存仅填ΔX；默认单步最多600mm。'
                        '同请求号、同参数重发不会重复移动。这里软件注入正常业务入口，不用于检验NX串口接线。')
        text.setWordWrap(True)
        grid.addWidget(text, 3, 0, 1, 4)
        layout.addWidget(group)
        self.status = W.QLabel('等待板端协议状态')
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.status)
        layout.addStretch()

        # 复用主面板的限速查询，不增加独立的串口读线程或查询洪流。
        original_visible = host.visible_parameters
        def visible():
            selected = set(original_visible())
            selected.update(i for i, item in host.table.items() if item['name'] in STATUS_NAMES)
            return list(selected)
        host.visible_parameters = visible
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)
        self.refresh()

    def send_notification(self, value):
        self.panel.write_one('test_send_resp', value)

    def send_shift(self):
        values = [(name, field.value()) for name, field in self.fields.items()]
        dx, dy = self.fields['ring_shift_test_dx'].value(), self.fields['ring_shift_test_dy'].value()
        if (dx == 0) == (dy == 0):
            self.host.log('0x23未提交：只填一个方向的非零位移。')
            return
        if not self.panel.begin_operation():
            return
        try:
            values.append(('ring_shift_test_cmd', 1))  # 参数全部确认写入后才触发。
            self.panel.transact(self.panel.commands(values), self.panel.end_operation)
        except ValueError as error:
            self.panel.fail(str(error))

    def refresh(self):
        table = getattr(self.host, 'table', {})
        manual = next((item for item in table.values() if item['name'] == 'test_send_resp'), {})
        for code in (0x45, 0x25, 0x24):
            self.buttons[code].setEnabled(float(manual.get('max', 0)) >= 6)
        self.shift_button.setEnabled(any(item['name'] == 'ring_shift_test_cmd' for item in table.values()))
        data = getattr(self.host, 'mission_values', {})
        def value(name):
            raw = data.get(name, self.panel.cache.get(name))
            return raw if isinstance(raw, (int, float)) and math.isfinite(raw) else None
        def show(name):
            raw = value(name)
            return '--' if raw is None else '%g' % raw
        heartbeat = {0:'INIT 初始化/未开放', 1:'READY 可接新任务', 2:'BUSY 任务中', 3:'FAULT 故障'}
        shift = {0:'无已接纳请求', 1:'已暂存，等待可执行', 2:'正在移动', 3:'DONE 已停车', 5:'FAILED 失败锁定', 6:'CANCELLED 已取消'}
        sent = {0:'无请求', 1:'已进入发送队列', 2:'无粗移记录，未发送0x24', 3:'命令值无效',
                4:'启动编号未就绪，未发送心跳', 5:'发送队列忙', 6:'未发45：任务占用或已停止；运行中不重启，停止后先复位'}
        wait_cause = {0:'准备启动',2:'等当前机构动作完成/收回',4:'等新定位'}
        self.status.setText(
            '心跳：%s | boot_id %s | 下一序号 %s | 心跳已入队 %s帧\n'
            '粗移：请求%s，%s，原因%s | 最近拒绝：请求%s / 原因%s | 目标XY %s / %s\n'
            '最近手动发送：%s | 面板0x45次数 %s | 0x24累计 %s' % (
                heartbeat.get(value('mcu_heartbeat_state'), '--'), show('mcu_boot_id'),
                show('mcu_heartbeat_sequence'), show('mcu_heartbeat_tx_count'), show('ring_shift_id'),
                shift.get(value('ring_shift_state'), '--'), show('ring_shift_reason'),
                show('ring_shift_reject_id'), show('ring_shift_reject_reason'),
                show('ring_shift_target_x'), show('ring_shift_target_y'),
                sent.get(value('manual_send_state'), '--'), show('manual_tx45_count'), show('ring_shift_tx_count')) +
            '\n暂存等待：%s，已等%s ms；忙时不报FAILED，完成后自动执行' % (wait_cause.get(value('ring_shift_wait_cause'),'--'),show('ring_shift_wait_ms')))
