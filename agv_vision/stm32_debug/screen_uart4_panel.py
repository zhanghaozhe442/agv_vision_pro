"""屏幕→STM32 UART4接收记录；只消费被动诊断，不发控制命令。"""
import csv
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtWidgets as W
from panel_paths import log_directory as default_log_directory

PARSE_RESULTS = {1: '按钮已入队', 2: '按钮事件队列满，未入队', 3: '帧尾错误，未触发按钮'}
HANDLE_RESULTS = {0: '尚未处理按钮', 1: '启动已接受；全流程已开放，0x45已排队',
                  2: '启动被拦截：任务忙或停止/故障未清除',
                  3: '全流程已开放，但0x45发送队列满', 4: '未知按钮，已忽略'}
CSV_FIELDS = ['电脑时间', '记录类型', 'MCU时间us', '序号', '按钮ID', '结果码', '原始HEX', '说明', '原始诊断行']


class ScreenUart4Panel(W.QWidget):
    def __init__(self, host=None, log_directory=None):
        super().__init__()
        self.host = host
        self.log_directory = Path(log_directory) if log_directory else default_log_directory()
        self.file = None
        self.writer = None
        self.path = None
        self.rows = deque(maxlen=1000)
        self.pending = deque(maxlen=1000)
        self.last_seq = None
        self.gaps = self.parse_errors = self.board_resets = 0
        self.last_seen = 0
        self.last_status = None
        self.status_text = '等待US4诊断；需要烧录支持UART4记录的新固件。'
        layout = W.QVBoxLayout(self)
        title = W.QLabel('屏幕 → STM32 · UART4 接收记录')
        title.setStyleSheet('font-size:20px;font-weight:bold;color:#167')
        layout.addWidget(title)
        note = W.QLabel('接线：屏幕TX → PC11，屏幕RX ← PC10，共地；115200。启动按钮帧：A5 01 5A。\n'
                        '此页只显示真实UART4接收；电脑面板发送0x45不会出现在这里。无需额外打开串口。')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.summary = W.QLabel(self.status_text)
        self.summary.setWordWrap(True)
        self.summary.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.summary)
        bar = W.QHBoxLayout()
        self.pause = W.QCheckBox('暂停滚动（继续记录到文件）')
        bar.addWidget(self.pause)
        clear = W.QPushButton('清空显示（保留CSV）')
        clear.clicked.connect(self.clear_view)
        bar.addWidget(clear)
        folder = W.QPushButton('打开记录文件夹')
        folder.clicked.connect(self.open_directory)
        bar.addWidget(folder)
        bar.addStretch()
        layout.addLayout(bar)
        self.view = W.QPlainTextEdit()
        self.view.setReadOnly(True)
        self.view.setMaximumBlockCount(1000)
        self.view.setLineWrapMode(W.QPlainTextEdit.NoWrap)
        layout.addWidget(self.view, 1)
        self.file_label = W.QLabel('收到诊断后自动保存CSV；窗口最多保留最近1000条。')
        self.file_label.setWordWrap(True)
        self.file_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.file_label)
        hint = W.QLabel('RX不增加：单片机没收到屏幕字节；RX增加但有效帧不增加：检查HEX与按钮格式；'
                        '按钮已入队但启动被拦截：核查当前任务/停止/故障。\n'
                        '日志按队列上传，可能有延迟；高频输入或拉表过久可能丢记录，丢弃数会明确显示。'
                        '“0x45已排队”表示下位机已提交发送，不代表NX已经收到。')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.render)
        self.timer.start(100)
        self.flush_timer = QtCore.QTimer(self)
        self.flush_timer.timeout.connect(self.flush_file)
        self.flush_timer.start(1000)

    def start_session(self):
        self.close_files()
        self.last_seq = self.last_status = None
        self.last_seen = 0
        self.gaps = self.parse_errors = self.board_resets = 0
        self.status_text = '已开始新连接；等待板端US4诊断。旧记录仍在CSV文件中。'
        self.clear_view()
        self.file_label.setText('收到诊断后自动保存CSV；窗口最多保留最近1000条。')
        self.render()

    def clear_view(self):
        self.rows.clear()
        self.pending.clear()
        self.view.clear()

    def open_directory(self):
        self.log_directory.mkdir(parents=True, exist_ok=True)
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(self.log_directory)))

    def close_files(self):
        if self.file:
            try:
                self.file.flush()
                self.file.close()
            except OSError:
                pass
        self.file = self.writer = None

    def flush_file(self):
        if self.file:
            try:
                self.file.flush()
            except OSError as exc:
                self.file_label.setText('记录文件写入失败：' + str(exc))
                self.close_files()

    def record(self, kind, mcu_us, seq, ident, result, raw, text, wire):
        stamp = datetime.now().isoformat(timespec='milliseconds')
        row = [stamp, kind, mcu_us, seq, ident, result, raw, text, wire]
        self.rows.append(row)
        shown = '%s  MCU %.3fs  #%s  %s  %s' % (stamp[11:], mcu_us / 1000000, seq or '-', kind, text)
        self.pending.append(shown)
        try:
            if not self.file:
                self.log_directory.mkdir(parents=True, exist_ok=True)
                self.path = self.log_directory / ('screen_uart4_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
                self.file = self.path.open('w', encoding='utf-8-sig', newline='')
                self.writer = csv.writer(self.file)
                self.writer.writerow(CSV_FIELDS)
                self.file_label.setText('自动记录：' + str(self.path))
            self.writer.writerow(row)
        except OSError as exc:
            self.file_label.setText('记录文件写入失败：' + str(exc))
            self.close_files()

    def on_wire(self, wire):
        fields = wire.strip().split()
        try:
            if not fields:
                raise ValueError()
            if fields[0] == 'US4':
                if len(fields) != 11:
                    raise ValueError()
                seq, us, kind, ident, result, length = map(int, fields[1:7])
                rx, event_drops, trace_drops = map(int, fields[8:])
                if any(v < 0 or v > 0xffffffff for v in (seq, us, rx, event_drops, trace_drops)):
                    raise ValueError()
                if kind not in (1, 2, 3) or not 0 <= ident <= 255 or not 0 <= length <= 16:
                    raise ValueError()
                if kind == 1:
                    if result != 0 or length == 0 or len(fields[7]) != length * 2:
                        raise ValueError()
                    payload = bytes.fromhex(fields[7])
                    if len(payload) != length:
                        raise ValueError()
                    raw = payload.hex(' ').upper()
                    text = '收到HEX：' + raw + '（原始字节块）'
                    label = '原始接收'
                else:
                    if length != 0 or fields[7] != '-':
                        raise ValueError()
                    mapping = PARSE_RESULTS if kind == 2 else HANDLE_RESULTS
                    if result not in mapping or (kind == 3 and result == 0):
                        raise ValueError()
                    raw = ''
                    text = '按钮%d：%s' % (ident, mapping[result])
                    label = '按钮解析' if kind == 2 else '处理结果'
                if self.last_seq is not None:
                    delta = (seq - self.last_seq) & 0xffffffff
                    if delta == 0:
                        return False
                    if delta < 0x80000000:
                        self.gaps += delta - 1
                    else:
                        self.board_resets += 1
                self.last_seq = seq
                self.last_seen = time.monotonic()
                self.record(label, us, seq, ident, result, raw, text, wire)
            elif fields[0] == 'US4S':
                if len(fields) != 10:
                    raise ValueError()
                version, us, rx, frames, bad, event_drops, trace_drops, ident, result = map(int, fields[1:])
                if version != 1 or any(v < 0 or v > 0xffffffff for v in (us, rx, frames, bad, event_drops, trace_drops)):
                    raise ValueError()
                if not 0 <= ident <= 255 or result not in HANDLE_RESULTS:
                    raise ValueError()
                status = (rx, frames, bad, event_drops, trace_drops, ident, result)
                if self.last_status is not None and rx < self.last_status[0]:
                    self.last_seq = None
                self.last_seen = time.monotonic()
                self.status_text = ('UART4 RX %d字节 | 有效按钮帧 %d | 错误帧尾 %d | 事件丢弃 %d | 日志丢弃 %d\n'
                                    '最近处理按钮%d：%s') % (rx, frames, bad, event_drops, trace_drops, ident, HANDLE_RESULTS[result])
                if status != self.last_status:
                    self.record('计数状态', us, '', ident, result, '', self.status_text.replace('\n', '；'), wire)
                self.last_status = status
            else:
                raise ValueError()
            return True
        except (ValueError, IndexError):
            self.parse_errors += 1
            return False

    def render(self):
        age = '尚无数据' if not self.last_seen else '最近上传 %.1fs前' % (time.monotonic() - self.last_seen)
        self.summary.setText(self.status_text + '\n' + age + ' | 上传序号缺口 %d | 序号重启 %d | 格式错误 %d' %
                             (self.gaps, self.board_resets, self.parse_errors))
        if self.pause.isChecked() or not self.pending:
            return
        self.view.appendPlainText('\n'.join(self.pending))
        self.pending.clear()
