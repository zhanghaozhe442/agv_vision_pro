#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV 通用调试上位机 (对应固件 USER/dbg_link.c)
  - 独立调试口(USART1，BT04/USB配置), 与视觉/陀螺仪互不干扰
  - 上行 JustFloat 实时曲线; 下行 ASCII 命令(调参/回读/jog/急停)
  - 参数表由固件 Q 命令吐出, 界面自动生成(名字/单位/量程/用途/说明)
  - 支持把整套参数存/读 JSON

依赖: pip install PyQt5 pyqtgraph pyserial numpy bleak
运行: python dbg_panel.py
"""
import sys, os, json, time, struct, threading, math, re
from collections import deque
from agv_setup_panel import SetupPanel
from agv_tuning_panel import ApproachTuningPanel
from agv_observe_panel import ObservePanel
from screen_uart4_panel import ScreenUart4Panel
from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph as pg
import serial
from serial.tools import list_ports
from ble_transport import BleSerial, scan_devices, device_address
from panel_paths import firmware_root, log_directory

try:
    import pid_analysis as PA            # 旧工具的分析层(阶跃指标/推荐)
except Exception:
    PA = None

SERIAL_WRITE_TIMEOUT = 0.1  # USB驱动异常时最多等待100ms，避免界面无限阻塞
TELEMETRY_UI_INTERVAL = 0.1  # 数据逐帧缓存，控件最多10Hz重绘

BAUD_DEFAULT = 460800
PORT_DEFAULT = "COM9"
TAIL = b'\x00\x00\x80\x7f'
HB_MS = 200                      # 界面定时刷新；固件断联看门狗当前关闭

# 「说明」页 HTML(只读); 由 Main 里 QTextBrowser 显示
HELP_HTML = """
<h2>现场实测调试</h2>
<p>优先使用“现场调试”页中的操作说明。XY按本次实测反号，扫码点X=-1100；显示与跑点使用同一套车体中心坐标。
规则书只决定轴顺序和通道，运行XY全部现场采集。13个目标，四禁区和场地外边界均须实测确认。</p>
<p>0x31/0x33 ID都代表车载槽1~3。0x42/44不触发动作。四种动作均可独立调三件；
每件用视觉ID选槽，三槽完成后停止。H停止任务；失联看门狗当前关闭。</p>
<p>抓取用全场定位锁0度，独立轮速及航向PID仅逼近时生效；其余机械步骤和延时保留。
地图故障锁存，查明命中边界后明确清除。路线RAM、本地JSON、源码写回分别操作。</p>
<p>详见USER/MISSION_DEBUG.md与USER/ONSITE_POINTS.md。没有提供规则书估算运行坐标。</p>
"""

# ----------------------------------------------------------------------------
class Link(QtCore.QThread):
    """串口读写线程: 解 JustFloat 帧 + 收集 ASCII 行"""
    got_frames = QtCore.pyqtSignal(list)      # 一帧 = list[float]
    got_line   = QtCore.pyqtSignal(str)
    failed     = QtCore.pyqtSignal(str)

    def __init__(self, ser, nchan=1):
        super().__init__()
        self.ser = ser
        self.nchan = nchan
        self.buf = b''
        self.run_flag = True
        self.lock = threading.Lock()
        self.nbytes = 0
        self.nraw_frames = 0
        self.rx_preview = b''
        self.tx_queue = deque()
        self.tx_failed = False
        self.last_rx_at = 0
        self.rx_error_reported = False

    def fail_link(self, message):
        # 一次断线只报一次；立即废弃未发送命令，禁止读失败后继续尝试写入。
        with self.lock:
            if self.tx_failed: return
            self.tx_failed = True
            self.run_flag = False
            self.tx_queue.clear()
        self.failed.emit(message)
        self.got_line.emit(message)

    def set_nchan(self, n):
        with self.lock:
            self.nchan = int(n)

    def send(self, s):
        # GUI只入队；驱动write即使等待100ms也只占工作线程。
        payload = (s + '\n').encode('ascii')
        with self.lock:
            if not self.run_flag or self.tx_failed: return False
            if s.strip().upper() == 'H':
                self.tx_queue.clear()  # 人工停车取消尚未发送的旧动作。
                self.tx_queue.appendleft(payload)
            elif len(self.tx_queue) >= 64:
                self.got_line.emit('SERIAL TX ERROR: 发送队列已满，命令未发送')
                return False
            else:
                self.tx_queue.append(payload)
        return True

    def write_pending(self):
        with self.lock:
            payload = self.tx_queue.popleft() if self.tx_queue and not self.tx_failed else None
        if payload is None: return
        try:
            written = self.ser.write(payload)
            if written != len(payload):
                raise IOError('仅写入%d/%d字节' % (written or 0, len(payload)))
        except Exception as error:
            self.fail_link('SERIAL TX ERROR: '+str(error)+'；未重发命令')

    def run(self):
        while self.run_flag:
            self.write_pending()
            if not self.run_flag: break
            try:
                nw = self.ser.in_waiting
                if nw <= 0:
                    time.sleep(0.003); continue
                d = self.ser.read(min(nw, 8192))
            except Exception as error:
                self.fail_link('SERIAL RX ERROR: '+str(error))
                break
            if d:
                self.nbytes += len(d)
                self.last_rx_at = time.monotonic()
                self.consume(d)
        with self.lock: self.tx_queue.clear()
        if self.tx_failed:
            try: self.ser.close()
            except Exception: pass

    def consume(self, data):
        """按完整包拆分文字回复和浮点帧；串口任意分包都不会把两者粘在一起。"""
        self.rx_preview = (self.rx_preview + data)[-96:]
        self.buf += data
        prefixes = (b'#', b'V ', b'OK', b'ERR', b'ACK', b'BEGIN Q ', b'BEGIN N ', b'NP ', b'NF ', b'ND ', b'NS ', b'DL ', b'DT ', b'VF ', b'DBGLINK', b'PID', b'DS ', b'EV ', b'PA ', b'US4 ', b'US4S ')
        while self.buf:
            with self.lock:
                count = self.nchan
            size = count * 4 + 4
            # 先认定长二进制，避免浮点数里的回车/换行被当作文字行。
            if len(self.buf) >= size and self.buf[size - 4:size] == TAIL:
                body, self.buf = self.buf[:size - 4], self.buf[size:]
                self.nraw_frames += 1
                self.got_frames.emit(list(struct.unpack('<%df' % count, body)))
                continue
            text_start = any(self.buf.startswith(p) for p in prefixes)
            newline = self.buf.find(b'\n')
            line = self.buf[:newline].rstrip(b'\r') if newline >= 0 else b''
            text_valid = (re.match(rb'^#\d+,', line) or
                          re.fullmatch(rb'V \d+ [-+0-9.eE]+', line) or
                          line.startswith((b'OK', b'ERR', b'ACK', b'BEGIN Q ', b'BEGIN N ', b'NP ', b'NF ', b'ND ', b'NS ', b'DL ', b'DT ', b'VF ', b'DBGLINK', b'PID', b'DS ', b'EV ', b'PA ', b'US4 ', b'US4S ')))
            if text_start and text_valid and newline >= 0 and b'\x00' not in line:
                line, self.buf = self.buf[:newline], self.buf[newline + 1:]
                self.got_line.emit(line.decode('utf-8', 'replace').rstrip('\r'))
                continue
            # 重连可能从上一条文字中间开始。不能让半行挡住后续ACK/表头，
            # 一直等到浮点帧尾才把整段参数表一起丢掉。先等够一帧并排除
            # 完整二进制，再只丢可打印的残行；浮点里的换行不作分隔。
            if not text_start and newline >= 0 and len(self.buf) >= size:
                following = self.buf[newline+1:]
                if (line and all(b == 9 or 32 <= b < 127 for b in line) and
                        any(following.startswith(p) for p in prefixes)):
                    self.buf = following
                    continue
            end = self.buf.find(TAIL)
            if end >= 0:
                # 刚连接或重设通道时允许重新对齐；文字回复已在上方单独取走。
                body, self.buf = self.buf[:end], self.buf[end + 4:]
                inferred = len(body) // 4
                if len(body) % 4 == 0 and 1 <= inferred <= 64:
                    with self.lock:
                        self.nchan = inferred
                    self.nraw_frames += 1
                    self.got_frames.emit(list(struct.unpack('<%df' % inferred, body)))
                continue
            if len(self.buf) > 8192:
                self.buf = b''  # 长时间噪声，丢弃无边界的残包。
            break  # 半条文字或半帧浮点，等待下一次串口读取。

# 步含义映射(用于「入口」页实时显示当前跑到第几步)
# 注意: 与 agv_actions.c 的串行Case一致；料盘允许提前转，其余机械步骤逐项到位
GRAB_STEP_MEAN = {1: '记录本轮伸缩/升降原位，张准备角30度，进入步骤2。',
 2: '用0x33做底盘逼近；到位进3，无新鲜帧时由公共入口停车等待。',
 3: '伸缩相对伸出、升降相对下降，同时执行；进入4等待。',
 4: '等待伸缩与升降均到位，进入5。',
 5: '闭爪5度抓取物块，进入6等待。',
 6: '等待夹爪闭合到位，再开始50ms计时，进入7。',
 7: '闭爪延时到后，收至绝对17mm、升至绝对0mm，进入8。',
 8: '等待伸缩/升降均到位，云台转到车载料盘，进入9。',
 9: '云台软件角度到位后再软等grab_gimbal_wait_ms，才下降放料；进入10。',
 10: '等待升降到位，进入11。',
 11: '放料直接张爪80度并开始计时，跳过旧步骤12，进入13。',
 13: '爪到80度且从张爪命令起已过50ms，伸缩/升降回本轮原位，进入14。',
 14: '等待伸缩/升降回原位，云台回170度，进入15。',
 15: '等待云台到位后置0；公共入口确认全机构到位，再发0x43并结束本轮。'}
PLACE_STEP_MEAN = {1: '用0x31逼近地面环；帧龄超过500ms时停车等待；逼近到位进2。',
 2: '料盘通常已在公共入口按ID选好；只保留未归位时回1号槽的兜底，进入3。',
 3: '先复核本件到位，再升到最高、张爪、伸出并转云台；进入4。',
 4: '等待四项均到位，再相对伸出10mm并下降10mm，进入5。',
 5: '等待伸缩/升降到位，闭爪5度取料，进入6。',
 6: '等待夹爪闭合，升降升至最高；此处没有额外50ms延时，进入7。',
 7: '等待伸缩/升降到位，云台转地面放置方向，进入8。',
 8: '等待云台到位，伸缩到放置专用95mm、升降相对下降140mm，进入9。',
 9: '伸缩/升降连续到位50ms后张爪80度，进入10；离开目标则重新计时。',
 10: '等待张爪到位，发送0x43，料盘切到下一槽，伸缩回0、升降回最高，进入11。',
 11: '等待伸缩回0后置0；公共入口继续等升降等本件机构到位；下一槽预转不阻塞收尾。'}


def step_meaning(name, v):
    try: n = int(round(float(v)))
    except Exception: return ""
    if n <= 0: return "空闲"
    if name == "grab_test": return "步%d %s" % (n, GRAB_STEP_MEAN.get(n, ""))
    if name == "p_st": return "步%d %s" % (n, PLACE_STEP_MEAN.get(n, ""))
    return ""

# ----------------------------------------------------------------------------
class Param(QtWidgets.QWidget):
    """一个参数行: 名字 值 单位 [写]"""
    def __init__(self, item, link, log):
        super().__init__()
        self.item = item; self.link = link; self.log = log
        h = QtWidgets.QHBoxLayout(self); h.setContentsMargins(2,1,2,1)
        t = "%s  %s" % (item['name'], ("[G]" if item['scope']=='G' else
              "[P]" if item['scope']=='P' else "[%s]" % item['scope']))
        lb = QtWidgets.QLabel(t); lb.setMinimumWidth(190)
        if item['desc']:
            lb.setToolTip(item['desc'] + ("" if item['rw'] else " (只读)"))
        h.addWidget(lb)
        if item['desc']:
            dl = QtWidgets.QLabel(item['desc'])
            dl.setStyleSheet("color:#5a6570")
            dl.setToolTip(item['desc'])
            self.lbl_desc = dl
            h.addWidget(dl)
        self.ed = QtWidgets.QLineEdit(); self.ed.setFixedWidth(160); h.addWidget(self.ed)
        self.step_lbl = None        # 仅 grab_test/p_st 行: 值框后显示当前步含义
        if item['name'] in ('grab_test', 'p_st'):
            self.step_lbl = QtWidgets.QLabel("")
            self.step_lbl.setStyleSheet("color:#06c; font-size:12px")
            self.step_lbl.setToolTip("当前步含义")
            h.addWidget(self.step_lbl)
        self.dirty = False          # 只有"你手动改过"才置位 -> 增量下发用
        self.ed.textEdited.connect(lambda _=None: setattr(self, 'dirty', True))
        h.addWidget(QtWidgets.QLabel(item['unit'])); h.addStretch(1)
        rng = "%s ~ %s" % (item['min'], item['max'])
        h.addWidget(QtWidgets.QLabel(rng))
        if item['rw']:
            b = QtWidgets.QPushButton("写"); b.setFixedWidth(40)
            b.clicked.connect(self.do_write); h.addWidget(b)
        br = QtWidgets.QPushButton("读"); br.setFixedWidth(40)
        br.setToolTip("读回这一项在板子里的当前值 (发 Q id, 板子回 V id 值)")
        def _rd(_=None, i=item['id'], nm=item['name']):
            self.link.send("Q %d" % i)
            self.log(">> Q %d   (读 %s)" % (i, nm))
        br.clicked.connect(_rd)
        h.addWidget(br)
        if item['scope'] == 'E' and item['rw']:    # 入口(E组)可写项: 一键触发/置0, 免"填1再写"(只读项不给按钮, 免误按报ERR)
            bt = QtWidgets.QPushButton("触发"); bt.setFixedWidth(44)
            bt.setToolTip("把值框设为 1 并立即下发 W <id> 1")
            bt.clicked.connect(self.do_trigger); h.addWidget(bt)
            bz = QtWidgets.QPushButton("置0"); bz.setFixedWidth(40)
            bz.setToolTip("立即下发 W <id> 0")
            bz.clicked.connect(self.do_zero); h.addWidget(bz)
        self.last_value_time = None
        self.current_value = None
        self.actual = QtWidgets.QLabel('板上：未读取')
        self.actual.setMinimumWidth(165)
        self.actual.setToolTip('板子实际回传值；待写输入框不会被自动刷新覆盖')
        h.insertWidget(h.indexOf(self.ed), self.actual)
        self.ed.setPlaceholderText('待写值' if item['rw'] else '未读取')
        if not item['rw']:
            self.ed.setReadOnly(True)
        self.update_age(time.monotonic())

    def set_value(self, v):
        self.current_value = float(v)
        self.last_value_time = time.monotonic()
        # 持续显示实测值，但保留尚未下发的输入。
        if not self.dirty and not self.ed.hasFocus():
            text = repr(float(v))
            if self.ed.text() != text:
                self.ed.setText(text)
        self.update_age(self.last_value_time)
        if getattr(self, 'step_lbl', None) is not None:
            self.step_lbl.setText(step_meaning(self.item['name'], v))

    def update_age(self, now, disconnected=False):
        if self.last_value_time is None:
            if self.actual.text() != '板上：未读取': self.actual.setText('板上：未读取')
            if self.actual.styleSheet() != 'color:#888': self.actual.setStyleSheet('color:#888')
            return
        age = max(0, now - self.last_value_time)
        suffix = '断联，保留值' if disconnected else ('%.1fs前' % age)
        text = '板上：%.6g  [%s]' % (self.current_value, suffix)
        if self.actual.text() != text: self.actual.setText(text)
        style = 'color:#b06000' if disconnected or age > 2 else 'color:#067'
        if self.actual.styleSheet() != style: self.actual.setStyleSheet(style)

    def do_write(self):
        try:
            v = float(self.ed.text())
        except ValueError:
            self.log("值不合法"); return
        self.link.send("W %d %s" % (self.item['id'], repr(float(v))))
        self.dirty = False
        try:
            base = self.lbl_desc.text().split("   [")[0]
            self.lbl_desc.setText(base + "   [已改写: %s (未固化)]" % repr(float(v)))
            self.lbl_desc.setStyleSheet("color:#b06000")
        except Exception:
            pass
        self.log(">> W %d %s  (%s)" % (self.item['id'], repr(float(v)), self.item['name']))

    def do_trigger(self):
        self.ed.setText("1")
        self.link.send("W %d 1" % self.item['id'])
        self.dirty = False
        self.log(">> W %d 1  (%s) [触发]" % (self.item['id'], self.item['name']))

    def do_zero(self):
        self.ed.setText("0")
        self.link.send("W %d 0" % self.item['id'])
        self.dirty = False
        self.log(">> W %d 0  (%s) [置0]" % (self.item['id'], self.item['name']))

class TuningParam(Param):
    """宽参数卡片，沿用Param的实际值刷新、增量编辑和串口读写。"""
    def __init__(self, item, link, log):
        QtWidgets.QWidget.__init__(self)
        self.item, self.link, self.log = item, link, log
        self.dirty = False
        self.step_lbl = None
        self.last_value_time = self.current_value = None
        self.setMinimumWidth(250)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(4, 3, 4, 3)
        title = QtWidgets.QLabel(item['name'] + ('  ' + item['unit'] if item['unit'] else ''))
        title.setStyleSheet('font-size:14px; font-weight:bold')
        layout.addWidget(title)
        self.lbl_desc = QtWidgets.QLabel(item['desc'])
        self.lbl_desc.setWordWrap(True)
        self.lbl_desc.setStyleSheet('color:#5a6570')
        layout.addWidget(self.lbl_desc)
        self.actual = QtWidgets.QLabel()
        layout.addWidget(self.actual)
        row = QtWidgets.QHBoxLayout()
        self.ed = QtWidgets.QLineEdit()
        self.ed.setMinimumWidth(120)
        self.ed.setMinimumHeight(32)
        self.ed.setPlaceholderText('填写待写值')
        self.ed.setToolTip('范围 %s～%s；只写本项，不修改其他动作' % (item['min'], item['max']))
        self.ed.textEdited.connect(lambda _=None: setattr(self, 'dirty', True))
        row.addWidget(self.ed, 1)
        write = QtWidgets.QPushButton('写入')
        write.setEnabled(item['rw'])
        write.clicked.connect(self.do_write)
        row.addWidget(write)
        read = QtWidgets.QPushButton('读回')
        read.clicked.connect(lambda: self.link.send('Q %d' % item['id']))
        row.addWidget(read)
        layout.addLayout(row)
        self.ed.setReadOnly(not item['rw'])
        self.update_age(time.monotonic())

    def do_write(self):
        try:
            value = float(self.ed.text())
            if not math.isfinite(value) or not self.item['min'] <= value <= self.item['max']:
                raise ValueError()
        except ValueError:
            self.log('%s：请输入范围%s～%s内的有限数值' % (self.item['name'], self.item['min'], self.item['max']))
            return
        super().do_write()


# ----------------------------------------------------------------------------
class Main(QtWidgets.QMainWindow):
    port_opened = QtCore.pyqtSignal(object, object)
    ble_scanned = QtCore.pyqtSignal(int, object)
    def __init__(self):
        super().__init__()
        self.setWindowTitle("AGV 调试上位机 · BLE / USB 2026-11-06")
        self.resize(1280, 820)
        self.link = None; self.ser = None
        self.failed_links = []
        self.connection_error = ''
        self.tab = {}            # id -> [Param]  (同一参数可能出现在多个标签页)
        self.table = {}          # id -> dict
        self.sel = []            # 上行通道 id 列表
        self.slow_ids = []
        self.transport_diagnostics = None
        self.last_board_rx = 0
        self.connecting = False
        self.open_generation = 0
        self.open_cancel = threading.Event()
        self.scan_generation = 0
        self.scanning = False
        self.ble_devices = {}
        self.port_opened.connect(self.complete_open)
        self.ble_scanned.connect(self.complete_scan)
        self.id2name = {}        # id -> name
        self.plot_curves = {}
        self.mission_values = {}
        self.value_times = {}
        self.poll_pending = None
        self.poll_deadline = 0
        self.poll_last_send = 0
        self.parameters_loaded = False
        self.observe_pending = False
        self.observe_generation = 0
        self._qpending = []
        self.poll_visible_count = 0
        self.distbuf = []                # (t, dist) 阶跃响应缓冲
        self.csv_f = None
        self.plotbuf = {}
        self._plot_versions = {}
        self._drawn_plot_versions = {}
        self.log_lines = []
        self.nframes = 0
        self.nframes_last = 0
        self.nbytes_last = 0
        self._hb = 0
        self.quiet = False
        self.got_q = False
        self.q_loading = False
        self.q_expected = None
        self.link_diagnostics = None
        self.q_last_progress = 0
        self.q_started = 0
        self.handshake_generation = 0
        self.handshake_wait_ack = False

        # ---- 顶部连接条 ----
        top = QtWidgets.QHBoxLayout()
        self.cmb_port = QtWidgets.QComboBox(); self.cmb_port.setMinimumWidth(150)
        self.cmb_port.setMaximumWidth(260)
        self.cmb_port.setMinimumContentsLength(18)
        self.cmb_port.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cmb_port.setEditable(True)                       # 枚举不到也能手输 COM9
        self.cmb_port.setInsertPolicy(QtWidgets.QComboBox.NoInsert)
        self.refresh_ports()
        self.btn_rescan = QtWidgets.QPushButton("刷新"); self.btn_rescan.clicked.connect(self.refresh_ports)
        self.cmb_baud = QtWidgets.QComboBox()
        self.cmb_baud.addItems(["460800", "921600", "1000000", "2000000", "5000000", "115200"])
        self.cmb_transport = QtWidgets.QComboBox()
        self.cmb_transport.addItems(['CH343 / USB', '蓝牙串口 SPP', 'BLE 蓝牙'])
        self.cmb_transport.setCurrentIndex(2 if '--ble' in sys.argv else (1 if '--bt04' in sys.argv else 0))
        self.cmb_transport.setToolTip('hc05V2.3_le选BLE，直接扫描连接；普通SPP才选出站COM。蓝牙用115200固件；失联仅提示，任务继续。')
        self.cmb_curve_group = QtWidgets.QComboBox()
        self.cmb_curve_group.addItems(['跑点/状态', '升降', '伸缩', '四轮速度', '抓取逼近'])
        self.cmb_curve_group.setToolTip('连接前选择；蓝牙最多12个快速曲线通道，其余状态分批回传。')
        self.cmb_transport.currentIndexChanged.connect(self.transport_changed)
        self.transport_changed()
        self.chk_quiet = QtWidgets.QCheckBox("静默监听")
        self.btn_conn = QtWidgets.QPushButton("连接"); self.btn_conn.clicked.connect(self.toggle)
        self.btn_ble_repair = QtWidgets.QPushButton('修复重连')
        self.btn_ble_repair.setToolTip('HC-05 约30秒掉线时使用。仅重建所选地址的配对，并立即连接。')
        self.btn_ble_repair.clicked.connect(lambda: self.toggle(repair_ble=True))
        self.btn_ble_repair.setVisible(self.ble_mode() and sys.platform == 'win32')
        self.lbl = QtWidgets.QLabel("未连接")
        self.btn_rst = QtWidgets.QPushButton("复位板子")
        self.btn_rst.setToolTip("通过调试器串口 COM6 脉冲 DTR/RTS 复位板子(需该调试器 DTR 接了 NRST)")
        self.btn_rst.clicked.connect(self.reset_board)
        self.update_reset_button()
        self.btn_stop = QtWidgets.QPushButton("急停 H"); self.btn_stop.clicked.connect(lambda: self.send("H"))
        self.btn_ping = QtWidgets.QPushButton("心跳 P"); self.btn_ping.clicked.connect(lambda: self.send("P"))
        self.btn_pull = QtWidgets.QPushButton("重拉表"); self.btn_pull.clicked.connect(self._handshake)
        self.lbl_frames = QtWidgets.QLabel("监控已关")
        self.lbl_yaw = QtWidgets.QLabel("陀螺仪 Z: --")
        self.lbl_yaw.setStyleSheet("font-size:16px; font-weight:bold; color:#0a7")
        self.lbl_yaw.setToolTip("板子回传的陀螺偏航角 gyro_yaw (顺时针为正)")
        self.lbl_endpoint = QtWidgets.QLabel('BLE设备' if self.ble_mode() else '串口')
        self.lbl_baud = QtWidgets.QLabel('模块UART' if self.ble_mode() else '波特')
        for w in (self.lbl_endpoint, self.cmb_port, self.btn_rescan,
                  self.cmb_transport, self.cmb_curve_group, self.lbl_baud, self.cmb_baud, self.chk_quiet, self.btn_conn,
                  self.btn_ble_repair,
                  self.btn_ping, self.btn_pull, self.btn_stop, self.btn_rst, self.lbl):
            top.addWidget(w)
        top.addStretch(1)
        status_bar=QtWidgets.QHBoxLayout()
        self.lbl_frames.setWordWrap(True)
        self.lbl_frames.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Preferred)
        self.lbl_frames.setMinimumHeight(38)
        status_bar.addWidget(self.lbl_yaw);status_bar.addWidget(self.lbl_frames,1)

        # ---- Tab ----
        self.tabs = QtWidgets.QTabWidget()
        self.wg_over = QtWidgets.QWidget(); self.wg_servo = QtWidgets.QWidget()
        self.wg_grab = QtWidgets.QWidget(); self.wg_place = QtWidgets.QWidget()
        self.wg_jog = QtWidgets.QWidget(); self.wg_vis = QtWidgets.QWidget()
        self.wg_all = QtWidgets.QWidget()
        self.wg_back = QtWidgets.QWidget()
        self.wg_stack = QtWidgets.QWidget()
        self.wg_mission = QtWidgets.QWidget()
        self.wg_entry = QtWidgets.QWidget(); self.wg_obs = QtWidgets.QWidget(); self.wg_mech = QtWidgets.QWidget()
        self.tabs.addTab(self.wg_entry, "入口"); self.tabs.addTab(self.wg_over, "总览"); self.tabs.addTab(self.wg_servo, "底盘伺服")
        self.tabs.addTab(self.wg_obs, "观测(底盘/状态)")
        self.tabs.addTab(self.wg_mech, "机构PID")
        self.tabs.addTab(self.wg_back, "抓回"); self.tabs.addTab(self.wg_grab, "抓取"); self.tabs.addTab(self.wg_place, "放置")
        self.tabs.addTab(self.wg_stack, "码垛")
        self.tabs.addTab(self.wg_jog, "机构jog"); self.tabs.addTab(self.wg_vis, "视觉")
        self.tabs.addTab(self.wg_all, "全部参数")
        self.tabs.insertTab(1, self.wg_mission, "任务跑点")
        self.wg_help = QtWidgets.QWidget()
        _hb = QtWidgets.QVBoxLayout(self.wg_help)
        self.help_browser = QtWidgets.QTextBrowser()
        self.help_browser.setHtml(HELP_HTML)
        _hb.addWidget(self.help_browser)
        self.tabs.addTab(self.wg_help, "说明")
        self.build_over(); self.build_servo(); self.build_jog()
        self.build_lists()

        self.setup_panel = SetupPanel(self)
        self.tabs.insertTab(0, self.setup_panel, "现场调试")
        self.wg_entry.layout().insertWidget(0, self.setup_panel.batch_controls())
        self.tabs.setCurrentWidget(self.setup_panel)
        self.observe_panel = ObservePanel(self)
        self.tabs.insertTab(1, self.observe_panel, "状态机 / 视觉记录")
        from vision_command_panel import VisionCommandPanel
        self.screen_uart4_panel = ScreenUart4Panel(self)
        self.tabs.addTab(self.screen_uart4_panel, "屏幕UART4记录")
        self.vision_commands = VisionCommandPanel(self)
        self.tabs.addTab(self.vision_commands, "视觉命令")

        # ---- 日志 ----
        self.logbox = QtWidgets.QPlainTextEdit(); self.logbox.setReadOnly(True)
        self.logbox.document().setMaximumBlockCount(200)
        self.logbox.setMaximumHeight(140)
        self.log("就绪。连上后会自动 Q 拉参数表。")
        self.local = self.load_local()      # 中文说明从本地源码取(串口过不去中文)
        self.code = self.load_code_vals()   # 源码里写死的初值(灰字 [代码值: x])

        self.live_pose = QtWidgets.QLabel('全场定位（车体中心）：X = -- mm    Y = -- mm    yaw = --°  |  未收到定位数据')
        self.live_pose.setWordWrap(True)
        self.live_pose.setStyleSheet('font-size:20px; font-weight:bold; color:#167')
        self.live_state = QtWidgets.QLabel('抓取步 --  |  放置步 --  |  码垛步 --  |  抓回步 --  |  等待板子回传')
        self.live_state.setWordWrap(True)
        self.live_readback = QtWidgets.QLabel('当前页参数持续读回；“板上”是实测值，右侧输入框是待写值。未回传时显示未读取。')
        self.live_readback.setWordWrap(True)
        lay = QtWidgets.QVBoxLayout(); lay.addLayout(top);lay.addLayout(status_bar)
        lay.addWidget(self.live_pose); lay.addWidget(self.live_state); lay.addWidget(self.live_readback)
        lay.addWidget(self.tabs, 1)
        lay.addWidget(self.logbox)
        c = QtWidgets.QWidget(); c.setLayout(lay); self.setCentralWidget(c)

        self.tmr = QtCore.QTimer(); self.tmr.timeout.connect(self.heartbeat)
        self.tmr.start(HB_MS)   # 帧率显示(不再发K)

        self.live_timer = QtCore.QTimer(self)
        self.live_timer.timeout.connect(self.poll_live)
        self.live_timer.start(20)  # 每次最多1个Q，等回包后才继续，避开固件单条接收缓冲。
        self.tabs.currentChanged.connect(lambda _: self.update_live_labels())

        self.plot_timer = QtCore.QTimer(); self.plot_timer.timeout.connect(self.redraw); self.plot_timer.start(33)

    # ---------- 界面 ----------
    def build_over(self):
        g = QtWidgets.QGridLayout(self.wg_over)
        self.over = {}
        g.addWidget(QtWidgets.QLabel('目标/实际：转子度；转速：rpm；电流为控制指令，非电调实测值。灰色表示未回传或超过1秒未更新。'), 0, 0, 1, 6)
        keys = [("ext.Out_Angle","伸缩目标"),("ext.Now_Angle","伸缩实际"),("ext.Now_Speed","伸缩转速"),
                ("ext.Out_Current","伸缩PID输出"),("ext.can_current","伸缩CAN指令"),("dbg_ext_dist_now","伸缩mm"),
                ("lift.Out_Angle","升降目标"),("lift.Now_Angle","升降实际"),("lift.Now_Speed","升降转速"),
                ("lift.Out_Current","升降PID输出"),("lift.can_current","升降CAN指令"),("dbg_lift_dist_now","升降mm")]
        for i,(k,t) in enumerate(keys):
            g.addWidget(QtWidgets.QLabel(t), 1+i//3, (i%3)*2)
            lb = QtWidgets.QLabel("--"); lb.setStyleSheet("color:#888"); g.addWidget(lb, 1+i//3, (i%3)*2+1)
            self.over[k] = (lb, t)

    def refresh_overview(self):
        now = time.monotonic()
        for name, (label, _) in self.over.items():
            stamp = self.value_times.get(name)
            fresh = self.link is not None and stamp is not None and now - stamp < 1.0
            value = self.mission_values.get(name)
            text = '--' if value is None else '%.3f%s' % (value, '' if fresh else '（已过期）')
            if label.text() != text: label.setText(text)
            style = 'color:#0a0' if fresh else 'color:#888'
            if label.styleSheet() != style: label.setStyleSheet(style)

    def build_servo(self):
        outer = QtWidgets.QVBoxLayout(self.wg_servo)
        self.servo_tabs = QtWidgets.QTabWidget()
        outer.addWidget(self.servo_tabs)
        self.tuning_panel = ApproachTuningPanel(self, TuningParam)
        self.servo_tabs.addTab(self.tuning_panel, '四动作逼近参数')
        diagnostics = QtWidgets.QWidget()
        self.servo_tabs.addTab(diagnostics, '阶跃 / 公共轮速')
        v = QtWidgets.QVBoxLayout(diagnostics)
        self.pw = pg.PlotWidget(title="底盘: 伺服 dist/vx/vy + 4轮 目标 vs 实际转速")
        self.pw.addLegend(); self.pw.showGrid(x=True, y=True, alpha=0.3)
        for k,col in (("servo_dbg_dist","y"),("servo_dbg_vx","r"),("servo_dbg_vy","c"),
                      ("agv_w0_t","g"),("agv_w1_t","m"),("agv_w2_t","#0090ff"),("agv_w3_t","#606060"),
                      ("agv_w0_a","r"),("agv_w1_a","c"),("agv_w2_a","#ff8800"),("agv_w3_a","#a000c0")):
            self.plot_curves[k] = self.pw.plot(pen=pg.mkPen(col, width=2), name=k)
        v.addWidget(self.pw, 1)
        self.step_lbl = QtWidgets.QLabel("底盘阶跃(不动伸缩/升降): 0=关")
        h = QtWidgets.QHBoxLayout()
        self.ed_amp = QtWidgets.QLineEdit("50"); self.ed_per = QtWidgets.QLineEdit("2000")
        b1 = QtWidgets.QPushButton("打阶跃"); b2 = QtWidgets.QPushButton("停")
        b1.clicked.connect(self.step_start); b2.clicked.connect(lambda: self.send("S 0 0 0"))
        for w in (QtWidgets.QLabel("幅度mm"), self.ed_amp, QtWidgets.QLabel("周期ms"), self.ed_per, b1, b2, self.step_lbl):
            h.addWidget(w)
        h.addStretch(1)
        v.addLayout(h)
        # 四轮速度环 PID 一键写 (agv_sp0~3_P/I/D)
        hw = QtWidgets.QHBoxLayout()
        self.ed_wp = QtWidgets.QLineEdit("8.3");  self.ed_wp.setFixedWidth(60)
        self.ed_wi = QtWidgets.QLineEdit("0.25"); self.ed_wi.setFixedWidth(60)
        self.ed_wd = QtWidgets.QLineEdit("0.38"); self.ed_wd.setFixedWidth(60)
        bw = QtWidgets.QPushButton("四轮一起写")
        bw.setToolTip("把下面 P/I/D 同时写给 4 个轮子 (agv_sp0~3_P/I/D), 每 30ms 发一条")
        bw.clicked.connect(self.write_wheel_pid)
        br = QtWidgets.QPushButton("读四轮")
        br.setToolTip("读回 agv_sp0~3_P/I/D (发 Q)")
        br.clicked.connect(self.read_wheel_pid)
        self.lbl_wheel = QtWidgets.QLabel("--")
        for w in (QtWidgets.QLabel("四轮PID  P"), self.ed_wp, QtWidgets.QLabel("I"), self.ed_wi,
                  QtWidgets.QLabel("D"), self.ed_wd, bw, br, self.lbl_wheel):
            hw.addWidget(w)
        hw.addStretch(1)
        v.addLayout(hw)
        area = QtWidgets.QScrollArea(); area.setWidgetResizable(True); area.setMaximumHeight(250)
        inner = QtWidgets.QWidget(); self.servo_panel = QtWidgets.QVBoxLayout(inner)
        area.setWidget(inner); v.addWidget(area)
        h2 = QtWidgets.QHBoxLayout()
        bA = QtWidgets.QPushButton("分析阶跃"); bR = QtWidgets.QPushButton("参考PID"); bC = QtWidgets.QPushButton("应用建议")
        bA.clicked.connect(self.do_analyze); bR.clicked.connect(self.do_suggest); bC.clicked.connect(self.apply_ref)
        self.btn_csv = QtWidgets.QPushButton("●CSV记录"); self.btn_csv.setCheckable(True)
        self.btn_csv.clicked.connect(self.toggle_csv)
        bW = QtWidgets.QPushButton("写入固件源码")
        bW.setToolTip("把轮0速度环P/I/D写进 RCS_PIDctrl.c 的 PID_Get_RM3508_Speed_Pid()(改死值, 先备份.bak)")
        bW.clicked.connect(self.write_src)
        self.lbl_metric = QtWidgets.QLabel("指标: --")
        self.lbl_ref = QtWidgets.QLabel("参考: --")
        b43 = QtWidgets.QPushButton("发0x43"); b43.setToolTip("手动发一帧视觉响应 0x43 (抓取完成) -> X 67")
        b43.clicked.connect(lambda: self.mission_write("test_send_resp", 3))
        b41 = QtWidgets.QPushButton("发0x41"); b41.setToolTip("手动发 0x41 -> X 65")
        b41.clicked.connect(lambda: self.send("X 65"))
        for w in (bA, bR, bC, bW, b43, b41, self.btn_csv, self.lbl_metric, self.lbl_ref):
            h2.addWidget(w)
        h2.addStretch(1); v.addLayout(h2)

    # ---------- 四轮速度环 PID 一键写 ----------
    def _wheel_names(self):
        return ["agv_sp%d_%s" % (w, ax) for w in range(4) for ax in ("P", "I", "D")]

    def write_wheel_pid(self):
        try:
            P = float(self.ed_wp.text()); I = float(self.ed_wi.text()); D = float(self.ed_wd.text())
        except ValueError:
            self.log("四轮PID: 值不合法"); return
        byname = {v['name']: v['id'] for v in self.table.values()}
        todo = [(nm, {"P": P, "I": I, "D": D}[nm.split('_')[-1]]) for nm in self._wheel_names() if nm in byname]
        if not todo:
            self.log("四轮PID: 表里没找到 agv_sp*_P/I/D"); return
        for k, (nm, val) in enumerate(todo):
            QtCore.QTimer.singleShot(k * 30,
                lambda i=byname[nm], v=val, n=nm: self._send_wheel(i, v, n))
        self.log("四轮PID 开始下发: P=%g I=%g D=%g (共%d项, 30ms/条)" % (P, I, D, len(todo)))

    def _send_wheel(self, i, v, n):
        self.send("W %d %s" % (i, repr(float(v))))
        self.log(">> W %d %s  (%s)" % (i, repr(float(v)), n))

    def read_wheel_pid(self):
        byname = {v['name']: v['id'] for v in self.table.values()}
        for k, nm in enumerate(self._wheel_names()):
            if nm in byname:
                i = byname[nm]
                QtCore.QTimer.singleShot(k * 30, lambda ii=i, n=nm: self._send_q_wheel(ii, n))

    def _send_q_wheel(self, i, n):
        self.send("Q %d" % i)
        self.log(">> Q %d  (%s)" % (i, n))

    def build_lists(self):
        """抓取/放置/视觉/全部参数 用"垂直滚动参数列", 表到齐后填充"""
        self.list_lays = {}
        self.all_rows = []            # [(name, widget)] 供过滤
        self.ed_filter = None
        for wg, name in ((self.wg_mission,"任务跑点"),(self.wg_entry,"入口"),(self.wg_obs,"观测(底盘/状态)"),(self.wg_mech,"机构PID"),(self.wg_back,"抓回"),(self.wg_stack,"码垛"),(self.wg_grab,"抓取"),(self.wg_place,"放置"),(self.wg_vis,"视觉"),(self.wg_all,"全部参数")):
            area = QtWidgets.QScrollArea(); area.setWidgetResizable(True)
            inner = QtWidgets.QWidget(); lay = QtWidgets.QVBoxLayout(inner)
            area.setWidget(inner)
            v = QtWidgets.QVBoxLayout(wg)
            if name == "任务跑点":
                note = QtWidgets.QLabel("先确认区域和站点 → mis_next=1 跑下一点 → 到站自动视觉。\n"
                    "mis_wait 显示等待原因；mis_debug_station 选站，mis_debug_enter=1 跑路线、=2 原地测试。\n"
                    "改坐标：nav_edit_point 选1..13 → nav_edit_cmd=1读取 → 修改X/Y/yaw → cmd=2应用。\n"
                    "H 停止整个流程；mis_reset=1从头重置。坐标修改仅在内存生效。")
                note.setWordWrap(True)
                v.addWidget(note)
                self.lbl_mission = QtWidgets.QLabel("等待固件参数表和实时数据")
                self.lbl_mission.setWordWrap(True)
                self.lbl_mission.setStyleSheet("font-size:15px; font-weight:bold; color:#167")
                v.addWidget(self.lbl_mission)
                controls = QtWidgets.QHBoxLayout()
                for title, parameter_name, value in (("下一跑点", "mis_next", 1),
                                           ("从头重置", "mis_reset", 1)):
                    button = QtWidgets.QPushButton(title)
                    button.clicked.connect(lambda checked=False, n=parameter_name, x=value: self.mission_write(n, x))
                    controls.addWidget(button)
                controls.addStretch(1)
                v.addLayout(controls)
            if name == "入口":
                self.lbl_step = QtWidgets.QLabel("抓取 step: -      放置 step: -")
                self.lbl_step.setStyleSheet("font-size:16px; color:#06c")
                v.addWidget(self.lbl_step)
            if name == "全部参数":
                self.ed_filter = QtWidgets.QLineEdit()
                self.ed_filter.setPlaceholderText("过滤参数名: 如 ext_ang / lift_spd / servo")
                self.ed_filter.textChanged.connect(self.apply_filter)
                v.addWidget(self.ed_filter)
            if name == "机构PID":
                pw = pg.PlotWidget(title="机构: 目标(Out) vs 实际(Now) 角/速")
                pw.addLegend(); pw.showGrid(x=True, y=True, alpha=0.3)
                for k, col in (("ext.Out_Angle", "y"), ("ext.Now_Angle", "r"),
                               ("lift.Out_Angle", "c"), ("lift.Now_Angle", "m"),
                               ("ext.Now_Speed", "b"), ("lift.Now_Speed", "g")):
                    self.plot_curves[k] = pw.plot(pen=pg.mkPen(col, width=2), name=k)
                v.addWidget(pw, 1)
                hb = QtWidgets.QHBoxLayout()
                self.ed_ma = QtWidgets.QLineEdit("500"); self.ed_mb = QtWidgets.QLineEdit("500")
                bT = QtWidgets.QPushButton("伸缩T阶跃"); bU = QtWidgets.QPushButton("升降U阶跃")
                bT.clicked.connect(lambda: self.mech_step("T", self.ed_ma))
                bU.clicked.connect(lambda: self.mech_step("U", self.ed_mb))
                bAn = QtWidgets.QPushButton("分析阶跃"); bAn.clicked.connect(self.do_analyze)
                bCsv2 = QtWidgets.QPushButton("●CSV"); bCsv2.setCheckable(True)
                self.btn_csv2 = bCsv2
                bCsv2.clicked.connect(self.toggle_csv)
                bRef2 = QtWidgets.QPushButton("参考PID"); bRef2.clicked.connect(self.do_suggest)
                for x in (QtWidgets.QLabel("伸缩目标角"), self.ed_ma, bT,
                          QtWidgets.QLabel("升降目标角"), self.ed_mb, bU, bAn, bCsv2, bRef2):
                    hb.addWidget(x)
                hb.addStretch(1); v.addLayout(hb)
            v.addWidget(area)
            self.list_lays[name] = lay

    def mission_write(self, name, value):
        item = next((it for it in self.table.values() if it['name'] == name), None)
        if item is None:
            self.log("缺少任务参数，请连接新固件并重拉表: " + name)
            return
        self.send("W %d %s" % (item['id'], value))

    def update_mission_summary(self):
        data = self.mission_values
        def value(name):
            return int(data.get(name, 0))
        stations = {0:"等导航", 1:"二维码", 2:"原料①", 3:"粗加工①", 4:"暂存①",
                    5:"原料②", 6:"粗加工②", 7:"暂存②码垛", 8:"回起点"}
        actions = {0:"无", 1:"抓取", 2:"放置", 3:"码垛", 4:"抓回"}
        waits = {0:"执行", 1:"等区域导航", 2:"等手动下一跑点", 3:"正在跑点",
                 4:"等新的视觉帧", 5:"视觉帧过期", 6:"机构执行/收尾", 7:"本站完成，等下一站",
                 8:"槽号无效，需1/2/3", 9:"本阶段该槽已完成", 10:"已停止，需重置",
                 11:"区域与预期站序不符", 12:"全场定位无帧/过期", 13:"停在指定动作步骤", 15:"坐标编辑无效", 16:"跑点/地图未实测或路径越界"}
        self.lbl_mission.setText(
            "收到区域 %d / 功能码 0x%02X / ID %d\n当前 %s，跑点 %d，动作 %s 第%d步\n%s" % (
                value('mis_rx_zone'), value('mis_rx_code'), value('mis_rx_slot'),
                stations.get(value('mis_station'), "未知"), value('mis_nav_point'),
                actions.get(value('act_kind'), "未知"), value('act_step'),
                waits.get(value('mis_wait'), "等待原因 %d" % value('mis_wait'))))

    def apply_filter(self):
        if self.ed_filter is None: return
        q = self.ed_filter.text().strip().lower()
        for nm, w in self.all_rows:
            w.setVisible((q == "") or (q in nm.lower()))

    def build_jog(self):
        g = QtWidgets.QGridLayout(self.wg_jog)
        row = 0
        self.jog_eds = {}
        for tag, sub, unit in (("伸缩mm (+/-)","D","mm"),("升降mm (+/-)","K","mm"),
                               ("云台 J","G","deg"),("料盘 J","T","deg"),("夹爪 J","C","deg")):
            g.addWidget(QtWidgets.QLabel(tag), row, 0)
            ed = QtWidgets.QLineEdit("5"); ed.setFixedWidth(80); g.addWidget(ed, row, 1)
            self.jog_eds[sub] = ed
            b = QtWidgets.QPushButton("相对 +"); b.clicked.connect(lambda _, s=sub: self.jog(s, +1)); g.addWidget(b, row, 2)
            b2 = QtWidgets.QPushButton("相对 -"); b2.clicked.connect(lambda _, s=sub: self.jog(s, -1)); g.addWidget(b2, row, 3)
            ba = QtWidgets.QPushButton("绝对"); ba.clicked.connect(lambda _, s=sub: self.jog_abs(s)); g.addWidget(ba, row, 4)
            row += 1
        g.addWidget(QtWidgets.QLabel("(绝对: 伸缩/升降=转子度, 云台/料盘/夹爪=舵机度)"), row, 0, 1, 5)

    # ---------- 连接 ----------
    def refresh_ports(self):
        if getattr(self, 'connecting', False) or self.link is not None:
            return
        if hasattr(self, 'cmb_transport') and self.ble_mode():
            if self.scanning: return
            self.scan_generation += 1
            generation = self.scan_generation
            self.scanning = True
            self.btn_rescan.setEnabled(False); self.btn_rescan.setText('扫描中…')
            if hasattr(self, 'lbl'): self.lbl.setText('正在扫描BLE，约6秒；模块保持供电')
            previous = self.cmb_port.currentData() or QtCore.QSettings('AGV', 'DebugPanel').value('ble_address', '')
            try: previous = device_address(previous)
            except ValueError: previous = None
            def scan():
                try: result = scan_devices(prior_address=previous)
                except Exception as error: result = error
                try: self.ble_scanned.emit(generation, result)
                except RuntimeError: pass
            threading.Thread(target=scan, daemon=True).start()
            return
        previous = self.cmb_port.currentText()
        self.cmb_port.clear()
        for p in list_ports.comports():
            self.cmb_port.addItem(p.device)
        i = self.cmb_port.findText(previous or PORT_DEFAULT)
        if i >= 0:
            self.cmb_port.setCurrentIndex(i)

    def complete_scan(self, generation, result):
        if generation != self.scan_generation: return
        self.scanning = False
        if not self.ble_mode(): return
        self.btn_rescan.setText('扫描BLE')
        self.btn_rescan.setEnabled(not self.connecting and self.link is None)
        if isinstance(result, Exception):
            self.lbl.setText('BLE扫描失败：'+str(result)); self.log(str(result)); return
        previous = self.cmb_port.currentData() or self.cmb_port.currentText()
        if not previous:
            previous = QtCore.QSettings('AGV', 'DebugPanel').value('ble_address', '')
        # 扫描期间如果用户已按手填MAC发起连接，不再替换他选中的地址。
        if self.connecting or self.link is not None: return
        self.cmb_port.clear()
        self.ble_devices.clear()
        for name, address, rssi, device in result:
            signal = 'Windows已配对' if rssi is None else '%ddBm' % rssi
            self.cmb_port.addItem('%s [%s] %s' % (name, address, signal), address)
            self.cmb_port.setItemData(self.cmb_port.count()-1, '%s\n%s\n%s' % (name, address, signal), QtCore.Qt.ToolTipRole)
            self.ble_devices[address] = device
        selected = self.cmb_port.findData(previous)
        if selected >= 0: self.cmb_port.setCurrentIndex(selected)
        self.cmb_port.lineEdit().setCursorPosition(0)
        self.lbl.setText('找到%d个BLE设备，请选择HC-05后连接' % len(result) if result else '未找到BLE设备，请检查供电后重新扫描')

    def ble_mode(self):
        return self.cmb_transport.currentIndex() == 2

    def bluetooth_mode(self):
        return self.cmb_transport.currentIndex() in (1, 2) and not getattr(self,'simulation_mode',False)

    def transport_changed(self):
        bt=self.cmb_transport.currentIndex() in (1, 2)
        ble=self.ble_mode()
        if hasattr(self, 'btn_ble_repair'):
            self.btn_ble_repair.setVisible(ble and sys.platform == 'win32')
        self.cmb_baud.setCurrentText('115200' if bt else '460800')
        self.cmb_baud.setEnabled(not ble)
        self.cmb_baud.setToolTip('BLE没有电脑COM波特率；模块UART须预先配置115200，面板不发送AT改值。' if ble else '')
        self.cmb_curve_group.setVisible(bt and not getattr(self, 'fixed_telemetry', False))
        self.scan_generation += 1; self.scanning = False
        self.ble_devices.clear()
        self.btn_rescan.setText('扫描BLE' if ble else '刷新')
        self.btn_rescan.setEnabled(True)
        self.cmb_port.clear()
        if hasattr(self, 'lbl_endpoint'):
            self.lbl_endpoint.setText('BLE设备' if ble else '串口')
            self.lbl_baud.setText('模块UART' if ble else '波特')
        if ble:
            self.cmb_port.setToolTip('扫描后按地址选择模块，或手填MAC。HC-05连接时建立或复用Windows配对。')
            QtCore.QTimer.singleShot(0, self.refresh_ports)
        else:
            self.cmb_port.setToolTip('USB选CH343；普通SPP蓝牙选Windows配对生成的出站COM。')
            self.refresh_ports()
        if hasattr(self,'observe_panel'):self.observe_panel.transport_note.setVisible(bt)
        if hasattr(self,'btn_rst'):self.update_reset_button()

    def update_reset_button(self):
        self.btn_rst.setEnabled(not self.ble_mode())
        self.btn_rst.setToolTip('BLE没有STM32复位线；掉线请重新连接，需要复位请使用板上按键。' if self.ble_mode() else
                                '通过本地SWD调试器复位，需要已安装pyocd；此按钮不是重新连接。')

    def connection_controls(self, enabled):
        self.cmb_transport.setEnabled(enabled); self.cmb_curve_group.setEnabled(enabled)
        self.cmb_port.setEnabled(enabled); self.cmb_baud.setEnabled(enabled and not self.ble_mode())
        self.btn_rescan.setEnabled(enabled and not self.scanning)
        self.btn_ble_repair.setEnabled(enabled)

    def toggle(self, *, repair_ble=False):
        if self.connecting:
            self.open_cancel.set()
            self.open_generation += 1; self.connecting=False
            self.btn_conn.setText('连接');self.lbl.setText('已取消连接')
            self.connection_controls(True)
            return
        if self.ble_mode() and self.scanning:
            self.lbl.setText('BLE扫描中，请等扫描完成后选择模块并连接')
            return
        if self.setup_panel.operation_busy:
            self.setup_panel.fail('连接状态改变，取消当前配置操作；请重新读取')
        if self.link is not None:
            self.connection_error = ''
            self.observe_generation += 1; self.observe_pending = False
            self.handshake_generation += 1
            self.handshake_wait_ack = False; self.q_loading = False
            self.observe_panel.close_files(); self.screen_uart4_panel.close_files()
            self.link.run_flag = False
            if self.ble_mode(): self.ser.close()
            self.link.wait(500)
            try: self.ser.close()
            except Exception: pass
            self.link = None; self.ser = None; self.connection_controls(True); self.btn_conn.setText("连接"); self.lbl.setText("未连接")
            self.lbl.setStyleSheet("")
            return
        port=self.cmb_port.currentText().strip();baud=int(self.cmb_baud.currentText())
        ble = self.ble_mode()
        if ble:
            try: port=device_address(port)
            except ValueError as error:
                self.lbl.setText(str(error)); return
        if not port:
            QtWidgets.QMessageBox.warning(self,'没有COM口','蓝牙先在Windows配对，选择出站COM；USB先插入CH343，然后点刷新。')
            return
        self.open_generation += 1
        self.open_cancel = threading.Event()
        cancel = self.open_cancel
        ble_device = self.ble_devices.get(port) if ble else None
        details=(self.open_generation,port,baud)
        self.connecting=True;self.btn_conn.setText('取消连接')
        self.lbl.setText(('正在重建配对并连接 ' if repair_ble else '正在打开 ')+port)
        self.connection_controls(False)
        # Windows蓝牙COM打开可能等待数秒，不能放在GUI线程。
        def open_port():
            try:
                if ble:
                    result = BleSerial(port, cancel=cancel, device=ble_device, repair_pairing=repair_ble)
                else:
                    result = serial.Serial(port,baud,timeout=0.02,write_timeout=SERIAL_WRITE_TIMEOUT)
            except Exception as error: result=error
            try: self.port_opened.emit(details,result)
            except RuntimeError:
                if not isinstance(result,Exception):result.close()
        threading.Thread(target=open_port,daemon=True).start()

    def complete_open(self, details, result):
        generation,port,baud=details
        if generation!=self.open_generation or not self.connecting:
            if not isinstance(result,Exception):result.close()
            return
        self.connecting=False
        if isinstance(result,Exception):
            self.btn_conn.setText('连接');self.lbl.setText('连接失败：'+str(result))
            self.connection_controls(True)
            self.log('连接失败：'+str(result));return
        self.ser=result
        self.connection_error = ''
        if self.ble_mode():
            QtCore.QSettings('AGV', 'DebugPanel').setValue('ble_address', port)
        try:
            self.ser.dtr = False; self.ser.rts = False   # 防止某些板子 DTR/RTS 拉 NRST, 一连就复位
        except Exception:
            pass
        self.mission_values.clear(); self.value_times.clear()
        self.link_diagnostics = None
        self.transport_diagnostics = None
        self.last_board_rx = 0
        self.parameters_loaded = False; self.poll_pending = None
        self.handshake_generation += 1
        self.handshake_wait_ack = False; self.q_loading = False
        self.setup_panel.pose_timestamp = 0
        self.setup_panel.cache.clear()
        self.setup_panel.complete_snapshot = False
        self.observe_panel.start_session()
        self.screen_uart4_panel.start_session()
        self.link = Link(self.ser, 12)  # 当前固件上电默认12路，避免把半帧当成文字。
        current_link = self.link
        self.link.got_frames.connect(lambda frame, link=current_link: self.on_frames(frame) if self.link is link else None)
        self.link.got_line.connect(lambda line, link=current_link: self.on_line(line) if self.link is link else None)
        self.link.failed.connect(lambda reason, link=current_link: self.connection_failed(link, reason))
        self.link.start()
        self.connection_controls(False)
        self.quiet = self.chk_quiet.isChecked()
        endpoint = ('BLE %s（模块UART %d）' if self.ble_mode() else '%s @ %d') % (port, baud)
        self.btn_conn.setText("断开"); self.lbl.setText('已连接 '+endpoint)
        if self.quiet:
            self.log('静默监听 '+endpoint+'：不发任何命令，只接收板端数据')
        else:
            # 延迟握手: 端口打开可能触发板子复位, 等它启动完(0.6s)再发 P/Q
            self.log('连接 '+endpoint+'，0.6s后握手…')
            generation = self.handshake_generation
            QtCore.QTimer.singleShot(600, lambda: self._handshake()
                                    if self.link is current_link and self.handshake_generation == generation else None)

    def connection_failed(self, link, reason):
        if self.link is not link: return
        self.handshake_generation += 1; self.observe_generation += 1
        self.handshake_wait_ack = False; self.q_loading = False; self.observe_pending = False
        self.parameters_loaded = False; self.poll_pending = None; self._qpending = []
        if self.setup_panel.operation_busy or self.setup_panel.pending:
            self.setup_panel.fail('通信已断开，请重连后回读确认')
        self.observe_panel.close_files(); self.screen_uart4_panel.close_files()
        # 保存工作线程引用直到真正结束，避免窗口重连时销毁仍运行的QThread。
        self.failed_links.append(link)
        def release():
            if link in self.failed_links: self.failed_links.remove(link)
        link.finished.connect(release)
        if not link.isRunning(): release()
        self.link = None; self.ser = None
        self.nbytes_last = 0; self.nframes_last = self.nframes
        self.connection_error = '蓝牙已断开，点“连接”重连；任务继续，旧命令已清空' if self.bluetooth_mode() else '连接已断开，请重新连接；旧命令已清空'
        self.connection_controls(True); self.btn_conn.setText('连接')
        self.lbl.setText(self.connection_error); self.lbl.setStyleSheet('color:#c30')
        self.log(reason)
        self.heartbeat()

    def send(self, s):
        setup = getattr(self, 'setup_panel', None)
        if setup and setup.operation_busy and not setup.sending:
            if s.strip() == 'H':
                setup.fail('人工停止，取消配置操作')
            else:
                self.log('正在确认现场配置，稍后再执行该命令')
                return False
        if self.link:
            if self.link.send(s) is False:
                self.log('串口发送失败：' + s)
                return False
            self.log(">> " + s)
            return True
        return False

    def _handshake(self):
        if self.link is None: return
        self.handshake_generation += 1
        generation = self.handshake_generation
        self.handshake_wait_ack = True
        self.q_loading = False
        self.got_q = False
        self.parameters_loaded = False
        self.poll_pending = None
        self._qpending = []
        self.observe_generation += 1; self.observe_pending = False
        self.send('P')
        # USB保留缺ACK时的Q恢复；BLE收到ACK后再传大表，防止初始化丢行。
        QtCore.QTimer.singleShot(250, lambda: self._bootstrap_q(generation))
        QtCore.QTimer.singleShot(1200, lambda: self._ack_check(generation, 0))

    def _bootstrap_q(self, generation):
        if (generation != self.handshake_generation or self.link is None or self.quiet or
                self.q_loading or self.parameters_loaded):
            return
        if self.ble_mode() and self.handshake_wait_ack:
            self.log('BLE先等待心跳ACK，再开始整套参数传输；正在后台重试心跳。')
            return
        self.log('自动请求参数表；P/ACK用于诊断，不再阻塞Q。')
        self._send_q(0, generation)

    def _ack_check(self, generation, attempt):
        if generation != self.handshake_generation or not self.link or not self.handshake_wait_ack: return
        if self.parameters_loaded:
            self.handshake_wait_ack = False
            return
        if attempt < (12 if self.ble_mode() else 2):
            self.send('P')
            QtCore.QTimer.singleShot(1200, lambda: self._ack_check(generation, attempt + 1))
        else:
            self.handshake_wait_ack = False
            self.log('自动握手暂未收到ACK；稍后收到ACK会自动拉表，也可点“心跳 P”或“重拉表”重试。')
            if self.link_diagnostics:
                self.log(self.link_diagnostics['text'])
            else:
                self.log('尚未收到板端DL接收诊断；本次P发送字节为50 0A。')

    def _send_q(self, try_n, generation=None):
        if generation is None: generation = self.handshake_generation
        if self.link is None or generation != self.handshake_generation: return
        if try_n == 0:
            self.got_q = False
            self.table.clear()
            self.q_started = time.monotonic()
        self.q_loading = True
        self.q_expected = None
        self.q_last_progress = time.monotonic()
        self.send('Q')
        QtCore.QTimer.singleShot(1500, lambda: self._q_check(try_n, generation))

    def _q_check(self, try_n, generation=None):
        if generation is None: generation = self.handshake_generation
        if generation != self.handshake_generation or self.link is None or self.got_q: return
        now = time.monotonic()
        if now - self.q_last_progress < (5 if self.bluetooth_mode() else 1.5) and now - self.q_started < (120 if self.bluetooth_mode() else 30):
            QtCore.QTimer.singleShot(500, lambda: self._q_check(try_n, generation))
        elif try_n < 2 and now - self.q_started < (120 if self.bluetooth_mode() else 30):
            self.log('参数表接收中断，已收%d项，重试%d/2' % (len(self.table), try_n + 1))
            self._send_q(try_n + 1, generation)
        else:
            self.q_loading = False
            self.log('参数表未完整结束：已收%d项。需收到 BEGIN Q 总项数、完整表及OK Q；请确认烧录当前固件，再点“重拉表”。' % len(self.table))

    def heartbeat(self):
        # 不再每200ms发K, 也不刷[监控]日志(用户要: 只看右上角帧率)
        self._hb += 1
        rate = (self.nframes - self.nframes_last) * (1000.0 / HB_MS)
        self.nframes_last = self.nframes
        b = getattr(self.link, "nbytes", 0) if self.link else 0
        brate = (b - self.nbytes_last) * (1000.0 / HB_MS)
        self.nbytes_last = b
        st = "板子在线" if rate > 1 else ("有字节-帧失步" if brate > 10 else "无数据")
        if brate > 10 and not self.parameters_loaded:
            st = ('接收参数表：%d项' % len(self.table) if self.q_loading else
                  '默认遥测中，尚未完成握手' if getattr(self.link, 'nraw_frames', 0) else '收到字节，尚未识别完整帧/ACK')
        if self.link_diagnostics and time.monotonic() - self.link_diagnostics['time'] < 2:
            st += ' | ' + self.link_diagnostics['text']
        if self.transport_diagnostics:
            d=self.transport_diagnostics
            st += ' | 调试耗时%dμs/峰值%dμs 循环%.1fms | TX跳过%d 状态合并%d 视觉抽样%d' % (
                d[7],d[8],d[9]/1000,d[4],d[5],d[6])
        if self.link and self.last_board_rx and time.monotonic()-self.last_board_rx>2:
            st='数据已超过2秒未更新；任务按设定继续，未自动停车'
        if self.link and getattr(self.link,'tx_failed',False):
            st='发送失败，请重连；任务按设定继续，未自动停车'
        if getattr(self,'simulation_mode',False):st='离线仿真（没有实车连接）'
        elif self.connection_error: st=self.connection_error
        self.lbl_frames.setText("帧:%d (%.0f/s)  收:%.0f B/s  %s" % (
            self.nframes, rate, brate, st))
        self.update_live_labels()

    def visible_parameters(self):
        page = self.tabs.currentWidget()
        visible = [ident for ident, rows in self.tab.items()
                   if any(page.isAncestorOf(row) and not row.isHidden() for row in rows)]
        if page is self.wg_over:
            visible.extend(ident for ident, item in self.table.items() if item['name'] in self.over)
        return list(dict.fromkeys(visible))

    def poll_live(self):
        """高速状态走遥测；当前页配置和视觉细节逐项读回，不猜源码初值。"""
        now = time.monotonic()
        setup = self.setup_panel
        if not self.link or self.quiet or not self.parameters_loaded or self.observe_pending or self.q_loading:
            return
        if setup.operation_busy or setup.pending or setup.queue:
            return  # 采点/启动事务优先；不夹入任何后台Q。
        if self.poll_pending is not None:
            if now < self.poll_deadline:
                return
            self.poll_pending = None  # 失联不连续灌命令，每1秒最多重试1条。
        if now - self.poll_last_send < (0.2 if self.bluetooth_mode() else 0.02):
            return
        visible = self.visible_parameters()
        self.poll_visible_count = len(visible)
        extra = {'obj_cam.x', 'obj_cam.y', 'ring_off.x', 'ring_off.y', 'ring_yaw',
                 'mis_batch', 'mis_allowed', 'act_done_count', 'act_tx43_count', 'mis_tx39_count',
                 'base_rel_state', 'base_rel_active', 'base_rel_target_x', 'base_rel_target_y', 'base_rel_target_yaw', 'mis_skip_vision'}
        candidates = set(visible) | {i for i, it in self.table.items() if it['name'] in extra}
        candidates.difference_update(self.sel + getattr(self,'slow_ids',[]))
        if candidates:
            ident = min(candidates, key=lambda i: self.value_times.get(self.id2name.get(i), 0))
        elif self._qpending:
            ident = self._qpending.pop(0)
        else:
            return
        # 一次性全量读取也持续推进，已经读过的项不再重复排队。
        if self._qpending:
            self._qpending = [i for i in self._qpending if self.id2name.get(i) not in self.value_times]
        if self._qpending and (not candidates or now - getattr(self, 'poll_background_time', 0) > (2 if self.bluetooth_mode() else 0.1)):
            ident = self._qpending.pop(0)
            self.poll_background_time = now
        self.poll_pending = ident
        self.poll_deadline = now + (3 if self.bluetooth_mode() else 1)
        self.poll_last_send = now
        self.link.send('Q %d' % ident)

    def flush_telemetry_rows(self):
        pending = getattr(self, '_telemetry_rows', {})
        self._telemetry_rows = {}
        for cid, (value, stamp) in pending.items():
            for row in self.tab.get(cid, ()):
                row.set_value(value)
                row.last_value_time = stamp

    def update_live_labels(self):
        self.flush_telemetry_rows()
        if not getattr(self,'task_only',False):self.refresh_overview()
        now = time.monotonic()
        d = self.mission_values
        coordinate_names = ('loc_x', 'loc_y', 'loc_yaw')
        have_pose = all(n in d for n in coordinate_names)
        age = max((now - self.value_times.get(n, 0) for n in coordinate_names), default=0)
        if not have_pose:
            self.live_pose.setText('全场定位（车体中心）：X = -- mm    Y = -- mm    yaw = --°  |  未收到定位数据')
        else:
            if not self.link:
                health = '已断联，以下为最后值'
            elif age > 1:
                health = '面板回传中断 %.1fs，以下为最后值' % age
            elif d.get('mis_loc_age_ms', 1000) > 500:
                health = '全场定位已过期，GPS帧龄 %.0fms' % d.get('mis_loc_age_ms', 1000)
            else:
                health = '定位新鲜，GPS帧龄 %.0fms' % d.get('mis_loc_age_ms', 0)
            self.live_pose.setText('全场定位（车体中心）：X = %+.1f mm    Y = %+.1f mm    yaw = %+.1f°  |  %s' %
                                   (d['loc_x'], d['loc_y'], d['loc_yaw'], health))
        fresh = have_pose and self.link and age <= 1 and d.get('mis_loc_age_ms', 1000) <= 500
        self.live_pose.setStyleSheet('font-size:20px; font-weight:bold; color:' + ('#067' if fresh else '#b06000'))
        number = lambda n: '--' if n not in d else str(int(d[n]))
        code = '--' if 'mis_rx_code' not in d else '0x%02X' % int(d['mis_rx_code'])
        status_age = now - self.value_times.get('act_step', 0)
        status = '状态回传中断/未收到' if not self.link or status_age > 1 else '状态连续回传'
        self.live_state.setText('抓取步 %s  |  放置步 %s  |  码垛步 %s  |  抓回步 %s  |  收到 %s 区域%s ID%s  |  %s' %
                                (number('grab_test'), number('p_st'), number('st_st'), number('back_st'), code,
                                 number('mis_rx_zone'), number('mis_rx_slot'), status))
        observed = self.observe_panel.summary()
        if observed: self.live_state.setText(observed)
        if d.get('act_kind') == 4 and d.get('mis_rx_code') == 0x33 and d.get('mis_rx_slot') == 0:
            self.live_state.setText(self.live_state.text() + ' | 收到ID=0，顺序存入槽%s' % number('act_slot'))
        visible = self.visible_parameters()
        unknown = sum(self.id2name.get(i) not in self.value_times for i in visible)
        ages = [now - self.value_times[self.id2name[i]] for i in visible if self.id2name.get(i) in self.value_times]
        oldest = '--' if not ages else '%.1fs' % max(ages)
        self.live_readback.setText('动态状态/定位按所选连接配置回传；当前页配置逐项轮询。共%d项，未读%d项，最旧读数%s。%s' %
                                   (len(visible), unknown, oldest, '采点/启动事务期间暂停后台读回。' if self.setup_panel.operation_busy else '“板上”是实际值，输入框保留待写改动。'))
        page = self.tabs.currentWidget()
        for rows in self.tab.values():
            for row in rows:
                if page.isAncestorOf(row) and not row.isHidden():
                    row.update_age(now, disconnected=not self.link)

    # ---------- 数据 ----------
    def on_frames(self, fr):
        if not fr:
            return
        # 帧计数与参数映射分开；开机默认12路也是完整帧，不能显示为0帧。
        self.nframes += 1
        if getattr(self,'awaiting_r',False):return
        if not self.parameters_loaded or len(fr) != len(self.sel) or not all(math.isfinite(v) for v in fr):
            return
        t = time.time()
        received = time.monotonic()
        self._last_fr = fr
        paint = received - getattr(self, "_telemetry_ui_at", 0) >= TELEMETRY_UI_INTERVAL
        if paint: self._telemetry_ui_at = received
        if not hasattr(self, "_telemetry_rows"): self._telemetry_rows = {}
        names = {self.id2name.get(i) for i in self.sel}
        if {'loc_x', 'loc_y', 'loc_yaw'} <= names:
            self.setup_panel.pose_timestamp = received
        if getattr(self, "_t0", None) is None:
            self._t0 = t          # X 用相对时间: epoch 秒(1.7e9)在 pyqtgraph float32 里粒度过粗 -> 曲线成竖线
        for i, v in enumerate(fr):
            if i < len(self.sel):
                cid = self.sel[i]
                k = self.id2name.get(cid, cid)
                if isinstance(k, str):
                    self.mission_values[k] = v
                    self.value_times[k] = received
                if k in self.plot_curves and not getattr(self,'task_only',False):
                    xs, ys = self.plotbuf.setdefault(k, ([], []))
                    xs.append(t - self._t0); ys.append(v)
                    self._plot_versions[k] = self._plot_versions.get(k, 0) + 1
                    if len(xs) > 4000: del xs[:2000]; del ys[:2000]
                self._telemetry_rows[cid] = (v, received)
                if k == "gyro_yaw":
                    self._yaw = v
                elif k == "rot_target":
                    self._rot_tgt = v
                elif k == "rot_err":
                    self._rot_err = v
                if k == "grab_test":
                    self._gstep = v
                elif k == "p_st":
                    self._pstep = v
                elif k == "st_st":
                    self._sstep = v
                if k == "servo_dbg_dist":
                    self.distbuf.append((t, v))
                    if len(self.distbuf) > 6000: del self.distbuf[:3000]

        if paint and not getattr(self,'task_only',False):
            self.refresh_overview()
            self._update_yaw_label()
            self._update_step_label()
            self.flush_telemetry_rows()
            self.update_mission_summary()

    def _update_yaw_label(self):
        lbl = getattr(self, "lbl_yaw", None)
        if lbl is None: return
        y = getattr(self, "_yaw", None)
        t = getattr(self, "_rot_tgt", None)
        e = getattr(self, "_rot_err", None)
        s = "陀螺仪 Z: %s" % ("--" if y is None else "%+.1f°" % y)
        if t is not None:
            s += "   0x61目标: %+.0f°" % t
        if e is not None:
            s += "   剩余: %+.1f°" % e
        lbl.setText(s)

    def _update_step_label(self):
        lbl = getattr(self, "lbl_step", None)
        if lbl is None: return
        g = getattr(self, "_gstep", None); p = getattr(self, "_pstep", None)
        gs = "-" if g is None else "%d" % int(round(g))
        ps = "-" if p is None else "%d" % int(round(p))
        gm = GRAB_STEP_MEAN.get(int(round(g)), "") if (g is not None and int(round(g)) > 0) else ""
        pm = PLACE_STEP_MEAN.get(int(round(p)), "") if (p is not None and int(round(p)) > 0) else ""
        s = getattr(self, "_sstep", None)
        ss = "-" if s is None else "%d" % int(round(s))
        lbl.setText("抓取 step: %s  %s      放置 step: %s  %s      码垛 step: %s" % (gs, gm, ps, pm, ss))

    def redraw(self):                              # 限频重绘(约30帧/s), 不跟随每帧
        self._csv_row(getattr(self, "_last_fr", []))
        for k, (xs, ys) in self.plotbuf.items():
            if xs and k in self.plot_curves:
                curve = self.plot_curves[k]
                plot = curve.getViewBox()
                version = self._plot_versions.get(k, 0)
                # 隐藏页保留数据，切回来再画；没有新采样时不重复计算曲线。
                if (plot is None or plot.scene() is None or
                        not any(view.isVisible() for view in plot.scene().views()) or
                        self._drawn_plot_versions.get(k) == version):
                    continue
                curve.setData(xs[-1500:], ys[-1500:])
                self._drawn_plot_versions[k] = version

    def on_line(self, s):
        ss = s.strip()
        if ss.startswith(('SERIAL TX ERROR:', 'SERIAL RX ERROR:')):
            self.log(ss); self.lbl.setText('通信异常；任务继续，请重连核对')
            self.lbl.setStyleSheet('color:#c30')
            if self.setup_panel.operation_busy: self.setup_panel.fail(ss)
            return
        # JustFloat 二进制漏出来的行首垃圾 -> 先找到真正回复的起点, 再判断
        j0 = None
        for tk in ("#", "OK", "ERR", "V ", "ACK", "BEGIN Q ", "BEGIN N ", "NP ", "NF ", "ND ", "NS ", "DL ", "DT ", "VF ", "DBGLINK", "PID", "DS ", "EV ", "PA ", "US4 ", "US4S "):
            j = ss.find(tk)
            if j >= 0 and (j0 is None or j < j0):
                j0 = j
        if j0 is None or j0 > 16:
            return
        ss = ss[j0:]
        self.last_board_rx=time.monotonic()
        if ss.startswith(('US4 ', 'US4S ')):
            self.screen_uart4_panel.on_wire(ss)
            return
        if ss.startswith('DT '):
            try:
                values=[int(v) for v in ss.split()[1:]]
                if len(values)!=11 or any(v<0 for v in values):raise ValueError()
                self.transport_diagnostics=values
                if bool(values[0]) != self.bluetooth_mode() and not getattr(self,'simulation_mode',False):
                    self.lbl.setText('连接配置与板端不一致；先断开并选择对应配置')
            except ValueError:self.log('传输诊断格式不符：'+ss)
            return
        if ss.startswith('VF '):
            fields=ss.split()[1:]
            if len(fields)%2:return
            for n in range(0,len(fields),2):
                try:
                    ident=int(fields[n]); value=float(fields[n+1])
                    if ident not in self.table or not math.isfinite(value):continue
                    name=self.table[ident]['name'];self.mission_values[name]=value
                    self.value_times[name]=time.monotonic();self.setup_panel.cache[name]=value
                    if not hasattr(self,'_telemetry_rows'):self._telemetry_rows={}
                    self._telemetry_rows[ident]=(value,time.monotonic())
                except (ValueError,KeyError):continue
            return
        if ss.startswith('DL '):
            try:
                fields = [int(v) for v in ss.split()[1:]]
                if len(fields) != 9 or any(v < 0 for v in fields):
                    raise ValueError()
                loops, rx, lines, errors, drops, ok, bad, pings, last = fields
                if last > 255:
                    raise ValueError()
                text = '板端：循环%d RX%d字节/%d行 P处理%d 错误%d 丢弃%d 最近0x%02X' % (loops, rx, lines, pings, errors, drops, last)
                self.link_diagnostics = dict(time=time.monotonic(), text=text, fields=fields)
                if not self.parameters_loaded:
                    self.log(text)
            except ValueError:
                self.log('板端DL诊断格式不符：' + ss)
            return
        if ss.startswith(('DS ', 'EV ', 'PA ')):
            self.observe_pending = False
            self.observe_panel.on_wire(ss)
            return
        if ss == 'OK R':self.awaiting_r=False
        if ss == 'OK D':
            self.observe_pending = False
        if ss == 'ERR D':
            self.observe_pending = False
            self.observe_panel.current.setText('板上固件不支持诊断记录，请烧录本次实编固件。')
        self.setup_panel.on_wire(ss)
        h = ss.find('#')                      # 容忍 JustFloat 帧边界混入的前导字节
        if h > 0: ss = ss[h:]
        if not ss.startswith(('#', 'OK R', 'V ', 'NP ', 'NF ', 'ND ', 'NS ')):
            self.log("<< " + s)
        if "READY" in s:                      # 上电横幅: DBGLINK READY / PIDTUNE READY
            if self.setup_panel.operation_busy:
                self.setup_panel.fail('板子已重启，取消未完成的配置读取/写入')
            self.lbl.setText("板子已就绪: %s" % ss)
            self.lbl.setStyleSheet("color:#0a0")
            if not self.quiet and self.link:
                self.log("检测到板子启动, 自动重握手(P/Q)...")
                self._handshake()             # 板子每次(重)启动后自动拉一次参数表
        elif ss == "ACK":                     # P 的心跳回包 -> 下行通
            self.lbl.setText("板子在线, 下行 OK")
            self.lbl.setStyleSheet("color:#0a0")
            waiting_ack = self.handshake_wait_ack
            self.handshake_wait_ack = False  # 拉表中收到ACK也须结束诊断重试。
            # 自动握手超时后，迟到的ACK或手动心跳仍应恢复拉表。
            # 已加载或正在加载时只确认在线，避免重复ACK重启参数表。
            if (self.link is not None and not self.quiet and not self.q_loading and
                    (waiting_ack or not self.parameters_loaded)):
                self._send_q(0, self.handshake_generation)
        if ss.startswith('BEGIN Q '):
            if not self.q_loading:
                return
            try:
                count = int(ss.split()[2])
                if not 0 < count <= 4096:
                    raise ValueError()
            except (ValueError, IndexError):
                self.log('参数表头无效：' + ss)
                return
            self.table.clear()
            self.q_expected = count
            self.q_last_progress = time.monotonic()
        elif ss.startswith("#"):
            if not self.q_loading or self.q_expected is None:
                return  # 忽略新表头之前残留的旧表数据。
            p = ss[1:].split(',', 8)
            if len(p) >= 9:
                try:
                    self.table[int(p[0])] = dict(id=int(p[0]), name=p[1], type=p[2], unit=p[3],
                                                 min=float(p[4]), max=float(p[5]),
                                                 rw=(p[6] == '1'), scope=p[7],
                                                 desc=self._desc_with_code(p[1], p[8]))
                    self.q_last_progress = time.monotonic()
                except Exception:
                    pass
        elif ss.startswith("OK Q"):
            if not self.q_loading:
                return
            if self.q_expected is None or len(self.table) != self.q_expected:
                self.log('参数表不完整：收到%d项，应为%s项，等待重试。' %
                         (len(self.table), '--' if self.q_expected is None else self.q_expected))
                self.q_last_progress = 0
                return
            self.q_loading = False
            self.read_all_drip()
            self.got_q = True
            self.fill_params()
            if self.ser is not None and any(it['name']=='route_snapshot_version' for it in self.table.values()):
                generation = self.handshake_generation
                QtCore.QTimer.singleShot(50, lambda: self.auto_read_route(generation))
        elif ss.startswith("V "):
            try:
                _, i, v = ss.split()
                for w in self.tab.get(int(i), ()): w.set_value(float(v))
                item = self.table.get(int(i))
                if item:
                    self.mission_values[item['name']] = float(v)
                    self.value_times[item['name']] = time.monotonic()
                    if item['name'] in self.over:
                        self.refresh_overview()
                if self.poll_pending == int(i):
                    self.poll_pending = None
            except Exception:
                pass

    def auto_read_route(self, generation):
        if generation != self.handshake_generation or not self.link or self.quiet: return
        if self.setup_panel.operation_busy: return  # 不打断用户已经开始的操作。
        self.setup_panel.read_all()

    def load_code_vals(self):
        """从工程源码抓'代码里写死的初值' -> 显示成 [代码值: x] (不读板子)"""
        import re
        root = firmware_root()
        if root is None:
            return {}
        cands = [root / 'USER' / n for n in (
            'mechanism_control.c', 'action_localization.c', 'UpctrlTask.c',
            'vision_cmd.c', 'vision_comm.c', 'agv_actions.c', 'agv_mission.c', 'agv_navigation.c', 'pid_tune.h')]
        cands += [root / 'RCSLIB' / n for n in ('RCS_PIDctrl.c', 'RCS_AGV_BaseMove.c')]
        kv = {}
        for p in cands:
            if not os.path.isfile(p):
                continue
            try:
                s = open(p, encoding='utf-8', errors='replace').read()
            except Exception:
                continue
            for m in re.finditer(r"([A-Za-z_]\w*(?:\s*\[[^\]]*\])?(?:\s*\.\s*[A-Za-z_]\w*)?)\s*=\s*(-?\d+(?:\.\d+)?)f?\s*;", s):
                kv.setdefault(m.group(1).replace(' ', ''), m.group(2))
            for m in re.finditer(r"(?:volatile\s+)?float\s+([A-Za-z_]\w*)\s*=\s*(-?\d+(?:\.\d+)?)f?", s):
                kv.setdefault(m.group(1), m.group(2))
        self.log("源码'代码值'抓到 %d 条" % len(kv))
        return kv

    def _desc_with_code(self, name, desc_wire):
        desc = self.local.get(name, desc_wire)          # 中文说明用本地源码的
        v = getattr(self, "n2v", {}).get(name, "")
        cv = getattr(self, "code", {}).get(v, None)
        return (desc + ("   [代码值: %s]" % cv)) if cv else desc

    def load_local(self):
        """从工程源码 USER/dbg_link.c 解析 名字->说明。
        串口那一路对 >=0x80 的字节会丢, 中文必然残缺, 所以说明走本地解析。"""
        import re
        root = firmware_root()
        self.n2v = {}
        cands = [root / 'USER/dbg_link.c'] if root is not None else []
        for cand in cands:
            if os.path.isfile(cand):
                try:
                    src = open(cand, encoding='utf-8', errors='replace').read()
                except Exception:
                    continue
                d = {}
                for m in re.finditer(r"\(\s*(?:DBG_\w+|[0-9]+)\s*,\s*\"([^\"]*)\"[^)]*?'([^']+)'\s*,\s*\"([^\"]*)\"", src):
                    d[m.group(1)] = m.group(3)
                for m in re.finditer(r"\(\s*(?:DBG_\w+|[0-9]+)\s*,\s*\"([^\"]*)\"\s*,\s*([^,]+?)\s*,", src):
                    self.n2v[m.group(1)] = m.group(2).strip()
                if d:
                    self.log("本地说明载入: %d 条 <- %s" % (len(d), os.path.normpath(cand)))
                    return d
        self.log('可设置 AGV_STM32_ROOT 读取本地固件参数说明。')
        return {}

    def fill_params(self):
        # 批量建表期间合并界面绘制，避免每添加一项都重排整页。
        self.setUpdatesEnabled(False)
        try:
            self._fill_params()
        finally:
            self.setUpdatesEnabled(True)

    def _fill_params(self):
        for lay in self.list_lays.values():
            while lay.count():
                w = lay.takeAt(0).widget()
                if w: w.deleteLater()
        while self.servo_panel.count():
            widget = self.servo_panel.takeAt(0).widget()
            if widget: widget.deleteLater()
        self.tab.clear()
        self.all_rows = []
        if not getattr(self,'task_only',False):
            for it in sorted(self.table.values(), key=lambda x: x['id']):
                ws = []
                w = Param(it, self, self.log); self.list_lays["全部参数"].addWidget(w); ws.append(w)
                self.all_rows.append((it['name'], w))
                if it['name'] in ['auto_grab', 'grab_pick_gim', 'grab_align_mm', 'place_loop_test', 'back_loop', 'stack_auto', 'ring_sv_stable', 'cmd42_target', 'micro_armed', 'micro_age_ms', 'post_hold_ms', 'g3_st', 'g3_gate', 'g3_micro_ret', 'tray_wait_grab', 'rot_busy', 'rot_target', 'rot_err']:
                    self.tab[it['id']] = ws
                    continue
                if it['name'].startswith(('mis_', 'act_', 'nav_edit_', 'vision_rx_queue_')):
                    w = Param(it, self, self.log)
                    self.list_lays["任务跑点"].addWidget(w); ws.append(w)
                    self.tab[it['id']] = ws
                    continue
                if it['name'] == 'hold_case':
                    # 调试冻结点: 放「入口」和「放置」两页(和触发按钮/步显示一起用), 不再只留在机构PID页
                    for _pg in ("入口", "放置"):
                        w = Param(it, self, self.log); self.list_lays[_pg].addWidget(w); ws.append(w)
                    self.tab[it['id']] = ws
                    continue
                if it['scope'] in ('E',):
                    if it['name'] not in ('grab3_test', 'place_test', 'stack_test', 'back_test'):
                        w = Param(it, self, self.log); self.list_lays["入口"].addWidget(w); ws.append(w)
                if it['name'].startswith('back_') or it['name'] in ('grab_ext_pos_mm','grab_lift_top','grab_lift_pos_mm','grab_place_gim','grab_home_gim','claw_open_delay_ms','grab_gimbal_wait_ms'):
                    w = Param(it, self, self.log); self.list_lays['抓回'].addWidget(w); ws.append(w)
                if it['scope'] in ('G',):
                    w = Param(it, self, self.log); self.list_lays["抓取"].addWidget(w); ws.append(w)
                if it['name'].startswith(('stack_', 'st_')) or it['name'] in ('st_st', 'servo_scale_stack'):
                    w = Param(it, self, self.log); self.list_lays['码垛'].addWidget(w); ws.append(w)
                if it['scope'] in ('P',):
                    w = Param(it, self, self.log); self.list_lays["放置"].addWidget(w); ws.append(w)
                if it['scope'] in ('V',):
                    w = Param(it, self, self.log); self.list_lays["视觉"].addWidget(w); ws.append(w)
                if it['scope'] in ('B', 'S'):
                    w = Param(it, self, self.log); ws.append(w)
                    KEEP = ('servo_kp', 'servo_ki', 'servo_kd', 'servo_ksqrt', 'servo_isum',
                            'servo_vmax', 'servo_dead', 'servo_stable', 'servo_mode',
                            'servo_dir_x', 'servo_dir_y', 'servo_hold_yaw',
                            'servo_target_x', 'servo_target_y')
                    if it['name'] in KEEP:
                        self.servo_panel.addWidget(w)                 # 底盘伺服页: 只留常用PID
                    else:
                        self.list_lays["观测(底盘/状态)"].addWidget(w)
                if it['scope'] in ('M',):
                    w = Param(it, self, self.log); self.list_lays["机构PID"].addWidget(w); ws.append(w)
                self.tab[it['id']] = ws
            self.tuning_panel.fill()
            for ident, widgets in self.tab.items():
                for widget in widgets:
                    widget.ed.textEdited.connect(lambda text, i=ident: self.sync_param_edit(i, text))
            # 全部参数页: 存/读 JSON
            lay = self.list_lays["全部参数"]
            bar = QtWidgets.QHBoxLayout()
            b1 = QtWidgets.QPushButton("保存JSON"); b2 = QtWidgets.QPushButton("加载JSON")
            b3 = QtWidgets.QPushButton("下发改动项"); b4 = QtWidgets.QPushButton("读回全部值")
            b1.clicked.connect(self.save_json); b2.clicked.connect(self.load_json)
            b3.clicked.connect(self.write_all); b4.clicked.connect(self.read_all)
            for b in (b1, b2, b3, b4): bar.addWidget(b)
            bar.addStretch(1); lay.addLayout(bar)
        # 选上行通道(按名字匹配固件表, 顺序即曲线顺序)
        # 43路优先回传任务位置/步骤及机构闭环。其余字段在当前页逐项读取。
        NAMES = ['mis_rx_code', 'mis_rx_zone', 'mis_rx_slot', 'mis_station', 'mis_count', 'mis_wait',
                 'mis_nav_point', 'mis_nav_running', 'mis_target_x', 'mis_target_y', 'mis_target_yaw',
                 'loc_x', 'loc_y', 'loc_yaw', 'act_kind', 'act_step', 'act_slot',
                 'nav_phase', 'nav_axis', 'nav_fault', 'field_fault', 'field_hit',
                 'act_elapsed_ms', 'mis_vision_age_ms', 'mis_loc_age_ms',
                 'grab_test', 'p_st', 'st_st', 'back_st', 'gyro_yaw', 'mis_phase',
                 'ext.Out_Angle', 'ext.Now_Angle', 'ext.Now_Speed', 'ext.Out_Current', 'dbg_ext_dist_now',
                 'lift.Out_Angle', 'lift.Now_Angle', 'lift.Now_Speed', 'lift.Out_Current', 'dbg_lift_dist_now',
                 'ext.can_current', 'lift.can_current',
                 'act_done_count', 'act_tx43_count', 'mis_tx39_count', 'mis_pending_station',
                 'obj_cnt', 'ring_cnt', 'tray_tar', 'tray_servo.Servo_angle']
        byname = {v['name']: v['id'] for v in self.table.values()}
        self.id2name = {v['id']: v['name'] for v in self.table.values()}
        if getattr(self,'task_only',False):
            # 同样43路，把专用页需要的阶段/冲突/当前小段放进连续遥测，避免逐项Q造成延迟。
            NAMES = ['loc_x','loc_y','loc_yaw','gyro_yaw',
                     'mis_station','mis_phase','mis_wait','mis_count','mis_nav_point','mis_nav_running',
                     'mis_target_x','mis_target_y','mis_target_yaw',
                     'act_kind','act_step','act_slot','act_wait','nav_phase','nav_axis','nav_stage',
                     'nav_command_x','nav_command_y','nav_command_yaw','nav_fault','nav_conflict','nav_conflict_hit',
                     'field_fault','field_hit','field_limit','field_warn_only',
                     'mis_rx_code','mis_rx_zone','mis_rx_slot','mis_rx_x','mis_rx_y','mis_rx_yaw',
                     'mis_loc_age_ms','mis_vision_age_ms','mis_tx39_count','act_tx43_count',
                     'ext.Now_Angle','lift.Now_Angle','field_guard_enabled']
        NAMES = getattr(self, "telemetry_names", NAMES)
        self.slow_ids=[]
        if self.bluetooth_mode():
            if 'dbg_transport_bt04' not in byname:
                self.log('蓝牙需要新版后台发送固件；未开放调试入口，请先烧录。')
                self.parameters_loaded=False
                return
            common=['loc_x','loc_y','loc_yaw','gyro_yaw']
            groups={
                '跑点/状态':['mis_phase','mis_nav_point','act_kind','act_step','ext.Now_Angle','lift.Now_Angle','mis_loc_age_ms','mis_wait'],
                '升降':['lift.Out_Angle','lift.Now_Angle','lift.Now_Speed','lift.Out_Current','lift.can_current','dbg_lift_dist_now','act_kind','act_step'],
                '伸缩':['ext.Out_Angle','ext.Now_Angle','ext.Now_Speed','ext.Out_Current','ext.can_current','dbg_ext_dist_now','act_kind','act_step'],
                '四轮速度':['agv_w%d_%s'%(i,k) for i in range(4) for k in ('t','a')],
                '抓取逼近':['servo_dbg_dist','servo_dbg_vx','servo_dbg_vy','obj_cam.x','obj_cam.y','servo_dbg_state','act_kind','act_step']}
            fast=getattr(self,'fast_telemetry_names',common+groups[self.cmb_curve_group.currentText()])
            self.sel=[byname[n] for n in fast if n in byname][:12]
            slow=list(dict.fromkeys(NAMES+['mis_skip_vision','mis_allowed','base_rel_state','base_rel_active','mis_stop','act_slot','act_wait','mis_batch']))
            self.slow_ids=[byname[n] for n in slow if n in byname and byname[n] not in self.sel][:44]
        else:
            self.sel=[byname[n] for n in NAMES if n in byname][:43]
        if self.link:
            self.awaiting_r=isinstance(self.link,Link)
            self.link.set_nchan(max(1,len(self.sel)))
            self.send('R '+','.join(str(i) for i in self.sel))
            if self.bluetooth_mode():self.send('B '+','.join(str(i) for i in self.slow_ids))
        self.parameters_loaded = True
        self.observe_generation += 1
        generation = self.observe_generation
        if self.ser is not None and not self.quiet:
            QtCore.QTimer.singleShot(100, lambda: self.enable_observe(generation, 0))
        self.poll_pending = None
        self._qpending = list(self.tab)
        self.log("参数表已加载: %d 项; 上行通道: %d" % (len(self.table), len(self.sel)))
        self.apply_filter()

    def enable_observe(self, generation, attempt):
        if generation != self.observe_generation or not self.link or self.quiet: return
        if self.setup_panel.operation_busy or (self.poll_pending is not None and time.monotonic() < self.poll_deadline):
            QtCore.QTimer.singleShot(50, lambda: self.enable_observe(generation, attempt))
            return
        self.poll_pending = None
        self.observe_pending = True
        self.send('D 1')
        QtCore.QTimer.singleShot(1000, lambda: self.check_observe(generation, attempt))

    def check_observe(self, generation, attempt):
        if generation != self.observe_generation or not self.link or not self.observe_pending: return
        if attempt < 2:
            self.enable_observe(generation, attempt + 1)
        else:
            self.observe_pending = False
            self.observe_panel.current.setText('未收到诊断开启确认；请检查板上固件和调试串口。')

    def sync_param_edit(self, ident, text):
        for widget in self.tab.get(ident, []):
            widget.ed.setText(text)
            widget.dirty = bool(widget.item['rw'])

    def save_json(self):
        f, _ = QtWidgets.QFileDialog.getSaveFileName(self, "保存参数", "params.json", "JSON (*.json)")
        if not f: return
        d = {}
        for i, ws in self.tab.items():
            try: d[str(i)] = float(ws[0].ed.text())
            except ValueError: pass
        json.dump(d, open(f, 'w'), indent=2)
        self.log("已保存 -> %s (%d 项)" % (f, len(d)))

    def load_json(self):
        f, _ = QtWidgets.QFileDialog.getOpenFileName(self, "加载参数", "", "JSON (*.json)")
        if not f: return
        d = json.load(open(f))
        n = 0
        for k, v in d.items():
            ws = self.tab.get(int(k))
            if ws:
                for w in ws:
                    w.ed.setText(repr(float(v)))
                    w.dirty = bool(w.item["rw"])
                n += 1
        self.log("已加载 <- %s (%d 项); 点'全量下发'写进板子" % (f, n))

    def write_all(self):
        dirty = [next(w for w in ws if getattr(w, 'dirty', False)) for ws in self.tab.values()
                 if ws and ws[0].item['rw'] and any(getattr(w, 'dirty', False) for w in ws)]
        if not dirty:
            self.log("没有改动项 -> 什么都没下发(不会碰你没动过的参数)")
            return
        r = QtWidgets.QMessageBox.question(self, "确认下发",
                                           "只下发你改过的 %d 项?\n(未改动的绝不碰)" % len(dirty),
                                           QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
        if r != QtWidgets.QMessageBox.Yes:
            return
        for w in dirty:
            w.do_write()
            for sibling in self.tab.get(w.item['id'], []):
                sibling.dirty = False
        self.log("增量下发 %d 项 (未改的不动)" % len(dirty))

    # ---------- 阶跃分析 / 参考PID / CSV ----------
    def do_analyze(self):
        d = self.distbuf
        if len(d) < 20:
            self.log("数据太少 -> 先点[打阶跃], 等响应完再[分析阶跃]"); return
        t0 = d[0][0]
        ts = [x[0] - t0 for x in d]; ds = [x[1] for x in d]
        amp = max((abs(x) for x in ds), default=1.0) or 1.0
        tail = ds[-max(5, len(ds) // 10):]
        ss = sum(tail) / len(tail)
        tr = next((t for t, v in zip(ts, ds) if abs(v) <= 0.05 * amp), None)
        peak = max(ds, key=abs)
        over = (abs(peak) - abs(ss)) / amp * 100.0
        self.lbl_metric.setText("指标: 上升%.0fms 超调%.1f%% 稳态%.2fmm 峰值%.1fmm" %
                                ((tr or 0) * 1000, over, ss, peak))
        self.log("阶跃指标: 上升 %.0fms, 超调 %.1f%%, 稳态 %.3fmm, 峰值 %.3fmm" %
                 ((tr or 0) * 1000, over, ss, peak))

    def do_suggest(self):
        if PA is None:
            self.log("参考PID: 没找到 pid_analysis.py"); return
        d = self.distbuf
        if len(d) < 30:
            self.log("参考PID: 数据太少 -> 先打一次阶跃"); return
        try:
            t0 = d[0][0]
            ts = [x[0] - t0 for x in d]
            ds = [abs(x[1]) for x in d]
            amp = max(ds) or 1.0
            tgt = [amp] * len(ds)
            act = [amp - x for x in ds]
            m = PA.analyze_step(ts, tgt, act, 0.05 * amp)
            self.log("阶跃指标(m): %s" % (PA.describe_response(m) if hasattr(PA, "describe_response") else m))
            s = None
            try: s = PA.suggest(m)
            except Exception:
                try: s = PA.recommend_pid(m, None, None)
                except Exception: s = None
            if s:
                self.lbl_ref.setText("参考: %s" % s)
                self.log("参考PID: %s" % s)
            else:
                self.log("参考PID: 分析完成, 但 suggest() 未给结果(接口不匹配)")
        except Exception as e:
            self.log("参考PID 出错: %s" % e)

    def apply_ref(self):
        self.log("应用建议: 把建议值填进对应 servo_* 框, 再点那行的[写] (或[下发改动项])")

    def toggle_csv(self):
        import datetime, csv as _csv
        w = self.sender()
        if not hasattr(w, "isChecked"):
            w = self.btn_csv
        on = w.isChecked()
        for b in (getattr(self, "btn_csv", None), getattr(self, "btn_csv2", None)):
            if b is not None and b is not w:
                b.setChecked(on)
        if on:
            folder = log_directory()
            folder.mkdir(parents=True, exist_ok=True)
            default = str(folder / ("pid_log_%s.csv" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))
            f, _ = QtWidgets.QFileDialog.getSaveFileName(self, "保存CSV到...", default, "CSV (*.csv)")
            if not f:
                w.setChecked(False)
                for b in (getattr(self, "btn_csv", None), getattr(self, "btn_csv2", None)):
                    if b is not None: b.setChecked(False)
                self.log("CSV: 已取消保存"); return
            self.csv_path = f
            self.csv_f = open(f, "w", newline="")
            self.csv_w = _csv.writer(self.csv_f)
            self.csv_w.writerow(["t"] + [self.id2name.get(i, str(i)) for i in self.sel])
            self.csv_n = 0; self.csv_t0 = time.time()
            self.log("CSV开始(限速50Hz, 上限20万行) -> %s" % f)
        else:
            try: self.csv_f.close()
            except Exception: pass
            self.log("CSV停止: %d 行 -> %s" % (getattr(self, "csv_n", 0), getattr(self, "csv_path", "")))

    def _csv_row(self, fr):
        f = getattr(self, "csv_f", None)
        if not f or f.closed or not fr: return
        now = time.time()
        if now - self.csv_t0 < 0.008: return                # 限速 ~120Hz(上行100Hz, 尽量抓高频抖)
        if self.csv_n >= 200000:                            # 上限, 防爆磁盘
            self.btn_csv.setChecked(False); self.toggle_csv(); return
        self.csv_w.writerow(["%.4f" % (now - self.csv_t0)] + [repr(float(x)) for x in fr])
        self.csv_n += 1

    def mech_step(self, cmd, ed):
        """机构阶跃: T=伸缩目标角 / U=升降目标角 (绝对, 转子度)"""
        try: v = float(ed.text())
        except ValueError:
            self.log("目标角不合法"); return
        self.distbuf = []                     # 清缓冲, 从这次开始分析
        self.send("%s %s" % (cmd, repr(float(v))))
        self.log("机构阶跃: %s %s (绝对转子度) -> 等走完点[分析阶跃]" % (cmd, repr(float(v))))

    def _pv(self, name):
        """取面板里某项的当前文本值(数字)"""
        try:
            cid = {v: k for k, v in self.id2name.items()}.get(name)
            ws = self.tab.get(cid)
            w = ws[0] if isinstance(ws, (list, tuple)) else ws
            return float(w.ed.text()) if w is not None else None
        except Exception:
            return None

    def write_src(self):
        """把所有【有改动】的可写参数写回固件源码(自动定位定义行, 先备份 .bak)"""
        import re as _re
        try:
            root = firmware_root(required=True)
        except OSError as error:
            self.log(str(error))
            return
        files = [os.path.join(root, "USER", f) for f in
                 ("UpctrlTask.c", "agv_actions.c", "agv_mission.c", "action_localization.c", "mechanism_control.c",
                  "dbg_link.c", "vision_cmd.c", "vision_comm.c")]
        files.append(os.path.join(root, "RCSLIB", "RCS_PIDctrl.c"))
        files = [f for f in files if os.path.isfile(f)]
        if not files:
            self.log("找不到固件源码目录"); return

        MECH = os.path.join(root, "USER", "mechanism_control.c")
        PIDC = os.path.join(root, "RCSLIB", "RCS_PIDctrl.c")

        # 机构 PID / 限幅: 源码里是结构体字段, 单独匹配
        special = {}
        for nm, fld in (("ext_ang_P", "ext_ang_pid.P"), ("ext_ang_I", "ext_ang_pid.I"),
                        ("ext_ang_D", "ext_ang_pid.D"), ("ext_spd_P", "ext_spd_pid.P"),
                        ("ext_spd_I", "ext_spd_pid.I"), ("ext_spd_D", "ext_spd_pid.D"),
                        ("lift_ang_P", "lift_ang_pid.P"), ("lift_ang_I", "lift_ang_pid.I"),
                        ("lift_ang_D", "lift_ang_pid.D"), ("lift_spd_P", "lift_spd_pid.P"),
                        ("lift_spd_I", "lift_spd_pid.I"), ("lift_spd_D", "lift_spd_pid.D"),
                        ("ext_ang_LimitOut", "ext_ang_pid.Limit_Output"),
                        ("ext_spd_LimitOut", "ext_spd_pid.Limit_Output"),
                        ("lift_ang_LimitOut", "lift_ang_pid.Limit_Output"),
                        ("lift_spd_LimitOut", "lift_spd_pid.Limit_Output")):
            special[nm] = r"(%s\s*=\s*)[-\d.]+f?" % _re.escape(fld)

        def cur(nm):
            return self._pv(nm)

        def srcval(nm):
            v = getattr(self, "code", {}).get(nm)
            try:
                return float(v)
            except Exception:
                return None

        def changed(nm):
            c = cur(nm)
            if c is None:
                return False
            d = srcval(nm)
            if d is None:
                return abs(c) > 1e-9
            return abs(c - d) > 1e-9

        # ---- 1) 收集改动项 ----
        plan = []      # (name, value, kind)
        for nm in special:
            if changed(nm):
                plan.append((nm, cur(nm), "special"))

        # 底盘四轮: 源码里只有 RM2006 速度环一个默认值 -> 用轮1的值, 四轮不一致时提示
        wv = [cur("agv_sp%d_%s" % (w, ax)) for w in range(4) for ax in "PID"]
        if any(v is not None for v in wv) and any(changed("agv_sp0_" + ax) for ax in "PID"):
            for ax in "PID":
                v = cur("agv_sp0_" + ax)
                if v is not None and changed("agv_sp0_" + ax):
                    plan.append(("__wheel_" + ax + "__", v, "wheel"))
            diff = set(round(v, 6) for v in wv if v is not None)
            if len(diff) > 1:
                self.log("提示: 四轮 PID 不完全一致, 源码只会写入轮1(agv_sp0_*)的整组值")

        # 其余可写参数: 按普通定义行匹配
        for it in self.table.values():
            nm = it["name"]
            if not it.get("rw"):
                continue
            if nm in special or nm.startswith("agv_sp"):
                continue
            if changed(nm):
                plan.append((nm, cur(nm), "generic"))

        if not plan:
            self.log("没有检测到任何“与源码初值不同”的参数(先[读]或[读回全部值], 并确认确实改过)")
            return

        names = [p[0].replace("__wheel_", "轮").replace("__", "") for p in plan[:8]]
        if QtWidgets.QMessageBox.question(
                self, "写入固件源码",
                "检测到 %d 项参数的当前值与源码初值不同:\n%s%s\n\n"
                "将自动定位各参数的“定义行”并改写数字(不是全部文件乱写)。\n"
                "机构PID->mechanism_control.c, 轮速环默认->RCS_PIDctrl.c, 其余->各自定义文件。\n"
                "都会先备份 .bak。继续?" % (
                    len(plan), ", ".join(names), " ..." if len(plan) > 8 else "")
        ) != QtWidgets.QMessageBox.Yes:
            return

        # ---- 2) 应用 ----
        done = {}          # path -> text
        written, miss = [], []

        def ensure(path):
            if path not in done:
                s = open(path, encoding="utf-8", errors="replace").read()
                open(path + ".bak", "w", encoding="utf-8").write(s)
                done[path] = s
            return done[path]

        def put_mech(pat, val):
            s = ensure(MECH)
            s2, n = _re.subn(pat, lambda mm: mm.group(1) + val, s, count=1)
            done[MECH] = s2
            return n

        def put_wheel(ax, val):
            s = ensure(PIDC)
            s2, n = _re.subn(r"(speed_pid\.%s\s*=\s*)[-\d.]+" % ax,
                             lambda mm: mm.group(1) + val, s, count=1)
            done[PIDC] = s2
            return n

        def put_generic(nm, v):
            rx = _re.compile(
                r"^[ \t]*(?:volatile[ \t]+)?(float|double|uint8_t|uint16_t|uint32_t|int16_t|int)"
                r"[ \t]+" + _re.escape(nm) +
                r"[ \t]*=[ \t]*([-+0-9.eE]+)([fFuU]?)[ \t]*;", _re.M)
            for path in files:
                s = open(path, encoding="utf-8", errors="replace").read()
                m = rx.search(s)
                if not m:
                    continue
                typ = m.group(1)
                if typ in ("float", "double"):
                    new = ("%.6g" % v) + "f"
                else:
                    new = "%dU" % int(round(v))
                s2, n = _re.subn(
                    r"(^[ \t]*(?:volatile[ \t]+)?(?:float|double|uint8_t|uint16_t|uint32_t|int16_t|int)"
                    r"[ \t]+" + _re.escape(nm) +
                    r"[ \t]*=[ \t]*)([-+0-9.eE]+[fFuU]?)",
                    lambda mm: mm.group(1) + new, s, count=1, flags=_re.M)
                if n:
                    done[path] = s2
                    return path
            return None

        for nm, v, kind in plan:
            ok = False
            if kind == "special":
                ok = put_mech(special[nm], str(float(v)) + "f") > 0
            elif kind == "wheel":
                ok = put_wheel(nm.replace("__wheel_", "").replace("__", ""), str(float(v))) > 0
            else:
                ok = put_generic(nm, float(v)) is not None
            (written if ok else miss).append(nm.replace("__wheel_", "轮").replace("__", ""))
            if kind == "special" and not ok:
                # 可能在别的文件里(不是 mechanism_control.c)
                ok2 = put_generic(nm, float(v)) is not None
                if ok2:
                    written.append(nm); miss = [x for x in miss if x != nm]

        for path, s in done.items():
            open(path, "w", encoding="utf-8").write(s)
            self.log("已写入 %s (备份 .bak)" % os.path.normpath(path))
        self.log("写入完成: %d 项 -> %s" % (len(written), ", ".join(written[:12])))
        if miss:
            self.log("没匹配到定义行(跳过): %s" % ", ".join(miss[:8]))
        self.log("-> 请 Keil 重编, 固化生效")

    def read_all_drip(self):
        """参数表建立后自动读实际值；随后持续轮询当前页。"""
        self.log('参数表完成后自动读取板上值，未回传的项显示未读取')

    def reset_board(self):
        """复位: 优先 pyocd 走 SWD(CMSIS-DAP 正确姿势); 不行再退回 COM6 的 DTR/RTS 脉冲"""
        if self.ble_mode():
            self.log('BLE不能复位STM32。掉线请点“连接”重新连接；需要复位请按板上复位键。')
            return
        try:
            import subprocess, sys as _s
            ok = False
            for args in ([_s.executable, "-m", "pyocd", "reset"],                     # 通用 cortex_m(WCH-Link 实测可用)
                         [_s.executable, "-m", "pyocd", "reset", "-t", "stm32f407vetx"]):
                r = subprocess.run(args, capture_output=True, text=True, timeout=25)
                out = ((r.stdout or "") + (r.stderr or "")).strip()
                if r.returncode == 0:
                    self.log("复位: pyocd(SWD) 成功 ✓")
                    ok = True; break
                self.log("pyocd 失败[%s]: %s" % (" ".join(args[3:]), out.splitlines()[-1][:70] if out else ""))
            if ok: return
        except Exception as e:
            self.log("pyocd 不可用: %s   (装一下: pip install pyocd)" % e)
        name = "COM6"
        try:
            s = serial.Serial(name, 115200, timeout=0.1)
            s.dtr = False; s.rts = False
            time.sleep(0.05)
            s.dtr = True;  s.rts = True
            time.sleep(0.15)
            s.dtr = False; s.rts = False
            s.close()
            self.log("复位: 退回串口脉冲 %s (CMSIS-DAP 这条一般无效)" % name)
        except Exception as e:
            self.log("复位失败(%s): %s  <- 端口被占/不存在?" % (name, e))

    def read_all(self):
        self._qpending = list(self.tab)
        # 明确请求全量重读时，保留排队项直到收到本轮回包。
        for ident in self._qpending:
            self.value_times.pop(self.id2name.get(ident), None)
        self.log('排队读回全部 %d 项；一次一个Q，当前页持续刷新' % len(self._qpending))

    # ---------- 动作 ----------
    def step_start(self):
        try:
            a = float(self.ed_amp.text()); p = float(self.ed_per.text())
        except ValueError:
            self.log("阶跃参数不合法"); return
        self.distbuf = []          # 清缓冲: 从这次阶跃开始分析
        self.send("S 1 %s %s" % (repr(float(a)), repr(float(p))))
        self.step_lbl.setText("阶跃: 开 %.1fmm/%.0fms" % (a, p))

    def jog(self, sub, sgn):
        try: v = float(self.jog_eds[sub].text()) * sgn
        except ValueError: return
        self.send("J%s %s" % (sub, repr(float(v))))

    def jog_abs(self, sub):
        try: v = float(self.jog_eds[sub].text())
        except ValueError: return
        self.send("A%s %s" % (sub, repr(float(v))))

    def closeEvent(self, event):
        self.open_cancel.set(); self.scan_generation += 1
        self.open_generation+=1;self.connecting=False
        self.observe_generation += 1
        self.observe_panel.close_files(); self.screen_uart4_panel.close_files()
        if isinstance(self.link, Link):
            self.link.run_flag = False
            if self.ble_mode() and self.ser is not None: self.ser.close()
            self.link.wait(500)
            if self.ser is not None: self.ser.close()
        event.accept()

    def log(self, s):
        self.log_lines.append(s)
        if len(self.log_lines) > 400: self.log_lines = self.log_lines[-300:]
        self.logbox.appendPlainText(s)
        self.logbox.verticalScrollBar().setValue(self.logbox.verticalScrollBar().maximum())

# ----------------------------------------------------------------------------
def main():
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOptions(antialias=False)
    w = Main(); w.show()
    # 界面连续10秒未响应时记录线程栈，便于定位现场卡顿；不操作板子。
    import faulthandler
    from datetime import datetime
    trace = None
    try:
        folder = log_directory()
        folder.mkdir(parents=True, exist_ok=True)
        trace = (folder / datetime.now().strftime('panel_hang_%Y%m%d_%H%M%S_%f.log')).open('w', encoding='utf-8')
        faulthandler.enable(file=trace)
        def arm_trace():
            faulthandler.dump_traceback_later(10, repeat=True, file=trace)
        timer = QtCore.QTimer(w)
        timer.timeout.connect(arm_trace)
        timer.start(1000)
        arm_trace()
        w.log('卡顿诊断文件：' + str(trace.name))
    except (OSError, RuntimeError) as error:
        w.log('卡顿记录未启用：' + str(error))
    result = app.exec_()
    if trace:
        faulthandler.cancel_dump_traceback_later()
        faulthandler.disable()
        trace.close()
    sys.exit(result)

if __name__ == "__main__":
    main()
