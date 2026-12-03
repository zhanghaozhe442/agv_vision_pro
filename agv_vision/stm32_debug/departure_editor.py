"""原料离开后的可选起步点；和主跑点共用固件原子编辑入口。"""
import copy
import math
import time
from PyQt5 import QtCore, QtWidgets as W


class DepartureEditor(W.QGroupBox):
    def __init__(self, panel):
        super().__init__('原料 → 过渡点 → 粗加工（两轮独立）')
        self.panel = panel
        self.rendering = False
        layout = W.QVBoxLayout(self)
        body = W.QWidget()
        rows = W.QVBoxLayout(body)
        note = W.QLabel('第一轮：原料点3 → 过渡① → 粗加工点4；第二轮：原料点8 → 过渡② → 粗加工点9。\n'
                        '分别填全场定位实测X、Y、yaw，选轴顺序，勾启用后点应用。yaw是底盘目标航向；过渡点不发送视觉到站通知。')
        note.setWordWrap(True)
        note.setStyleSheet('font-size:16px')
        rows.addWidget(note)
        self.table = W.QTableWidget(2, 6)
        self.table.setHorizontalHeaderLabels(['两轮独立过渡点', 'X mm', 'Y mm', '目标yaw°', '轴顺序', '启用'])
        self.table.setMinimumHeight(190)
        self.table.setStyleSheet("QTableWidget{font-size:17px;} QHeaderView::section{font-size:16px;padding:8px;}")
        self.table.verticalHeader().setDefaultSectionSize(64)
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, W.QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        rows.addWidget(self.table)
        bar = W.QHBoxLayout()
        for text, fn in [('采集XY（保留所填yaw）', self.capture), ('应用选中过渡点', self.apply)]:
            button = W.QPushButton(text)
            button.clicked.connect(fn)
            bar.addWidget(button)
        rows.addLayout(bar)
        self.status = W.QLabel('应用写RAM；保存路线JSON或写回源码可保留这两个过渡点。')
        rows.addWidget(self.status)
        layout.addWidget(body)
        self.table.itemChanged.connect(self.changed)
        self.refresh()

    def refresh(self):
        self.rendering = True
        for row, point in enumerate(self.panel.config['departures']):
            self.table.setItem(row, 0, W.QTableWidgetItem('%d 第%d轮原料→粗加工过渡' % (14+row,row+1)))
            self.table.item(row, 0).setFlags(QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable)
            for col, value in enumerate(point['target'], 1):
                self.table.setItem(row, col, W.QTableWidgetItem('%g' % value))
            old_order = self.table.cellWidget(row, 4)
            if old_order is not None: old_order.hide()
            order = W.QComboBox()
            order.addItems(['先X后Y', '先Y后X'])
            order.setCurrentIndex(point['order'])
            order.currentIndexChanged.connect(lambda v, r=row: self.order_changed(r, v))
            self.table.setCellWidget(row, 4, order)
            enabled = W.QTableWidgetItem('')
            enabled.setFlags(QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable | QtCore.Qt.ItemIsUserCheckable)
            enabled.setCheckState(QtCore.Qt.Checked if point['ready'] else QtCore.Qt.Unchecked)
            self.table.setItem(row, 5, enabled)
        self.rendering = False
        if self.table.currentRow() < 0:
            self.table.selectRow(0)

    def order_changed(self, row, value):
        if not self.rendering:
            self.panel.config['departures'][row]['order'] = value
            self.status.setText('本地改动未应用。')

    def changed(self, item):
        if self.rendering:
            return
        point = self.panel.config['departures'][item.row()]
        try:
            if item.column() in (1, 2, 3):
                value = float(item.text())
                if not math.isfinite(value) or abs(value) > 50000:
                    raise ValueError()
                point['target'][item.column()-1] = value
            elif item.column() == 5:
                point['ready'] = int(item.checkState() == QtCore.Qt.Checked)
            self.status.setText('本地改动未应用。')
        except ValueError:
            self.status.setText('请输入有限坐标；当前无效输入不会下发。')

    def capture(self):
        d = self.panel.host.mission_values
        if not self.panel.host.link or 'loc_x' not in d or 'loc_y' not in d or d.get('mis_loc_age_ms', 1000) > 500 or time.monotonic()-self.panel.host.value_times.get('loc_x',0)>1:
            self.status.setText('定位未收到或已过期，未采集。')
            return False
        row = max(0, self.table.currentRow())
        self.panel.config['departures'][row]['target'][:2] = [d['loc_x'], d['loc_y']]
        self.refresh()
        self.status.setText('已采集XY到本地，保留yaw；点应用选中过渡点生效。')
        return True

    def apply(self):
        p = self.panel
        row = max(0, self.table.currentRow())
        if any(p.host.mission_values.get(n, 0) for n in ('act_kind', 'mis_nav_running', 'base_rel_active')):
            self.status.setText('请等停车或先H，再应用出发点。')
            return
        try:
            target = [float(self.table.item(row, col).text()) for col in (1, 2, 3)]
            if not all(math.isfinite(v) and abs(v) <= 50000 for v in target):
                raise ValueError()
        except ValueError:
            self.status.setText('当前行有无效坐标，未下发。')
            return
        if not p.begin_operation(True):
            return
        requested = copy.deepcopy(p.config['departures'][row])
        requested['target'] = target
        def finished():
            p.end_operation()
            self.status.setText('第%d轮过渡点已应用 / 已回读；启用后先到此处，再去粗加工点。'%(row+1))
        try:
            p.route_editor.write_departure(row,finished,requested)
        except ValueError as error:
            p.fail(str(error))
