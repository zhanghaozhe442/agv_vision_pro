"""四种动作的逼近调参分组；参数值与串口读写由主面板统一管理。"""
from PyQt5 import QtWidgets as W


GROUPS = [
    ('抓取', [
        ('轮速内环：仅抓取逼近生效', ['grab_sp_P', 'grab_sp_I', 'grab_sp_D']),
        ('XY视觉外环：控制逼近速度', ['servo_kp', 'servo_ki', 'servo_kd']),
        ('XY目标与限速', ['servo_vmax', 'servo_dead', 'servo_stable', 'servo_target_x', 'servo_target_y',
                        'servo_mode', 'servo_ksqrt', 'servo_isum', 'servo_dir_x', 'servo_dir_y']),
        ('全场定位航向：固定0度', ['grab_yaw_P', 'grab_yaw_I', 'grab_yaw_D', 'grab_yaw_dead', 'grab_yaw_max']),
    ]),
    ('放置', [
        ('轮速内环：仅放置逼近生效', ['place_sp_P', 'place_sp_I', 'place_sp_D']),
        ('XY视觉外环：默认P=2，I=D=0', ['place_xy_P', 'place_xy_I', 'place_xy_D']),
        ('XY限速与到位条件', ['place_vmax', 'ring_sv_dead', 'ring_sv_stable', 'ring_dir_x', 'ring_dir_y']),
        ('视觉相对yaw外环', ['place_yaw_P', 'place_yaw_I', 'place_yaw_D', 'place_yaw_dead',
                          'place_yaw_max', 'place_yaw_limit', 'place_yaw_dir']),
    ]),
    ('码垛', [
        ('轮速内环：沿用原整轮生效范围', ['stack_sp_P', 'stack_sp_I', 'stack_sp_D']),
        ('XY视觉外环：沿用原P控制', ['stack_gain', 'stack_vmax', 'stack_dead', 'stack_tx', 'stack_ty']),
        ('视觉相对yaw：原共用参数现供码垛使用', ['yaw_kp', 'yaw_dead', 'yaw_max', 'yaw_limit', 'yaw_dir']),
    ]),
    ('抓回', [
        ('轮速内环：仅抓回逼近生效', ['back_sp_P', 'back_sp_I', 'back_sp_D']),
        ('XY视觉外环：默认P=2，I=D=0', ['back_xy_P', 'back_xy_I', 'back_xy_D']),
        ('XY目标、限速与到位条件', ['back_vmax', 'back_dead', 'back_tx', 'back_ty', 'servo_dir_x', 'servo_dir_y']),
        ('视觉相对yaw外环', ['back_yaw_P', 'back_yaw_I', 'back_yaw_D', 'back_yaw_dead',
                          'back_yaw_max', 'back_yaw_limit', 'back_yaw_dir']),
    ]),
]


class ApproachTuningPanel(W.QWidget):
    def __init__(self, host, parameter_widget):
        super().__init__()
        self.host, self.parameter_widget = host, parameter_widget
        layout = W.QVBoxLayout(self)
        note = W.QLabel('先选动作，再分别调轮速内环、XY逼近外环和航向。每项显示板上实际值；输入框保留待写值。\n'
                        '放置/抓回初值沿用原轮速8.3/0.25/0.38、XY P=2、限速100mm/s；新增I/D默认0。\n'
                        '放置、抓回、码垛的视觉yaw无效时，用全场定位保持本件启动航向。抓回XY方向与抓取共用。')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.tabs = W.QTabWidget()
        layout.addWidget(self.tabs)

    def fill(self):
        while self.tabs.count():
            page = self.tabs.widget(0)
            self.tabs.removeTab(0)
            page.deleteLater()
        byname = {item['name']: item for item in self.host.table.values()}
        for title, groups in GROUPS:
            area = W.QScrollArea()
            area.setWidgetResizable(True)
            page = W.QWidget()
            layout = W.QVBoxLayout(page)
            for heading, names in groups:
                box = W.QGroupBox(heading)
                grid = W.QGridLayout(box)
                for index, name in enumerate(names):
                    item = byname.get(name)
                    if item is None:
                        missing = W.QLabel(name + '：固件参数未加载')
                        grid.addWidget(missing, index // 3, index % 3)
                        continue
                    widget = self.parameter_widget(item, self.host, self.host.log)
                    grid.addWidget(widget, index // 3, index % 3)
                    self.host.tab.setdefault(item['id'], []).append(widget)
                for column in range(3):
                    grid.setColumnStretch(column, 1)
                layout.addWidget(box)
            layout.addStretch(1)
            area.setWidget(page)
            self.tabs.addTab(area, title)

    def select_action(self, index):
        self.tabs.setCurrentIndex(index)
