"""共用的启停区选择器：停车切换，等待板端处理结果，再读取整套表。"""
import time
from PyQt5 import QtCore, QtWidgets as W


class StartAreaSelector(W.QGroupBox):
    def __init__(self, host):
        super().__init__('启停区 / 独立实测路线')
        self.host, self.panel = host, host.setup_panel
        layout = W.QVBoxLayout(self)
        row = W.QHBoxLayout()
        self.choice = W.QComboBox()
        self.choice.addItems(['启停区1', '启停区2'])
        self.choice_dirty=False
        self.last_area=None
        self.choice.currentIndexChanged.connect(lambda index: setattr(self,'choice_dirty',True))
        row.addWidget(self.choice)
        self.apply = W.QPushButton('切换并读取此区')
        self.apply.clicked.connect(self.switch)
        row.addWidget(self.apply)
        self.status = W.QLabel('板上区域尚未回读')
        row.addWidget(self.status, 1)
        layout.addLayout(row)
        note = W.QLabel('两区各有13点、2个原料→粗加工过渡点和5组边界。切换不清定位、不启动车；先建立本区原点，再逐点试跑。')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(150)
        self.tick()

    def tick(self):
        supported = any(v['name']=='nav_start_area' for v in self.host.table.values())
        self.apply.setEnabled(supported and self.host.parameters_loaded and not self.panel.operation_busy)
        area = self.host.mission_values.get('nav_start_area', self.panel.cache.get('nav_start_area'))
        if area in (1, 2):
            if area!=self.last_area:
                if not self.choice_dirty:
                    blocked=self.choice.blockSignals(True)
                    self.choice.setCurrentIndex(int(area)-1)
                    self.choice.blockSignals(blocked)
                self.last_area=area
            self.status.setText('板上当前：启停区%d；返程到本区点13' % area)
            if self.panel.complete_snapshot and self.panel.config.get('start_area',1)!=int(area) and not self.panel.operation_busy:
                self.panel.complete_snapshot=False
                self.panel.config_progress.setText('板端区域已变化，请读取当前区域整套表后再编辑。')
        elif not supported:
            self.status.setText('当前固件未提供区域切换；旧配置按启停区1处理')

    def switch(self):
        panel, host = self.panel, self.host
        d = host.mission_values
        if any(int(d.get(n,0)) for n in ('act_kind','mis_nav_running','base_rel_active')) or (
                int(d.get('mis_phase',0)) in (1,2) and not int(d.get('mis_stop',0))):
            host.log('区域未切换：请先按停止H，等动作和跑点停止后再切换。')
            return
        editor = panel.route_editor
        if panel.complete_snapshot and (editor.invalid or any(editor.dirty('point',i) for i in range(13)) or
                any(editor.dirty('rect',i) for i in range(5)) or
                any(editor.dirty('setting',i) for i in range(editor.settings.rowCount())) or
                any(editor.baseline_departures[i] != panel.config['departures'][i] for i in range(2))):
            host.log('区域未切换：当前表有本地草稿，请先应用；或保存JSON后重新读取板上表，再切换。')
            return
        if not panel.begin_operation():
            return
        requested = self.choice.currentIndex()+1
        generation = panel.generation
        deadline = time.monotonic()+5
        def start():
            old_seq = panel.cache['nav_area_seq']
            def poll():
                if generation != panel.generation:
                    return
                def checked():
                    if panel.cache['nav_area_cmd'] or panel.cache['nav_area_seq']==old_seq:
                        if time.monotonic()<deadline:
                            QtCore.QTimer.singleShot(30,poll)
                        else:
                            panel.fail('启停区切换处理超时；请回读当前区域')
                        return
                    if panel.cache['nav_area_result']!=1 or panel.cache['nav_start_area']!=requested:
                        panel.fail('启停区未切换：板端结果%d（2任务占用，3区域号错误）'%panel.cache['nav_area_result'])
                        return
                    self.choice_dirty=False
                    self.last_area=None
                    panel.complete_snapshot=False
                    panel.end_operation()
                    host.log('已切换启停区%d，正在读取本区整套表；Action定位没有清零。'%requested)
                    panel.read_all()
                panel.transact(panel.queries(['nav_area_cmd','nav_area_seq','nav_area_result','nav_start_area']),checked)
            panel.transact(panel.commands([('nav_area_request',requested),('nav_area_cmd',1)]),poll)
        try:
            panel.transact(panel.queries(['nav_area_seq']),start)
        except ValueError as error:
            panel.fail(str(error))
