"""离线仿真面板：实际C控制代码、本地理想反馈、启动/互斥故障复现。"""
import time
import json
from route_checks import check_route
from simulation.vision_replay import VisionReplay
from collections import deque
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtWidgets as W
from simulation.runtime import Engine
from panel_paths import log_directory


class Loader(QtCore.QThread):
    ready=QtCore.pyqtSignal(object)
    failed=QtCore.pyqtSignal(str)
    def run(self):
        try:self.ready.emit(Engine())
        except Exception as error:self.failed.emit(str(error))


class SimSerial:
    def close(self):pass


class SimLink(QtCore.QObject):
    def __init__(self,host,engine,controls):
        super().__init__(host);self.host=host;self.engine=engine;self.controls=controls
        self.nbytes=0;self.run_flag=True;self.nchan=1
        self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(50)

    def set_nchan(self,n):self.nchan=n
    def wait(self,ms):return True
    def reply(self,line):
        def deliver():
            if self.run_flag and self.host.link is self:self.host.on_line(line)
        QtCore.QTimer.singleShot(0,deliver)

    def send(self,line):
        p=line.split()
        try:
            if not p:return True
            if p[0]=='W':
                item=self.engine.metadata[int(p[1])]
                self.engine.set(item['name'],float(p[2]));self.engine.tick(.005)
                self.reply('OK W')
            elif p[0]=='Q' and len(p)==2:
                self.reply('V %s %.9g'%(p[1],self.engine.get(self.engine.metadata[int(p[1])]['name'])))
            elif p==['Q']:
                self.reply('BEGIN Q %d'%len(self.engine.metadata))
                for ident,item in self.engine.metadata.items():
                    self.reply('#%d,%s,%s,%s,%.9g,%.9g,%d,%s,%s'%(
                        ident,item['name'],item['type'],item['unit'],item['min'],item['max'],
                        int(item['rw']),item['scope'],item['desc']))
                self.reply('OK Q')
            elif p[0]=='N':
                for value in self.engine.snapshot_lines():self.reply(value)
            elif p[0]=='P':self.reply('ACK')
            elif p[0]=='D':self.reply('OK D')
            elif p[0]=='R':self.reply('OK R')
            elif p[0]=='H':
                self.engine.set('mis_stop',1);self.engine.tick(.005);self.reply('OK H')
            else:self.reply('ERR SIM unsupported')
        except (ValueError,KeyError,RuntimeError) as error:self.reply('ERR SIM '+str(error))
        return True

    def tick(self):
        if not self.run_flag:return
        try:
            seconds=.05*self.controls.speed.currentData()
            if self.controls.replay:
                self.controls.replay.tick(self.engine,seconds)
            else:
                self.engine.tick(seconds)
            self.controls.show_peer(self.engine)
            values=self.engine.values();now=time.monotonic()
            self.host.mission_values.update(values)
            self.host.value_times.update({n:now for n in values})
            self.host.on_frames([values.get(self.host.id2name.get(i),0) for i in self.host.sel])
            for line in self.engine.diagnostic_lines():self.host.on_line(line)
            self.host.update_live_labels();self.controls.map.update_state(self.engine)
            self.controls.outputs.setText('四轮目标 rpm：'+ ' / '.join('%+.0f'%v for v in self.engine.data['wheels'])+
                ' | 到站39：%d | 作业43：%d'%tuple(self.engine.data['counts'][:2]))
        except Exception as error:
            self.timer.stop();self.host.log('离线仿真停止：'+str(error))
            self.controls.outputs.setText('仿真停止：'+str(error))

    def close(self):
        self.run_flag=False;self.timer.stop();self.engine.close()


class RouteMap(W.QWidget):
    def __init__(self):
        super().__init__();self.setMinimumSize(430,260);self.routes=[];self.rects=[];self.pose=[0,0,0];self.conflict=False;self.trail=deque(maxlen=1200)
    def update_state(self,engine):
        self.routes=engine.data['routes'];self.rects=engine.data['rects'];self.pose=engine.data['pose']
        self.departures=engine.data['departures']
        # 示意颜色依据当前位置，不能把保留的历史告警画成当前越界。
        x,y=self.pose[:2];outer=self.rects[0];tolerance=engine.get('field_edge_tolerance_mm')
        self.conflict=bool(outer[4]) and not (outer[0]-tolerance<=x<=outer[1]+tolerance and outer[2]-tolerance<=y<=outer[3]+tolerance)
        self.conflict=self.conflict or any(r[4] and r[0]+.01<x<r[1]-.01 and r[2]+.01<y<r[3]-.01 for r in self.rects[1:])
        self.trail.append(self.pose[:2]);self.update()
    def paintEvent(self,event):
        painter=QtGui.QPainter(self);painter.fillRect(self.rect(),QtGui.QColor('#fafafa'))
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        margin=38;size=min(self.width()-2*margin,self.height()-2*margin);scale=size/2500
        left=(self.width()-size)/2
        def point(x,y):return QtCore.QPointF(left+(y+50)*scale,self.height()-margin-(-x+50)*scale)
        painter.setPen(QtGui.QPen(QtGui.QColor('#dddddd'),1))
        for n in range(0,2500,500):
            painter.drawLine(point(-n,0),point(-n,2400));painter.drawLine(point(0,n),point(-2400,n))
        painter.setPen(QtGui.QColor('#444444'));painter.drawText(10,22,'场地坐标：XY已反号，扫码点X=-1100（mm）')
        # 画的就是板上中心安全线，不按车身再次扩边。
        for index,rect in enumerate(self.rects):
            if not rect[4]:continue
            shape=QtCore.QRectF(point(rect[0],rect[2]),point(rect[1],rect[3])).normalized()
            painter.setPen(QtGui.QPen(QtGui.QColor('#4b686f' if index==0 else '#bc8f24'),2))
            painter.setBrush(QtCore.Qt.NoBrush if index==0 else QtGui.QColor(243,208,94,75))
            painter.drawRect(shape)
            if index:painter.drawText(shape.center(),'禁区%d'%index)
        painter.setBrush(QtCore.Qt.NoBrush)
        painter.drawText(10,self.height()-8,'外框/禁区为中心安全线；车身方框仅示意')
        groups=[]
        for i,route in enumerate(self.routes):
            p=point(route[0],route[1]);painter.drawEllipse(p,3,3)
            found=next((g for g in groups if abs(g[0]-route[0])+abs(g[1]-route[1])<60),None)
            if found:found[2].append(str(i+1))
            else:groups.append([route[0],route[1],[str(i+1)]])
        for x,y,labels in groups:painter.drawText(point(x,y)+QtCore.QPointF(5,-4),'/'.join(labels))
        for index,departure in enumerate(getattr(self,'departures',[]),1):
            if departure[4]:
                painter.setPen(QtGui.QColor('#225ca8'))
                p=point(departure[0],departure[1]);painter.drawEllipse(p,4,4)
                painter.drawText(p+QtCore.QPointF(5,13),'原料出发%d'%index)
        painter.setPen(QtGui.QPen(QtGui.QColor('#198575'),2))
        for a,b in zip(list(self.trail),list(self.trail)[1:]):painter.drawLine(point(*a),point(*b))
        painter.save();painter.translate(point(*self.pose[:2]));painter.rotate(-self.pose[2])
        painter.setPen(QtGui.QPen(QtGui.QColor('#b62d23' if self.conflict else '#225ca8'),2))
        painter.setBrush(QtGui.QColor('#f6c9c3' if self.conflict else '#d7e6f8'))
        painter.drawRect(QtCore.QRectF(-150*scale,-150*scale,300*scale,300*scale))
        painter.drawLine(QtCore.QPointF(0,0),QtCore.QPointF(0,-210*scale));painter.restore()


class SimulationControls(W.QWidget):
    def __init__(self,host,workspace):
        super().__init__();self.host=host;self.workspace=workspace;self.link=None;self.loader=None;self.replay=None;self.peer_key=None
        layout=W.QVBoxLayout(self)
        note=W.QLabel('离线仿真：运行实际固件的任务、跑点、视觉解析、四状态机和四轮速度计算。\n'
            '视觉任务参照task_manager_node_tested：只收到39才正常到站、收到43才换件；图像检测仍是理想输入。')
        note.setWordWrap(True);layout.addWidget(note)
        bar=W.QHBoxLayout()
        for text,callback in [('从所选站逐点试跑',workspace.start_points),('下一跑点',workspace.next_point),
                              ('模拟视觉全流程',workspace.start_full_flow),('停止H',lambda:host.send('H'))]:
            button=W.QPushButton(text);button.clicked.connect(callback);bar.addWidget(button)
        layout.addLayout(bar)
        row=W.QHBoxLayout();row.addWidget(W.QLabel('仿真速度'))
        self.speed=W.QComboBox()
        for value in (1,5,10,20):self.speed.addItem('%d倍'%value,value)
        self.speed.setCurrentIndex(2);row.addWidget(self.speed)
        self.flow=W.QCheckBox('参照视觉任务自动切站');self.flow.setChecked(True)
        self.flow.toggled.connect(self.change_flow);row.addWidget(self.flow)
        row.addStretch(1);layout.addLayout(row)
        self.outputs=W.QLabel('点顶部“离线仿真”进入；无需串口和车辆。');self.outputs.setWordWrap(True);layout.addWidget(self.outputs)
        faults=W.QGroupBox('故障复现：取消勾选，观察“为什么不动”；勾回来后观察恢复')
        fault_bar=W.QHBoxLayout(faults)
        self.checks=[]
        for index,title in enumerate(['定位有数据','视觉有坐标','料盘会到位','升降会到位','底盘有位移']):
            check=W.QCheckBox(title);check.setChecked(True)
            check.toggled.connect(lambda value,i=index:self.fault(i,value));fault_bar.addWidget(check);self.checks.append(check)
        layout.addWidget(faults)
        peer_bar=W.QHBoxLayout()
        self.peer_checks=[]
        for flag,text in [(8,'当前目标色可见'),(7,'视觉能收到39/43'),(10,'复现视觉30秒超时继续')]:
            check=W.QCheckBox(text);check.setChecked(True)
            if flag==7:check.setToolTip('恢复链路不会补发已丢的43；可手动补发对应响应，或重新启动全流程使两端进度一致。')
            check.toggled.connect(lambda value,i=flag:self.fault(i,value));peer_bar.addWidget(check)
            self.peer_checks.append((flag,check))
        layout.addLayout(peer_bar)
        self.peer_status=W.QLabel('视觉任务模型：进入仿真后显示站序、任务色、地面环和车载槽。')
        self.peer_status.setWordWrap(True);layout.addWidget(self.peer_status)
        preset_bar=W.QHBoxLayout()
        self.preset=W.QComboBox();self.preset.addItems(['9月1日原路线（实车默认，含待校准冲突）','规则中心线示例（验证完整协议流程）'])
        preset_bar.addWidget(self.preset,1)
        button=W.QPushButton('只载入仿真');button.clicked.connect(self.load_preset);preset_bar.addWidget(button)
        button=W.QPushButton('回放vision.csv');button.clicked.connect(self.load_replay);preset_bar.addWidget(button)
        button=W.QPushButton('恢复任务模型');button.clicked.connect(self.stop_replay);preset_bar.addWidget(button)
        layout.addLayout(preset_bar)
        self.map=RouteMap();layout.addWidget(self.map,1)
        inject=W.QHBoxLayout()
        self.slot=W.QComboBox();self.slot.addItems(['自动视觉槽号正常','强制发槽1','强制发槽2','强制发槽3'])
        self.slot.currentIndexChanged.connect(lambda v:self.fault(6,v));inject.addWidget(self.slot)
        button=W.QPushButton('注入原料区搜索 +X 50mm')
        button.clicked.connect(lambda:self.inject_search());inject.addWidget(button)
        layout.addLayout(inject)
        self.offline_button=W.QPushButton('离线仿真（无需接车）')
        self.offline_button.clicked.connect(self.enter)
        host.centralWidget().layout().itemAt(0).layout().insertWidget(7,self.offline_button)
        self.original_toggle=host.toggle
        host.btn_conn.clicked.disconnect();host.btn_conn.clicked.connect(self.connection_button)
        app=W.QApplication.instance();app.aboutToQuit.connect(self.cleanup)

    def change_flow(self,value):
        self.fault(5,value)
        if value and self.replay:
            self.replay=None
            self.fault(1,int(self.checks[1].isChecked()))

    def show_peer(self,engine):
        if self.replay:
            self.peer_status.setText('视觉数据回放：%d/%d帧；%s；回放不会随虚拟车位姿重新识别图像。' %
                (self.replay.index,len(self.replay.rows),'已结束' if self.replay.finished else '按原接收时间发送'))
            return
        state,station,kind,index,slot,color,ring,timeouts,seen39,seen43,window=engine.data['peer']
        phases={0:'等全流程启动',1:'已发21，等39到站',2:'持续发目标，等43换件',3:'视觉全程结束'}
        phase=phases.get(state,str(state))
        if kind==1 and not window:phase='等当前任务色进入可抓窗口，不发送旧坐标'
        text='视觉侧：站%d | %s | 颜色%d / 地面环%d / 车载槽%d | 收39=%d / 收43=%d' % (
            station,phase,color,ring,slot,seen39,seen43)
        if timeouts:text+=' | 风险：已有%d次未收到39却按视觉源码超时继续'%timeouts
        self.peer_status.setText(text)
        key=(state,station,kind,index,timeouts,window)
        if key!=self.peer_key:self.host.log(text);self.peer_key=key

    def load_preset(self):
        if not self.link:return
        if any(self.link.engine.get(n) for n in ('mis_nav_running','act_kind','base_rel_active')):
            self.host.log('请先停止H，再加载仿真预置。');return
        filename=('september_route.json','center_lines_initial.json')[self.preset.currentIndex()]
        config=json.loads((Path(__file__).resolve().parent/filename).read_text(encoding='utf-8'))
        # 仅停住仿真，防止等待视觉时应用预置又被新帧启动；不会操作实车。
        self.link.engine.set('mis_stop',1);self.link.engine.tick(.005)
        self.link.engine.apply_route(config);self.link.engine.sim_pose(0,0,0)
        self.map.trail.clear();self.host.setup_panel.read_all()
        issues=check_route(config)
        self.host.log('已停住并加载到仿真，未改实车源码；请重新启动：'+filename)
        for issue in issues:self.host.log('路线预检：'+issue['text'])

    def load_replay(self):
        if not self.link:return
        filename,_=W.QFileDialog.getOpenFileName(self,'选择实车视觉记录vision.csv','','CSV (*.csv)')
        if not filename:return
        try:
            replay=VisionReplay(filename)
            self.flow.setChecked(False);self.link.engine.sim_fault(1,0)
            self.replay=replay
            self.host.log('只回放坐标和协议，不证明视觉闭环到位：'+filename)
        except (ValueError,KeyError,OSError) as error:self.host.log('回放载入失败：'+str(error))

    def stop_replay(self):
        if not self.link:return
        self.replay=None;self.link.engine.sim_fault(1,int(self.checks[1].isChecked()))
        self.flow.setChecked(True);self.link.engine.sim_fault(5,1)
        self.host.log('已恢复视觉任务模型；从运行页重新启动全流程。')

    def fault(self,index,value):
        if self.link:self.link.engine.sim_fault(index,int(value))

    def inject_search(self):
        if self.link:self.link.engine.sim_frame(0x22,50,0,0,0)

    def enter(self):
        if self.host.link is not None:
            self.host.log('请先断开当前连接，再进入离线仿真。');return
        if self.loader and self.loader.isRunning():return
        self.offline_button.setText('正在加载仿真…');self.offline_button.setEnabled(False)
        self.host.btn_conn.setEnabled(False)
        self.loader=Loader();self.loader.ready.connect(self.loaded);self.loader.failed.connect(self.failed);self.loader.start()

    def failed(self,error):
        self.host.log('仿真载入失败：'+error);self.outputs.setText('仿真载入失败：'+error)
        self.offline_button.setText('离线仿真（无需接车）');self.offline_button.setEnabled(True);self.host.btn_conn.setEnabled(True)

    def loaded(self,engine):
        host=self.host
        if host.link is not None:engine.close();self.failed('当前连接已改变');return
        host.simulation_mode=True;host.handshake_generation+=1
        host.mission_values.clear();host.value_times.clear();host.poll_pending=None
        host.table=engine.metadata.copy();host.ser=SimSerial();host.quiet=False
        self.link=SimLink(host,engine,self);host.link=self.link
        host.fill_params();host.observe_panel.start_session(log_directory() / 'simulation' / 'diagnostics')
        host.btn_conn.setText('退出仿真');host.btn_conn.setEnabled(True)
        host.lbl.setText('离线仿真 · 实际C控制代码 · 无实车连接')
        host.setWindowTitle('AGV · 离线仿真（没有连接真实车辆）')
        host.cmb_port.setEnabled(False);host.cmb_baud.setEnabled(False)
        for index,check in enumerate(self.checks):engine.sim_fault(index,int(check.isChecked()))
        for flag,check in self.peer_checks:engine.sim_fault(flag,int(check.isChecked()))
        engine.sim_fault(5,int(self.flow.isChecked()));engine.sim_fault(6,self.slot.currentIndex())
        self.offline_button.setText('已进入离线仿真')
        for button in host.findChildren(W.QPushButton):
            if '写回源码' in button.text():button.setEnabled(False)
        host.setup_panel.read_all()
        host.log('已进入离线仿真；路线表、速度和启动按钮均操作仿真进程，不发送串口。')

    def connection_button(self):
        if not getattr(self.host,'simulation_mode',False):return self.original_toggle()
        self.leave()

    def leave(self):
        host=self.host
        if host.setup_panel.operation_busy:host.setup_panel.fail('退出离线仿真')
        if self.link:self.link.close()
        self.link=None;host.link=None;host.ser=None;host.simulation_mode=False
        host.parameters_loaded=False;host.mission_values.clear();host.value_times.clear()
        host.setup_panel.complete_snapshot=False;host.observe_panel.close_files();self.workspace.close_trace()
        host.handshake_generation+=1;host.observe_generation+=1
        host.btn_conn.setText('连接');host.cmb_port.setEnabled(True);host.cmb_baud.setEnabled(True)
        host.lbl.setText('未连接');host.setWindowTitle('AGV · 跑点与视觉全流程')
        self.offline_button.setText('离线仿真（无需接车）');self.offline_button.setEnabled(True)
        for button in host.findChildren(W.QPushButton):
            if '写回源码' in button.text():button.setEnabled(True)
        host.update_live_labels()

    def cleanup(self):
        if self.link:self.link.close();self.link=None
