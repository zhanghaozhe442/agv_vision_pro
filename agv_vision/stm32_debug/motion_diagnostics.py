"""把任务入口、互斥和等待条件翻译成现场可操作的提示。"""
import time
import csv
from pathlib import Path
from datetime import datetime
from PyQt5 import QtGui
from failure_notes import help_text
from PyQt5 import QtCore, QtWidgets as W
from agv_observe_panel import reason_text


def diagnose(host):
    d=host.mission_values
    if not host.link:return '未连接：可直接点顶部“离线仿真”，无需接车。', []
    if not host.parameters_loaded:return '参数表尚未加载完成，请等待连接初始化。', []
    if time.monotonic()-host.value_times.get('mis_phase',0)>1:
        return '状态回传已中断；当前显示的是最后值。', [('状态数据','超过1秒未回传','先恢复连接，再判断启动条件')]
    n=lambda key:int(d.get(key,0))
    rows=[('任务阶段',str(n('mis_phase'))+'（0等区域/1跑点/2视觉/3结束/4停止）','运行页选择明确的启动入口'),
          ('停止状态',str(n('mis_stop')),'停止后点“从所选站…”重新启动'),
          ('机构占用','动作%d，步骤%d'%(n('act_kind'),n('act_step')),'动作收尾结束后才允许跑下一站'),
          ('底盘单测占用',str(n('base_rel_active')),'相对移动和任务导航不能同时执行'),
          ('定位新鲜度','%d ms'%n('mis_loc_age_ms'),'跑点/搜索要求定位帧龄不超过500ms'),
          ('导航放行','运行%d / 下一点请求%d'%(n('mis_nav_running'),n('mis_next')),'逐点模式每到一点都要点“下一跑点”'),
          ('当前点配置','点%d / 导航故障%d'%(n('mis_nav_point'),n('nav_fault')),'核对目标XYZ、轴顺序和目标启用'),
          ('视觉入口','导航跳过视觉%d / 允许动作%d'%(n('mis_skip_vision'),n('mis_allowed')),'独立三件入口仍可用；放置等31，其余等33'),
          ('视觉槽号','本件%d / 最新%d'%(n('act_slot'),n('mis_rx_slot')),'槽号是车载槽；本件逼近期间需要相同ID'),
          ('场地限制','开启%d / 故障%d'%(n('field_guard_enabled'),n('field_fault')),'按中心安全线检查；命中编号1外框、2~5四禁区')]
    if n('mis_stop') or n('mis_phase')==4:return 'H停车正在生效；点“从所选站…”才能重新启动。',rows
    if n('base_rel_active'):return '底盘相对移动正在占用控制；结束前其他启动入口被拒绝。',rows
    if n('mis_wait')==12:return '定位超过500ms未更新，底盘已停车；先恢复定位数据。',rows
    fault=n('nav_fault')
    if fault:return {1:'当前目标未启用：到“路线改表”核对勾选并应用本行。',
        2:'地图未就绪：在路线改表核对外框和四禁区是否启用。',
        3:'当前路径越过安全线%d；检查目标位置及先X/先Y顺序。'%n('field_hit')+'',4:'跑点参数无效，请检查有限数值、速度和轴顺序。'}.get(fault,'导航故障%d'%fault),rows
    if n('field_guard_enabled') and n('field_warn_only') and (n('nav_conflict') or n('field_limit')==3):
        return '路径或当前位置与安全线冲突；当前是仅提示模式，继续执行跑点。',rows
    if n('field_guard_enabled') and n('field_limit')==2:
        return '向安全线%d外移动的方向已被拦截；可用相对移动向安全范围内退回。'%n('field_hit'),rows
    if n('act_kind'):
        if n('act_wait'):
            return '已到取料/回盘步骤，等待料盘到位；初始逼近已不受选槽等待阻挡。',rows
        if n('hold_case') and n('act_step')==n('hold_case'):
            return '命中了人工冻结步骤；将hold_case设为0后继续。',rows
        if n('act_kind')==1 and n('act_step')==2:
            state=n('servo_dbg_state')
            reason={1:'没有收到0x33坐标',2:'抓取固定0度航向还未到位',
                3:'位置已对准，等待足够的新视觉帧',4:'最新坐标槽号与本件锁定槽号不符',5:'视觉坐标已超过500ms'}
            if state in reason:return reason[state]+'；本件槽号%d。'%n('act_slot'),rows
        observer=host.observe_panel
        if observer.latest and time.monotonic()-observer.received_at<1:
            mask=observer.latest['reason']
            if mask:return '当前状态机在等待：'+reason_text(mask)+'。',rows
        return '状态机正在执行；只有逼近步骤驱动底盘，其余步骤等待机构。',rows
    wait=n('mis_wait')
    if wait==14:return '视觉小步搜索正在执行，暂不启动抓取。',rows
    if n('mis_phase')==1:
        if not n('mis_nav_running'):return '正在等你放行下一跑点：点“② 下一跑点”。',rows
        wheels=[d.get('agv_w%d_t'%i) for i in range(4)]
        if all(v is not None for v in wheels) and max(abs(v) for v in wheels)>1:
            return '四轮已有目标转速输出；若实车不动，继续核对轮速反馈和底盘驱动。',rows
        return '导航已启动，正在计算当前位置与目标；核对目标是否与当前位置重合。',rows
    if n('mis_phase')==0:return '等待启动，或等待视觉发送扫码区0x21区域请求。',rows
    if n('mis_phase')==3:return '本次路线已结束；要重跑请重新选择开始站。',rows
    if wait==7:return '本站已完成，等待视觉请求下一站；此时无需继续发目标坐标。',rows
    if wait==8:return '视觉槽号不是有效的1～3；检查当前接收ID。',rows
    if wait==9:return '这个槽已完成过，本帧被去重；等待下一件的新槽号。',rows
    if wait==5:return '视觉坐标已过期；恢复连续发送当前目标。',rows
    if wait==16:return '启动被固件拒绝；展开检查占用、允许动作、槽号和场地限制。',rows
    code='0x31' if n('mis_allowed')==2 else '0x33'
    return '等待新的%s坐标与车载槽号；尚未启动状态机。'%code,rows


class MotionDiagnostics(W.QWidget):
    def __init__(self,host):
        super().__init__();self.host=host
        layout=W.QVBoxLayout(self);layout.setContentsMargins(0,0,0,0)
        self.summary=W.QLabel('未连接也可以使用离线仿真。');self.summary.setWordWrap(True)
        self.summary.setStyleSheet('font-size:16px;font-weight:bold;color:#9b4800')
        layout.addWidget(self.summary)
        button=W.QPushButton('展开“为什么不动”条件检查');button.setCheckable(True)
        layout.addWidget(button)
        self.advice=W.QLabel('');self.advice.setWordWrap(True);layout.addWidget(self.advice)
        self.journal_file=None;self.journal_writer=None;self.journal_directory=None;self.journal_key=None
        self.last_snapshot=None
        self.journal_button=W.QPushButton('打开本次卡点与恢复记录');self.journal_button.clicked.connect(self.open_journal)
        layout.addWidget(self.journal_button)
        self.details=W.QTreeWidget();self.details.setHeaderLabels(['检查项','当前值','处理方法'])
        self.details.setMaximumHeight(200);self.details.hide();layout.addWidget(self.details)
        self.details.setColumnWidth(0,130);self.details.setColumnWidth(1,240)
        button.toggled.connect(self.details.setVisible)
        self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(200)

    def tick(self):
        text,rows=diagnose(self.host);self.summary.setText('为什么不动 / 当前在做什么：'+text)
        self.advice.setText('核查说明：'+help_text(self.host))
        self.record_change(text)
        if self.details.isVisible():
            self.details.clear()
            for row in rows:self.details.addTopLevelItem(W.QTreeWidgetItem(row))

    def close_journal(self):
        if self.journal_file:self.journal_file.close()
        self.journal_file=self.journal_writer=None;self.journal_key=None

    def open_journal(self):
        if self.journal_directory:
            QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(self.journal_directory)))

    def record_change(self,text):
        observer=self.host.observe_panel
        fresh=time.monotonic()-self.host.value_times.get('mis_phase',0)<=1
        if not self.host.link or not observer.record.isChecked() or not fresh:
            self.close_journal();return
        directory=observer.directory
        if directory is None:return
        if directory!=self.journal_directory:
            self.close_journal();self.journal_directory=Path(directory)
            self.journal_button.setToolTip(str(self.journal_directory/'blockers.csv'))
        fields=['mis_station','mis_phase','mis_wait','mis_nav_point','nav_fault','field_fault','field_hit','field_limit','nav_conflict','nav_conflict_hit',
                'act_kind','act_step','act_slot','act_wait','mis_rx_code','mis_rx_slot','mis_rx_x','mis_rx_y','mis_rx_yaw',
                'loc_x','loc_y','loc_yaw','gyro_yaw','mis_loc_age_ms','mis_vision_age_ms',
                'field_warn_only','field_guard_enabled','nav_stage','nav_axis','nav_command_x','nav_command_y','nav_command_yaw']
        d=self.host.mission_values
        state=observer.latest or {}
        waiting=int(state.get('wait_ms',0))>=3000 and bool(state.get('reason',0))
        key=tuple(d.get(n) for n in fields[:14])+tuple(d.get(n) for n in
            ('field_warn_only','field_guard_enabled','nav_stage','nav_axis'))+(state.get('reason'),waiting,)
        if key==self.journal_key:return
        try:
            if self.journal_file is None:
                path=self.journal_directory/'blockers.csv';is_new=not path.exists() or path.stat().st_size==0
                self.journal_file=path.open('a',encoding='utf-8-sig',newline='')
                self.journal_writer=csv.writer(self.journal_file)
                if is_new:self.journal_writer.writerow(['pc_time','event','description','check_note','wait_ms','reason_mask']+fields)
            event='同一等待已超过3秒' if waiting else '状态或恢复变化'
            self.journal_writer.writerow([datetime.now().astimezone().isoformat(timespec='milliseconds'),event,
                text,help_text(self.host),state.get('wait_ms',''),state.get('reason','')]+[d.get(n,'') for n in fields])
            self.journal_file.flush();self.journal_key=key
        except OSError as error:
            self.close_journal();self.host.log('卡点记录失败：'+str(error))

    def closeEvent(self,event):
        self.close_journal();super().closeEvent(event)
