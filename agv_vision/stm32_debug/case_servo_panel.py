"""所选Case实际使用的舵机角度与等待参数。"""
import math
import time
from PyQt5 import QtWidgets as W


def case_parameters(kind, step):
    if kind in (1, 4):
        prefix = 'grab' if kind == 1 else 'back'
        release = 11 if kind == 1 else 12
        if step < 5:
            claw = (prefix + '_claw_open', 'Case1准备张爪')
        elif step < release:
            claw = (prefix + '_claw_close', 'Case5两机构到位后闭爪')
        else:
            claw = (prefix + '_claw_release', f'Case{release}回盘放料')
        gimbal = (prefix + '_place_gim', 'Case8转向料盘') if 8 <= step <= 13 else (prefix + '_home_gim', 'Case14回正对方向')
    else:
        prefix = 'place' if kind == 2 else 'stack'
        if step < 3:
            claw = None
        elif step < 5:
            claw = (prefix + '_claw_open', 'Case3准备张爪')
        elif step < 9:
            claw = (prefix + '_claw_close', 'Case5伸缩及升降到位后闭爪')
        else:
            claw = (prefix + '_claw_release', 'Case9伸缩及升降连续到位后放料')
        gimbal = (prefix + '_pick_gim', 'Case3转向料盘') if 3 <= step <= 6 else (prefix + '_place_gim', 'Case7转向放料方向')
    return claw, gimbal


def case_gimbal_wait(kind, step):
    return 'grab_gimbal_wait_ms' if kind == 1 and step == 9 else None


def grab_close_status(values, fresh):
    if not fresh:
        return '闭爪核查：状态未收到或已过期，请连接后看新数据。'
    if int(values.get('act_kind', 0)) != 1:
        return '闭爪核查：当前不是抓取状态机。'
    step = int(values.get('act_step', 0))
    if values.get('hold_case') == step and step:
        return '闭爪核查：当前Case已人工冻结，需点“继续”才执行本步。'
    if step in (3, 4, 5):
        waits = []
        limit = values.get('dbg_err', math.nan)
        for axis, title in [('ext', '伸缩'), ('lift', '升降')]:
            err = abs(values.get(axis + '.Now_Angle', math.nan) - values.get(axis + '.Out_Angle', math.nan))
            if not math.isfinite(err) or not math.isfinite(limit):
                waits.append(title + '到位数据未读取')
            elif err >= limit:
                waits.append('%s误差%.2f ≥ 容差%.2f转子度' % (title, err, limit))
        if waits:
            return '尚未闭爪：' + '、'.join(waits) + '。Case4等两机构到位，Case5下发闭合角。'
        return 'Case5下发闭合角。Case6等夹爪软件角进入到位范围。'
    if 6 <= step <= 10:
        return '已下发闭爪：目标%.2f°，软件命令角%.2f°。Case7等旧版50ms后收机构，软件角不是实物反馈。' % (values.get('claw_tar', math.nan), values.get('claw_servo.Servo_angle', math.nan))
    if step >= 11:
        return '当前为放料或收尾。Case11张释放角，Case14云台回正对方向。'
    return '当前为准备张爪或视觉逼近，随后Case5闭爪。'


class CaseServoPanel(W.QWidget):
    def __init__(self, workspace):
        super().__init__()
        self.workspace = workspace
        self.current = None
        layout = W.QVBoxLayout(self)
        self.title = W.QLabel('选择左侧Case，直接修改它实际使用的舵机角度。')
        self.title.setWordWrap(True)
        self.title.setStyleSheet('font-size:16px;font-weight:bold')
        layout.addWidget(self.title)
        note = W.QLabel('修改后点“应用并回读”；已下发目标需暂停后单测。料盘槽角四动作共用。')
        note.setToolTip('等待步沿用上游目标，不新增动作。已停在等待步时先暂停当前Case，再展开下方单测；调好后继续。')
        note.setWordWrap(True)
        self.title.setToolTip(note.text()+"\n"+note.toolTip())
        layout.addWidget(note)
        note.hide()
        self.area = workspace.area()
        layout.addWidget(self.area, 1)
        test = W.QGroupBox('直接单测舵机绝对角（复用已有点动保护）')
        self.test_group = test
        test.setCheckable(True)
        test.setChecked(False)
        content = W.QWidget()
        test_layout = W.QVBoxLayout(test)
        test_layout.addWidget(content)
        test.toggled.connect(content.setVisible)
        test.toggled.connect(lambda expanded: test.setMaximumHeight(16777215 if expanded else 32))
        test.setMaximumHeight(32)
        content.setVisible(False)
        row = W.QGridLayout(content)
        self.test_angles = {}
        for index, (name, code, limit) in enumerate([('云台', 'G', 270), ('夹爪', 'C', 180), ('料盘', 'T', 270)]):
            edit = W.QDoubleSpinBox()
            edit.setRange(0, limit)
            edit.setDecimals(2)
            edit.setSuffix(' °')
            self.test_angles[code] = edit
            row.addWidget(W.QLabel(name), index, 0)
            row.addWidget(edit, index, 1)
            button = W.QPushButton('单测填写角度')
            button.clicked.connect(lambda _, c=code, e=edit: workspace.guarded_command('A%s %.6f' % (c, e.value())))
            row.addWidget(button, index, 2)
        layout.addWidget(test)

    def render(self, kind, step):
        self.current = kind, step
        claw, gimbal = case_parameters(kind, step)
        groups, notes = [], []
        for title, entry in [('夹爪', claw), ('云台', gimbal)]:
            if entry:
                name, detail = entry
                groups.append((title+'角度：'+detail, [name] + ([case_gimbal_wait(kind, step)] if title=='云台' and case_gimbal_wait(kind, step) else [])))
            else: notes.append(title+'：本步没有下发新角度，保持当前目标')
        groups.append(('料盘槽角（各Case按本轮视觉ID使用；四动作共用）', ['tray_id1_deg','tray_id2_deg','tray_id3_deg']))
        if kind in (1,4) and step in (7,13):
            groups.insert(0, ('旧版闭爪后 / 放料释放等待', ['claw_open_delay_ms']))
        elif kind in (2,3) and step==9:
            groups.insert(0, ('机构连续到位后放料等待', ['stack_open_delay_ms']))
        self.workspace.fill_groups(self.area, groups)
        self.title.setText('Case%d：对应舵机角度可直接改\n%s' % (step, '；'.join(notes)))

