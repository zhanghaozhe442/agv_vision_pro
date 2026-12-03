"""现场路线表格编辑：本地草稿、单行应用、板端确认回读。"""
import copy
import math
from collections import deque
from PyQt5 import QtCore, QtGui, QtWidgets as W

SETTINGS = [
    ('field_body_length_mm', '整车长', 'mm', '旧文件兼容字段，新保护不读取'),
    ('field_body_width_mm', '整车宽', 'mm', '收拢后的最大外廓'),
    ('field_margin_mm', '禁区余量', 'mm', '当前禁区限制关闭'),
    ('field_edge_margin_mm', '外边界余量', 'mm', '当前外边界限制关闭'),
    ('field_lookahead_s', '运动前瞻', 's', '靠近中心安全线时提前减速；默认0.3秒'),
    ('field_reverse_x', 'X反向', '0/1', '改动会停车，并使旧采点失效，必须重新采集'),
    ('field_reverse_y', 'Y反向', '0/1', '改动会停车，并使旧采点失效，必须重新采集'),
    ('field_edge_tolerance_mm', '外边界容差', 'mm', '范围0~10mm，仅吸收外框定位噪声，不放宽禁区'),
]


class RouteTableEditor(W.QWidget):
    def __init__(self, panel, point_labels, rect_labels):
        super().__init__(panel)
        self.panel = panel
        self.point_labels, self.rect_labels = point_labels, rect_labels
        self.baseline_points = [None] * 13
        self.baseline_rects = [None] * 5
        self.baseline_departures = [None] * 2
        self.baseline_settings = {}
        self.invalid = {}
        self.rendering = False
        self.tabs = W.QTabWidget()
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.tabs)
        self.points = self.make_table(13, ['跑点', 'X mm', 'Y mm', 'yaw°', '轴顺序',
            '转向起X', '转向起Y', '转向完X', '转向完Y', '目标启用', '转向起启用', '转向完启用', '应用状态'])
        self.rects = self.make_table(5, ['中心安全线（已含车体安全余量）', 'X最小', 'X最大', 'Y最小', 'Y最大', '启用记录', '应用状态'])
        self.settings = self.make_table(len(SETTINGS), ['参数', '数值', '单位', '说明', '应用状态'])
        for table, title in [(self.points, '13个跑点（直接改表）'), (self.rects, '外框 / 四禁区'), (self.settings, '保护参数')]:
            self.tabs.addTab(table, title)
        # 仅显示每点XY/yaw、轴顺序和启用。旧协议占位列不再供用户配置。
        for column in (5,6,7,8,10,11):self.points.hideColumn(column)
        for row in (0,1,2,3,5,6):self.settings.hideRow(row)

        self.points.itemChanged.connect(lambda item: self.changed('point', item))
        self.rects.itemChanged.connect(lambda item: self.changed('rect', item))
        self.settings.itemChanged.connect(lambda item: self.changed('setting', item))

    @staticmethod
    def make_table(rows, labels):
        table = W.QTableWidget(rows, len(labels))
        table.setHorizontalHeaderLabels(labels)
        table.setEditTriggers(W.QAbstractItemView.DoubleClicked | W.QAbstractItemView.EditKeyPressed | W.QAbstractItemView.AnyKeyPressed)
        table.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        table.setSelectionMode(W.QAbstractItemView.SingleSelection)
        table.verticalHeader().setDefaultSectionSize(29)
        table.horizontalHeader().setStretchLastSection(True)
        return table

    @staticmethod
    def number(item):
        value = float(item.text())
        if not math.isfinite(value) or abs(value) > 50000:
            raise ValueError('请输入有限数值，范围-50000~50000')
        return value

    @staticmethod
    def fields(point):
        return {name: point[name] for name in ('target', 'order', 'ready')}

    def dirty(self, kind, row):
        if any(key[:2] == (kind, row) for key in self.invalid): return True
        if kind == 'point':
            baseline = self.baseline_points[row]
            return baseline is None or self.fields(self.panel.config['points'][row]) != self.fields(baseline)
        if kind == 'departure':
            return self.baseline_departures[row] != self.panel.config['departures'][row]
        if kind == 'rect':
            b = self.panel.config['rectangles'][row]
            return self.baseline_rects[row] != dict(bounds=b['bounds'], ready=b['ready'])
        name = SETTINGS[row][0]
        return self.baseline_settings.get(name) != self.panel.config['settings'][name]

    def item(self, table, row, col, value, editable=True, checked=None):
        kind = 'point' if table is self.points else 'rect' if table is self.rects else 'setting'
        text = self.invalid.get((kind, row, col), str(value))
        item = W.QTableWidgetItem(text)
        flags = QtCore.Qt.ItemIsSelectable | QtCore.Qt.ItemIsEnabled
        if checked is not None:
            flags |= QtCore.Qt.ItemIsUserCheckable
            item.setText('')
            item.setCheckState(QtCore.Qt.Checked if checked else QtCore.Qt.Unchecked)
        elif editable:
            flags |= QtCore.Qt.ItemIsEditable
        item.setFlags(flags)
        table.setItem(row, col, item)
        return item

    def refresh_points(self, only=None):
        self.rendering = True
        blocked = self.points.blockSignals(True)
        try:
            for row in range(13) if only is None else [only]:
                p = self.panel.config['points'][row]
                self.item(self.points, row, 0, self.point_labels[row], False).setToolTip(p.get('planning_note', ''))
                for col, value in enumerate(p['target'], 1): self.item(self.points, row, col, format(value, '.9g'))
                combo = W.QComboBox()
                combo.addItems(['先X后Y', '先Y后X'])
                combo.setCurrentIndex(p['order'])
                combo.currentIndexChanged.connect(lambda value, r=row: self.order_changed(r, value))
                self.points.setCellWidget(row, 4, combo)
                for col, value in enumerate(p['begin'] + p['end'], 5): self.item(self.points, row, col, format(value, '.9g'))
                for col, bit in zip((9, 10, 11), (1, 2, 4)): self.item(self.points, row, col, '', checked=bool(p['ready'] & bit))
                self.status('point', row)
            if only is None:
                self.points.resizeColumnsToContents()
                for col in (1, 2, 5, 6, 7, 8): self.points.setColumnWidth(col, max(85, self.points.columnWidth(col)))
        finally:
            self.points.blockSignals(blocked)
            self.rendering = False

    def refresh_aux(self):
        self.rendering = True
        try:
            for row, b in enumerate(self.panel.config['rectangles']):
                self.item(self.rects, row, 0, self.rect_labels[row], False)
                for col, value in enumerate(b['bounds'], 1): self.item(self.rects, row, col, format(value, '.9g'))
                self.item(self.rects, row, 5, '', checked=bool(b['ready']))
                self.status('rect', row)
            for row, (name, label, unit, note) in enumerate(SETTINGS):
                self.item(self.settings, row, 0, label, False).setToolTip(name)
                self.item(self.settings, row, 1, format(self.panel.config['settings'][name], '.9g'))
                self.item(self.settings, row, 2, unit, False)
                self.item(self.settings, row, 3, note, False)
                self.status('setting', row)
            self.rects.resizeColumnsToContents()
            self.settings.resizeColumnsToContents()
        finally:
            self.rendering = False

    def status(self, kind, row):
        table, col = {'point': (self.points, 12), 'rect': (self.rects, 6), 'setting': (self.settings, 4)}[kind]
        invalid = any(key[:2] == (kind, row) for key in self.invalid)
        dirty = self.dirty(kind, row)
        text = '输入错误，未应用' if invalid else '待应用' if dirty else '已应用 / 已回读'
        item = self.item(table, row, col, text, False)
        item.setForeground(QtGui.QBrush(QtGui.QColor('#b22' if invalid else '#a65' if dirty else '#067')))

    def changed(self, kind, item):
        if self.rendering: return
        row, col = item.row(), item.column()
        key = (kind, row, col)
        try:
            if kind == 'point' and col in (1, 2, 3):
                value = self.number(item)
                group = 'target' if col < 4 else 'begin' if col < 7 else 'end'
                index = col - (1 if group == 'target' else 5 if group == 'begin' else 7)
                p = self.panel.config['points'][row]
                p[group][index] = value
                bit, check_col = {'target': (1, 9), 'begin': (2, 10), 'end': (4, 11)}[group]
                p['ready'] |= bit
                self.rendering = True
                self.points.item(row, check_col).setCheckState(QtCore.Qt.Checked)
                self.rendering = False
            elif kind == 'point' and col == 9:
                p = self.panel.config['points'][row]
                bit = {9: 1, 10: 2, 11: 4}[col]
                p['ready'] = p['ready'] | bit if item.checkState() == QtCore.Qt.Checked else p['ready'] & ~bit
            elif kind == 'rect' and col in (1, 2, 3, 4):
                self.panel.config['rectangles'][row]['bounds'][col-1] = self.number(item)
            elif kind == 'rect' and col == 5:
                self.panel.config['rectangles'][row]['ready'] = int(item.checkState() == QtCore.Qt.Checked)
            elif kind == 'setting' and col == 1:
                value = self.number(item)
                name = SETTINGS[row][0]
                self.validate_setting(name, value)
                self.panel.config['settings'][name] = value
            else:
                return
            self.invalid.pop(key, None)
        except ValueError as error:
            self.invalid[key] = item.text()
            item.setToolTip(str(error))
        self.rendering = True
        self.status(kind, row)
        self.rendering = False
        if kind == 'point': self.panel.select_row()
        self.panel.config_progress.setText('表格修改是本地草稿；点“应用选中行到RAM”，收到回读确认后生效。')

    def order_changed(self, row, order):
        if self.rendering: return
        self.panel.config['points'][row]['order'] = order
        self.points.selectRow(row)
        self.rendering = True
        self.status('point', row)
        self.rendering = False
        self.panel.select_row()

    @staticmethod
    def validate_setting(name, value):
        if not math.isfinite(value) or not 0 <= value <= 1000: raise ValueError('参数范围0~1000')
        limits = {'field_body_length_mm': (1,1000), 'field_body_width_mm': (1,1000),
                  'field_margin_mm': (0,200), 'field_edge_margin_mm': (0,200),
                  'field_lookahead_s': (.05,2), 'field_edge_tolerance_mm': (0,10)}
        if name in limits and not limits[name][0] <= value <= limits[name][1]:
            raise ValueError('该参数范围%g~%g' % limits[name])
        if name in ('field_body_length_mm', 'field_body_width_mm', 'field_lookahead_s') and value <= 0:
            raise ValueError('尺寸和前瞻必须大于0')
        if name.startswith('field_reverse_') and value not in (0, 1): raise ValueError('反向只能填0或1')
        if name == 'field_edge_tolerance_mm' and value > 10: raise ValueError('容差范围0~10mm')

    def validate_row(self, kind, row):
        if any(key[:2] == (kind, row) for key in self.invalid): raise ValueError('当前行存在无效输入，请先修正')
        if kind == 'departure':
            point=self.panel.config['departures'][row]
            if not all(math.isfinite(v) for v in point['target']):raise ValueError('出发点坐标无效')
        if kind == 'setting': self.validate_setting(SETTINGS[row][0], self.panel.config['settings'][SETTINGS[row][0]])
        if kind == 'rect':
            b = self.panel.config['rectangles'][row]
            a = b['bounds']
            if b['ready'] and not (a[0] < a[1] and a[2] < a[3]): raise ValueError('启用的边界要求最小值小于最大值')

    def board_snapshot(self):
        self.invalid.clear()
        self.baseline_points = copy.deepcopy(self.panel.config['points'])
        self.baseline_departures = copy.deepcopy(self.panel.config['departures'])
        self.baseline_rects = [dict(bounds=list(b['bounds']), ready=b['ready']) for b in self.panel.config['rectangles']]
        self.baseline_settings = copy.deepcopy(self.panel.config['settings'])

    def group_readback(self, row, kind):
        baseline = self.baseline_points[row]
        if baseline is not None:
            p = self.panel.config['points'][row]
            name = ('target', 'begin', 'end')[kind]
            baseline[name] = copy.deepcopy(p[name])
            baseline['ready'], baseline['order'] = p['ready'], p['order']

    def editable(self, enabled):
        for table in (self.points, self.rects, self.settings): table.setEnabled(enabled)

    def apply_selected(self):
        departure = getattr(self.panel, "departure_editor", None)
        if departure is not None and self.tabs.currentWidget() is departure:
            departure.apply()
            return
        table = (self.points, self.rects, self.settings)[self.tabs.currentIndex()]
        kind = ('point', 'rect', 'setting')[self.tabs.currentIndex()]
        self.apply_jobs([(kind, max(0, table.currentRow()))])

    def apply_changes(self, full=False):
        jobs = [('setting', i) for i in range(len(SETTINGS))] + [('point', i) for i in range(13)] + [('departure', i) for i in range(2)] + [('rect', i) for i in range(5)]
        self.apply_jobs([job for job in jobs if full or self.dirty(*job)], close_guard=full)

    def apply_jobs(self, jobs, close_guard=False):
        p = self.panel
        if not p.complete_snapshot:
            p.host.log('请先连接等待自动读回，或加载路线JSON')
            return
        d = p.host.mission_values
        if any(int(d.get(name, 0)) for name in ('act_kind', 'mis_nav_running', 'base_rel_active')):
            p.host.log('当前正在运动，请等停车后再应用表格参数')
            return
        try:
            for job in jobs: self.validate_row(*job)
        except ValueError as error:
            p.host.log('未下发：' + str(error)); return
        if not jobs:
            p.host.log('没有待应用的改动'); return
        if not p.begin_operation(True): return
        draft = copy.deepcopy(p.config)
        work = deque(jobs)
        count = len(work)
        generation = p.generation
        def next_job():
            if generation != p.generation: return
            if not work:
                p.end_operation()
                p.config_progress.setText('已应用并回读确认 %d 行；可以直接试跑，无需重读整套。' % count)
                p.host.log('表格应用完成：%d行；未启动运动，未重置任务进度。' % count)
                return
            kind, row = work.popleft()
            p.config_progress.setText('应用表格：%d / %d 行' % (count-len(work), count))
            try:
                if kind == 'point': self.write_point(row, next_job, draft['points'][row])
                elif kind == 'departure': self.write_departure(row,next_job,draft['departures'][row])
                elif kind == 'rect': self.write_rect(row, next_job, draft['rectangles'][row])
                else: self.write_setting(row, next_job, draft['settings'][SETTINGS[row][0]])
            except (ValueError, KeyError) as error:
                p.fail(str(error))
        try:
            if close_guard:
                next_job()
            else:
                next_job()
        except (ValueError, KeyError) as error:
            p.fail(str(error))

    def write_point(self, row, done, requested=None):
        p=self.panel
        requested=copy.deepcopy(p.config['points'][row] if requested is None else requested)
        requested['begin']=[0,0];requested['end']=[0,0];requested['ready'] &= 1
        values=[('nav_edit_point',row+1),('nav_edit_kind',0),('nav_edit_order',requested['order']),
                ('nav_edit_ready',requested['ready']),('nav_edit_x',requested['target'][0]),
                ('nav_edit_y',requested['target'][1]),('nav_edit_yaw',requested['target'][2])]
        def finish():
            requested['ready']=int(p.cache['nav_edit_ready']) & 1
            p.config['points'][row]=requested
            self.baseline_points[row]=copy.deepcopy(requested)
            self.refresh_points(row);p.select_row();done()
        def received():
            requested['target']=[p.cache[n] for n in ('nav_edit_x','nav_edit_y','nav_edit_yaw')]
            requested['order']=int(p.cache['nav_edit_order'])
            if int(p.cache['nav_edit_ready']) != requested['ready']:
                p.edit('nav_edit',[('nav_edit_point',row+1),('nav_edit_ready',requested['ready'])],5,p.point_names(),finish)
            else:finish()
        p.edit('nav_edit',values,2,p.point_names(),received)

    def write_departure(self,row,done,requested=None):
        p=self.panel
        requested=copy.deepcopy(p.config['departures'][row] if requested is None else requested)
        target=requested['target']
        values=[('nav_edit_point',14+row),('nav_edit_kind',0),('nav_edit_order',requested['order']),
                ('nav_edit_x',target[0]),('nav_edit_y',target[1]),('nav_edit_yaw',target[2])]
        def finish():
            requested['ready']=int(p.cache['nav_edit_ready'])
            p.config['departures'][row]=requested
            self.baseline_departures[row]=copy.deepcopy(requested)
            if hasattr(p,'departure_editor'):p.departure_editor.refresh()
            done()
        def received():
            requested['target']=[p.cache[n] for n in ('nav_edit_x','nav_edit_y','nav_edit_yaw')]
            if int(p.cache['nav_edit_ready'])!=requested['ready']:
                p.edit('nav_edit',[('nav_edit_point',14+row),('nav_edit_ready',requested['ready'])],5,p.point_names(),finish)
            else:finish()
        p.edit('nav_edit',values,2,p.point_names(),received)

    def write_rect(self, row, done, requested=None):
        p = self.panel
        b = copy.deepcopy(p.config['rectangles'][row] if requested is None else requested)
        values = [('field_edit_index', row+1), ('field_edit_ready', b['ready'])] + list(zip(p.rect_names()[:4], b['bounds']))
        valid = b['bounds'][0] < b['bounds'][1] and b['bounds'][2] < b['bounds'][3]
        op = 2 if valid else 3
        def received():
            b['bounds'] = [p.cache[name] for name in p.rect_names()[:4]]
            b['ready'] = int(p.cache['field_edit_ready'])
            p.config['rectangles'][row] = b
            self.baseline_rects[row] = dict(bounds=list(b['bounds']), ready=b['ready'])
            self.refresh_aux(); p.select_rect(); done()
        if valid:
            p.edit('field_edit', values, op, p.rect_names(), received)
        else:
            p.edit('field_edit', [('field_edit_index', row+1)], 3, p.rect_names(),
                   lambda: p.edit('field_edit', [('field_edit_index', row+1)], 1, p.rect_names(), received))

    def write_setting(self, row, done, requested=None):
        p = self.panel
        name = SETTINGS[row][0]
        value = p.config['settings'][name] if requested is None else requested
        previous = self.baseline_settings.get(name)
        def received():
            actual = p.cache[name]
            p.config['settings'][name] = actual
            self.baseline_settings[name] = actual
            if name.startswith('field_reverse_') and previous is not None and previous != actual:
                for point in p.config['points']: point['ready'] = 0
                for rect in p.config['rectangles']: rect['ready'] = 0
                self.baseline_points = copy.deepcopy(p.config['points'])
                self.baseline_rects = [dict(bounds=list(b['bounds']), ready=0) for b in p.config['rectangles']]
                self.refresh_points()
                p.host.log('轴向已改变，旧坐标启用位已清除，必须重新采点')
            self.refresh_aux(); done()
        p.transact(p.commands([(name, value)]), lambda: p.transact(p.queries([name]), received))
