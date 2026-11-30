"""PEA page in the existing collection platform, also usable as an offline standalone window."""
import argparse
import codecs
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
import uuid

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from .pea import (PeaSession, balanced_plan, calibrate, exclusive_json, identify,
                  load_pea_config, preview, simulate_probe)
from .pea_cli import default_config
from .pea_tasks import (PROFILES,STACK,LEFT,EVIDENCE_LABELS,task_id,record_task,select_task,
                        profile as task_profile,event_labels)

LABELS = {'nominal': '正常', 'gain': '软件增益', 'payload': '实际载荷',
          'baseline': '只用策略', 'pea': '策略 + PEA',
          'demonstration': '训练演示', 'evaluation': '对照评测', 'calibration': '探针标定'}
EVENTS = ('scene_ready', 'execute_start', 'release', 'task_complete')
EVENT_LABELS = ('确认摆放并清场', '标记任务开始', '标记夹爪已释放', '确认稳定保持完成')


def offline_check(cfg):
    root = Path(cfg['simulation_root']) / ('check_' + time.strftime('%Y%m%dT%H%M%S') + '_' + uuid.uuid4().hex[:6])
    root.mkdir(parents=True, exist_ok=False)
    traces = [simulate_probe(cfg, [g] * 6, seed=i) for g in (.6, 1., 1.6) for i in range(5)]
    for i, t in enumerate(traces):
        exclusive_json(root / f'train_{i:02d}.json', t)
    ref = calibrate(traces, cfg)
    test = simulate_probe(cfg, cfg['gain_condition'], delay=2, seed=100)
    estimate = identify(test, ref)
    error = max(abs(a / b - 1) for a, b in zip(estimate['gain'], cfg['gain_condition']))
    passed = estimate['correction_used'] and estimate['delay_steps'] == 2 and error < .03
    exclusive_json(root / 'reference.json', ref); exclusive_json(root / 'heldout_probe.json', test)
    result = dict(simulated=True, passed=bool(passed), hardware_validated=False, robot_commands_sent=0,
                  estimate=estimate, max_relative_gain_error=error, directory=str(root))
    exclusive_json(root / 'result.json', result)
    return result


class PeaPanel(W.QWidget):
    idle = C.pyqtSignal()

    def __init__(self, store, legacy_cfg=None, config_path=None, busy=lambda: False, parent=None):
        super().__init__(parent)
        self.store = store; self.legacy_cfg = legacy_cfg; self.other_busy = busy
        self.config_path = str(Path(config_path or default_config()).expanduser().resolve())
        self.cfg = load_pea_config(self.config_path)
        self.cfg = select_task(self.cfg,task_id(self.cfg))
        if legacy_cfg and Path(legacy_cfg['output_root']).resolve() != Path(self.cfg['rc3_output_root']).resolve():
            # Mismatched roots must never silently create an unprotected live recording.
            self.legacy_root_matches = False
        else:
            self.legacy_root_matches = True
        self.proc = None; self.meta = None; self.path = None; self.paths = []; self.plan_rows = []
        self.buffer = ''; self.decoder = None; self.closing = False; self.pending = False
        self.last_scan = 0; self.log_stream = None
        outer = W.QVBoxLayout(self)
        self.task_title = W.QLabel(); self.task_title.setStyleSheet('font-size:24px;font-weight:700;')
        outer.addWidget(self.task_title)
        self.description = W.QLabel('训练演示、探针标定和对照评测分别记录；RC3 任务与数据保持独立。')
        outer.addWidget(self.description)
        self.instruction_label=W.QLabel();self.instruction_label.setWordWrap(True);outer.addWidget(self.instruction_label)
        self.criteria_label=W.QLabel();self.criteria_label.setWordWrap(True);outer.addWidget(self.criteria_label)
        self.hardware_state = W.QLabel(); self.hardware_state.setWordWrap(True); outer.addWidget(self.hardware_state)
        top = W.QHBoxLayout(); outer.addLayout(top)
        form = W.QFormLayout(); top.addLayout(form, 2)
        self.task_choice=W.QComboBox()
        for value,p in PROFILES.items():self.task_choice.addItem(p['label'],value)
        self.task_choice.setCurrentIndex(self.task_choice.findData(task_id(self.cfg)))
        form.addRow('任务',self.task_choice)
        self.purpose = self.combo(('demonstration', 'evaluation', 'calibration'))
        self.condition = self.combo(('nominal', 'gain', 'payload')); self.method = self.combo(('baseline', 'pea'))
        form.addRow('用途', self.purpose); form.addRow('条件', self.condition); form.addRow('方法', self.method)
        self.layout = W.QLineEdit('layout_001'); self.pair = W.QLineEdit('pair_001')
        self.repeat = W.QSpinBox(); self.repeat.setRange(1, 10000)
        self.operator = W.QLineEdit('operator01')
        self.mass = W.QDoubleSpinBox(); self.mass.setRange(0, 10); self.mass.setDecimals(3); self.mass.setSuffix(' kg')
        for label, widget in [('摆法编号', self.layout), ('配对编号', self.pair), ('重复编号', self.repeat),
                              ('操作者', self.operator), ('附加载荷（实测）', self.mass)]:
            form.addRow(label, widget)
        self.note = W.QLineEdit(); form.addRow('备注 / 失败原因', self.note)
        side = W.QVBoxLayout(); top.addLayout(side, 3)
        row = W.QHBoxLayout(); self.preview_button = W.QPushButton('保存探针预览')
        self.check_button = W.QPushButton('离线探针自检')
        self.preview_button.clicked.connect(self.save_preview); self.check_button.clicked.connect(self.check_offline)
        row.addWidget(self.preview_button); row.addWidget(self.check_button); side.addLayout(row)
        row = W.QHBoxLayout(); self.calibrate_button = W.QPushButton('从实机探针拟合标定')
        self.reference_button = W.QPushButton('选择实机标定文件')
        self.calibrate_button.clicked.connect(self.fit_reference); self.reference_button.clicked.connect(self.choose_reference)
        row.addWidget(self.calibrate_button); row.addWidget(self.reference_button); side.addLayout(row)
        self.reference_label = W.QLabel('标定：' + (self.cfg.get('reference_file') or '尚未选择'))
        self.reference_label.setWordWrap(True); side.addWidget(self.reference_label)
        self.plan_button = W.QPushButton('生成 60 次平衡顺序计划'); self.plan_button.clicked.connect(self.make_plan)
        side.addWidget(self.plan_button); self.plan_choice = W.QComboBox(); self.plan_choice.addItem('手动设置条目')
        self.plan_choice.currentIndexChanged.connect(self.select_plan); side.addWidget(self.plan_choice)
        self.input_state = W.QLabel('等待设备'); self.input_state.setWordWrap(True); side.addWidget(self.input_state)
        self.probe_info = W.QLabel('30 步六轴探针，10 Hz 时约 3 秒；夹爪保持不动。实机运行后另外检查返回。')
        self.probe_info.setWordWrap(True); side.addWidget(self.probe_info)
        self.stage = W.QLabel('尚未录制'); self.stage.setStyleSheet('font-size:19px;font-weight:600;'); side.addWidget(self.stage)
        self.start_button = W.QPushButton('开始 PEA 实机录制'); self.start_button.clicked.connect(self.start_record)
        self.event_button = W.QPushButton(EVENT_LABELS[0]); self.event_button.clicked.connect(self.mark_event)
        self.probe_button = W.QPushButton('运行实机探针'); self.probe_button.clicked.connect(lambda: self.send(dict(action='probe')))
        for b in (self.start_button, self.event_button, self.probe_button):
            side.addWidget(b)
        self.evidence_box=W.QGroupBox('保存成功前确认 · 人工判定')
        evidence_layout=W.QVBoxLayout(self.evidence_box);self.evidence_checks={}
        for key,label in EVIDENCE_LABELS.items():
            check=W.QCheckBox(label);evidence_layout.addWidget(check);self.evidence_checks[key]=check
        side.addWidget(self.evidence_box)
        row = W.QHBoxLayout(); self.success_button = W.QPushButton('保存成功')
        self.failure_button = W.QPushButton('保存失败'); self.uncertain_button = W.QPushButton('保存待确认')
        self.abort_button = W.QPushButton('中止并保留')
        for b, outcome in [(self.success_button, 'success'), (self.failure_button, 'failure'), (self.uncertain_button, 'uncertain')]:
            b.clicked.connect(lambda checked=False, o=outcome: self.finish(o)); row.addWidget(b)
        self.abort_button.clicked.connect(self.abort); row.addWidget(self.abort_button); side.addLayout(row)
        self.cameras = {}
        cameras = W.QHBoxLayout(); outer.addLayout(cameras)
        for key, label in [('fixed_rgb', '固定相机'), ('right_rgb', '腕部相机')]:
            box = W.QGroupBox(label); box_layout = W.QVBoxLayout(box)
            image = W.QLabel('等待相机连接'); image.setAlignment(C.Qt.AlignCenter); image.setMinimumSize(240, 145)
            image.setMaximumHeight(210); image.setStyleSheet('background:#172331;color:white;')
            box_layout.addWidget(image); cameras.addWidget(box); self.cameras[key] = image
        self.result = W.QLabel(); self.result.setWordWrap(True); outer.addWidget(self.result)
        self.history = W.QTableWidget(0, 6)
        self.history.setHorizontalHeaderLabels(['记录编号', '用途', '条件', '方法', '结果', '摆法 / 配对'])
        self.history.horizontalHeader().setSectionResizeMode(W.QHeaderView.ResizeToContents)
        self.history.horizontalHeader().setMinimumSectionSize(75)
        self.history.horizontalHeader().setStretchLastSection(True)
        self.history.setSelectionBehavior(W.QAbstractItemView.SelectRows); self.history.setSelectionMode(W.QAbstractItemView.SingleSelection)
        self.history.setEditTriggers(W.QAbstractItemView.NoEditTriggers); self.history.setMinimumHeight(110)
        outer.addWidget(self.history, 1)
        row = W.QHBoxLayout(); self.export_button = W.QPushButton('导出所选训练演示')
        self.export_button.clicked.connect(self.export_selected); self.open_button = W.QPushButton('打开所选数据目录')
        self.open_button.clicked.connect(self.open_selected); row.addWidget(self.export_button); row.addWidget(self.open_button); outer.addLayout(row)
        self.console = W.QPlainTextEdit(); self.console.setReadOnly(True); self.console.setMaximumHeight(90)
        self.console.document().setMaximumBlockCount(300); outer.addWidget(self.console)
        footer = W.QLabel('训练演示由现场操作。评测策略通过 /pea/control/action_chunks 发送末端增量与夹爪开度，平台按所选条件执行修正和增益变化；未经过此接口的动作不计入策略评测。软件中止不能替代现场急停。')
        footer.setWordWrap(True); outer.addWidget(footer)
        self.timer = C.QTimer(self); self.timer.timeout.connect(self.refresh); self.timer.start(150)
        self.task_choice.currentIndexChanged.connect(self.change_task)
        self.purpose.currentIndexChanged.connect(self.update_task_view)
        for check in self.evidence_checks.values():check.toggled.connect(self.refresh)
        self.update_task_view()
        self.scan(); self.refresh()

    def combo(self, values):
        c = W.QComboBox()
        for value in values:
            c.addItem(LABELS[value], value)
        return c

    def recording(self):
        return self.proc is not None and self.proc.state() != C.QProcess.NotRunning

    def data_root(self):
        return Path(self.cfg['simulation_root'] if self.cfg['simulated'] else self.cfg['output_root'])

    def update_task_view(self,*_):
        p=task_profile(self.cfg)
        self.task_title.setText('PEA 实验 · '+p['label'])
        self.instruction_label.setText('任务指令：'+p['instruction'])
        self.criteria_label.setText('成功判据：'+p['success_definition']+
                                    f" 稳定保持 {self.cfg['task']['stable_seconds']} 秒，时限 {self.cfg['task']['timeout_seconds']} 秒。")
        needs_evidence=task_id(self.cfg)==LEFT and self.purpose.currentData()!='calibration'
        self.evidence_box.setVisible(needs_evidence)

    def change_task(self,*_):
        if self.recording():return
        self.cfg=select_task(self.cfg,self.task_choice.currentData())
        self.plan_rows=[];self.plan_choice.clear();self.plan_choice.addItem('手动设置条目')
        self.path=None;self.meta=None
        for check in self.evidence_checks.values():check.setChecked(False)
        self.update_task_view();self.scan();self.refresh()
        self.result.setText('已切换到 '+task_profile(self.cfg)['label']+'。数据独立保存：\n'+self.cfg['output_root'])

    def fields(self):
        return dict(purpose=self.purpose.currentData(), condition=self.condition.currentData(), method=self.method.currentData(),
                    task_id=task_id(self.cfg),
                    layout=self.layout.text().strip(), pair=self.pair.text().strip(), repeat=self.repeat.value(),
                    operator=self.operator.text().strip(), payload_kg=self.mass.value(), note=self.note.text(),
                    plan_row=self.plan_rows[self.plan_choice.currentIndex() - 1] if self.plan_choice.currentIndex() > 0 else None)

    def save_preview(self):
        try:
            path = Path(self.cfg['simulation_root']) / ('preview_' + uuid.uuid4().hex[:10] + '.json')
            report = preview(self.cfg); exclusive_json(path, report)
            self.result.setText(f"探针预览已保存：{report['steps']} 步 / {report['nominal_seconds']:.1f} 秒；发送机器人命令 0 条。\n{path}")
        except Exception as exc:
            self.result.setText(str(exc))

    def check_offline(self):
        try:
            r = offline_check(self.cfg)
            self.result.setText(('离线自检通过' if r['passed'] else '离线自检失败') +
                                f"：合成增益最大相对误差 {r['max_relative_gain_error']:.2%}，合成延迟 {r['estimate']['delay_steps']} 步。发送机器人命令 0 条。\n{r['directory']}")
        except Exception as exc:
            self.result.setText(str(exc))

    def make_plan(self):
        try:
            rows = balanced_plan(10, seed=0,task=task_id(self.cfg))
            path = self.data_root() / 'plans' / ('plan_' + uuid.uuid4().hex[:10] + '.jsonl')
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open('x') as f:
                for row in rows:
                    f.write(json.dumps(row) + '\n')
            self.plan_rows = rows; self.plan_choice.clear(); self.plan_choice.addItem('手动设置条目')
            for row in rows:
                self.plan_choice.addItem(f"{row['trial']:02d} · {LABELS[row['condition']]} · {row['layout']} · {LABELS[row['method']]}")
            self.result.setText('已生成 60 次计划，同一摆法两种方法配对、先后顺序平衡。\n' + str(path))
        except Exception as exc:
            self.result.setText(str(exc))

    def fit_reference(self):
        directory = W.QFileDialog.getExistingDirectory(self, '选择包含正常与已知增益标定记录的目录', self.cfg['output_root'])
        if not directory:
            return
        try:
            from .core import sha256
            from .pea import signature
            traces = []; sources = []
            for p in sorted(Path(directory).rglob('probe.json')):
                meta_path = p.parent / 'episode.json'
                if not meta_path.exists():
                    continue
                meta = json.loads(meta_path.read_text()); trace = json.loads(p.read_text())
                if (meta.get('purpose') == 'calibration' and meta.get('outcome') == 'success' and
                        meta.get('condition') in ('nominal', 'gain') and trace.get('simulated') is False and
                        trace.get('returned') and trace.get('signature') == signature(self.cfg)):
                    traces.append(trace); sources.append(dict(path=str(p.resolve()), sha256=sha256(p)))
            ref = calibrate(traces, self.cfg)
            ref['source_traces'] = sources
            path = Path(self.cfg['output_root']) / 'references' / ('ref_' + uuid.uuid4().hex[:10] + '.json')
            exclusive_json(path, ref); self.cfg['reference_file'] = str(path)
            self.reference_label.setText('标定：' + str(path))
            self.result.setText('标定已保存。默认只补偿增益和延迟；载荷漂移补偿需另行测量单位命令响应并验收。')
        except Exception as exc:
            self.result.setText(str(exc))

    def choose_reference(self):
        path, _ = W.QFileDialog.getOpenFileName(self, '选择实机 PEA 标定文件', self.cfg['output_root'], 'JSON (*.json)')
        if not path:
            return
        try:
            from .pea import signature
            ref = json.loads(Path(path).read_text())
            if ref.get('schema') != 'piperx.pea.reference.v1' or ref.get('simulated') is not False or ref.get('signature') != signature(self.cfg):
                raise ValueError('标定类型或探针频率、幅度不匹配')
            self.cfg['reference_file'] = str(Path(path).resolve()); self.reference_label.setText('标定：' + str(path))
        except Exception as exc:
            self.result.setText(str(exc))

    def select_plan(self, index):
        if index <= 0 or index > len(self.plan_rows):
            return
        row = self.plan_rows[index - 1]
        if row.get('task_id',STACK)!=task_id(self.cfg):
            self.result.setText('计划属于另一任务，请切换任务后重新生成计划。');return
        for key in ('purpose', 'condition', 'method'):
            w = getattr(self, key); w.setCurrentIndex(w.findData(row[key]))
        self.layout.setText(row['layout']); self.pair.setText(row['pair']); self.repeat.setValue(row['repeat'])

    def start_record(self):
        if self.recording() or self.other_busy():
            return
        try:
            PeaSession(self.cfg, self.fields())
            if self.condition.currentData() == 'payload' and self.mass.value() <= 0:
                raise ValueError('请填写实际附加载荷质量')
            for check in self.evidence_checks.values():check.setChecked(False)
            self.meta = None; self.path = None; self.pending = True; self.buffer = ''
            self.decoder = codecs.getincrementaldecoder('utf-8')()
            self.proc = C.QProcess(self); self.proc.setProcessChannelMode(C.QProcess.MergedChannels)
            self.proc.readyReadStandardOutput.connect(self.read_output); self.proc.finished.connect(self.finished)
            self.proc.errorOccurred.connect(self.process_error)
            import yaml
            frozen = self.data_root() / 'config_snapshots' / ('record_' + uuid.uuid4().hex + '.yaml')
            frozen.parent.mkdir(parents=True, exist_ok=True)
            with frozen.open('x') as f:
                f.write(yaml.safe_dump(self.cfg, allow_unicode=True, sort_keys=False))
            self.proc.start(sys.executable, ['-u', '-m', 'piperx_shell_capture.pea_cli', '--config', str(frozen),
                                           'record', '--fields', json.dumps(self.fields(), ensure_ascii=False)])
            self.stage.setText('正在检查输入并开始录制…')
        except Exception as exc:
            self.result.setText(str(exc)); self.pending = False

    def process_error(self, error):
        self.result.setText(self.proc.errorString() if self.proc else 'PEA process error')
        if error == C.QProcess.FailedToStart and self.proc:
            self.finished(-1, C.QProcess.CrashExit)

    def read_output(self):
        if not self.proc:
            return
        text = self.decoder.decode(bytes(self.proc.readAllStandardOutput()))
        self.console.moveCursor(G.QTextCursor.End); self.console.insertPlainText(text); self.buffer += text
        while '\n' in self.buffer:
            line, self.buffer = self.buffer.split('\n', 1)
            if not line.startswith('@pea '):
                continue
            message = json.loads(line[5:])
            if message['type'] == 'state':
                self.meta = message['meta']; self.path = message['path']; self.pending = False
                probe = self.meta.get('probe')
                if probe:
                    est = probe.get('estimate')
                    self.probe_info.setText('探针已返回。' + (json.dumps(est, ensure_ascii=False) if est else '标定原始响应已保存。'))
            elif message['type'] == 'busy':
                self.pending = True; self.stage.setText(message['message'])
            elif message['type'] == 'rejected':
                self.pending = False; self.result.setText('本步未执行：' + message['message'])
            elif message['type'] == 'error':
                self.result.setText(message['message'])
            elif message['type'] == 'saved':
                self.path = message['path']; self.result.setText('已保存：' + message['outcome'] + '\n' + self.path)

    def send(self, message):
        if self.recording() and not self.pending:
            self.pending = True
            self.proc.write((json.dumps(message) + '\n').encode())

    def mark_event(self):
        n = len(self.meta['events']) if self.meta else 0
        if n < len(EVENTS):
            self.send(dict(action='event', event=EVENTS[n]))

    def finish(self, outcome):
        self.send(dict(action='finish', outcome=outcome, note=self.note.text(),
                       success_evidence={k:c.isChecked() for k,c in self.evidence_checks.items()} if task_id(self.cfg)==LEFT else {}))

    def abort(self):
        if self.recording():
            self.pending = True; self.stage.setText('正在中止并保存；请现场确认机械臂已停止')
            os.kill(int(self.proc.processId()), signal.SIGINT)

    def finished(self, code, status):
        self.read_output()
        if self.proc:
            self.proc.deleteLater()
        self.proc = None; self.pending = False; self.meta = None
        self.stage.setText('录制已结束并保留' if self.path else f'录制未开始，退出码 {code}')
        self.scan(); self.idle.emit()

    def scan(self):
        row = self.history.currentRow()
        selected = self.paths[row][0] if 0 <= row < len(self.paths) else None
        self.last_scan = time.monotonic(); self.paths = []
        root = self.data_root()
        for path in sorted(root.glob('*/episode.json'), reverse=True):
            try:
                meta = json.loads(path.read_text())
                if meta.get('schema') == 'piperx.pea.episode.v1' and record_task(meta)==task_id(self.cfg):
                    self.paths.append((path.parent, meta))
            except (ValueError, OSError):
                pass
        self.history.setRowCount(len(self.paths))
        for i, (path, m) in enumerate(self.paths):
            for j, text in enumerate([path.name, LABELS[m['purpose']], LABELS[m['condition']], LABELS[m['method']],
                                      m.get('outcome') or m['status'], m['layout'] + ' / ' + m['pair']]):
                self.history.setItem(i, j, W.QTableWidgetItem(str(text)))
            if path == selected:
                self.history.selectRow(i)

    def export_selected(self):
        row = self.history.currentRow()
        if row < 0:
            return
        try:
            from .pea_export import export_demonstration
            output = export_demonstration(self.paths[row][0])
            self.result.setText('导出完成（反馈重建的关节目标与夹爪宽度）：\n' + str(output))
        except Exception as exc:
            self.result.setText(str(exc))

    def open_selected(self):
        row = self.history.currentRow()
        if row >= 0:
            G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(self.paths[row][0])))

    def refresh(self):
        live = self.store.snapshot()
        missing = [k for k, spec in self.cfg['streams'].items() if spec['required'] and
                   (not live.get(k, {}).get('fresh') or live.get(k, {}).get('age', math.inf) > self.cfg['probe']['feedback_timeout_s'] or
                    live.get(k, {}).get('hz', 0) < spec['min_hz'])]
        self.input_state.setText('输入就绪' if not missing else '等待输入：' + '、'.join(missing))
        h = self.cfg['hardware']
        self.hardware_state.setText(('实机探针已配置，运行前仍需现场清场与急停值守。' if h['commissioned'] else
                                     '实机探针待验收，当前保持关闭；可先做离线预览、自检和计划准备。') +
                                    '\nPEA 数据：' + self.cfg['output_root'])
        if self.cfg['simulated']:
            self.hardware_state.setText('合成数据测试模式 · 不计入实机实验\n模拟数据：'+self.cfg['simulation_root'])
        self.start_button.setText('开始 PEA 模拟录制' if self.cfg['simulated'] else '开始 PEA 实机录制')
        owned = self.recording()
        permitted = not self.other_busy() and self.legacy_root_matches and not (self.legacy_cfg or {}).get('simulated', False)
        needs_evidence=task_id(self.cfg)==LEFT and self.purpose.currentData()!='calibration'
        self.start_button.setEnabled(not owned and not missing and permitted)
        for w in (self.purpose, self.condition, self.method, self.layout, self.pair, self.repeat, self.operator,
                  self.mass, self.plan_choice, self.plan_button, self.preview_button, self.check_button,self.task_choice):
            w.setEnabled(not owned)
        self.calibrate_button.setEnabled(not owned); self.reference_button.setEnabled(not owned)
        count = len(self.meta['events']) if self.meta else 0
        labels=event_labels(self.cfg)
        calibration = bool(self.meta and self.meta['purpose'] == 'calibration')
        if calibration:labels=('确认探针起点与清场',*labels[1:])
        for check in self.evidence_checks.values():check.setEnabled(owned and count>=3 and not self.pending)
        can_event = owned and not self.pending and count < 4 and not (calibration and count >= 1)
        if self.meta and self.meta['purpose'] == 'evaluation' and count == 1 and not h['commissioned']:
            can_event = False
        self.event_button.setEnabled(can_event)
        if count < 4:
            self.event_button.setText(labels[count])
        if owned and not self.pending:
            self.stage.setText(('探针标定录制中' if calibration else '当前阶段：' + (labels[count] if count < 4 else '已满足时间要求，请确认任务结果')))
        returned = bool(self.meta and self.meta.get('probe', {}).get('returned')) if self.meta and self.meta.get('probe') else False
        probe_method = bool(self.meta and (calibration or self.meta['method'] == 'pea'))
        self.probe_button.setEnabled(owned and not self.pending and count == 1 and not returned and h['commissioned'] and probe_method)
        wait = 0
        if self.meta and count == 3:
            wait = max(0, self.cfg['task']['stable_seconds'] - (time.monotonic_ns() - self.meta['events'][-1]['monotonic_ns']) / 1e9)
            self.event_button.setEnabled(can_event and wait <= 0)
            if wait > 0:
                self.event_button.setText(f'稳定保持剩余 {wait:.1f} 秒')
        evidence_ready=not needs_evidence or all(c.isChecked() for c in self.evidence_checks.values())
        self.success_button.setEnabled(owned and not self.pending and (count == 4 or (calibration and returned)) and evidence_ready)
        self.failure_button.setEnabled(owned and not self.pending); self.uncertain_button.setEnabled(owned and not self.pending)
        self.abort_button.setEnabled(owned); self.export_button.setEnabled(not owned)
        for key, image in self.cameras.items():
            item = live.get(key)
            if not item or not item.get('fresh'):
                image.clear(); image.setText('等待相机连接 / 图像过期'); continue
            msg = item['msg']
            try:
                from .image_codec import image_rgb
                pixels = image_rgb(msg)
                h0, w0 = pixels.shape[:2]
                img = G.QImage(pixels.data, w0, h0, pixels.strides[0], G.QImage.Format_RGB888).copy()
                image.setPixmap(G.QPixmap.fromImage(img).scaled(image.size(), C.Qt.KeepAspectRatio, C.Qt.SmoothTransformation))
            except Exception as exc:
                image.setText(str(exc))
        if time.monotonic() - self.last_scan > 4 and not owned:
            self.scan()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(default_config())); parser.add_argument('--offline', action='store_true')
    parser.add_argument('--control-config')
    parser.add_argument('--control-tab',action='store_true')
    args = parser.parse_args(argv); cfg = load_pea_config(args.config)
    app = W.QApplication(sys.argv[:1])
    from .platform_live import LiveStore, ROSReader
    store = LiveStore(); reader = None
    lock_dir = Path.home() / '.cache/piperx_collection'; lock_dir.mkdir(parents=True, exist_ok=True)
    lock = C.QLockFile(str(lock_dir / ('pea_offline.lock' if args.offline else 'platform.lock')))
    if not lock.tryLock(100):
        W.QMessageBox.information(None, '平台已运行', '请使用已有采集工作台中的 PEA 页签。'); return 0
    if not args.offline:
        reader = ROSReader(cfg, store)
    window = W.QMainWindow(); panel = PeaPanel(store, config_path=args.config, busy=lambda: args.offline)
    from .robot_control_gui import make_control_panel
    controls = make_control_panel(store, args.control_config, busy=panel.recording, offline=args.offline)
    panel.other_busy = lambda: args.offline or controls.busy()
    scroll = W.QScrollArea(); scroll.setWidgetResizable(True); scroll.setWidget(panel)
    control_scroll = W.QScrollArea(); control_scroll.setWidgetResizable(True); control_scroll.setWidget(controls)
    tabs = W.QTabWidget(); tabs.addTab(scroll, 'PEA 实验'); tabs.addTab(control_scroll, '机械臂控制')
    content = W.QWidget(); layout = W.QVBoxLayout(content)
    stop_button = W.QPushButton('电子急停（可能卸力）· Esc'); stop_button.setStyleSheet('background:#bb2525;color:white;font-size:18px;font-weight:700;padding:10px;')
    stop_button.clicked.connect(controls.emergency_stop); layout.addWidget(stop_button); layout.addWidget(tabs)
    shortcut = W.QShortcut(G.QKeySequence('Esc'), window)
    shortcut.activated.connect(controls.hold_current if controls.cfg.get('integrated_control') else controls.emergency_stop)
    controls.stopped.connect(lambda: panel.abort() if panel.recording() else None)
    stop_suffix = '' if controls.cfg.get('integrated_control') else ' · Esc'
    controls.timer.timeout.connect(lambda:stop_button.setText(
        ('急停已锁定（需支撑）' if controls.latch.read()['latched'] else '电子急停（可能卸力）') + stop_suffix))
    if args.control_tab:tabs.setCurrentIndex(1)
    window.setCentralWidget(content); window.setWindowTitle('PEA 实验平台'); window.resize(1280, 980)
    def close_event(event):
        if controls.busy() or controls.jobs:
            panel.closing = True; controls.release_motion(); event.ignore()
        elif panel.recording():
            panel.closing = True; panel.abort(); event.ignore()
        else:
            if controls.shutdown():
                panel.timer.stop(); event.accept()
            else:
                panel.closing = True; event.ignore()
    window.closeEvent = close_event
    panel.idle.connect(lambda: window.close() if panel.closing else None)
    controls.idle.connect(lambda: window.close() if panel.closing else None)
    window.show()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: window.close())
    try:
        return app.exec_()
    finally:
        if reader:
            reader.close()
        lock.unlock()


if __name__ == '__main__':
    raise SystemExit(main())
