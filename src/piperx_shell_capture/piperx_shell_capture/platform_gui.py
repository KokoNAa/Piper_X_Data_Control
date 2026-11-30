"""PiPER-X collection platform for RC3, Quest and PEA."""
import argparse
import codecs
import copy
from collections import deque
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sys
import time
import uuid

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from .core import load_config
from .platform_model import (COLORS_ZH, POSITIONS_ZH, STAGES, STEP_NAMES, DatasetIndex,
                             pilot_rows, read_plan, identity, row_status, wait_remaining, ensure_export)
from .platform_live import LeftArmStore, LiveStore, ROSReader

STATE_ZH={'accepted':'合格成功','pending':'待补标','recording':'录制中','issue':'需复核',
          'unsuccessful':'失败/中止','retry':'可重录','todo':'待采集'}
SPLITS={'pilot':'试采','train':'训练','development':'开发','test':'测试'}


class Job(C.QThread):
    result=C.pyqtSignal(object);failed=C.pyqtSignal(str)
    def __init__(self,fn):super().__init__();self.fn=fn
    def run(self):
        try:self.result.emit(self.fn())
        except Exception as exc:self.failed.emit(str(exc))


class CameraPreviews(W.QWidget):
    def __init__(self, cameras, minimum_size):
        super().__init__()
        self.views = {}
        self.shown_stamps = {}
        layout = W.QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        for key, title in cameras:
            box = W.QGroupBox(title)
            column = W.QVBoxLayout(box)
            caption = W.QLabel('未收到图像')
            picture = W.QLabel('等待相机接入')
            picture.setAccessibleName(title + '预览')
            picture.setAlignment(C.Qt.AlignCenter)
            picture.setMinimumSize(*minimum_size)
            picture.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Ignored)
            picture.setStyleSheet('background:#172331;color:#cbd8e6;')
            column.addWidget(caption)
            column.addWidget(picture, 1)
            layout.addWidget(box, 1)
            self.views[key] = caption, picture

    def update_frames(self, live):
        if not self.isVisible():
            return
        for key, (caption, picture) in self.views.items():
            item = live.get(key)
            if item is None:
                self.shown_stamps.pop(key, None)
                caption.setText('未收到图像')
                picture.setText('等待相机接入')
                continue
            if not item['fresh']:
                self.shown_stamps.pop(key, None)
                caption.setText('图像数据已过期')
                picture.setText('等待新图像')
                continue
            caption.setText(f"{item['hz']:.1f} FPS · {item['age']*1000:.0f} ms")
            msg = item['msg']
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec, picture.width(), picture.height())
            if self.shown_stamps.get(key) == stamp:
                continue
            self.shown_stamps[key] = stamp
            try:
                import numpy as np
                if hasattr(msg, 'encoding'):
                    if msg.encoding not in ('rgb8', 'bgr8'):
                        raise ValueError('不支持的编码 ' + msg.encoding)
                    pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
                    pixels = pixels[:, :msg.width*3].reshape(msg.height, msg.width, 3)
                    if msg.encoding == 'bgr8':
                        pixels = pixels[:, :, ::-1]
                    pixels = np.ascontiguousarray(pixels)
                else:
                    import cv2
                    pixels = cv2.cvtColor(cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
                height, width = pixels.shape[:2]
                image = G.QImage(pixels.data, width, height, pixels.strides[0], G.QImage.Format_RGB888)
                picture.setPixmap(G.QPixmap.fromImage(image).scaled(picture.size(), C.Qt.KeepAspectRatio, C.Qt.SmoothTransformation))
                picture.setToolTip('')
            except Exception as exc:
                picture.setToolTip(str(exc))
                picture.setText('图像无法显示')


class PlatformWindow(W.QMainWindow):
    def __init__(self,config_path,cfg,store,plan_path=None,pea_config_path=None,control_config_path=None,control_offline=False):
        super().__init__();self.config_path=str(Path(config_path).expanduser().resolve());self.cfg=cfg;self.store=store
        self.index=DatasetIndex(cfg['output_root'],cfg['simulated']);self.episodes=[];self.counts={}
        self.rows=pilot_rows();self.selected=0;self.auto_select=True;self.plan_path=plan_path
        self.has_scanned=False
        self.proc=None;self.owned_path=None;self.next_stage=None;self.events=[];self.waiting=False;self.sealing=False
        self.external=None;self.close_requested=False;self.review_widget=None;self.decoder=None;self.buffer=''
        self.log_file=None;self.job=None;self.queue=deque();self.live={};self.current_review=None
        self.record_started=None;self.storage_updated=0;self.storage_cached=''
        self.state_path=None;self.screenshot_path=None;self.state_written=0
        self.log_root=Path.home()/'agx_arm_ws/logs/collection_platform';self.log_root.mkdir(parents=True,exist_ok=True)
        self.setWindowTitle('PiPER-X 数据采集工作台');screen=W.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1520,screen.width()-40),min(980,screen.height()-60))
        self.setStyleSheet('''
            QWidget{font-family:"Noto Sans CJK SC","DejaVu Sans";font-size:14px;color:#23354a;}
            QMainWindow{background:#edf2f7;} QGroupBox{background:white;border:1px solid #d6e0eb;border-radius:8px;margin-top:13px;padding:15px 10px 8px;}
            QGroupBox::title{subcontrol-origin:margin;left:12px;padding:0 5px;font-weight:600;}
            QPushButton{background:#fff;border:1px solid #c7d3e1;border-radius:6px;padding:8px 12px;}
            QPushButton:hover{background:#eaf2fc;} QPushButton:disabled{background:#edf0f4;color:#95a2b3;}
            QTableWidget{background:white;gridline-color:#e4ebf3;} QHeaderView::section{background:#edf3fa;padding:6px;border:0;}
            QLineEdit,QComboBox{background:white;border:1px solid #ccd8e5;border-radius:4px;padding:5px;}
            QTabWidget::pane{border:1px solid #d6e0eb;background:white;} QListWidget{border:0;background:white;}
        ''')
        central=W.QWidget();self.setCentralWidget(central);outer=W.QVBoxLayout(central)
        header=W.QHBoxLayout();title=W.QLabel('PiPER-X 数据采集工作台');title.setStyleSheet('font-size:27px;font-weight:700;color:#163858;')
        header.addWidget(title);header.addStretch()
        self.connection=W.QLabel('等待数据');header.addWidget(self.connection);outer.addLayout(header)
        self.global_stop=W.QPushButton('电子急停（可能卸力）· Esc');self.global_stop.setStyleSheet('background:#bb2525;color:white;font-weight:700;padding:10px;');header.addWidget(self.global_stop)
        if cfg['simulated']:
            badge=W.QLabel('软件测试模式 · 合成相机/关节 · 不计入实机采集');badge.setStyleSheet('background:#fff1ce;padding:7px;color:#8a5a00;');outer.addWidget(badge)
        cards=W.QHBoxLayout();self.cards={}
        for key,label in [('accepted','合格成功'),('pending','待补标'),('issue','需复核'),('unsuccessful','失败 / 中止'),('recording','录制中')]:
            card=W.QLabel(label+'  —');card.setStyleSheet('background:white;border:1px solid #d6e0eb;border-radius:7px;padding:12px;font-size:18px;')
            self.cards[key]=card;cards.addWidget(card)
        outer.addLayout(cards);self.tabs=W.QTabWidget();outer.addWidget(self.tabs,1)
        self.rc3_tabs = W.QTabWidget()
        self.rc3_capture_page = self.make_rc3_capture_page()
        self.rc3_tabs.addTab(self.rc3_capture_page, '计划与采集')
        self.rc3_tabs.addTab(self.make_history_page(), '数据与统计')
        self.review_page=W.QWidget();self.review_layout=W.QVBoxLayout(self.review_page)
        self.review_placeholder=W.QLabel('录制保存后会自动打开本条录像补标。也可在“数据与统计”选择已有记录。')
        self.review_layout.addWidget(self.review_placeholder);self.rc3_tabs.addTab(self.review_page,'录像补标')
        from .pea_gui import PeaPanel
        self.pea_panel=PeaPanel(store,cfg,pea_config_path,busy=lambda:self.running() or bool(self.external),parent=self)
        self.pea_page=W.QScrollArea();self.pea_page.setWidgetResizable(True);self.pea_page.setWidget(self.pea_panel)
        self.pea_panel.idle.connect(lambda:self.close() if self.close_requested else None)
        from .robot_control_gui import make_control_panel
        left_panel = None
        def collection_busy():
            return self.running() or bool(self.external) or self.pea_panel.recording()

        self.control_panel=make_control_panel(store,control_config_path,
            busy=lambda:collection_busy() or bool(left_panel and left_panel.busy()),
            offline=control_offline or cfg['simulated'],parent=self)
        control_scroll=W.QScrollArea();control_scroll.setWidgetResizable(True);control_scroll.setWidget(self.control_panel)
        control_page = control_scroll
        arm_tabs = None
        self.control_panels = [self.control_panel]
        left_config = Path.home() / 'agx_arm_ws/robot_control_config/left_control.yaml'
        if not cfg['simulated'] and left_config.is_file():
            from .robot_control import load_control_config
            left_cfg = load_control_config(left_config)
            left_panel = make_control_panel(LeftArmStore(store), left_config,
                busy=lambda:collection_busy() or self.control_panel.busy(),
                offline=control_offline or not left_cfg['commissioned'], parent=self)
            self.control_panels.append(left_panel)
            left_scroll = W.QScrollArea()
            left_scroll.setWidgetResizable(True)
            left_scroll.setWidget(left_panel)
            arm_tabs = W.QTabWidget()
            arm_tabs.addTab(control_scroll, '右臂')
            arm_tabs.addTab(left_scroll, '左臂')
            arm_tabs.currentChanged.connect(self.release_control_panel_motion)
            control_page = arm_tabs
        self.control_page = control_page
        from .quest_collection_workbench import collection_tab

        def choose_return_pose(path):
            self.control_panel.scan_poses()
            saved = self.control_panel.saved
            saved.setCurrentIndex(saved.findData(str(path)))
            self.control_panel.invalidate_preview()
            if arm_tabs is not None:
                arm_tabs.setCurrentWidget(control_scroll)
            self.tabs.setCurrentWidget(self.control_page)

        self.collection_strategies = W.QListWidget()
        quest_options = {}
        if cfg['simulated']:
            quest_options['root'] = Path(cfg['output_root']) / 'quest_collection_mock'
        else:
            quest_options.update(control_config=self.control_panel.cfg, on_pose_added=choose_return_pose)
        self.quest_cameras = CameraPreviews(
            (('fixed_rgb', '固定相机 · 全局'), ('left_rgb', '左腕相机'), ('right_rgb', '右腕相机')),
            minimum_size=(186, 164))
        self.quest_cameras.setSizePolicy(W.QSizePolicy.Preferred, W.QSizePolicy.Maximum)
        self.collection_page = collection_tab(
            self, rc3_page=self.rc3_tabs, strategy_list=self.collection_strategies,
            camera_preview=self.quest_cameras, **quest_options)
        self.quest_teleop = None
        if cfg['simulated']:
            self.collection_strategies.setCurrentRow(0)
        elif not control_offline:
            from .quest_teleop_gui import QuestTeleopBar
            self.quest_teleop = QuestTeleopBar(self.quest_start_issue, self.collection_page)
            self.quest_teleop.idle.connect(lambda: self.close() if self.close_requested else None)
            self.collection_page.layout().insertWidget(0, self.quest_teleop)
        self.tabs.addTab(self.collection_page, '通用采集')
        self.tabs.addTab(self.pea_page, 'PEA 实验')
        self.tabs.addTab(self.control_page, '机械臂控制')
        self.dual_feedback_page = None
        if not cfg['simulated']:
            from .dual_feedback_tab import dual_feedback_tab
            self.dual_feedback_page = dual_feedback_tab(store, self)
            self.tabs.addTab(self.dual_feedback_page, '双臂反馈')
        self.pea_panel.other_busy=lambda:self.running() or bool(self.external) or self.control_busy()
        self.global_stop.clicked.connect(self.control_panel.emergency_stop)
        self.stop_shortcut=W.QShortcut(G.QKeySequence('Esc'),self)
        self.stop_shortcut.activated.connect(self.hold_control_panel_motion)
        for panel in self.control_panels:
            panel.stopped.connect(self.abort_recordings_for_stop)
            panel.idle.connect(lambda:self.close() if self.close_requested else None)
        self.footer=W.QLabel('相机、关节只读监视；按钮只标记阶段或保存文件。机械臂示教/回放由现场操作，软件中止不能代替现场停止。')
        self.footer.setWordWrap(True);outer.addWidget(self.footer)
        self.tabs.currentChanged.connect(self.update_mode)
        self.collection_strategies.currentItemChanged.connect(self.update_mode)
        self.update_mode()
        self.pulse=C.QTimer(self);self.pulse.timeout.connect(self.refresh_live);self.pulse.start(100)
        self.scan_timer=C.QTimer(self);self.scan_timer.timeout.connect(self.scan);self.scan_timer.start(2500)
        self.scan();self.refresh_plan()

    def group(self,title,parent):
        box=W.QGroupBox(title);layout=W.QVBoxLayout(box);parent.addWidget(box);return layout

    def update_mode(self):
        page = self.tabs.currentWidget()
        selected = self.collection_strategies.currentItem()
        rc3_selected = page is self.collection_page and selected is not None and selected.data(C.Qt.UserRole) is None
        for card in self.cards.values():
            card.setVisible(rc3_selected)
        if rc3_selected:
            hint = 'RC3 在此标记阶段、保存和补标。机械臂示教与回放由现场操作。'
        elif page is self.collection_page:
            hint = '导入任务和录制规则，使用 Quest 录制与回放。录制文件保存在通用采集目录。'
        elif page is self.pea_page:
            hint = 'PEA 页签包含探针与策略执行接口；实机后端默认关闭，设备验收后才可配置启用。软件中止不能代替现场急停。'
        elif page is self.control_page:
            hint = '按住按钮低速移动，松开或窗口失去焦点即停止。返回不自动改变夹爪；电子停止不能代替实体急停。'
        else:
            hint = '左右臂实测关节与夹爪开度。'
        self.footer.setText(hint)

    def show_rc3(self, page):
        self.collection_strategies.setCurrentRow(0)
        self.tabs.setCurrentWidget(self.collection_page)
        self.rc3_tabs.setCurrentWidget(page)

    def control_busy(self):
        return any(panel.busy() for panel in self.control_panels)

    def quest_start_issue(self):
        if self.running() or self.external or self.pea_panel.recording():
            return '当前有采集在进行，请先保存或结束。'
        if self.control_busy():
            return '机械臂控制面板正在执行动作，请等它停止。'
        return ''

    def release_control_panel_motion(self):
        for panel in self.control_panels:
            if panel.busy():
                panel.release_motion()

    def hold_control_panel_motion(self):
        self.release_control_panel_motion()
        if self.control_panel.cfg.get('integrated_control'):
            self.control_panel.hold_current()
        else:
            self.control_panel.emergency_stop()

    def abort_recordings_for_stop(self):
        if self.quest_teleop is not None:
            self.quest_teleop.stop()
        if self.pea_panel.recording():self.pea_panel.abort()
        if self.running():self.send('abort')

    def make_rc3_capture_page(self):
        scroll=W.QScrollArea();scroll.setWidgetResizable(True);page=W.QWidget();scroll.setWidget(page)
        layout=W.QHBoxLayout(page);left=W.QVBoxLayout();right=W.QVBoxLayout();layout.addLayout(left,3);layout.addLayout(right,8)
        plan=self.group('任务与计划',left);self.mode=W.QComboBox();self.mode.addItems(['当前试采组（红 / 蓝 / 绿）','正式 48 条计划'])
        plan.addWidget(self.mode);self.mode.currentIndexChanged.connect(self.change_plan)
        self.plan_table=W.QTableWidget(0,4);self.plan_table.setHorizontalHeaderLabels(['条目','目标','位置','状态'])
        self.plan_table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch);self.plan_table.verticalHeader().hide()
        self.plan_table.setSelectionBehavior(W.QAbstractItemView.SelectRows);self.plan_table.setSelectionMode(W.QAbstractItemView.SingleSelection)
        self.plan_table.setEditTriggers(W.QAbstractItemView.NoEditTriggers);self.plan_table.setMinimumHeight(140);self.plan_table.setMaximumHeight(240)
        self.plan_table.cellClicked.connect(self.select_plan);plan.addWidget(self.plan_table)
        self.progress=W.QLabel();self.progress.setWordWrap(True);plan.addWidget(self.progress)
        buttons=W.QHBoxLayout();next_button=W.QPushButton('选择下一条');next_button.clicked.connect(self.choose_next);buttons.addWidget(next_button)
        browse=W.QPushButton('载入计划文件');browse.clicked.connect(self.browse_plan);buttons.addWidget(browse);plan.addLayout(buttons)
        self.target=W.QLabel();self.target.setWordWrap(True);self.target.setStyleSheet('font-size:21px;font-weight:700;padding:7px;');plan.addWidget(self.target)
        self.spec=W.QLabel();self.spec.setWordWrap(True);plan.addWidget(self.spec)
        form=W.QFormLayout();self.operator=W.QLineEdit('operator01');form.addRow('操作者',self.operator)
        self.image_storage_choice=W.QComboBox()
        self.image_storage_choice.addItems(['JPEG 95 · 高质量 4:4:4','RAW · 未压缩原图'])
        self.image_storage_choice.setCurrentIndex(0 if self.cfg.get('image_storage',{}).get('codec')=='jpeg' else 1)
        form.addRow('图像存储',self.image_storage_choice);plan.addLayout(form)
        steps=self.group('当前步骤',left);self.steps=W.QListWidget()
        for i,name in enumerate(STEP_NAMES+('保存与录像补标',)):self.steps.addItem(f'{i+1:02d}  {name}')
        self.steps.setMinimumHeight(200);steps.addWidget(self.steps);left.addStretch()
        self.rc3_cameras = CameraPreviews(
            (('fixed_rgb', '固定 D435 · 全局'), ('right_rgb', '腕部 D405')), minimum_size=(270, 200))
        right.addWidget(self.rc3_cameras)
        action=self.group('采集操作',right);self.stage_label=W.QLabel('准备开始');self.stage_label.setStyleSheet('font-size:23px;font-weight:700;color:#164f89;');action.addWidget(self.stage_label)
        self.hint=W.QLabel('选择目标，准备颜色提示与遮挡物，保持机械臂静止，然后开始电脑录制。');self.hint.setWordWrap(True);action.addWidget(self.hint)
        self.timer_label=W.QLabel();action.addWidget(self.timer_label)
        row=W.QHBoxLayout();self.start_button=W.QPushButton('开始新一条');self.start_button.clicked.connect(self.start_capture)
        self.start_button.setEnabled(False)
        self.action_button=W.QPushButton('等待开始');self.action_button.clicked.connect(self.advance)
        self.action_button.setStyleSheet('QPushButton{background:#1768b2;color:white;font-weight:700;padding:13px;} QPushButton:disabled{background:#dce4ed;color:#7e8fa2;}')
        self.action_button.setEnabled(False)
        self.abort_button=W.QPushButton('中止并保留');self.abort_button.clicked.connect(lambda:self.send('abort'))
        self.abort_button.setEnabled(False)
        row.addWidget(self.start_button);row.addWidget(self.action_button,1);row.addWidget(self.abort_button);action.addLayout(row)
        feedback=self.group('关键参数',right);self.feedback=W.QLabel('等待关节反馈');self.feedback.setWordWrap(True);feedback.addWidget(self.feedback)
        self.storage=W.QLabel();self.storage.setWordWrap(True);feedback.addWidget(self.storage)
        self.error=W.QLabel();self.error.setStyleSheet('color:#b34b28;font-weight:600;');self.error.setWordWrap(True);feedback.addWidget(self.error)
        self.console=W.QPlainTextEdit();self.console.setReadOnly(True);self.console.setMaximumHeight(110);self.console.document().setMaximumBlockCount(500)
        right.addWidget(self.console);right.addStretch()
        return scroll

    def make_history_page(self):
        page=W.QWidget();layout=W.QVBoxLayout(page);self.summary=W.QLabel();layout.addWidget(self.summary)
        self.history=W.QTableWidget(0,6);self.history.setHorizontalHeaderLabels(['数据编号','目标','划分','状态','分组','检查信息'])
        self.history.horizontalHeader().setSectionResizeMode(W.QHeaderView.ResizeToContents);self.history.horizontalHeader().setStretchLastSection(True)
        self.history.setSelectionBehavior(W.QAbstractItemView.SelectRows);self.history.setSelectionMode(W.QAbstractItemView.SingleSelection)
        self.history.setEditTriggers(W.QAbstractItemView.NoEditTriggers);self.history.verticalHeader().hide();layout.addWidget(self.history,1)
        row=W.QHBoxLayout()
        for title,fn in [('打开录像补标',self.review_selected),('重新检查质量',self.inspect_selected),('导出训练数据',self.export_selected),('打开数据目录',self.open_directory),('刷新统计',self.scan)]:
            button=W.QPushButton(title);button.clicked.connect(fn);row.addWidget(button)
        layout.addLayout(row);self.data_result=W.QLabel();self.data_result.setWordWrap(True);layout.addWidget(self.data_result)
        return page

    def submit(self,fn,success=None,failure=None,tag='work'):
        if tag=='stats' and (self.job is not None or self.queue):return
        self.queue.append((fn,success,failure,tag));self.run_next_job()

    def run_next_job(self):
        if self.job is not None or not self.queue:return
        fn,success,failure,tag=self.queue.popleft();self.job=Job(fn)
        if success:self.job.result.connect(success)
        self.job.failed.connect(failure or self.show_error)
        self.job.finished.connect(self.job_finished);self.job.start()

    def job_finished(self):
        old=self.job;self.job=None;old.deleteLater();self.run_next_job()
        if self.close_requested and not self.running() and self.job is None and not self.queue:self.close()

    def scan(self):self.submit(self.index.scan,self.apply_scan,tag='stats')

    def apply_scan(self,snapshot):
        selected=self.selected_episode();selected_path=selected['path'] if selected else None
        self.episodes=sorted(snapshot['episodes'],key=lambda e:e['start_wall_time_ns'],reverse=True);self.counts=snapshot['counts']
        self.has_scanned=True
        for key,label in [('accepted','合格成功'),('pending','待补标'),('issue','需复核'),('unsuccessful','失败 / 中止'),('recording','录制中')]:
            self.cards[key].setText(f'{label}  {self.counts[key]}')
        self.summary.setText(f"全部尝试 {self.counts['total']} 条  |  合格试采 {self.counts['pilot']}  |  合格训练 {self.counts['train']}  |  合格开发 {self.counts['development']}\n数据目录：{self.cfg['output_root']}")
        self.history.setRowCount(len(self.episodes))
        for i,e in enumerate(self.episodes):
            for j,text in enumerate([e['episode_id'],COLORS_ZH.get(e['target'],str(e['target'])),SPLITS.get(e['split'],str(e['split'])),STATE_ZH[e['state']],e.get('group_id'),e.get('error','')]):
                self.history.setItem(i,j,W.QTableWidgetItem(str(text)))
            if e['path']==selected_path:self.history.selectRow(i)
        self.external=next((e for e in self.episodes if e['state']=='recording' and e['path']!=self.owned_path),None)
        if self.external and not self.running():
            cfg=self.external['config'];events=self.external['events'];from .tasks import profile
            stages=profile(cfg)['stages'];done={e['event'] for e in events};self.next_stage=next((s for s in stages if s not in done),None);self.events=events
            self.stage_label.setText('外部终端正在录制 · '+self.external['episode_id']);self.hint.setText('平台显示当前阶段；请在原终端完成或中止这一条。')
            if self.next_stage in STAGES:self.steps.setCurrentRow(STAGES.index(self.next_stage))
        self.refresh_plan()

    def refresh_plan(self):
        self.plan_table.blockSignals(True);self.plan_table.setRowCount(len(self.rows))
        self.plan_table.setFixedHeight(48+min(len(self.rows),4)*32)
        statuses=[row_status(r,self.episodes) for r in self.rows]
        for i,row in enumerate(self.rows):
            pos=('left','center','right')[row['layout_colors_left_to_right'].index(row['target'])]
            for j,text in enumerate([str(i+1),COLORS_ZH[row['target']],POSITIONS_ZH[pos],STATE_ZH[statuses[i]]]):self.plan_table.setItem(i,j,W.QTableWidgetItem(text))
        if self.auto_select and self.has_scanned:
            self.selected=next((i for i,s in enumerate(statuses) if s!='accepted'),0);self.auto_select=False
        self.selected=min(self.selected,len(self.rows)-1);self.plan_table.selectRow(self.selected);self.plan_table.blockSignals(False)
        self.progress.setText(f"当前计划：{sum(s=='accepted' for s in statuses)} / {len(self.rows)} 合格成功（试采与正式计划分开统计）")
        row=self.rows[self.selected];pos=('左边','中间','右边')[row['layout_colors_left_to_right'].index(row['target'])]
        self.target.setText(f"{COLORS_ZH[row['target']]}提示 → 触碰{pos}方块")
        self.target.setStyleSheet('font-size:21px;font-weight:700;padding:7px;color:'+{'red':'#be3b3b','blue':'#196aa7','green':'#18835b'}[row['target']]+';')
        self.spec.setText('左 → 右：'+' / '.join(COLORS_ZH[c] for c in row['layout_colors_left_to_right'])+
                          f"\n{SPLITS[row['split']]} · 重复 {row['repeat']}\n布局：{row['layout_id']}")
        self.spec.setToolTip('完整分组编号：'+row['group_id'])

    def select_plan(self,row,column):
        if self.running():return
        self.selected=row;self.auto_select=False;self.refresh_plan()

    def choose_next(self):
        if not self.running():self.auto_select=True;self.refresh_plan()

    def restore_selection(self,saved):
        row=saved.get('selected_trial')
        if not row:return
        self.plan_path=saved.get('plan_path') or self.plan_path
        mode=saved.get('plan_mode',0 if row.get('split')=='pilot' else 1)
        self.mode.setCurrentIndex(mode)
        if mode==1:self.change_plan(1)
        for i,candidate in enumerate(self.rows):
            if identity(candidate)==identity(row):
                self.selected=i;self.auto_select=False;break
        self.operator.setText(saved.get('operator','operator01'));self.refresh_plan()

    def change_plan(self,index):
        if self.running():return
        try:self.rows=pilot_rows() if index==0 else read_plan(self.plan_path or Path.home()/'agx_arm_ws/rc3_capture_config/collection_plan_48.jsonl',self.cfg)
        except Exception as exc:
            self.show_error(str(exc));self.mode.blockSignals(True);self.mode.setCurrentIndex(0);self.mode.blockSignals(False);self.rows=pilot_rows()
        self.selected=0;self.auto_select=True;self.refresh_plan()

    def browse_plan(self):
        if self.running():return
        path,_=W.QFileDialog.getOpenFileName(self,'选择采集计划',str(Path.home()/'agx_arm_ws/rc3_capture_config'),'JSON Lines (*.jsonl)')
        if path:
            try:read_plan(path,self.cfg)
            except Exception as exc:self.show_error(str(exc));return
            self.plan_path=path;self.mode.setCurrentIndex(1);self.change_plan(1)

    def running(self):return self.proc is not None and self.proc.state()!=C.QProcess.NotRunning

    def start_capture(self):
        if self.running() or self.external:return
        if self.pea_panel.recording() or self.control_busy():self.show_error('PEA 正在录制或机械臂正在手动移动，请先结束。');return
        row=self.rows[self.selected];state=row_status(row,self.episodes)
        if state=='pending':
            e=next(e for e in self.episodes if identity(e)==identity(row) and e['state']=='pending');self.open_review(e['path']);return
        if state in ('accepted','issue'):
            self.show_error('本条已合格或需要先复核，请选择待采目标。');return
        required=[k for k,s in self.cfg['streams'].items() if s['required']]
        if any(not self.live.get(k,{}).get('fresh') for k in required):
            self.show_error('请先确认两路相机和关节反馈均在线。');return
        if shutil.disk_usage(self.cfg['output_root']).free<1024**3:self.show_error('剩余空间不足 1 GiB');return
        operator=self.operator.text().strip()
        if not operator:self.show_error('请填写操作者');return
        episode='rc3_'+row['target']+'_'+time.strftime('%Y%m%dT%H%M%S')+'_'+uuid.uuid4().hex[:6]
        self.owned_path=str(Path(self.cfg['output_root'])/episode);self.events=[];self.next_stage=None;self.waiting=True;self.sealing=False;self.error.clear()
        self.record_started=time.monotonic()
        import yaml
        record_cfg=copy.deepcopy(self.cfg)
        record_cfg['image_storage']=dict(codec='jpeg',jpeg_quality=95,chroma_subsampling='444') if self.image_storage_choice.currentIndex()==0 else dict(codec='raw')
        record_config_path=self.log_root/(episode+'_config.yaml')
        record_config_path.write_text(yaml.safe_dump(record_cfg,allow_unicode=True,sort_keys=False))
        args=['-u','-m','piperx_shell_capture.rc3','--config',str(record_config_path),'record','--episode',episode,
              '--layout',row['layout_id'],'--group',row['group_id'],'--target',row['target'],'--layout-colors',*row['layout_colors_left_to_right'],
              '--repeat',str(row['repeat']),'--split',row['split'],'--operator',operator,'--mode','native_replay',
              '--teach-after-choices','--defer-contact-annotation','--gui-events']
        if self.mode.currentIndex()==1:
            from .core import sha256
            # record-plan retains the exact plan path/hash/trial provenance.
            plan=str(Path(self.plan_path or Path.home()/'agx_arm_ws/rc3_capture_config/collection_plan_48.jsonl').resolve())
            args=['-u','-m','piperx_shell_capture.rc3','--config',str(record_config_path),'record-plan',plan,'--trial',str(row['trial']),
                  '--episode',episode,'--operator',operator,'--mode','native_replay','--teach-after-choices','--defer-contact-annotation','--gui-events']
        self.proc=C.QProcess(self);self.decoder=codecs.getincrementaldecoder('utf-8')();self.buffer=''
        self.log_file=(self.log_root/(episode+'.log')).open('w',buffering=1)
        self.proc.setProcessChannelMode(C.QProcess.MergedChannels);self.proc.readyReadStandardOutput.connect(self.read_output)
        self.proc.finished.connect(self.capture_finished);self.proc.errorOccurred.connect(self.process_error)
        self.stage_label.setText('正在启动电脑录制…');self.hint.setText('正在检查输入与创建数据文件。')
        self.show_rc3(self.rc3_capture_page)
        self.collection_strategies.setEnabled(False)
        self.proc.start(sys.executable,args)

    def process_error(self,error):
        self.show_error(self.proc.errorString() if self.proc else '录制进程错误')
        if error==C.QProcess.FailedToStart and self.proc:self.capture_finished(-1,C.QProcess.CrashExit)

    def read_output(self):
        if not self.proc:return
        text=self.decoder.decode(bytes(self.proc.readAllStandardOutput()))
        if self.log_file:self.log_file.write(text)
        self.console.moveCursor(G.QTextCursor.End);self.console.insertPlainText(text);self.buffer+=text
        while '\n' in self.buffer:
            line,self.buffer=self.buffer.split('\n',1)
            if line.startswith('@capture '):
                try:self.recorder_event(json.loads(line[len('@capture '):]))
                except (ValueError,KeyError) as exc:self.show_error('阶段消息无效：'+str(exc))

    def recorder_event(self,event):
        if event['type']=='state':
            self.next_stage=event['next_stage'];self.events=event['events'];self.waiting=False;self.sealing=False
            if self.next_stage in STAGES:self.steps.setCurrentRow(STAGES.index(self.next_stage))
            self.show_stage()
            self.refresh_live()
        elif event['type']=='rejected':self.waiting=False;self.sealing=False;self.show_error('本步未执行：'+event['message'])
        elif event['type']=='saved':self.stage_label.setText('文件已保存');self.sealing=True;self.steps.setCurrentRow(9)

    def show_stage(self):
        row=self.rows[self.selected];color=COLORS_ZH[row['target']];position=('左边','中间','右边')[row['layout_colors_left_to_right'].index(row['target'])]
        texts={
            'cue_start':('展示颜色提示',f'在中央展示额外{color}样块，候选仍遮挡。两路可见提示、手退出、机械臂静止后点击。','提示已摆好，开始展示'),
            'cue_end':('结束展示',f'保持展示{color}提示达到下方时长，点击后再拿走提示。','展示结束，开始移除'),
            'cue_removed':('确认提示已移除','提示完全离开两路画面，候选继续遮挡；此后开始空白等待。','提示已完全移走'),
            'choices_ready':('显露并摆准候选','空白等待完成后显露候选，按左→右的颜色映射摆准，再点击。','候选已摆准'),
            'teaching_start':('进入手动示教准备段',f'先点击本按钮标记，再按已验证的本体方式开始手拖示教，目标是{position}{color}方块。','标记准备段，然后手动示教'),
            'teaching_end':('正在手动示教 · 准备段','这一遍不作为训练动作。完成并结束本体记录，回到电脑点击；拖动时无需按键。','本体示教已结束'),
            'execute_ready':('正式回放准备','复原候选位置，手和工具退出，机械臂停稳至少 1 秒，再点击。','已清场停稳，进入 execute_ready'),
            'execute_start':('标记正式回放开始','保持静止达到下方时长，先点击标记。看到下一步“正式回放录制中”后，才现场按按钮回放。','标记 execute_start，再现场回放'),
            'first_contact':('正式回放录制中',f'现在可现场按本体按钮回放，目标{position}{color}方块。退开观察；回放结束并停稳后再点保存，接触/完成稍后看录像补标。','回放已结束，保存并补标'),
        }
        title,hint,button=texts.get(self.next_stage,('等待录制','请查看日志。','等待'))
        self.stage_label.setText(title);self.hint.setText(hint);self.action_button.setText(button)

    def advance(self):
        if not self.running() or self.waiting or self.sealing:return
        self.send('done' if self.next_stage in ('teaching_end','first_contact') else '')

    def send(self,text):
        if not self.running():return
        self.error.clear();self.waiting=True
        if text=='abort' or (text=='done' and self.next_stage=='first_contact'):
            self.sealing=True;self.stage_label.setText('正在保存与校验…');self.hint.setText('录制正在收尾，请等待原始文件检查完成。')
        self.proc.write((text+'\n').encode())

    def capture_finished(self,code,status):
        self.read_output()
        if self.log_file:self.log_file.close();self.log_file=None
        self.proc.deleteLater();self.proc=None;self.waiting=False;self.sealing=False;self.next_stage=None
        self.collection_strategies.setEnabled(True)
        path=self.owned_path
        if path and (Path(path)/'episode.json').exists():
            meta=json.loads((Path(path)/'episode.json').read_text())
            if meta['status']=='pending_annotation' and (Path(path)/'checksums.json').exists():
                self.stage_label.setText('录制已保存 · 等待补标');self.hint.setText('在录像中选正式回放的接触和完成帧，再确认真实结果。')
                if not self.close_requested:self.open_review(path)
            else:self.stage_label.setText('本条已结束并保留');self.hint.setText(f"状态：{meta['status']}，结果：{meta.get('outcome')}。可在数据列表查看。")
        else:self.show_error(f'录制未创建数据文件，退出码 {code}；请查看日志。')
        self.scan()
        if self.close_requested and self.job is None and not self.queue:self.close()

    def refresh_live(self):
        self.live=self.store.snapshot()
        stop_text = '急停已锁定（需支撑）' if self.control_panel.latch.read()['latched'] else '电子急停（可能卸力）'
        if not self.control_panel.cfg.get('integrated_control'):
            stop_text += ' · Esc'
        self.global_stop.setText(('右臂 · ' if len(self.control_panels) > 1 else '') + stop_text)
        required=[k for k,s in self.cfg['streams'].items() if s['required']]
        fresh=all(self.live.get(k,{}).get('fresh') for k in required)
        self.connection.setText('● 输入在线' if fresh else '● 等待输入 / 数据过期')
        self.connection.setStyleSheet('font-weight:700;color:'+('#138367' if fresh else '#b56726')+';')
        self.rc3_cameras.update_frames(self.live)
        self.quest_cameras.update_frames(self.live)
        lines=[];j=self.live.get('joints')
        if j:
            msg=j['msg'];q=dict(zip(msg.name,msg.position))
            lines.append(f"关节 {j['hz']:.1f} Hz · 年龄 {j['age']*1000:.0f} ms · "+'  '.join(f'J{i} {math.degrees(q.get(f"joint{i}",0)):.1f}°' for i in range(1,7)))
            if self.cfg['gripper_joint'] in q:lines.append(f"夹爪原始反馈 {q[self.cfg['gripper_joint']]*1000:.2f} mm")
        tcp=self.live.get('tcp')
        if tcp:
            p=tcp['msg'].pose.position;lines.append(f'末端原始反馈 X {p.x*1000:.1f} / Y {p.y*1000:.1f} / Z {p.z*1000:.1f} mm（工具偏移未标定）')
        arm=self.live.get('arm_status')
        if arm:
            fields={v.key:v.value for entry in arm['msg'].status for v in entry.values}
            lines.append(f"控制 {fields.get('ctrl_mode','—')} · 本体示教状态 {fields.get('teach_status','—')} · 运动状态 {fields.get('motion_status','—')} · 错误码 {fields.get('err_status','—')}")
        self.feedback.setText('\n'.join(lines) or '等待关节反馈')
        root=Path(self.cfg['output_root']);root.mkdir(parents=True,exist_ok=True)
        free=shutil.disk_usage(root).free/1024**3
        elapsed=''
        if self.running() and self.events:
            elapsed=f" · 当前阶段 {(time.monotonic_ns()-self.events[-1]['monotonic_ns'])/1e9:.1f}s"
        if self.running() and self.record_started:
            if time.monotonic()-self.storage_updated>1:
                raw=Path(self.owned_path)/'raw'
                total=sum(p.stat().st_size for p in raw.glob('*') if p.is_file()) if raw.exists() else 0
                self.storage_cached=f' · 本条已写入 {total/1024**3:.2f} GiB';self.storage_updated=time.monotonic()
            elapsed=f' · 本条 {time.monotonic()-self.record_started:.0f}s'+elapsed+self.storage_cached
        self.storage.setText(f'剩余空间 {free:.1f} GiB'+elapsed+'  |  数据保存在 '+str(root))
        owned=self.running();state=row_status(self.rows[self.selected],self.episodes)
        self.start_button.setText('打开待补标记录' if state=='pending' else '开始新一条')
        self.start_button.setEnabled(not owned and not self.external and not self.pea_panel.recording() and not self.control_busy() and (state=='pending' or (state in ('todo','retry') and fresh and free>=1)))
        self.mode.setEnabled(not owned);self.plan_table.setEnabled(not owned);self.operator.setEnabled(not owned);self.image_storage_choice.setEnabled(not owned)
        remaining=wait_remaining(self.cfg,self.next_stage,self.events,time.monotonic_ns()) if owned and self.next_stage else 0
        self.timer_label.setText(f'最短等待剩余 {remaining:.1f} 秒' if remaining>0 else ('等待时长已满足，请确认现场状态后点击。' if owned and self.next_stage else ''))
        self.action_button.setEnabled(owned and not self.waiting and not self.sealing and remaining<=0)
        self.abort_button.setEnabled(owned and not self.sealing)
        if self.state_path and time.monotonic()-self.state_written>2:
            from .core import atomic_json
            path=Path(self.state_path);path.parent.mkdir(parents=True,exist_ok=True)
            atomic_json(path,dict(pid=os.getpid(),read_only_robot_interface=not ((self.pea_panel.recording() and self.pea_panel.cfg['hardware']['commissioned']) or self.control_busy()),simulated=self.cfg['simulated'],
                manual_control_moving=self.control_busy(),
                pea_recording=self.pea_panel.recording(),pea_hardware_commissioned=self.pea_panel.cfg['hardware']['commissioned'],
                counts=self.counts,selected_trial=self.rows[self.selected],recording=owned,
                operator=self.operator.text(),plan_mode=self.mode.currentIndex(),plan_path=self.plan_path,
                image_storage='jpeg95_444' if self.image_storage_choice.currentIndex()==0 else 'raw',
                episode=self.owned_path,next_stage=self.next_stage,sealing=self.sealing,
                live={k:{name:value for name,value in entry.items() if name!='msg'} for k,entry in self.live.items()},
                free_GiB=free,saved_at_unix=time.time()))
            self.state_written=time.monotonic()
        if self.screenshot_path and fresh and self.counts:
            path=Path(self.screenshot_path);path.parent.mkdir(parents=True,exist_ok=True)
            if self.grab().save(str(path)):self.screenshot_path=None

    def selected_episode(self):
        row=self.history.currentRow() if hasattr(self,'history') else -1
        return self.episodes[row] if 0<=row<len(self.episodes) else None

    def open_review(self,path):
        if self.running():self.show_error('当前录制仍在保存，请等待完成后补标。');return
        self.show_rc3(self.review_page);self.review_placeholder.setText('正在读取两路录像索引…')
        from .annotation_gui import prepare_review,make_window
        def prepared(data):
            if self.close_requested:return
            if self.review_widget:
                self.review_layout.removeWidget(self.review_widget);self.review_widget.close();self.review_widget.deleteLater()
            self.review_placeholder.hide();self.current_review=str(path)
            self.review_widget=make_window(path,self.operator.text().strip() or 'operator01',prepared=data,
                                          save_handler=lambda fn,ok,bad:self.submit(fn,ok,bad,'review-save'),on_saved=self.review_saved)
            self.review_layout.addWidget(self.review_widget);self.review_widget.show()
        self.submit(lambda:prepare_review(path),prepared)

    def review_saved(self,report):
        self.auto_select=True;self.scan()
        self.stage_label.setText('补标已保存 · '+('质量通过' if report['data_quality_pass'] else '需要复核'))
        self.data_result.setText('补标已保存，可在数据列表检查或导出。')

    def review_selected(self):
        e=self.selected_episode()
        if e:self.open_review(e['path'])

    def inspect_selected(self):
        e=self.selected_episode()
        if not e:return
        if e['state']=='recording':self.show_error('请等本条录制结束再检查。');return
        from .quality import inspect_episode
        def done(report):
            self.data_result.setText(('质量检查通过' if report['data_quality_pass'] else '未通过：'+'；'.join(report['errors']))+
                                    '\n'+'；'.join(report['warnings']));self.scan()
        self.submit(lambda:inspect_episode(e['path']),done)

    def export_selected(self):
        e=self.selected_episode()
        if e:self.start_export(e['path'])

    def start_export(self,path):
        self.data_result.setText('正在导出过滤后的训练数据…')
        self.submit(lambda:ensure_export(path),lambda output:self.data_result.setText('导出完成：'+output),lambda error:self.data_result.setText('导出未完成：'+error),'export')

    def open_directory(self):
        e=self.selected_episode()
        if e:G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(e['path']))

    def show_error(self,message):
        self.error.setText(message);self.data_result.setText(message)

    def closeEvent(self,event):
        if self.quest_teleop is not None and self.quest_teleop.active():
            self.close_requested = True
            self.quest_teleop.stop()
            event.ignore()
            return
        if self.control_busy() or any(panel.jobs for panel in self.control_panels):
            self.close_requested = True
            for panel in self.control_panels:
                panel.release_motion()
            event.ignore()
            return
        if self.pea_panel.recording():
            if not self.close_requested:
                answer=W.QMessageBox.question(self,'PEA 正在录制','中止并保留 PEA 本条记录后关闭？机械臂仍需现场确认停止。',W.QMessageBox.Yes|W.QMessageBox.Cancel,W.QMessageBox.Cancel)
                if answer!=W.QMessageBox.Yes:event.ignore();return
                self.close_requested=True;self.pea_panel.abort()
            event.ignore();return
        if self.running():
            if not self.close_requested:
                answer=W.QMessageBox.question(self,'正在录制','结束本条并保留为中止后关闭平台？机械臂运动仍需现场处理。',W.QMessageBox.Yes|W.QMessageBox.Cancel,W.QMessageBox.Cancel)
                if answer!=W.QMessageBox.Yes:event.ignore();return
                self.close_requested=True;self.send('abort')
            event.ignore();return
        if self.job is not None or self.queue:
            self.close_requested=True;self.footer.setText('等待文件操作完成后关闭…');event.ignore();return
        if not all(panel.shutdown() for panel in self.control_panels):self.close_requested=True;event.ignore();return
        self.pulse.stop();self.scan_timer.stop();self.pea_panel.timer.stop()
        if self.review_widget:self.review_widget.close()
        event.accept()


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=str(Path.home()/'agx_arm_ws/rc3_capture_config/hardware.yaml'))
    parser.add_argument('--control-tab',action='store_true')
    parser.add_argument('--plan');parser.add_argument('--screenshot');parser.add_argument('--state-file');parser.add_argument('--pea-config');parser.add_argument('--control-config');args=parser.parse_args(argv)
    cfg=load_config(Path(args.config).expanduser())
    if cfg['schema']!='piperx.rc3.config.v1':raise ValueError('当前平台仅支持 RC3')
    if cfg['simulated']:
        from .mock import verify_mock
        verify_mock(cfg)
    app=W.QApplication(sys.argv[:1]);app.setApplicationName('RC3 Collection Platform')
    lock_dir=Path.home()/'.cache/piperx_collection';lock_dir.mkdir(parents=True,exist_ok=True)
    lock=C.QLockFile(str(lock_dir/('platform_mock.lock' if cfg['simulated'] else 'platform.lock')))
    if not lock.tryLock(100):W.QMessageBox.information(None,'平台已运行','请使用已经打开的 PiPER-X 数据采集工作台。');return 0
    store=LiveStore();reader=ROSReader(cfg,store,include_left=not cfg['simulated'])
    window=PlatformWindow(args.config,cfg,store,args.plan,args.pea_config,args.control_config)
    window.state_path=args.state_file or str(window.log_root/('latest_mock.json' if cfg['simulated'] else 'latest.json'))
    state=Path(window.state_path)
    if state.exists():
        try:window.restore_selection(json.loads(state.read_text()))
        except Exception as exc:window.show_error('恢复上次选择失败：'+str(exc))
    if args.control_tab:
        window.tabs.setCurrentWidget(window.control_page)
    window.screenshot_path=args.screenshot;window.show()
    for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:window.close())
    try:return app.exec_()
    finally:reader.close();lock.unlock()


if __name__=='__main__':raise SystemExit(main())
