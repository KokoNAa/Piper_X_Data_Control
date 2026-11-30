"""Offline Qt frame review. No ROS node, publishers, CAN, or robot replay."""
import bisect
import json
from pathlib import Path
import sqlite3
import sys

from .annotations import frame_index, frame_reference, load_episode_metadata, save_review


class BagImages:
    def __init__(self, directory, config):
        self.config = config
        self.databases = []
        for path in sorted((Path(directory)/'raw').glob('*.db3')):
            connection = sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True)
            topics = dict(connection.execute('SELECT name,id FROM topics'))
            self.databases.append((connection, topics))
        if not self.databases:
            raise ValueError('No closed sqlite3 rosbag found')

    def image(self, ref):
        import cv2
        import numpy as np
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        spec = self.config['streams'][ref['stream']]
        payloads = []
        for database, topics in self.databases:
            if spec['topic'] in topics:
                payloads.extend(database.execute('SELECT data FROM messages WHERE topic_id=? AND timestamp=? LIMIT 2',
                                (topics[spec['topic']], ref['receive_ros_ns'])).fetchall())
        if len(payloads) != 1:
            raise ValueError('Frame missing or ambiguous in raw bag; annotation cannot use it')
        msg = deserialize_message(payloads[0][0], get_message(spec['type']))
        if spec['type'] == 'sensor_msgs/msg/CompressedImage':
            decoded = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if decoded is None:
                raise ValueError('Compressed frame cannot be decoded')
            return cv2.cvtColor(decoded, cv2.COLOR_BGR2RGB)
        if msg.encoding not in ('rgb8', 'bgr8'):
            raise ValueError(f'Unsupported review image encoding: {msg.encoding}')
        pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        pixels = pixels[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        return np.ascontiguousarray(pixels if msg.encoding == 'rgb8' else pixels[:, :, ::-1])

    def close(self):
        for database, _ in self.databases:
            database.close()


def prepare_review(directory):
    directory=Path(directory).expanduser().resolve()
    base=json.loads((directory/'episode.json').read_text())
    if not base.get('deferred_contact_annotation') or base['status']!='pending_annotation':
        raise ValueError('请选择已保存、可补标的两遍采集记录')
    if not (directory/'checksums.json').exists():raise ValueError('原始文件校验尚未完成')
    return dict(base=base,effective=load_episode_metadata(directory),frames=frame_index(directory,base))


def make_window(directory, annotator, prepared=None, save_handler=None, on_saved=None):
    from PyQt5.QtCore import Qt, QTimer
    from PyQt5.QtGui import QImage, QPixmap, QKeySequence
    from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
        QSlider, QComboBox, QCheckBox, QMessageBox, QShortcut, QScrollArea, QApplication)

    class ReviewWindow(QWidget):
        def __init__(self):
            super().__init__()
            self.directory = Path(directory).expanduser().resolve()
            data=prepared or prepare_review(self.directory)
            self.base = data['base']
            if not self.base.get('deferred_contact_annotation') or self.base['status'] != 'pending_annotation':
                raise ValueError('Choose a deferred drag episode saved with done, not a live/aborted recording')
            if not (self.directory/'checksums.json').exists():
                raise ValueError('Recorder has not finished sealing the source files')
            self.effective = data['effective']
            self.frames = data['frames']
            if any(not rows for rows in self.frames.values()):
                raise ValueError('Both camera streams are required for review')
            self.times = {key: [r['receive_monotonic_ns'] for r in rows] for key, rows in self.frames.items()}
            self.images = BagImages(self.directory, self.base['config'])
            self.events = {e['event']: e['monotonic_ns'] for e in self.base['events']}
            if 'execute_start' not in self.events:
                raise ValueError('Missing execute_start')
            self.markers = dict(self.effective.get('offline_review', {}).get('frames', {}))
            self.setWindowTitle('RC3 录像补标 — '+self.base['episode_id'])
            screen = QApplication.primaryScreen().availableGeometry()
            self.resize(min(1240,screen.width()-40), min(900,screen.height()-60))
            outer = QVBoxLayout(self)
            scroll = QScrollArea(); scroll.setWidgetResizable(True)
            content = QWidget(); layout = QVBoxLayout(content)
            scroll.setWidget(content); outer.addWidget(scroll)
            title = QLabel(('软件测试数据（合成画面，非实机示范）\n' if self.base['simulated'] else '')+
                           '录像补标：选择实际首次接触帧与保持完成帧\n'+self.base['episode_id'])
            title.setStyleSheet('font-size:18px;font-weight:bold;')
            layout.addWidget(title)
            layout.addWidget(QLabel('离线看图，不会让机械臂运动。左右键逐帧，空格播放/暂停；可切换定时视角。'))
            if self.base['config'].get('workflow') == 'rc3_teach_then_replay':
                layout.addWidget(QLabel('本条包含两遍：手拖示教属于准备段；只补标 execute_start 后的正式回放。训练导出会排除准备段。'))
            image_row = QHBoxLayout(); self.views = {}
            for key in self.frames:
                column = QVBoxLayout(); caption = QLabel('固定 D435' if key == 'fixed_rgb' else '腕部 D405')
                picture = QLabel(); picture.setMinimumSize(400, 280); picture.setAlignment(Qt.AlignCenter)
                picture.setStyleSheet('background:#182028;color:white;')
                column.addWidget(caption); column.addWidget(picture); image_row.addLayout(column)
                self.views[key] = (caption, picture)
            layout.addLayout(image_row)
            self.clock = QLabel(); layout.addWidget(self.clock)
            timeline = QHBoxLayout(); self.master = QComboBox()
            for key in self.frames:
                self.master.addItem('定时视角：固定 D435' if key == 'fixed_rgb' else '定时视角：腕部 D405', key)
            timeline.addWidget(self.master)
            self.slider = QSlider(Qt.Horizontal); timeline.addWidget(self.slider, 1); layout.addLayout(timeline)
            controls = QHBoxLayout()
            def button(text, action):
                widget = QPushButton(text); widget.clicked.connect(action); controls.addWidget(widget); return widget
            button('上一帧 ←', lambda: self.step(-1)); self.play_button = button('播放 / 暂停（空格）', self.toggle)
            button('下一帧 →', lambda: self.step(1)); button('跳到提示开始', lambda: self.jump('cue_start'))
            button('跳到执行开始', lambda: self.jump('execute_start'))
            layout.addLayout(controls)
            marks = QHBoxLayout()
            for text, label in [('此帧是首次接触（C）', 'first_contact'), ('此帧是保持完成（D）', 'task_complete')]:
                b = QPushButton(text); b.clicked.connect(lambda _, k=label: self.mark(k)); marks.addWidget(b)
            clear = QPushButton('清除标点'); clear.clicked.connect(self.clear_marks); marks.addWidget(clear)
            layout.addLayout(marks); self.marker_text = QLabel(); layout.addWidget(self.marker_text)
            results = QHBoxLayout(); self.outcome = QComboBox()
            for label, value in [('请选择实际结果', None), ('成功', 'success'), ('失败', 'failure'), ('无法确认', 'uncertain')]:
                self.outcome.addItem(label, value)
            self.touched = QComboBox()
            for label, value in [('实际触碰颜色：未确认', None), ('红色 red', 'red'), ('绿色 green', 'green'), ('蓝色 blue', 'blue')]:
                self.touched.addItem(label, value)
            results.addWidget(self.outcome); results.addWidget(self.touched); layout.addLayout(results)
            self.checks = {}
            for key, text in [('both_views_reviewed', '已查看固定和腕部两路录像'),
                              ('contact_and_hold_visible', '能够确认实际接触并持续保持；不是靠时间猜测'),
                              ('no_other_contact', '确认没有触碰其他候选')]:
                check = QCheckBox(text); layout.addWidget(check); self.checks[key] = check
            layout.addWidget(QLabel('看不清接触时请选“无法确认”，不要猜标点。失败/无法确认可以清除标点后保存。'))
            self.save_button = QPushButton('保存补标并检查数据'); self.save_button.clicked.connect(self.save); layout.addWidget(self.save_button)
            self.result = QLabel('待补标；此时禁止训练导出。原始录像和在线事件不会被修改。')
            self.result.setWordWrap(True); layout.addWidget(self.result)
            self.timer = QTimer(self); self.timer.setInterval(33); self.timer.timeout.connect(self.play_step)
            self.shortcuts = []
            for key, action in [('Left', lambda: self.step(-1)), ('Right', lambda: self.step(1)),
                                ('Space', self.toggle), ('C', lambda: self.mark('first_contact')),
                                ('D', lambda: self.mark('task_complete'))]:
                shortcut = QShortcut(QKeySequence(key), self); shortcut.activated.connect(action); self.shortcuts.append(shortcut)
            self.slider.valueChanged.connect(self.show_frame)
            self.master.currentIndexChanged.connect(self.change_master)
            self.slider.setRange(0, len(self.frames[self.master.currentData()])-1)
            self.jump('execute_start'); self.show_markers()

        def selected(self):
            return self.frames[self.master.currentData()][self.slider.value()]

        def change_master(self):
            self.timer.stop()
            self.slider.setRange(0, len(self.frames[self.master.currentData()])-1)
            self.jump('execute_start'); self.show_frame()

        def jump(self, event):
            self.timer.stop()
            index = bisect.bisect_left(self.times[self.master.currentData()], self.events[event])
            self.slider.setValue(min(index, self.slider.maximum())); self.show_frame()

        def step(self, count):
            self.timer.stop(); self.slider.setValue(max(0, min(self.slider.maximum(), self.slider.value()+count)))

        def play_step(self):
            if self.slider.value() >= self.slider.maximum(): self.timer.stop()
            else: self.slider.setValue(self.slider.value()+1)

        def toggle(self):
            self.timer.stop() if self.timer.isActive() else self.timer.start()

        def show_frame(self):
            row = self.selected(); now = row['receive_monotonic_ns']
            self.clock.setText(f"帧 {self.slider.value()+1}/{self.slider.maximum()+1}  |  录制后 {(now-self.base['start_monotonic_ns'])/1e9:.3f}s"
                               f"  |  execute_start 后 {(now-self.events['execute_start'])/1e9:+.3f}s")
            for key, (caption, picture) in self.views.items():
                i = bisect.bisect_right(self.times[key], now)-1
                if i < 0 or (now-self.times[key][i])/1e9 > self.base['config']['quality']['stale_seconds']:
                    picture.clear(); picture.setText('该时刻没有及时的相机帧'); continue
                ref = self.frames[key][i]
                try:
                    pixels = self.images.image(ref); h, w = pixels.shape[:2]
                    qimage = QImage(pixels.data, w, h, pixels.strides[0], QImage.Format_RGB888).copy()
                    picture.setPixmap(QPixmap.fromImage(qimage).scaled(picture.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
                    caption.setText(('固定 D435' if key == 'fixed_rgb' else '腕部 D405')+
                                    f'  帧 {i+1}  相对定时视角 {(ref["receive_monotonic_ns"]-now)/1e6:+.1f}ms')
                except Exception as exc:
                    self.timer.stop(); picture.clear(); picture.setText(str(exc))

        def mark(self, label):
            self.timer.stop(); row = self.selected()
            if not self.events['execute_start'] < row['receive_monotonic_ns'] < self.events['episode_end']:
                QMessageBox.warning(self, '选帧范围', '请选择 execute_start 之后、录制结束之前的帧。'); return
            try: self.images.image(row)
            except Exception as exc:
                QMessageBox.warning(self, '无法使用此帧', str(exc)); return
            self.markers[label] = frame_reference(row); self.show_markers()

        def clear_marks(self):
            self.markers.clear(); self.show_markers()

        def show_markers(self):
            text = []
            for key, label in [('first_contact','首次接触'),('task_complete','保持完成')]:
                ref = self.markers.get(key)
                text.append(label+(': 未选' if ref is None else f": 执行后 {(ref['receive_monotonic_ns']-self.events['execute_start'])/1e9:.3f}s ({ref['stream']} 帧 {ref['frame_index']+1})"))
            self.marker_text.setText('  |  '.join(text))

        def save(self):
            self.timer.stop()
            review = dict(annotator=annotator, outcome=self.outcome.currentData(), touched_target=self.touched.currentData(),
                          frames=dict(self.markers), **{k:v.isChecked() for k,v in self.checks.items()})
            self.save_button.setEnabled(False)
            self.result.setText('正在保存补标并检查数据…')
            if save_handler:
                save_handler(lambda:save_review(self.directory,review),self.saved,self.save_error)
            else:
                try:self.saved(save_review(self.directory,review))
                except Exception as exc:self.save_error(str(exc))

        def saved(self, report):
                self.save_button.setEnabled(True)
                self.result.setText('已保存补标 '+str(report['annotation_revision'])+'\n'+
                    ('数据质量检查通过；仍需确认手部遮挡和训练适用性。' if report['data_quality_pass'] else
                     '未通过质量检查：'+'；'.join(report['errors']))+
                    f"\n训练候选：{report['training_candidate']}")
                print(json.dumps(report, ensure_ascii=False), flush=True)
                if on_saved:on_saved(report)

        def save_error(self,message):
            self.save_button.setEnabled(True)
            self.result.setText('尚未保存：'+message)
            QMessageBox.warning(self,'尚未保存',message)

        def closeEvent(self, event):
            self.timer.stop(); self.images.close(); event.accept()

    return ReviewWindow()


def run_review(directory, annotator='operator01'):
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication(sys.argv[:1])
    window = make_window(directory, annotator); window.show()
    return app.exec_()
