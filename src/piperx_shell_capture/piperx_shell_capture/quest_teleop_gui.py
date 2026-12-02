"""Quest teleoperation switch for the collection workbench."""

import json
import sys

from PyQt5 import QtCore as C, QtWidgets as W


class QuestTeleopBar(W.QWidget):
    idle = C.pyqtSignal()

    def __init__(self, unavailable, parent=None):
        super().__init__(parent)
        self.unavailable = unavailable
        self.process = C.QProcess(self)
        self.process.setProcessChannelMode(C.QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.read_status)
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(self.process_error)
        self.pending = b''
        self.stopping = False
        self.reported = False

        self.setSizePolicy(W.QSizePolicy.Preferred, W.QSizePolicy.Maximum)
        layout = W.QHBoxLayout(self)
        layout.setContentsMargins(9, 7, 9, 0)
        self.mode = W.QComboBox()
        self.mode.setAccessibleName('Quest 遥操模式')
        self.mode.addItem('双臂高跟随模式', 'dual')
        self.mode.addItem('右臂高跟随模式', 'right')
        layout.addWidget(self.mode)
        self.toggle = W.QPushButton('开启 Quest 遥操')
        self.toggle.clicked.connect(self.toggle_session)
        layout.addWidget(self.toggle)
        self.message = W.QLabel('USB 连接 Quest 并允许调试后可启动。')
        self.message.setTextFormat(C.Qt.PlainText)
        self.message.setWordWrap(True)
        layout.addWidget(self.message, 1)

    def active(self):
        return self.process.state() != C.QProcess.NotRunning

    def toggle_session(self):
        if self.active():
            self.stop()
            return
        reason = self.unavailable()
        if reason:
            self.message.setText(reason)
            return
        self.pending = b''
        self.stopping = self.reported = False
        self.mode.setEnabled(False)
        self.toggle.setText('关闭 Quest 遥操')
        self.message.setText('正在启动 Quest 遥操…')
        self.process.start(sys.executable, ['-u', '-m', 'piperx_shell_capture.quest_teleop',
                                            self.mode.currentData(), '--managed'])

    def stop(self):
        if self.active() and not self.stopping:
            self.stopping = True
            self.toggle.setEnabled(False)
            self.message.setText('正在关闭 Quest 遥操…')
            self.process.closeWriteChannel()

    def read_status(self):
        self.pending += bytes(self.process.readAllStandardOutput())
        lines = self.pending.split(b'\n')
        self.pending = lines.pop()
        for line in lines:
            if line.startswith(b'@quest '):
                state = json.loads(line[len(b'@quest '):])
                if state['phase'] in ('error', 'idle'):
                    self.reported = True
                elif self.stopping:
                    continue
                self.message.setText(state['message'])

    def finished(self, code, _exit_status):
        self.read_status()
        self.mode.setEnabled(True)
        self.toggle.setText('开启 Quest 遥操')
        self.toggle.setEnabled(True)
        if not self.reported:
            self.message.setText(f'Quest 启动程序退出（{code}）。')
        self.idle.emit()

    def process_error(self, error):
        if error == C.QProcess.FailedToStart:
            self.finished(-1, C.QProcess.CrashExit)
