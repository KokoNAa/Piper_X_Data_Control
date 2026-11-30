"""Read-only joint and gripper feedback for both PiPER-X arms."""
import math
from pathlib import Path

from PyQt5 import QtCore as C, QtWidgets as W


def dual_feedback_tab(store, parent=None):
    panel = W.QWidget(parent)
    layout = W.QVBoxLayout(panel)
    summary = W.QLabel()
    layout.addWidget(summary)

    names = [f'joint{axis}' for axis in range(1, 7)]
    rows = [f'J{i} (°)' for i in range(1, 7)] + ['夹爪 (mm)']
    positions = W.QTableWidget(len(rows), 2, panel)
    positions.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
    positions.setVerticalHeaderLabels(rows)
    positions.setHorizontalHeaderLabels(['左臂', '右臂'])
    positions.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
    layout.addWidget(positions)
    data_cells = []
    for column in range(2):
        cells = []
        for row in range(len(rows)):
            cell = W.QTableWidgetItem('—')
            cell.setTextAlignment(C.Qt.AlignCenter)
            positions.setItem(row, column, cell)
            cells.append(cell)
        data_cells.append(cells)

    def refresh():
        snapshot = store.snapshot()
        status = []
        for (name, key, interface), cells in zip(
                [('左臂', 'left_joints', 'can1'), ('右臂', 'joints', 'can0')], data_cells):
            try:
                can_status = Path('/sys/class/net', interface, 'operstate').read_text().strip()
            except OSError:
                can_status = ''
            item = snapshot.get(key, {})
            measured = {}
            if item.get('fresh'):
                message = item['msg']
                measured = dict(zip(message.name, message.position))
                status.append(f"{name} {interface} · 回读 {item['hz']:.1f} Hz")
            elif can_status == 'up':
                status.append(f'{name} {interface} · 等待反馈')
            else:
                status.append(f'{name} {interface} · 接口未启用' if can_status else f'{name} · 未识别 {interface}')
            for cell, joint in zip(cells, names + ['gripper']):
                value = measured.get(joint)
                if value is None or not math.isfinite(value):
                    cell.setText('—')
                    continue
                display_value = value * 1000. if joint == 'gripper' else math.degrees(value)
                cell.setText(f'{display_value:.3f}')
        summary.setText('　　'.join(status))

    timer = C.QTimer(panel)
    timer.timeout.connect(refresh)
    timer.start(200)
    refresh()
    return panel
