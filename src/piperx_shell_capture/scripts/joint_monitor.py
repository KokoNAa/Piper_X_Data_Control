#!/usr/bin/env python3
"""Native, read-only ROS feedback dashboard. No control publishers or clients."""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from PyQt5 import QtCore, QtWidgets
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from diagnostic_msgs.msg import DiagnosticArray
from rosidl_runtime_py.convert import message_to_ordereddict


def number(value, scale=1.0, decimals=3):
    if value is None or not math.isfinite(float(value)):
        return '—'
    return f'{float(value) * scale:.{decimals}f}'


class FeedbackStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.streams = {}

    def receive(self, key, msg):
        now = time.monotonic()
        value = message_to_ordereddict(msg)
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        with self.lock:
            s = self.streams.setdefault(key, dict(times=deque(maxlen=400),
                source_times=deque(maxlen=400), stamp=None, changed=now, ranges={}))
            s['times'].append(now)
            if stamp != s['stamp'] and stamp != (0, 0):
                s['changed'] = now
                s['source_times'].append(now)
            s['stamp'] = stamp
            s['message'] = value
            if isinstance(msg, JointState):
                for name, pos in zip(msg.name, msg.position):
                    if math.isfinite(pos):
                        lo, hi = s['ranges'].get(name, (pos, pos))
                        s['ranges'][name] = (min(lo, pos), max(hi, pos))

    def snapshot(self):
        now = time.monotonic()
        result = {}
        with self.lock:
            for key, s in self.streams.items():
                def hz(times):
                    window = [t for t in times if now - t < 2]
                    return (len(window)-1)/(window[-1]-window[0]) if len(window)>1 else 0.0
                age = max(now-s['times'][-1], now-s['changed'])
                valid_stamp = s['stamp'] != (0, 0)
                result[key] = dict(message=s['message'], age_seconds=age,
                    fresh=valid_stamp and age < (2.0 if key.endswith('status') else 0.5),
                    ros_hz=hz(s['times']), source_hz=hz(s['source_times']),
                    ranges=dict(s['ranges']))
        return result


class Monitor(QtWidgets.QMainWindow):
    def __init__(self, args, store):
        super().__init__()
        self.args, self.store = args, store
        self.last_write = 0
        self.capture_pending = bool(args.screenshot)
        self.setWindowTitle(f'PiperX {"右" if args.arm == "right" else "左"}臂 · 实时状态（只读）')
        screen = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1040, screen.width()-60), min(940, screen.height()-80))
        self.setStyleSheet('''
            QWidget {font-family: "Noto Sans CJK SC", "DejaVu Sans"; font-size:15px;}
            QMainWindow {background:#f3f6fa;}
            QGroupBox {background:white;border:1px solid #d6e0eb;border-radius:8px;
                       margin-top:12px;padding:16px 12px 10px;font-weight:600;}
            QGroupBox::title {subcontrol-origin:margin;left:14px;padding:0 5px;}
            QTableWidget {background:white;border:0;gridline-color:#e7edf4;}
            QHeaderView::section {background:#edf3f9;padding:8px;border:0;}
            QTabWidget::pane {border:0;}
        ''')
        central = QtWidgets.QWidget()
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(central)
        self.setCentralWidget(scroll)
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(22, 18, 22, 18)
        title = QtWidgets.QLabel(f'PiperX {"右臂" if args.arm == "right" else "左臂"}  /  实时反馈')
        title.setStyleSheet('font-size:27px;font-weight:700;color:#183551;')
        layout.addWidget(title)
        layout.addWidget(QtWidgets.QLabel('只读监视 · 不发送运动、使能、回零或模式切换命令'))
        self.connection = QtWidgets.QLabel('等待关节反馈…')
        layout.addWidget(self.connection)
        self.tabs = QtWidgets.QTabWidget()
        self.tables, self.stream_labels = {}, {}
        for key, title in [('joints', '实测关节反馈'), ('drag', '拖动 / 主臂反馈')]:
            page = QtWidgets.QWidget(); box = QtWidgets.QVBoxLayout(page)
            info = QtWidgets.QLabel('尚无数据'); box.addWidget(info)
            table = QtWidgets.QTableWidget(6, 4)
            table.setHorizontalHeaderLabels(['关节', '角度（°）', '弧度（rad）', '本次变化幅度（°）'])
            table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
            table.verticalHeader().hide()
            table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
            table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
            for row in range(6):
                table.setRowHeight(row, 40)
                for col in range(4):
                    item = QtWidgets.QTableWidgetItem(f'J{row+1}' if col == 0 else '—')
                    item.setTextAlignment(QtCore.Qt.AlignCenter)
                    table.setItem(row, col, item)
            table.setMinimumHeight(285)
            box.addWidget(table)
            self.tables[key], self.stream_labels[key] = table, info
            self.tabs.addTab(page, title)
        motor_page = QtWidgets.QWidget(); motor_layout = QtWidgets.QVBoxLayout(motor_page)
        self.motor_age = QtWidgets.QLabel('等待电机反馈…'); motor_layout.addWidget(self.motor_age)
        self.motor_table = QtWidgets.QTableWidget(6, 6)
        self.motor_table.setHorizontalHeaderLabels(['关节','使能状态','电压（V）','电机温度（℃）','驱动温度（℃）','故障'])
        self.motor_table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.motor_table.verticalHeader().hide()
        self.motor_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.motor_table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        for row in range(6):
            self.motor_table.setRowHeight(row,40)
            for col in range(6):
                item=QtWidgets.QTableWidgetItem('—'); item.setTextAlignment(QtCore.Qt.AlignCenter)
                self.motor_table.setItem(row,col,item)
        self.motor_table.setMinimumHeight(285)
        motor_layout.addWidget(self.motor_table)
        self.tabs.addTab(motor_page,'电机详情')
        layout.addWidget(self.tabs)
        self.pose = self.group(layout, '末端位置 / 姿态')
        self.gripper = self.group(layout, '夹爪')
        self.status = self.group(layout, '机械臂状态')
        self.motors = self.group(layout,'电机概况')
        note = QtWidgets.QLabel('变化幅度 = 打开窗口后最大值 − 最小值。拖动反馈无数据不等于故障。\n'
            '末端工具偏移尚未标定；当前偏移为 0。窗口关闭后会停止由它启动的反馈进程。')
        note.setStyleSheet('color:#52677a;font-size:13px;')
        layout.addWidget(note)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh); self.timer.start(100)

    def group(self, layout, title):
        group = QtWidgets.QGroupBox(title); box = QtWidgets.QVBoxLayout(group)
        label = QtWidgets.QLabel('等待数据…'); label.setWordWrap(True)
        box.addWidget(label); layout.addWidget(group)
        return label

    @staticmethod
    def diagnostic(stream):
        entries = (stream or {}).get('message', {}).get('status', [])
        if not entries:
            return {}, '尚无数据'
        return {v['key']:v['value'] for v in entries[0]['values']}, entries[0]['message']

    def refresh(self):
        data = self.store.snapshot()
        joints = data.get('joints')
        fresh = bool(joints and joints['fresh'])
        self.connection.setText('● 关节反馈正常' if fresh else '● 等待反馈 / 数据已过期，请勿按旧数值判断状态')
        self.connection.setStyleSheet('font-weight:600;color:' + ('#087b61;' if fresh else '#b85b19;'))
        for key, table in self.tables.items():
            s = data.get(key)
            if not s:
                continue
            self.stream_labels[key].setText(
                f'{"实时" if s["fresh"] else "已过期"}  ·  ROS {s["ros_hz"]:.1f} Hz'
                f'  ·  源时间更新 {s["source_hz"]:.1f} Hz  ·  数据年龄 {s["age_seconds"]*1000:.0f} ms')
            pos = dict(zip(s['message']['name'], s['message']['position']))
            for row in range(6):
                name = f'joint{row+1}'; p = pos.get(name)
                limits = s['ranges'].get(name)
                delta = limits[1]-limits[0] if limits else None
                for col, text in enumerate([number(p,180/math.pi,2), number(p,1,5), number(delta,180/math.pi,2)],1):
                    table.item(row,col).setText(text)
            table.setEnabled(s['fresh'])
        p = data.get('tcp')
        if p:
            pose = p['message']['pose']; xyz=pose['position']; q=pose['orientation']
            self.pose.setText(('实时' if p['fresh'] else '已过期') + '  |  ' + '    '.join(
                f'{k.upper()} {number(xyz[k],1000,2)} mm' for k in ('x','y','z')) + '\n四元数 (x, y, z, w)：'
                + '   '.join(number(q[k],1,4) for k in ('x','y','z','w')))
        gs = data.get('gripper_status'); g, gm = self.diagnostic(gs)
        width = None
        if joints:
            positions = dict(zip(joints['message']['name'],joints['message']['position']))
            width = positions.get('gripper')
        enabled = {'true':'已使能', 'false':'未使能'}.get(g.get('driver_enable_status'), '状态未知')
        self.gripper.setText(f'开度 {number(width,1000,2)} mm'
            + ('' if fresh else '（开度缺失 / 过期）') + f'  |  {enabled}  |  '
            + ('状态实时' if gs and gs['fresh'] else '状态缺失 / 过期')
            + ('' if gm in ('disabled','enabled','尚无数据') else f'  |  {gm}'))
        a = data.get('arm_status'); values, message = self.diagnostic(a)
        if 'arm_status=NORMAL(0x0)' in message and values.get('err_status') == '0':
            message = '机械臂状态正常，错误码 0'
        self.status.setText(('实时' if a and a['fresh'] else '缺失 / 过期') + '  |  ' + message + '\n'
            + '    '.join(f'{label}：{values.get(key,"—")}' for key,label in
                         [('ctrl_mode','控制模式码'),('teach_status','示教状态码'),('motion_status','运动状态码')]))
        m = data.get('motor_status')
        if m:
            self.motor_age.setText(('实时' if m['fresh'] else '数据已过期')
                + f'  ·  数据年龄 {m["age_seconds"]*1000:.0f} ms')
            self.motor_table.setEnabled(m['fresh'])
            enabled_count=0; fault_count=0; temperatures=[]
            fault_names={'undervoltage':'欠压','motor_overtemp':'电机过温',
                'driver_overcurrent':'过流','driver_overtemp':'驱动过温',
                'collision_tripped':'碰撞触发','driver_error':'驱动错误','stall_tripped':'堵转'}
            for st in m['message']['status']:
                if st['name'] not in [f'joint{i}' for i in range(1,7)]: continue
                row=int(st['name'][5:])-1
                fields={v['key']:v['value'] for v in st['values']}
                enabled_count += fields.get('enabled') == 'true'
                faults=[label for key,label in fault_names.items() if fields.get(key) == 'true']
                if st['message'] not in ('enabled','disabled') and not faults:
                    faults=[st['message']]
                fault_count += bool(faults)
                temperature=fields.get('motor_temp_deg')
                if temperature is not None and math.isfinite(float(temperature)): temperatures.append(float(temperature))
                cells=[f'J{row+1}', {'true':'已使能','false':'未使能'}.get(fields.get('enabled'),'未知'),
                    number(fields.get('bus_voltage_v'),1,1),number(temperature,1,1),
                    number(fields.get('driver_temp_deg'),1,1),'、'.join(faults) if faults else '无']
                for col,text in enumerate(cells):
                    self.motor_table.item(row,col).setText(text)
                    self.motor_table.item(row,col).setToolTip(text)
            temp_text=(f'{min(temperatures):.0f}–{max(temperatures):.0f} ℃' if temperatures else '未知')
            self.motors.setText(('实时' if m['fresh'] else '已过期')
                + f'  |  已使能 {enabled_count}/6  |  故障 {fault_count} 个  |  电机温度 {temp_text}；逐关节数值见“电机详情”。')
        if time.monotonic()-self.last_write > 1:
            self.last_write = time.monotonic()
            out = Path(self.args.snapshot); out.parent.mkdir(parents=True,exist_ok=True)
            temp = out.with_suffix('.tmp')
            temp.write_text(json.dumps({'read_only':True,'arm':self.args.arm,'streams':data},ensure_ascii=False))
            temp.replace(out)
        if self.capture_pending and fresh and data.get('arm_status'):
            self.capture_pending = False
            QtCore.QTimer.singleShot(500,lambda:self.grab().save(self.args.screenshot))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--arm',choices=['left','right'],default='right')
    p.add_argument('--can',default='can0')
    p.add_argument('--start-driver',action='store_true')
    p.add_argument('--screenshot')
    p.add_argument('--snapshot',default=str(Path.home()/'agx_arm_ws/logs/piperx_monitor/latest.json'))
    args=p.parse_args()
    app=QtWidgets.QApplication(sys.argv[:1])
    rclpy.init(args=[])
    node=rclpy.create_node('piperx_read_only_monitor')
    store=FeedbackStore(); subscriptions=[]
    for key,topic,typ in [('joints','joint_states',JointState),('drag','leader_joint_states',JointState),
            ('tcp','tcp_pose',PoseStamped),('arm_status','arm_status',DiagnosticArray),
            ('motor_status','motor_status',DiagnosticArray),('gripper_status','gripper_status',DiagnosticArray)]:
        subscriptions.append(node.create_subscription(typ,f'/{args.arm}/feedback/{topic}',
            lambda msg,k=key:store.receive(k,msg),qos_profile_sensor_data))
    child=None; log=None
    if args.start_driver:
        # Discover existing publishers before starting our own bridge.
        deadline=time.monotonic()+1.5
        while time.monotonic()<deadline: rclpy.spin_once(node,timeout_sec=.1)
        if node.count_publishers(f'/{args.arm}/feedback/joint_states') == 0:
            directory=Path(args.snapshot).parent; directory.mkdir(parents=True,exist_ok=True)
            log=open(directory/'feedback.log','a',buffering=1)
            child=subprocess.Popen(['bash',str(Path(__file__).with_name('read_only_driver.sh')),args.can,args.arm],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    def spin():
        try: rclpy.spin(node)
        except ExternalShutdownException: pass
    thread=threading.Thread(target=spin,daemon=True); thread.start()
    window=Monitor(args,store); window.show()
    def close(*unused): app.quit()
    signal.signal(signal.SIGINT,close); signal.signal(signal.SIGTERM,close)
    try:
        app.exec_()
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try: child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGTERM); child.wait(timeout=3)
        if log: log.close()
        rclpy.try_shutdown(); thread.join(timeout=2); node.destroy_node()


if __name__=='__main__':
    main()
