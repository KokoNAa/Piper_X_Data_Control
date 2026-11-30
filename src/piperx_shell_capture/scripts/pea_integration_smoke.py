#!/usr/bin/env python3
"""Render the integrated RC3/PEA UI with an empty store; no ROS initialization."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
import json
from pathlib import Path
import tempfile
import time
import yaml
from PyQt5 import QtWidgets as W
from piperx_shell_capture.core import load_config
from piperx_shell_capture.pea import load_pea_config
from piperx_shell_capture.platform_gui import PlatformWindow
from piperx_shell_capture.platform_live import LiveStore

source = Path(__file__).resolve().parents[1]
root = Path(tempfile.mkdtemp(prefix='pea_integrated_ui_'))
rc3 = load_config(source / 'config/rc3_hardware.yaml'); rc3['output_root'] = str(root / 'rc3')
pea = load_pea_config(source / 'config/pea_hardware.yaml')
pea.update(output_root=str(root / 'pea'), simulation_root=str(root / 'synthetic'), rc3_output_root=rc3['output_root'])
rc3_path = root / 'rc3.yaml'; rc3_path.write_text(yaml.safe_dump(rc3))
pea_path = root / 'pea.yaml'; pea_path.write_text(yaml.safe_dump(pea))
app = W.QApplication([]); app.setQuitOnLastWindowClosed(False)
window = PlatformWindow(rc3_path, rc3, LiveStore(), pea_config_path=pea_path)
window.resize(1420, 980); window.show()
assert [window.tabs.tabText(i) for i in range(5)] == ['采集工作台', '数据与统计', '录像补标', 'PEA 实验', '机械臂控制']
window.tabs.setCurrentIndex(3)
end = time.monotonic() + 8
while time.monotonic() < end:
    app.processEvents(); time.sleep(.02)
    if window.job is None and not window.queue:
        break
assert not window.pea_panel.start_button.isEnabled() and not window.pea_panel.probe_button.isEnabled()
assert 'PEA 页签' in window.footer.text()
window.grab().save(str(root / 'integrated.png'))
window.tabs.setCurrentIndex(0); assert 'RC3 按钮' in window.footer.text()
window.close(); app.processEvents()
report = dict(passed=True, simulated=True, robot_commands_sent=0, ROS_initialized=False, screenshot=str(root / 'integrated.png'))
(root / 'result.json').write_text(json.dumps(report, indent=2)); print(json.dumps(report, indent=2))
