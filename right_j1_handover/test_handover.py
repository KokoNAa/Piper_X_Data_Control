import json
import math

import pytest

import j1_handover as handover


def test_preview_keeps_configuration_uncommissioned(tmp_path, monkeypatch, capsys):
    readback = {
        'joints_rad': [math.radians(x) for x in (-2.57, 54.091, -45.261, 46.525, -1.962, -5.151)],
        'flange_xyz_m': [.209185, -.008183, .293452],
    }
    path = tmp_path / 'pending.yaml'
    monkeypatch.setattr(handover, 'PENDING', path)
    monkeypatch.setattr(handover, 'check_host', lambda: None)
    monkeypatch.setattr(handover, 'registered_serial', lambda: 'TEST-RIGHT')
    monkeypatch.setattr(handover, 'sample', lambda: readback)

    assert handover.main(['preview']) == 0
    result = json.loads(capsys.readouterr().out)
    assert result['readback'] == readback
    cfg = handover.control.load_control_config(path)
    assert cfg['test_hold_target_rad'] == readback['joints_rad']
    assert not cfg['commissioned']
    with pytest.raises(ValueError, match='尚未验收'):
        handover.control.require_manual_commissioning(cfg)


@pytest.mark.parametrize('args', [
    ['prepare-confirmed', '--onsite-confirmed'],
    ['hold-driver', 'previously-confirmed.yaml', '--owner', 'piperx_shell_capture.robot_control_driver'],
    ['panel', 'previously-confirmed.yaml'],
])
def test_old_handover_commands_exit_before_touching_hardware(args, monkeypatch, capsys):
    def unexpected_host_check():
        pytest.fail('the retired entry point checked the hardware')

    monkeypatch.setattr(handover, 'check_host', unexpected_host_check)
    with pytest.raises(SystemExit) as exc:
        handover.main(args)
    assert exc.value.code == 2
    assert '旧交接入口已停用' in capsys.readouterr().err
