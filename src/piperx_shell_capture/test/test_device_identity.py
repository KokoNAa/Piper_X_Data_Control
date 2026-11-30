import importlib.util
import json
from pathlib import Path

import pytest

@pytest.fixture
def connector(monkeypatch):
    path=Path(__file__).resolve().parents[1]/'scripts/connect_collection_devices.py'
    spec=importlib.util.spec_from_file_location('identity_connection_under_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module,'usb_serial',lambda name:dict(can0='TASK',can1='SPARE')[name])
    return module


def mapped(tmp_path):
    path=tmp_path/'robot_mapping.json'
    path.write_text(json.dumps(dict(schema='piperx.capture-rig.v1',task_arm=dict(namespace='/right',can_name='can0',usb_serial='TASK'),standby_arms=[dict(usb_serial='SPARE')])))
    return path


def links(connector,monkeypatch,names):
    monkeypatch.setattr(connector.subprocess,'check_output',lambda *a,**k:json.dumps([dict(ifname=n,ifindex=i+1) for i,n in enumerate(names)]))


def test_verified_task_arm_accepts_registered_standby(connector,monkeypatch,tmp_path):
    links(connector,monkeypatch,['can0','can1'])
    assert connector.can_link(mapped(tmp_path))['ifname']=='can0'


def test_standby_is_optional_but_task_is_required(connector,monkeypatch,tmp_path):
    path=mapped(tmp_path)
    links(connector,monkeypatch,['can0'])
    assert connector.can_link(path)['ifname']=='can0'
    links(connector,monkeypatch,['can1'])
    with pytest.raises(connector.ConnectionError,match='唯一'):connector.can_link(path)


def test_cable_swap_is_rejected_even_when_both_links_are_up(connector,monkeypatch,tmp_path):
    links(connector,monkeypatch,['can0','can1'])
    monkeypatch.setattr(connector,'usb_serial',lambda name:dict(can0='SPARE',can1='TASK')[name])
    with pytest.raises(connector.ConnectionError,match='编号已变化'):connector.can_link(mapped(tmp_path))


def test_unknown_adapter_is_not_ignored(connector,monkeypatch,tmp_path):
    links(connector,monkeypatch,['can0','can1'])
    monkeypatch.setattr(connector,'usb_serial',lambda name:dict(can0='TASK',can1='UNKNOWN')[name])
    with pytest.raises(connector.ConnectionError,match='未登记'):connector.can_link(mapped(tmp_path))


@pytest.mark.parametrize('change',[dict(schema='other'),dict(task_arm=dict(namespace='/left',can_name='can0',usb_serial='TASK')),dict(standby_arms=[dict(usb_serial='TASK')])])
def test_invalid_identity_never_falls_back_to_interface_name(connector,monkeypatch,tmp_path,change):
    path=mapped(tmp_path);obj=json.loads(path.read_text());obj.update(change);path.write_text(json.dumps(obj))
    links(connector,monkeypatch,['can0'])
    with pytest.raises(connector.ConnectionError,match='身份配置无效'):connector.can_link(path)


def test_original_single_arm_behavior_is_preserved_without_mapping(connector,monkeypatch,tmp_path):
    links(connector,monkeypatch,['can0'])
    assert connector.can_link(tmp_path/'absent.json')['ifname']=='can0'
    links(connector,monkeypatch,['can0','can1'])
    with pytest.raises(connector.ConnectionError,match='多臂接入'):connector.can_link()


def test_disabled_adapter_indices_can_be_recovered(connector):
    swap = connector.CAN_SWAP_NAME
    current = {'can0': {'ifname': 'can1'}, 'can1': {'ifname': 'can0'}}
    assert connector.can_rename_steps(current) == [('can0', swap), ('can1', 'can0'), (swap, 'can1')]
    assert connector.can_pending(current) == {'can0', 'can1'}


def test_active_adapter_is_never_renamed(connector):
    current = {'can0': {'ifname': 'can1', 'flags': ['UP']}, 'can1': {'ifname': 'can0'}}
    with pytest.raises(connector.ConnectionError, match='均关闭'):
        connector.can_rename_steps(current)


@pytest.mark.parametrize(('task_name', 'expected'), [('can0', []), ('can1', [('can1', 'can0')])])
def test_interrupted_rename_can_resume(connector, task_name, expected):
    swap = connector.CAN_SWAP_NAME
    current = {'can0': {'ifname': task_name}, 'can1': {'ifname': swap}}
    assert connector.can_rename_steps(current) == expected + [(swap, 'can1')]
