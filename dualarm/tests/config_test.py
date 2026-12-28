#!/usr/bin/env python3
"""Offline dual-arm configuration checks; never connects to hardware."""
import copy
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

binary = Path(sys.argv[1]).resolve()
source = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix='rocos-dualarm-config-') as name:
    root = Path(name)
    def write(path, data):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data))
    for i, side in enumerate(('left', 'right')):
        folder = root / side
        folder.mkdir()
        shutil.copy(source / 'config/robots/talon/robot.urdf', folder / 'model.urdf')
        write(folder / 'robot.json', {
            'schema_version': 1, 'name': 'talon', 'package_version': '1.0.0',
            'urdf': 'model.urdf', 'base_link': 'base_link', 'tip_link': 'link_7',
            'ecat_id': i, 'hardware_config': str(source / 'config/robots/talon/hardware.yaml'),
            'master_type': 'mujoco', 'master_config': 'master.json'})
        write(folder / 'master.json', {'master': {'id': i, 'cycle': 1000, 'state': 'op'}})
        write(folder / 'device.json', {'schema_version': 1, 'id': f'offline_{side}',
              'expected_robot': {'name': 'talon', 'package_version': '1.0.0'}})
        write(folder / 'app.json', {'schema_version': 1, 'robot_config': 'robot.json',
              'device_config': 'device.json', 'tool_library': 'tools',
              'scripts': str(source / 'scripts'), 'web_root': str(source / 'web')})
    base = {'schema_version': 1, 'arms': {'left': {'config': 'left/app.json'},
            'right': {'config': 'right/app.json'}}, 'logging': {'directory': 'logs'}}
    cases = 0
    def run(data, expected, message=''):
        global cases
        if data is not None:
            write(root / 'entry.json', data)
        result = subprocess.run([str(binary), '--config', str(root / 'entry.json'), '--check_config'],
                                cwd='/', capture_output=True, text=True, timeout=10)
        output = result.stdout + result.stderr
        assert (result.returncode == 0) == expected, output
        assert not message or message in output, output
        cases += 1
    run(base, True)
    run(dict(base, workcell={'urdf': 'left/model.urdf', 'asset_root': 'left'}),
        False, 'workcell URDF must match both arm models')
    run(dict(base, workcell={'urdf': 'left/model.urdf', 'asset_root': 'left', 'typo': 1}),
        False, 'Unknown workcell field')
    for bad in ({}, [], {'schema_version': 9}, dict(base, typo=1), dict(base, http_port=0),
                dict(base, http_control_ttl_seconds=0), dict(base, diagnostics={'port': 8080}),
                dict(base, diagnostics={'port': 0}), dict(base, arms={'left': base['arms']['left']})):
        run(bad, False)
    data = copy.deepcopy(base)
    data['arms']['right']['config'] = 'left/app.json'
    run(data, False, 'different ecat_id')
    robot_path = root / 'right/robot.json'
    robot = json.loads(robot_path.read_text())
    for key, value, expected in (('urdf', '/not/a/model.urdf', 'resource'),
                                ('tip_link', 'missing_link', '')):
        altered = dict(robot, **{key: value})
        write(robot_path, altered)
        run(base, False, expected)
    write(robot_path, robot)
    device_path = root / 'right/device.json'
    device = json.loads(device_path.read_text())
    write(device_path, dict(device, id='offline_left'))
    run(base, False, 'different device IDs')
    write(device_path, device)
    child_path = root / 'right/app.json'
    child = json.loads(child_path.read_text())
    write(child_path, dict(child, tool_library='../left/tools'))
    run(base, False, 'different tool libraries')
    write(child_path, child)
    write(robot_path, dict(robot, urdf='../left/model.urdf'))
    run(base, False, 'same joint')
    write(robot_path, robot)
    write(child_path, dict(child, device_config='device2.json'))
    write(root / 'right/device2.json', dict(device, id='offline_right_2'))
    # Distinct devices sharing a directory would overwrite frames/payload files.
    left_child_path = root / 'left/app.json'
    left_child = json.loads(left_child_path.read_text())
    write(left_child_path, dict(left_child, device_config='../right/device.json'))
    run(base, False, 'different frame paths')
    write(left_child_path, left_child)
    write(child_path, child)
    # Validate deployment identity without a bus, controller or enabled drives.
    settings = {'enabled': True, 'start_error': 0.005, 'start_velocity': 0.01,
                'following_error': [0.02] * 7}
    for side in ('left', 'right'):
        folder = root / side
        app = json.loads((folder / 'app.json').read_text())
        write(folder / 'app.json', dict(app, user_config='user.json'))
        write(folder / 'user.json', {'robot': {'streaming': settings}})
    # A top-level switch would let the entry disagree with its device files.
    for override in (dict(master_type='ecm'), dict(simulated_master=False),
                     dict(hardware=True), dict(simulation=True)):
        run(dict(base, **override), False, 'Unknown dualarm field')
    # Reuse the same entry on disk, changing only the device-layer inputs.
    run(base, True, 'streaming.hardware=false')
    for side in ('left', 'right'):
        folder = root / side
        model = json.loads((folder / 'robot.json').read_text())
        write(folder / 'robot.json', dict(model, master_type='ecm'))
        master = json.loads((folder / 'master.json').read_text())['master']
        write(folder / 'master.json', {'master': dict(master, cpuidx=0,
              eni=str(source / 'config/robots/talon/eni7.xml'))})
        if side == 'left':
            run(None, False, 'Incompatible Streaming deployments')
    run(None, True, 'streaming.hardware=true')
    # HTTP binding is independent of the Streaming UDP endpoint.
    for host in ('127.0.0.1', '0.0.0.0', '192.0.2.10'):
        run(dict(base, http_host=host), True, 'streaming.hardware=true')
    run(dict(base, http_host=''), False)
    write(root / 'right/user.json', {'robot': {'streaming': dict(settings, bind_address='0.0.0.0')}})
    run(dict(base, http_host='0.0.0.0'), False, 'bind_address')
    write(root / 'right/user.json', {'robot': {'streaming': {'enabled': False}}})
    run(dict(base, http_host='192.0.2.10'), True, 'streaming.hardware=false')
    print(f'PASS: {cases} offline configuration cases')
