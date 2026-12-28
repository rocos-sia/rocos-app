#!/usr/bin/env python3
"""Copy a verified two-arm site into private directories. Never start a master or App."""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

import yaml

ROOT = Path(__file__).resolve().parents[1]
MODEL = 'f051b0ff1c4e72db5539cdcdceba27c7983bf5e20534af0e8e3510fc0dedf3ec'
ENI = 'e142d9195120c789e95806c0af07a8935ca027b4a0acbfbabddcfd803beddc82'
ENTRIES = ('left_from_right_dual.yaml', 'right_dual.yaml')


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def read(path):
    try:
        return yaml.safe_load(path.read_bytes())
    except yaml.YAMLError:
        raise ValueError(f'Invalid YAML in {path}') from None


def write(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True))


def verify(config, ecm):
    app = read(config / 'app.yaml')
    require(app['workcell'] == {'urdf': 'model/urdf/dualarm.urdf', 'asset_root': 'model'},
            'Unexpected workcell model path')
    model = config / app['workcell']['urdf']
    require(sha256(model.read_bytes()).hexdigest() == MODEL, 'Unverified left_from_right model')
    for index, side in enumerate(('left', 'right')):
        require(app['arms'][side]['config'] == ENTRIES[index], f'{side}: unexpected arm entry')
        arm = read(config / ENTRIES[index])
        require(arm['robot_config'] == f'robots/{side}.yaml' and
                arm['device_config'] == f'devices/{side}/device.yaml' and
                arm['user_config'] == 'streaming.yaml' and arm['tool_library'] == f'tools/{side}',
                f'{side}: invalid arm references')
        robot = read(config / arm['robot_config'])
        require(robot['ecat_id'] == index and robot['master_type'] == 'ecm' and
                robot['hardware_config'] == f'../hardware/{side}.yaml' and
                robot['urdf'] == '../model/urdf/dualarm.urdf' and
                robot['tip_link'] == side.title() + '_Link7', f'{side}: wrong robot binding')
        drives = read(config / 'hardware' / f'{side}.yaml')['hardware']
        require(len(drives) == 7, f'{side}: expected seven drives')
        for i, drive in enumerate(drives):
            require(drive['id'] == i and drive['joint_name'] == f'{side.title()}_Joint{i+1}' and
                    drive.get('velocity_feedforward') is True and
                    drive['outputs'].get('velocity_offset') == 'Velocity Offset',
                    f'{side}: check drive order and 60B1 settings at J{i+1}')
        master = read(ecm / f'{side}.yaml')['master']
        name = f'eni7_{side}_60b1.xml'
        require(master['id'] == index and master['cycle'] == 1000 and master['eni'] == name and
                master['state'] == 'op', f'{side}: wrong master or cycle')
        eni = (ecm / name).read_bytes()
        require(sha256(eni).hexdigest() == ENI, f'{side}: unverified ENI')
        image = ElementTree.fromstring(eni).find('.//ProcessImage/Outputs')
        offsets = [int(v.findtext('BitOffs')) for v in image.findall('Variable')
                   if v.findtext('Name', '').endswith('.Velocity Offset') and v.findtext('BitSize') == '32']
        require(offsets == [112 + 176*i for i in range(7)], f'{side}: invalid PDO layout')


def prepare(source, masters, dest, ecm):
    # The private master files may contain a license. Never print or parse them into tracked files.
    verify(source, masters)
    for path in (dest, ecm):
        require(not path.exists() and not path.is_symlink(), f'Refusing to overwrite {path}')
        path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=dest.parent) as app_dir, TemporaryDirectory(dir=ecm.parent) as bus_dir:
        stage = Path(app_dir) / 'local'
        bus = Path(bus_dir) / 'dualarm'
        stage.mkdir(mode=0o700)
        bus.mkdir(mode=0o700)
        (bus / '.gitignore').write_text('*\n')
        (stage / 'robots').mkdir()
        for name in ('model', 'hardware', 'devices', 'tools'):
            shutil.copytree(source / name, stage / name, symlinks=True)
        for link in stage.rglob('*'):
            if link.is_symlink():
                require(link.resolve(strict=True).is_relative_to(stage), f'External symlink: {link}')
        shutil.copyfile(source / 'streaming.yaml', stage / 'streaming.yaml')
        app = read(source / 'app.yaml')
        app['logging']['directory'] = os.path.relpath(ROOT / 'build/dualarm/logs', dest)
        write(stage / 'app.yaml', app)
        for side, entry in zip(('left', 'right'), ENTRIES):
            for name in (f'{side}.yaml', f'eni7_{side}_60b1.xml'):
                shutil.copyfile(masters / name, bus / name)
                (bus / name).chmod(0o600)
            arm = read(source / entry)
            for key, path in [('web_root', 'web'), ('scripts', 'scripts')]:
                arm[key] = os.path.relpath(ROOT / path, dest)
            write(stage / entry, arm)
            robot = read(source / arm['robot_config'])
            robot['master_config'] = str(ecm / f'{side}.yaml')
            write(stage / arm['robot_config'], robot)
        verify(stage, bus)
        bus.rename(ecm)
        try:
            stage.rename(dest)
        except OSError:
            ecm.rename(bus)
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path, help='Verified dualarm/config directory')
    parser.add_argument('--masters', required=True, type=Path, help='Verified ECM directory')
    parser.add_argument('--ecm-dir', required=True, type=Path, help='New private ECM directory')
    args = parser.parse_args()
    os.umask(0o077)
    dest = ROOT / 'dualarm/config/local'
    prepare(args.source.resolve(), args.masters.resolve(), dest, args.ecm_dir.absolute())
    print('Staged 2 x 7 drives with 60B1. Validate offline with --check_config --config', dest / 'app.yaml')


if __name__ == '__main__':
    main()
