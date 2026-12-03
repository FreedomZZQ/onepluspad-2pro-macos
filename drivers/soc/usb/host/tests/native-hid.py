#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the Erhai USB host, HID, OTG power and QEMU xHCI test suite on Linux."""

import argparse
from pathlib import Path
import runpy
import subprocess
import tarfile
import tempfile
import tomllib

HERE = Path(__file__).resolve().parent
USB = HERE.parents[1]
REPO = USB.parents[2]


def run(*args):
    subprocess.run(args, check=True)


def stage(checkout, revision, paths, destination, patches):
    destination.mkdir()
    archive = destination / 'sources.tar'
    run('git', '-C', checkout, 'archive', '--output', archive, revision, *paths)
    with tarfile.open(archive) as files:
        files.extractall(destination, filter='data')
    for name in (patches / 'series').read_text().splitlines():
        if name and not name.startswith('#'):
            run(
                'patch',
                '--batch',
                '--forward',
                '--fuzz=0',
                '-s',
                '-p1',
                '-d',
                destination,
                '-i',
                patches / name,
            )
    return destination / 'package'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'host_checkout', type=Path, help='Git checkout containing the usb-host.lock.toml revision'
    )
    parser.add_argument(
        'native_checkout', type=Path, help='Git checkout containing the native desktop recipe revision'
    )
    args = parser.parse_args()
    pins = REPO / 'pins'
    board = REPO / 'boards/erhai/board.toml'
    board_cfg = tomllib.loads(board.read_text())
    host_pin = tomllib.loads((pins / 'usb-host.lock.toml').read_text())['source']['commit']
    native_pin = tomllib.loads((pins / 'image-tools.lock.toml').read_text())['native-desktop-recipe'][
        'commit'
    ]

    with tempfile.TemporaryDirectory(prefix='erhai-hid-build-') as directory:
        out = Path(directory)
        host = stage(
            args.host_checkout,
            host_pin,
            [
                'package/' + d
                for d in ('PianoUsbHost', 'PianoXhciHost', 'PianoDwc3', 'PianoPower', 'include', 'common')
            ],
            out / 'host',
            USB / 'host',
        )
        native = stage(
            args.native_checkout,
            native_pin,
            ['package/PianoDwc3', 'package/PianoKeyboard'],
            out / 'native',
            USB / 'patches',
        )
        run('python3', USB / 'host/board-header.py', board, out / 'ErhaiUsbHostBoard.h')
        include = [
            out,
            USB,
            USB / 'hid',
            USB / 'host',
            host / 'PianoUsbHost',
            host / 'PianoDwc3',
            host / 'PianoPower',
            host / 'include',
            host / 'common',
            native / 'PianoKeyboard',
            REPO / 'drivers/common/smmu',
        ]
        flags = ['-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror']
        for source in (
            HERE / 'composite.cpp',
            HERE / 'native-usb2.cpp',
            HERE / 'qtest_host.cpp',
            host / 'PianoUsbHost/tests/xhcihost_host.cpp',
            host / 'PianoUsbHost/tests/ucsi_host.cpp',
            host / 'PianoUsbHost/tests/usbhost_host.cpp',
        ):
            binary = out / source.stem
            run('c++', *flags, *('-I' + str(p) for p in include), source, '-o', binary)
            if source.name != 'qtest_host.cpp':
                run(binary)

        power = REPO / 'drivers/soc/power'
        codec = power / 'protocol/BatteryBattmgr.c'
        inc = ['-I' + str(p) for p in (power, power / 'protocol')]
        run('cc', '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', *inc, '-c', codec, '-o', out / 'codec.o')
        run(
            'cc',
            '-std=c11',
            '-O2',
            '-Wall',
            '-Wextra',
            '-Werror',
            *inc,
            power / 'protocol/Test/battmgr.c',
            out / 'codec.o',
            '-o',
            out / 'battmgr',
        )
        run(out / 'battmgr')
        boost_ma = board_cfg['power']['otg_boost_current_ma']
        run(
            'c++',
            *flags,
            f'-DERHAI_OTG_BOOST_MA={boost_ma}u',
            *inc,
            power / 'tests/otg.cpp',
            out / 'codec.o',
            '-o',
            out / 'otg',
        )
        run(out / 'otg')
        run('c++', *flags, *inc, power / 'tests/charge.cpp', '-o', out / 'charge')
        run(out / 'charge')

        runpy.run_path(str(HERE / 'qemu_hid.py'))['verify'](out / 'qtest_host')


if __name__ == '__main__':
    main()
