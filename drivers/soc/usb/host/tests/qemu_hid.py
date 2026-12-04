# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the native USB 2.0 HID host controller against an isolated QEMU xHCI."""

import json
from pathlib import Path
import select
import socket
import subprocess
import tempfile
import time

HERE = Path(__file__).resolve().parent


def connect(path):
    deadline = time.monotonic() + 6
    while time.monotonic() < deadline:
        conn = socket.socket(socket.AF_UNIX)
        try:
            conn.connect(str(path))
            conn.settimeout(6)
            return conn
        except (FileNotFoundError, ConnectionRefusedError):
            conn.close()
            time.sleep(0.03)
    raise TimeoutError(path)


def run(temp, binary, nested=False, deny=False):
    bios = bytearray(65536)
    bios[-16:-12] = bytes.fromhex('fa f4 eb fd')  # idle CPU, no firmware or guest USB driver
    (temp / 'bios').write_bytes(bios)
    args = [
        'qemu-system-x86_64',
        '-machine',
        'q35,accel=tcg',
        '-m',
        '64',
        '-nodefaults',
        '-display',
        'none',
        '-bios',
        temp / 'bios',
        '-nic',
        'none',
        '-device',
        'qemu-xhci,id=xhci,addr=05,p2=1,p3=1',
        '-qmp',
        f'unix:{temp}/qmp,server=on,wait=off',
        '-qtest',
        f'unix:{temp}/qtest,server=on,wait=off',
        '-qtest-log',
        '/dev/null',
        '-no-reboot',
    ]
    vm = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
    try:
        with connect(temp / 'qmp') as control, control.makefile('rwb', buffering=0) as qmp:
            assert 'QMP' in json.loads(qmp.readline())

            def command(name, **fields):
                qmp.write(json.dumps(dict(execute=name, arguments=fields)).encode() + b'\n')
                while True:
                    message = json.loads(qmp.readline())
                    if 'error' in message:
                        raise RuntimeError(message)
                    if 'return' in message:
                        return message['return']

            command('qmp_capabilities')
            # Program the xHCI PCI BAR via config ports before the qtest worker connects.
            for name in (
                'o /w 0xcf8 0x80002810',
                'o /w 0xcfc 0xc0000000',
                'o /w 0xcf8 0x80002814',
                'o /w 0xcfc 0',
                'o /w 0xcf8 0x80002804',
                'o /h 0xcfc 6',
            ):
                result = command('human-monitor-command', **{'command-line': name})
                if result.strip():
                    raise RuntimeError(result)
            (device,) = [
                d for bus in command('query-pci') for d in bus['devices'] if d.get('qdev_id') == 'xhci'
            ]
            assert next(v['address'] for v in device['regions'] if v['bar'] == 0) == 0xC0000000
            proc = subprocess.Popen(
                [binary, temp / 'qtest', 'deny' if deny else 'nested' if nested else 'single'],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                bufsize=0,
            )

            def line():
                if not select.select([proc.stdout], [], [], 15)[0]:
                    raise TimeoutError('controller fixture')
                raw = proc.stdout.readline()
                if not raw:
                    raise RuntimeError(f'controller stopped at {proc.poll()}')
                return raw.decode().strip()

            def finish():
                command('quit')
                assert vm.wait(timeout=5) == 0
                proc.stdin.write(b'go\n')
                assert proc.wait(timeout=5) == 0

            try:
                map_line = line()
                assert map_line.startswith('MAP ') and line() == 'READY'
                command('device_add', driver='usb-hub', id='dock', bus='xhci.0', port='1')
                parent = '1'
                if nested:
                    command('device_add', driver='usb-hub', id='secondary', bus='xhci.0', port='1.3')
                    parent = '1.3'
                command('device_add', driver='usb-kbd', id='keyboard', bus='xhci.0', port=parent + '.1')
                command('device_add', driver='usb-mouse', id='mouse', bus='xhci.0', port=parent + '.2')
                proc.stdin.write(b'go\n')
                outcome = line().split()
                if deny:
                    assert outcome == ['REFUSED']
                    finish()
                    return
                assert outcome[0] == 'ENABLED' and line() == 'INPUT'
                proc.stdin.write(b'go\n')

                def key(down):
                    command(
                        'input-send-event',
                        events=[dict(type='key', data=dict(down=down, key=dict(type='qcode', data='a')))],
                    )

                key(True)
                assert line() == 'MOUSE'
                proc.stdin.write(b'go\n')
                # q35 also exposes a PS/2 mouse; select the dock's USB mouse explicitly.
                mice = command('query-mice')
                (mouse,) = [m for m in mice if m['name'] == 'QEMU HID Mouse']
                if not mouse['current']:
                    result = command(
                        'human-monitor-command', **{'command-line': f'mouse_set {mouse["index"]}'}
                    )
                    if result.strip():
                        raise RuntimeError(result)
                command(
                    'input-send-event',
                    events=[
                        dict(type='rel', data=dict(axis='x', value=9)),
                        dict(type='rel', data=dict(axis='y', value=-4)),
                    ],
                )
                for stage, button in [('WHEEL_UP', 'wheel-up'), ('WHEEL_DOWN', 'wheel-down')]:
                    assert line() == stage
                    proc.stdin.write(b'go\n')
                    command('input-send-event', events=[
                        dict(type='btn', data=dict(button=button, down=state)) for state in (True, False)
                    ])
                assert line() == 'RECOVER'
                proc.stdin.write(b'go\n')
                key(False)
                assert line() == 'PRESS'
                proc.stdin.write(b'go\n')
                key(True)
                assert line() == 'RELEASE'
                proc.stdin.write(b'go\n')
                key(False)
                hid = line().split()
                assert hid[:4] == ['HID', '1', '1', '1'] and line() == 'HOLD_KEY'
                key(True)
                proc.stdin.write(b'go\n')
                assert line() == 'REMOVE_KEYBOARD'
                command('device_del', id='keyboard')
                command('input-send-event', events=[dict(type='rel', data=dict(axis='x', value=3))])
                proc.stdin.write(b'go\n')
                assert line() == 'REATTACH_KEYBOARD'
                key(False)
                command('device_add', driver='usb-kbd', id='replacement', bus='xhci.0', port=parent + '.1')
                proc.stdin.write(b'go\n')
                assert line() == 'HOLD_REPLACEMENT'
                key(True)
                command('input-send-event', events=[dict(type='btn', data=dict(button='left', down=True))])
                proc.stdin.write(b'go\n')
                assert line() == 'REMOVE_MOUSE'
                command('device_del', id='mouse')
                proc.stdin.write(b'go\n')
                if nested:
                    assert line() == 'REMOVE_SECOND_HUB'
                    command('device_del', id='replacement')
                    command('device_del', id='secondary')
                    proc.stdin.write(b'go\n')
                assert line() == 'UNPLUG'
                if not nested:
                    command('device_del', id='replacement')
                command('device_del', id='dock')
                proc.stdin.write(b'go\n')
                assert line() == 'STOPPED'
                finish()
                port, before, after = map(int, outcome[1:])
                protocols = list(map(int, map_line.split()[1:]))
                assert protocols[port - 1] == 2 and before & 1 and not before & 2 and after & 3 == 3
                assert int(hid[4]) >= 3
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()
                proc.stdin.close()
                proc.stdout.close()
    finally:
        vm.terminate()
        try:
            vm.wait(timeout=5)
        except subprocess.TimeoutExpired:
            vm.kill()
            vm.wait()


def verify(binary):
    for name, nested, deny in [
        ('single hub', False, False),
        ('two hubs', True, False),
        ('no source power', False, True),
    ]:
        with tempfile.TemporaryDirectory(prefix='erhai-xhci-') as temp:
            run(Path(temp), binary, nested, deny)
        print(f'PASS QEMU {name}', flush=True)
