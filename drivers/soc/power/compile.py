#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Compile the board's PMIC GLINK battery and USB-C observer."""
import hashlib
import json
from pathlib import Path
import runpy
import tomllib

repo = Path('/project')
work = Path('/build/audio')
source = work / 'source/package'
here = Path(__file__).resolve().parent
pin = tomllib.loads((repo/'pins/power.lock.toml').read_text())
for name, digest in pin['publisher']['sha256'].items():
    if hashlib.sha256((source/'PianoPower'/name).read_bytes()).hexdigest() != digest:
        raise SystemExit(f'Power input mismatch: {name}')
board = tomllib.loads((repo/'boards/erhai/board.toml').read_text())['power']
if board['battery_layout'] != 'oplus' or not 1 <= board['ucsi_connector'] <= 127:
    raise ValueError('Unsupported battery layout or UCSI connector')
if not 0 < board['otg_boost_current_ma'] <= 5000:
    raise ValueError('Unsupported OTG boost current limit')
(work/'ErhaiPowerBoard.h').write_text(
    '// SPDX-License-Identifier: BSD-2-Clause-Patent\n'
    f'#define ERHAI_PMIC_CHANNEL {json.dumps(board["glink_channel"])}\n'
    f'#define ERHAI_UCSI_CONNECTOR {board["ucsi_connector"]}\n'
    f'#define ERHAI_FIXED_PD_MV {board["fixed_pd_mv"]}\n'
    f'#define ERHAI_PD_INPUT_MAX_UA {board["fixed_pd_max_input_ua"]}\n'
    f'#define ERHAI_OTG_BOOST_MA {board["otg_boost_current_ma"]}u\n')
drivers = runpy.run_path(str(repo/'tools/build-support/drivers.py'))
drivers['compile_driver']('ErhaiPower',
    [here/'ErhaiPower.cpp', here/'PowerSource.cpp', here/'protocol/BatteryBattmgr.c',
     source/'PianoPower/PortEvents.c'],
    [here, here/'protocol', work, source/'include', source/'PianoPower'],
    descriptor=here/'ErhaiPower.json')
