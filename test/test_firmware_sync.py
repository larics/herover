"""Values that are copied between the Arduino sketches must match.

An Arduino sketch cannot include files from a sibling sketch folder, so the
geometry, motor ids, INVERT_* flags, bauds and the kinematics are copied
between herover_openrb, herover_uno and the motor tests. This catches a copy
that was not updated. Plain file parsing: no ROS or compiler needed.

The shelved ESP32-only sketches (herover_esp32_direct,
herover_esp32_motor_test) are deliberately not checked.
"""

import re
from pathlib import Path

import pytest

FW = Path(__file__).parents[1] / 'firmware'
pytestmark = pytest.mark.skipif(not FW.is_dir(), reason='firmware/ is not in this checkout')
OPENRB_CONFIG = FW / 'herover_openrb' / 'config.h'

# Robot settings that every kind of robot must agree on.
ROBOT_CONFIGS = [
    FW / 'herover_uno' / 'config.h',
]
SHARED = [
    'WHEEL_RADIUS_M', 'HALF_WHEELBASE_M', 'HALF_TRACK_M', 'MAX_WHEEL_RPM',
    'DXL_ID_FL', 'DXL_ID_FR', 'DXL_ID_RL', 'DXL_ID_RR',
    'INVERT_FL', 'INVERT_FR', 'INVERT_RL', 'INVERT_RR',
    'DXL_BAUD', 'CMD_TIMEOUT_MS', 'DEBUG_PRINT',
]

# What each motor test copies.
MOTOR_TESTS = [
    FW / 'herover_openrb_motor_test' / 'herover_openrb_motor_test.ino',
    FW / 'herover_uno_motor_test' / 'herover_uno_motor_test.ino',
]
MOTOR_TEST = [
    'DXL_ID_FL', 'DXL_ID_FR', 'DXL_ID_RL', 'DXL_ID_RR',
    'INVERT_FL', 'INVERT_FR', 'INVERT_RL', 'INVERT_RR', 'DXL_BAUD',
]

# Files that must be byte-identical: (original, copy).
IDENTICAL = [
    (FW / 'herover_openrb' / 'mecanum.h', FW / 'herover_uno' / 'mecanum.h'),
    (FW / 'herover_uno' / 'dxl_tx.h',
     FW / 'herover_uno_motor_test' / 'dxl_tx.h'),
]


def defines(path: Path) -> dict:
    """Simple `#define NAME value` lines (no function-like macros)."""
    found = {}
    for m in re.finditer(r'^\s*#define\s+(\w+)\s+([^\s/]+)', path.read_text(), re.M):
        found.setdefault(m.group(1), m.group(2))
    return found


def short(path: Path) -> str:
    return str(path.relative_to(FW))


@pytest.mark.parametrize('config', ROBOT_CONFIGS, ids=short)
@pytest.mark.parametrize('name', SHARED)
def test_robot_config_matches_openrb(config, name):
    openrb, other = defines(OPENRB_CONFIG), defines(config)
    assert name in openrb and name in other, name
    assert other[name] == openrb[name], (
        f'{name}: {short(config)} has {other[name]}, '
        f'herover_openrb/config.h has {openrb[name]}')


@pytest.mark.parametrize('sketch', MOTOR_TESTS, ids=lambda p: p.stem)
@pytest.mark.parametrize('name', MOTOR_TEST)
def test_motor_test_matches_openrb(sketch, name):
    openrb, test = defines(OPENRB_CONFIG), defines(sketch)
    assert test.get(name) == openrb[name], (
        f'{name}: {sketch.name} has {test.get(name)}, '
        f'herover_openrb/config.h has {openrb[name]}')


@pytest.mark.parametrize('original, copy', IDENTICAL,
                         ids=lambda p: short(p))
def test_copies_identical(original, copy):
    assert copy.read_text() == original.read_text(), (
        f'{short(copy)} differs from {short(original)}: copy it over')
