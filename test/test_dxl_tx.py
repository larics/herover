"""Checks the Uno's send-only DYNAMIXEL packets (firmware/herover_uno/dxl_tx.h).

The Uno never hears the motors, so a wrong packet would fail silently: the
motors just ignore it. This compiles dxl_tx.h on the host and compares its
packets with the examples in the ROBOTIS Protocol 2.0 e-manual
(https://emanual.robotis.com/docs/en/dxl/protocol2/) and with a reference
built here. Needs a host C++ compiler; skipped without one. No ROS needed.
"""

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[1]
HEADER_DIR = ROOT / 'firmware' / 'herover_uno'
HARNESS = Path(__file__).parent / 'dxl_tx_host.cpp'
pytestmark = pytest.mark.skipif(not HEADER_DIR.is_dir(),
                                reason='firmware/ is not in this checkout')

# Packets as printed in the e-manual.
EMANUAL_WRITE = 'FF FF FD 00 01 09 00 03 74 00 00 02 00 00 CA 89'
EMANUAL_SYNC_WRITE = ('FF FF FD 00 FE 11 00 83 74 00 04 00 '
                      '01 96 00 00 00 02 AA 00 00 00 82 87')
EMANUAL_PING = 'FF FF FD 00 01 03 00 01 19 4E'
EMANUAL_BULK_WRITE = ('FF FF FD 00 FE 10 00 93 01 20 00 02 00 A0 00 '
                      '02 1F 00 01 00 50 B7 68')


def crc16(data: bytes) -> int:
    """Reference CRC-16 (poly 0x8005, init 0), as in the e-manual."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def with_crc(packet_without_crc: bytes) -> bytes:
    c = crc16(packet_without_crc)
    return packet_without_crc + bytes([c & 0xFF, c >> 8])


def hexstr(data: bytes) -> str:
    return ' '.join(f'{b:02X}' for b in data)


@pytest.fixture(scope='module')
def packets(tmp_path_factory):
    cxx = shutil.which('g++') or shutil.which('c++') or shutil.which('clang++')
    if cxx is None:
        pytest.skip('no host C++ compiler')
    exe = tmp_path_factory.mktemp('dxl_tx') / 'dxl_tx_host'
    subprocess.run(
        [cxx, '-std=c++11', '-Wall', '-Wextra', '-Werror',
         f'-I{HEADER_DIR}', str(HARNESS), '-o', str(exe)],
        check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True,
                         text=True).stdout
    result = {}
    for line in out.splitlines():
        name, _, rest = line.partition(' ')
        result[name] = rest
    return result


@pytest.mark.parametrize('packet', [
    EMANUAL_WRITE, EMANUAL_SYNC_WRITE, EMANUAL_PING, EMANUAL_BULK_WRITE])
def test_reference_crc_matches_emanual(packet):
    raw = bytes.fromhex(packet)
    assert with_crc(raw[:-2]) == raw


def test_crc_check_value(packets):
    # Standard check value of this CRC (CRC-16/UMTS, a.k.a. BUYPASS).
    assert packets['crc_check'] == 'FE E8'


def test_write_matches_emanual(packets):
    assert packets['write_example'] == EMANUAL_WRITE


def test_sync_write_matches_emanual(packets):
    assert packets['sync_example'] == EMANUAL_SYNC_WRITE


def test_sync_write_velocity(packets):
    body = bytes([0x83, 104, 0, 4, 0])
    for motor_id, value in [(3, 197), (4, -197), (1, -1), (2, 0)]:
        body += bytes([motor_id]) + value.to_bytes(4, 'little', signed=True)
    expected = with_crc(bytes([0xFF, 0xFF, 0xFD, 0x00, 0xFE])
                        + (len(body) + 2).to_bytes(2, 'little') + body)
    assert packets['sync_velocity'] == hexstr(expected)


def test_broadcast_write(packets):
    expected = with_crc(bytes.fromhex('FF FF FD 00 FE 06 00 03 40 00 01'))
    assert packets['torque_on'] == hexstr(expected)


def test_byte_stuffing(packets):
    # Body 03 00 00 FF FF FD 01 goes out as 03 00 00 FF FF FD FD 01, and the
    # length field (8 body bytes + 2 CRC) counts the extra FD.
    expected = with_crc(bytes.fromhex(
        'FF FF FD 00 FE 0A 00 03 00 00 FF FF FD FD 01'))
    assert packets['stuffing'] == hexstr(expected)


def test_too_big_is_refused(packets):
    assert packets['too_big'] == '0'
