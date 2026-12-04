#!/usr/bin/env python3
"""Read right GELLO positions without enabling torque or commanding a robot."""
import argparse
import json
import subprocess
from pathlib import Path
import yaml
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

ROOT = Path(__file__).resolve().parents[3]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--config', type=Path, default=ROOT / 'config/local_dual/devices.yaml')
args = parser.parse_args()
cfg = yaml.safe_load(args.config.read_text())
serial = cfg['gello']['right']['serial']
if not isinstance(serial, str) or not serial.isalnum():
    raise SystemExit('Invalid GELLO serial')
port_name = '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_' + serial + '-if00'
port_path = Path(port_name)
if not port_path.exists():
    raise SystemExit('Right GELLO is not connected')
try:
    check = subprocess.run(['lsof', '-t', port_name], capture_output=True, text=True, check=False)
except OSError as exc:
    raise SystemExit('Cannot check serial-port ownership: ' + str(exc))
if check.returncode not in (0, 1) or check.stdout.strip():
    raise SystemExit('Serial port is occupied or ownership cannot be checked')
p = PortHandler(port_name)
if not p.openPort():
    raise SystemExit('Cannot open right GELLO port')
try:
    if not p.setBaudRate(57600):
        raise SystemExit('Cannot set GELLO baud rate')
    packet = PacketHandler(2.0)
    readings = []
    for motor in range(1, 9):
        value, status, error = packet.read4ByteTxRx(p, motor, 132)
        if status != COMM_SUCCESS or error:
            raise SystemExit(f'Motor {motor} did not return a valid position')
        if value >= 2**31:
            value -= 2**32
        readings.append({'motor_id': motor, 'raw_ticks': value})
    print(json.dumps({'mode': 'read_only', 'motor_positions': readings,
                      'warning': 'Not calibrated; values do not authorize motion.'}, indent=2))
finally:
    p.closePort()
