#!/usr/bin/env python3
"""Read-only inventory for the local dual FR3 setup; never enables hardware."""
import argparse
import json
import socket
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
DEFAULT = ROOT / 'config/local_dual/devices.yaml'


def usb_devices(root=Path('/sys/bus/usb/devices')):
    result = []
    for path in root.iterdir():
        try:
            def read(name):
                try:
                    return (path / name).read_text().strip()
                except OSError:
                    return ''
            serial = read('serial')
            vendor = read('idVendor')
            if vendor in ('2bc5', '2f5d', '3553'):
                result.append({'serial': serial, 'vendor': vendor,
                               'product': read('product'), 'speed_mbps': read('speed')})
        except OSError:
            continue
    return result


def port_open(ip, port=443, timeout=2):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT)
    args = parser.parse_args()
    cfg = yaml.safe_load(args.config.read_text())
    devices = usb_devices()
    serials = {d['serial'] for d in devices if d['serial']}
    report = {'mode': 'read_only', 'robots': {}, 'gello': {}, 'cameras': {},
              'foot_switch_usb_visible': any(d['vendor'] == '3553' and d['product'] == 'FootSwitch' for d in devices),
              'right_gripper': cfg['right_gripper'], 'usb_devices': devices}
    for side, item in cfg['franka'].items():
        report['robots'][side] = {'ip': item['ip'], 'desk_tcp_443': port_open(item['ip'])}
    for side, item in cfg['gello'].items():
        report['gello'][side] = {'serial': item['serial'], 'usb_visible': item['serial'] in serials}
    report['gello']['right']['calibration_verified'] = cfg['gello']['right']['direction_and_zero_verified']
    for role, item in cfg['cameras'].items():
        report['cameras'][role] = {'serial': item['serial'], 'transport': item['transport'],
            'usb_visible': item['serial'] in serials if item['transport'] == 'usb' else None}
    report['notes'] = ['Network camera requires Orbbec SDK enumeration; USB check cannot determine its status.',
        'TCP reachability is not robot readiness; gripper and GELLO physical behavior are not tested.',
        'This diagnostic does not enable robot motion or change settings.']
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
