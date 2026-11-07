#!/usr/bin/env python3
"""
Verify that the UluluDriveDayun hwdef matches the netlist.

Checks that every pin the firmware drives is actually on the net the
firmware thinks it is, using the U1.<package pin> reference designators in
docs/ref/Netlist_2026-10-11.txt and the CYT4BB 144-TEQFP pin map.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
NETLIST = os.path.join(ROOT, 'docs', 'ref', 'Netlist_2026-10-11.txt')
HWDEF = os.path.join(ROOT, 'libraries', 'AP_HAL_Infineon', 'hwdef',
                     'UluluDriveDayun', 'hwdef.dat')

# CYT4BB7 144-TEQFP package pin -> port pin, taken from the datasheet
# "Package pin list and alternate functions" table (002-26591).
PACKAGE_TO_PORT = {
    2: 'P0.0', 3: 'P0.1', 4: 'P0.2', 5: 'P0.3', 6: 'P1.0',
    7: 'P1.1',
    8: 'P2.0', 9: 'P2.1', 10: 'P2.2', 11: 'P2.3',
    13: 'P3.0', 14: 'P3.1', 15: 'P3.2', 16: 'P3.3', 17: 'P3.4',
    23: 'P5.1', 24: 'P5.2', 25: 'P5.3', 26: 'P5.4',
    27: 'P6.0', 28: 'P6.1', 29: 'P6.2', 30: 'P6.3',
    31: 'P6.4', 32: 'P6.5', 33: 'P6.6', 34: 'P6.7',
    40: 'P7.0', 41: 'P7.1', 42: 'P7.2', 43: 'P7.3',
    44: 'P7.4', 45: 'P7.5', 46: 'P7.6', 47: 'P7.7',
    48: 'P8.0', 49: 'P8.1', 50: 'P8.2', 51: 'P8.3',
    52: 'P9.0', 53: 'P9.1',
    54: 'P10.0', 55: 'P10.1', 56: 'P10.2', 57: 'P10.3', 58: 'P10.4',
    59: 'P11.0', 60: 'P11.1',
    66: 'P12.0', 67: 'P12.1', 68: 'P12.2', 69: 'P12.3',
    70: 'P12.4', 71: 'P12.5',
    74: 'P13.0', 75: 'P13.1', 76: 'P13.2', 77: 'P13.3', 78: 'P13.4', 79: 'P13.5',
    83: 'P14.1', 84: 'P14.4', 85: 'P14.5',
    86: 'P15.0', 87: 'P15.1', 88: 'P15.2',
    95: 'P17.0', 96: 'P17.1', 97: 'P17.2', 98: 'P17.3', 99: 'P17.4',
    100: 'P18.0', 101: 'P18.1', 102: 'P18.2', 103: 'P18.3',
    104: 'P18.4', 105: 'P18.5', 106: 'P18.6', 107: 'P18.7',
    110: 'P19.0', 111: 'P19.1', 112: 'P19.2', 113: 'P19.3', 114: 'P19.4',
    115: 'P20.0', 116: 'P20.1', 117: 'P20.2', 118: 'P20.3',
    119: 'P21.0', 120: 'P21.1', 121: 'P21.2', 122: 'P21.3',
    128: 'P21.5', 129: 'P21.6',
    131: 'P22.1', 132: 'P22.2', 133: 'P22.3', 134: 'P22.4',
    135: 'P22.5', 136: 'P22.6', 137: 'P23.0',
    139: 'P23.3', 140: 'P23.4', 141: 'P23.5', 142: 'P23.6',
}


def parse_netlist(path):
    """return {net name: set('U1.<pin>')}"""
    text = open(path, encoding='utf-8').read()
    # rejoin continuation lines ("... C1 C2 ,\n   C3 ...")
    text = re.sub(r',\s*\n\s+', ' ', text)
    nets = {}
    for line in text.splitlines():
        if ';' not in line:
            continue
        name, rest = line.split(';', 1)
        name = name.strip().strip("'")
        for token in rest.replace(',', ' ').split():
            if token.startswith('U1.'):
                nets.setdefault(name, set()).add(token)
    return nets


def port_of(token):
    return PACKAGE_TO_PORT.get(int(token[3:]))


def check(label, nets, net_name, expected_port):
    pins = nets.get(net_name)
    if not pins:
        return [f'{label}: net {net_name!r} not found in netlist']
    ports = {port_of(p) for p in pins}
    if expected_port not in ports:
        return [f'{label}: {net_name} is on {sorted(x for x in ports if x)}, '
                f'expected {expected_port}']
    return []


def main():
    nets = parse_netlist(NETLIST)
    hwdef = json.load(open(HWDEF, encoding='utf-8'))
    errors = []

    # IMU SPI bus and its three chip selects
    errors += check('SCLK_IMU', nets, 'SCLK_IMU', 'P15.2')
    errors += check('MOSI_IMU', nets, 'MOSI_IMU', 'P15.1')
    errors += check('MISO_IMU', nets, 'MISO_IMU', 'P15.0')
    errors += check('CS_BMI_ACC', nets, 'CS_BMI_ACC', 'P20.2')
    errors += check('CS_BMI_GYRO', nets, 'CS_BMI_GYRO', 'P20.1')
    errors += check('CS_ICM', nets, 'CS_ICM', 'P19.2')

    # the IMU heater
    errors += check('PWM_HEAT', nets, 'PWM_HEAT', 'P14.1')

    # the WIFI SPI module is on SCB7, even though the netlist calls the
    # nets SCB1: P2.0..P2.3 carry no SCB1 alternate function at all
    errors += check('SCB7_MISO', nets, 'SCB1_MISO (0)', 'P2.0')
    errors += check('SCB7_MOSI', nets, 'SCB1_MOSI (0)', 'P2.1')
    errors += check('SCB7_SCLK', nets, 'SCB1_SCLK (0)', 'P2.2')
    errors += check('SCB7_SEL0', nets, 'SCB1_SEL0 (0)', 'P2.3')
    errors += check('WIFI_INT', nets, 'WIFI_INT', 'P0.2')
    errors += check('WIF_RST', nets, 'WIF_RST', 'P0.3')

    # I2C moved to SCB5
    errors += check('P7.1', nets, 'P7.1', 'P7.1')
    errors += check('P7.2', nets, 'P7.2', 'P7.2')

    # ESC TTL broadcast
    errors += check('A', nets, 'A', 'P13.1')
    errors += check('B', nets, 'B', 'P13.0')

    # the hwdef must agree with the netlist above
    spi = hwdef['SPI'][0][0]
    if (spi['CLK'], spi['MOSI'], spi['MISO']) != ([15, 2], [15, 1], [15, 0]):
        errors.append('hwdef SPI0 is not on SCB9 P15.2/P15.1/P15.0')

    spidev = {d['name']: d for d in hwdef['SPIDEV']}
    for name, pin in (('bmi088_a', [20, 2]), ('bmi088_g', [20, 1]),
                      ('icm42688p', [19, 2])):
        if spidev[name].get('gpio') != pin:
            errors.append(f'hwdef {name} chip select is not {pin}')
        if spidev[name].get('busid') != 0:
            errors.append(f'hwdef {name} is not on SPI bus 0')

    if hwdef.get('HAL_HEATER_GPIO_PIN') != 'MAKE_PIN(14,1)':
        errors.append('hwdef heater pin is not MAKE_PIN(14,1)')
    if hwdef.get('HAL_HAVE_IMU_HEATER') != 1:
        errors.append('hwdef does not enable HAL_HAVE_IMU_HEATER')

    i2c = hwdef['I2C'][0][0]
    if (i2c['SCL'], i2c['SDA'], i2c['SCB']) != ([7, 2], [7, 1], 5):
        errors.append('hwdef I2C0 is not SCB5 P7.2/P7.1')

    # The WIFI bus is SCB7. Its chip select is a plain GPIO (P2.3) rather than
    # the SCB7 hardware SELECT0: the module needs CS raised between frames, and
    # a hardware select with SSEL_CONTINUOUS stays asserted across transfers,
    # so the module never sees a frame boundary. This matches the reference
    # driver, which drives CS from software.
    wifi_bus = [b for b in hwdef['SPI'] if b[0].get('SCB') == 7]
    if len(wifi_bus) != 1:
        errors.append('hwdef has no SPI bus on SCB7')
    else:
        wifi = wifi_bus[0][0]
        if (wifi['CLK'], wifi['MOSI'], wifi['MISO']) != ([2, 2], [2, 1], [2, 0]):
            errors.append('hwdef SCB7 is not on P2.2/P2.1/P2.0')
        if wifi['select'] != []:
            errors.append('hwdef SCB7 must not claim a hardware select, the '
                          'chip select is a GPIO so CS rises between frames')

    wifi_dev = {d['name']: d for d in hwdef['SPIDEV']}.get('wifi')
    if wifi_dev is None:
        errors.append('hwdef has no wifi spidev')
    elif wifi_dev.get('busid') != 2 or wifi_dev.get('gpio') != [2, 3]:
        errors.append('hwdef wifi spidev is not on bus 2 with GPIO CS P2.3')

    for key, pin in (('HAL_WIFI_SPI_INT_PIN', 'MAKE_PIN(0,2)'),
                     ('HAL_WIFI_SPI_RST_PIN', 'MAKE_PIN(0,3)')):
        if hwdef.get(key) != pin:
            errors.append(f'hwdef {key} is not {pin}')
    if hwdef.get('HAL_WIFI_SPI_SPIDEV') != '"wifi"':
        errors.append('hwdef HAL_WIFI_SPI_SPIDEV does not name the wifi spidev')
    if hwdef.get('HAL_WIFI_SPI_ENABLED') != 1:
        errors.append('hwdef does not enable HAL_WIFI_SPI_ENABLED')

    # no peripheral may claim the same pin twice
    seen = {}

    def claim(pin, owner):
        key = tuple(pin)
        if key in seen:
            errors.append(f'pin {pin} claimed by both {seen[key]} and {owner}')
        seen[key] = owner

    for uart in hwdef['UART']:
        claim(uart[0]['tx'], f"UART{uart[0]['id']} TX")
        claim(uart[0]['rx'], f"UART{uart[0]['id']} RX")
    for bus in hwdef['I2C']:
        claim(bus[0]['SCL'], f"I2C{bus[0]['id']} SCL")
        claim(bus[0]['SDA'], f"I2C{bus[0]['id']} SDA")
    for bus in hwdef['SPI']:
        claim(bus[0]['CLK'], f"SPI{bus[0]['id']} CLK")
        claim(bus[0]['MOSI'], f"SPI{bus[0]['id']} MOSI")
        claim(bus[0]['MISO'], f"SPI{bus[0]['id']} MISO")
        for sel in bus[0]['select']:
            claim(sel, f"SPI{bus[0]['id']} select")
    for bus in hwdef['PWM']:
        claim(bus['PIN'], f"PWM{bus['id']}")
    for dev in hwdef['SPIDEV']:
        if 'gpio' in dev:
            claim(dev['gpio'], f"SPIDEV {dev['name']} CS")
    for analog in hwdef['Analog']:
        claim(analog['PIN'], f"Analog{analog['id']}")

    # the IMU heater shares its pin with nothing else
    if (14, 1) in seen:
        errors.append('heater pin P14.1 is also claimed by %s' % seen[(14, 1)])

    if errors:
        for e in errors:
            print('FAIL: ' + e)
        return 1

    print('netlist and hwdef agree')
    return 0


if __name__ == '__main__':
    sys.exit(main())
