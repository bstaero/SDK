#!/usr/bin/env python3
"""Write a netCDF flight log back out as a BST .bin that can_test -f replays.

Only STATE_STATE (system_time), ACTUATORS_VALUES and CONTROL_COMMAND are
written. Checksums are left zero, the replay parser does not check them.
"""
import argparse
import struct

import netCDF4
import numpy as np

STATE_STATE = 16
CONTROL_COMMAND = 33
ACTUATORS_VALUES = 48


def pkt(ptype, data):
    return struct.pack('<BBBBH', 0x55, 0x24, ptype, 0, len(data)) + data + b'\0\0'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('nc')
    ap.add_argument('out')
    ap.add_argument('--start', type=float, default=None, help='first system_time to keep [s]')
    ap.add_argument('--stop', type=float, default=None, help='last system_time to keep [s]')
    a = ap.parse_args()

    d = netCDF4.Dataset(a.nc)
    recs = []

    act = d['ACTUATORS_VALUES']
    at = np.asarray(act['system_time'][:], dtype=float)
    au = np.asarray(act['usec'][:]).astype('<i2')
    for t, u in zip(at, au):
        recs.append((t, 1, u.tobytes()))

    if 'CONTROL_COMMAND' in d.groups:
        cmd = d['CONTROL_COMMAND']
        ct = np.asarray(cmd['system_time'][:], dtype=float)
        cid = np.asarray(cmd['id'][:])
        cv = np.asarray(cmd['value'][:], dtype=float)
        for t, i, v in zip(ct, cid, cv):
            recs.append((t, 0, struct.pack('<Bf', int(i), float(v))))

    recs.sort(key=lambda r: (r[0], r[1]))
    lo = -np.inf if a.start is None else a.start
    hi = np.inf if a.stop is None else a.stop

    # commands are only logged when they change, carry their state into the window
    prior = {r[2][0]: r for r in recs if r[0] < lo and r[1] == 0}
    recs = [(lo, 0, r[2]) for r in prior.values()] + recs

    n_act = n_cmd = 0
    with open(a.out, 'wb') as f:
        for t, kind, data in recs:
            if t < lo or t > hi:
                continue
            f.write(pkt(STATE_STATE, struct.pack('<f', t)))
            if kind:
                f.write(pkt(ACTUATORS_VALUES, data))
                n_act += 1
            else:
                f.write(pkt(CONTROL_COMMAND, data))
                n_cmd += 1
    print('%s: %d actuator, %d command packets' % (a.out, n_act, n_cmd))


if __name__ == '__main__':
    main()
