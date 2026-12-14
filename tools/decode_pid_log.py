#!/usr/bin/env python3
"""Decode an ESP32 SROTPID1 file to CSV, retaining complete records on truncation."""
import argparse
import csv
import math
from pathlib import Path
import struct
import sys

RECORD = struct.Struct('<QII28f')
HEADER = struct.Struct('<8sHH')
FIELDS = ['boardUs', 'sequence', 'dropped', *(f'dshot{i}' for i in range(1, 9)),
          'targetRollRadS', 'targetPitchRadS', 'targetYawRadS', 'targetDepthM',
          'activeMask', 'traceSchema', 'gyroRollRadS', 'gyroPitchRadS', 'gyroYawRadS',
          'controlRollRad', 'controlPitchRad', 'controlYawRad', 'controlDepthM',
          'targetRollRad', 'targetPitchRad', 'targetYawRad', 'pidRoll', 'pidPitch',
          'pidYaw', 'pidDepth']


def decode(source, destination):
    if source.resolve() == destination.resolve():
        raise ValueError('choose a different output file')
    with source.open('rb') as src:
        header = src.read(512)
        if len(header) != 512 or HEADER.unpack_from(header) != (b'SROTPID1', RECORD.size, 2):
            raise ValueError('invalid PID header or unsupported schema')
        with destination.open('x', newline='', encoding='utf-8') as dst:
            writer = csv.writer(dst)
            writer.writerow(FIELDS)
            count = dropped = 0
            while raw := src.read(RECORD.size):
                if len(raw) != RECORD.size:
                    raise ValueError(f'truncated tail after {count} samples, complete rows retained')
                stamp, seq, dropped, *values = RECORD.unpack(raw)
                if not stamp:
                    if not dropped or any(values):
                        raise ValueError(f'invalid loss marker at byte {src.tell()-RECORD.size}')
                    writer.writerow(['', seq, dropped] + ['']*28)
                    continue
                if values[13] != 2 or not values[12].is_integer() or not 0 <= values[12] <= 255:
                    raise ValueError(f'invalid trace at byte {src.tell()-RECORD.size}')
                mask = int(values[12])
                commands = [int(values[i]) if mask & (1 << i) else '' for i in range(8)]
                writer.writerow([stamp, seq, dropped, *commands,
                                 *(format(v, '.9g') if math.isfinite(v) else '' for v in values[8:])])
                count += 1
    print(f'{count} samples, {dropped} cumulative drops', file=sys.stderr)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path, help='new CSV file')
    args = parser.parse_args()
    try:
        decode(args.source, args.destination)
    except (OSError, ValueError, OverflowError) as error:
        parser.exit(1, f'{error}\n')
