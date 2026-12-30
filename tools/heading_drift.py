#!/usr/bin/env python3
"""Compare the board's heading drift with the emulator's gyro rounding (sim#215).

Usage: heading_drift.py GYRO_CSV SENT_CSV ROUTE_TRACE
"""
import csv
import json
import math
import sys

COUNT = math.radians(2000) / 32767
SETTLE_S = 1.0
STILL = 0.003  # deg/s; less than this over the stopped stretch is no drift
TOLERANCE = 0.20


def spin(q):
    """Return world yaw rate per unit body rate, for each body axis."""
    w, x, y, z = q
    return 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)


def slope(points):
    """Least-squares slope."""
    mean_t = sum(t for t, _ in points) / len(points)
    mean_v = sum(v for _, v in points) / len(points)
    return sum((t - mean_t) * (v - mean_v) for t, v in points) / sum(
        (t - mean_t) ** 2 for t, _ in points)


def main(gyro, sent, trace):
    """Print the comparison and the verdict fixed before the run."""
    ticks, rounding, true_sum, board_sum = {}, 0.0, 0.0, 0.0
    rows = [[float(v) for v in row] for row in csv.reader(open(gyro)) if len(row) == 13]
    counts = [tuple(map(int, row)) for row in csv.reader(open(sent)) if len(row) == 3]
    for row in rows:
        axis = spin(row[1:5])
        true_rate = sum(a * r for a, r in zip(axis, row[5:8]))
        board_rate = sum(a * c * COUNT for a, c in zip(axis, row[8:11]))
        true_sum += true_rate * 1e-3
        board_sum += board_rate * 1e-3
        rounding += (board_rate - true_rate) * 1e-3
        ticks[round(row[0] / 1e6)] = (math.degrees(rounding), math.degrees(true_rate), row)
    logged = [tuple(int(v) for v in row[8:11]) for row in rows]
    best = max(range(8), key=lambda k: sum(a == b for a, b in zip(logged, counts[k:])))
    same = sum(a == b for a, b in zip(logged, counts[best:]))
    print(f'counts sent match the logged ones: {same}/{len(logged)} at offset {best}')

    samples = [json.loads(line) for line in open(trace)]
    samples = [s for s in samples if 'head_stamp' in s and round(s['head_stamp'] * 1e3) in ticks]
    between = [s for s in samples if s['phase'] == 'between-games']
    stopped, last = [], None
    for sample in between:
        moved = last and abs(math.remainder(sample['yaw'] - last['yaw'], 2 * math.pi))
        if last and moved < math.radians(0.05):
            stopped.append(sample)
        elif len(stopped) > 100:
            break
        else:
            stopped = []
        last = sample
    begin = stopped[0]['t'] + SETTLE_S
    stopped = [s for s in stopped if s['t'] >= begin]
    error = [(s['t'], math.degrees(s['heading_error'])) for s in stopped]
    summed = [(s['t'], ticks[round(s['head_stamp'] * 1e3)][0]) for s in stopped]
    head = [(s['t'], math.degrees(s['head_yaw'])) for s in stopped]
    board = [(s['t'], math.degrees(s['board_yaw'])) for s in stopped]
    print(f"stopped stretch {stopped[0]['t']:.2f}-{stopped[-1]['t']:.2f} s")
    for name, points in (('heading error', error), ('summed rounding', summed),
                         ('true head yaw', head), ('board yaw', board)):
        print(f'{name:16s} slope {slope(points):+.4f} deg/s  '
              f'change {points[-1][1] - points[0][1]:+.4f} deg')
    drift, rounded = slope(error), slope(summed)
    if abs(drift) < STILL:
        print('VERDICT: no drift, unresolved')
    elif abs(rounded - drift) <= TOLERANCE * abs(drift):
        print(f'VERDICT: rounding matches ({rounded / drift:.2f} of the drift)')
    else:
        print(f"VERDICT: rounding doesn't match ({rounded / drift:.2f} of the drift)")


if __name__ == '__main__':
    main(*sys.argv[1:])
