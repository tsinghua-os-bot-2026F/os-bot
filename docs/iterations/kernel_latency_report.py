"""Summarize one legacy akars log or AKARS_TRACE stream without changing it."""

import argparse
import csv
import itertools
import math
import re
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path


FRAME = re.compile(
    r"^\[time\] frame=(\d+) capture=([\d.]+) "
    r"(?:pre=([\d.]+) fwd=([\d.]+) post=([\d.]+) ms|ms \[bucket\])"
)
LOOP = re.compile(r"^\[FPS\].*?\(([\d.]+)ms, control=([\d.]+)ms\)")


def describe(name, values):
    data = sorted(values)
    if not data:
        return
    ranks = [data[math.ceil(len(data) * percentile / 100) - 1] for percentile in (50, 95, 99)]
    print(f"  {name} (ms): n={len(data)} mean={statistics.mean(data):.3f} "
          f"p50={ranks[0]:.3f} p95={ranks[1]:.3f} p99={ranks[2]:.3f} max={data[-1]:.3f}")


def legacy(lines):
    groups = defaultdict(list)
    pairs = defaultdict(list)
    errors = Counter()
    previous = pending = None
    incomplete = 0
    for line in lines:
        if line.startswith(('[camera] failed to get frame', '[bucket] frame failed')):
            errors[line.split(']')[0][1:]] += 1
            previous = None
        elif line.startswith(('[config]', '[camera] opened')):
            previous = None
        elif line.startswith('[time]'):
            incomplete += int(pending is not None)
            pending = FRAME.match(line)
            if not pending:
                incomplete += 1
                previous = None
        elif pending and (timing := LOOP.match(line)):
            index, capture, pre, forward, post = pending.groups()
            state = 'chase' if pre is not None else 'bucket'
            row = dict(capture=float(capture), loop=float(timing[1]), control=float(timing[2]))
            if pre is not None:
                row.update(pre=float(pre), fwd=float(forward), post=float(post))
                row['non_capture'] = row['pre'] + row['fwd'] + row['post']
                row['vision'] = row['capture'] + row['non_capture']
            groups[state].append(row)
            if previous and previous[0] == state and previous[1] + 1 == int(index):
                pairs[state].append((previous[2], row))
            previous = state, int(index), row
            pending = None
    if not groups:
        raise ValueError('No complete legacy [time] + [FPS] records. Check the input format.')
    print(f'Legacy: frame errors={sum(errors.values())} {dict(errors)}, incomplete={incomplete + int(pending is not None)}')
    for state, rows in groups.items():
        print(state)
        for metric in rows[0]:
            describe(metric, [row[metric] for row in rows])
        slow = sum(row['capture'] > 25 for row in rows)
        consecutive = sum(prev['capture'] > 25 and cur['capture'] > 25 for prev, cur in pairs[state])
        print(f'  capture >25 ms: {slow}/{len(rows)}; consecutive slow pairs: {consecutive}/{len(pairs[state])}')
        for label, lower, upper in [('<3.5', 0, 3.5), ('>=15', 15, math.inf)]:
            samples = [cur['capture'] for prev, cur in pairs[state] if lower <= prev['control'] < upper]
            if samples:
                print(f"  prev control {label} ms: next capture >25 ms: {sum(value > 25 for value in samples)}/{len(samples)}")


def trace(lines):
    reader = csv.DictReader(lines)
    required = {'elapsed_us', 'state', 'capture_us', 'age_us', 'forward_us', 'dropped_rows'}
    if not required.issubset(reader.fieldnames or []):
        raise ValueError('Missing AKARS_TRACE fields: ' + ', '.join(sorted(required.difference(reader.fieldnames or []))))
    groups = defaultdict(lambda: defaultdict(list))
    previous = None
    errors = max_dropped = 0
    for row in reader:
        state = row['state']
        now = int(row['elapsed_us'])
        dropped = int(row['dropped_rows'])
        max_dropped = max(max_dropped, dropped)
        if state == 'camera_error':
            errors += 1
            previous = None
            continue
        for field in ('capture_us', 'age_us', 'forward_us'):
            value = int(row[field])
            if value >= 0 and (field != 'forward_us' or value > 0):
                groups[state][field].append(value / 1000)
        if previous and previous[0] == state and previous[2] == dropped and now > previous[1]:
            groups[state]['sample_gap'].append((now - previous[1]) / 1000)
        previous = state, now, dropped
    if not groups and not errors:
        raise ValueError('No trace samples.')
    print(f'Trace: camera_error rows={errors}, peak reported dropped_rows={max_dropped}')
    print('capture = consumer wait; age = since delivery; sample_gap = trace spacing, not camera cadence.')
    for state, metrics in groups.items():
        print(state)
        for field, values in metrics.items():
            describe(field.removesuffix('_us'), values)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', help='One legacy log, one trace file or - for stdin (UTF-8)')
    args = parser.parse_args()
    with (sys.stdin if args.input == '-' else Path(args.input).open(encoding='utf-8-sig')) as source:
        first = next((line.lstrip('\ufeff') for line in source if line.strip()), '')
        analyze = trace if first.startswith('elapsed_us,') else legacy
        try:
            analyze(itertools.chain([first], source))
        except (ValueError, TypeError) as error:
            parser.error(str(error))


if __name__ == '__main__':
    main()
