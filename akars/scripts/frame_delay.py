import argparse
import bisect
import csv
import math
import statistics
from pathlib import Path


def bearing(camera, center, width):
    horizontal = (camera['cx'] - center) / camera['fx']
    yaw = math.radians(camera.get('yaw_deg', 0.))
    if not camera.get('bucket_diameter_mm'):
        return math.atan(horizontal) + yaw
    depth = camera['fx'] * camera['bucket_diameter_mm'] / width
    forward = camera.get('forward_mm', 0.) + depth * (math.cos(yaw) - horizontal * math.sin(yaw))
    left = camera.get('left_mm', 0.) + depth * (math.sin(yaw) + horizontal * math.cos(yaw))
    return math.atan2(left, forward)


def capture(rows, config):
    """Common encoder, clock, motion and image checks. Keep frame indices for interval fits."""
    camera, wheels = config['camera'], config['chassis']
    scale = math.pi * wheels['wheel_diameter_mm'] / config['motor']['ppr'] / wheels['wheel_base_mm']
    left = wheels['encoder_left_sign'] * config['localization']['left_scale']
    right = wheels['encoder_right_sign'] * config['localization']['right_scale']
    frames = {}
    for row in rows:
        if row['alignment'] == 'Ok':
            frames.setdefault(int(row['sequence']), []).append(row)
    times, headings, observations = [], [], []
    origin = None
    offset = 0.
    clipped = 0
    for index, items in enumerate(frames.values()):
        row = items[0]
        instant = int(row['encoder_at_us']) / 1000
        if times and not 0 < instant - times[-1] <= 220:
            raise ValueError('Encoder discontinuity')
        ticks = (int(row['left_ticks']), int(row['right_ticks']))
        if origin is None:
            origin = ticks
        first = left * (ticks[0] - origin[0])
        second = right * (ticks[1] - origin[1])
        distance = (first + second) * scale * wheels['wheel_base_mm'] * .5
        heading = (second - first) * scale
        if abs(distance) > 25 or (times and abs(distance - offset) > 8):
            raise ValueError(
                f"Too much translation for a stationary turn. 第 {row['sequence']} 帧编码器推算的前后位移超限。"
                f"累计 {distance:+.2f} mm（限 ±25），相邻采样差 {distance - offset:+.2f} mm（限 ±8）。"
                "请让两轮接地、等量反向滚动，车身绕轮轴中点转动。")
        if times and abs(heading - headings[-1]) > (instant - times[-1]) * .004 + .01:
            raise ValueError('Encoder heading jump')
        offset = distance
        times.append(instant)
        headings.append(heading)
        buckets = [item for item in items if item['kind'] == 'Bucket']
        if len(buckets) != 1:
            continue
        bucket = buckets[0]
        factor = camera['image_width'] / float(bucket['image_width'])
        center, width = float(bucket['cx']) * factor, float(bucket['width']) * factor
        if not math.isfinite(center) or not 0 < width < camera['image_width']:
            raise ValueError('Invalid bucket detection')
        if min(center, camera['image_width'] - center) <= width / 2 + 3:
            clipped += 1
            continue
        angle = bearing(camera, center, width)
        midpoint = int(bucket['midpoint_us']) / 1000
        if not instant - 120 < midpoint <= instant:
            raise ValueError('Clock mismatch')
        if midpoint >= times[0] + 170:
            observations.append((index, midpoint, angle))
    return times, headings, observations, clipped


def fit(rows, config):
    times, headings, observations, clipped = capture(rows, config)

    def interpolate(instant):
        end = bisect.bisect_left(times, instant, 1)
        fraction = (instant - times[end - 1]) / (times[end] - times[end - 1])
        return headings[end - 1] + fraction * (headings[end] - headings[end - 1])

    samples = []
    for _, midpoint, angle in observations:
        speed = (interpolate(midpoint) - interpolate(midpoint - 150)) / .15
        if 0.3 < abs(speed) < 2.5:
            samples.append((midpoint, angle, speed > 0))
    groups = [[sample for sample in samples if sample[2] == direction] for direction in (True, False)]
    counts = f'有效左转 {len(groups[0])} 帧，右转 {len(groups[1])} 帧，排除贴边框 {clipped} 帧。'
    if min(map(len, groups)) < 12:
        raise ValueError('Need at least 12 moving frames per direction with a single stationary bucket. '
                         + counts + '每个方向至少需要 12 帧。保持一个固定红桶完整可见，持续往返至停止提示。')

    def error(delay, subset):
        estimates = [[interpolate(midpoint - delay) + angle for midpoint, angle, sign in subset if sign == direction]
                     for direction in (True, False)]
        center = statistics.mean(statistics.median(values) for values in estimates)
        return math.degrees(statistics.mean(statistics.median(abs(value - center) for value in values)
                                            for values in estimates))

    fits = [min(range(171), key=lambda delay: error(delay, subset))
            for subset in (samples, groups[0][::2] + groups[1][::2], groups[0][1::2] + groups[1][1::2])]
    delay = fits[0]
    residual = error(delay, samples)
    baseline = error(0, samples)
    spread = max(fits) - min(fits)
    reasons = []
    if delay in (0, 170):
        reasons.append(f'最优值落在搜索边界 {delay} ms')
    if spread > 12:
        reasons.append(f'全组与两个交错子组相差 {spread} ms，超过 12 ms')
    if residual > 1.5:
        reasons.append(f'残差 {residual:.3f}° 超过 1.5°')
    if baseline < residual + .25:
        reasons.append(f'相比 0 ms 仅改善 {baseline - residual:.3f}°，要求至少 0.25°')
    if reasons:
        raise ValueError(f'Weak or inconsistent fit {fits}, residual={residual:.3f} deg. '
                         + counts + '。'.join(reasons) + '。请先核对视觉和编码器的转角比例。')
    return delay, residual, len(samples)


def measure(config, samples, repeat=None):
    if repeat and samples.read_bytes() == repeat.read_bytes():
        raise ValueError('Repeated measurement requires two separate recordings')
    results = []
    for path in [samples, repeat] if repeat else [samples]:
        with path.open(encoding='utf-8', newline='') as source:
            results.append(fit(csv.DictReader(source), config))
    delays = [result[0] for result in results]
    if max(delays) - min(delays) > 10:
        raise ValueError(f'Delay measurements disagree by more than 10 ms: {delays}')
    return round(statistics.mean(delays)), results


if __name__ == '__main__':
    import tomllib
    parser = argparse.ArgumentParser(description='Fit frame delay from bidirectional map-observe samples')
    parser.add_argument('profile', type=Path)
    parser.add_argument('samples', type=Path)
    parser.add_argument('--repeat', type=Path)
    parser.add_argument('--check-only', action='store_true', help='Check the recording without printing a config line')
    args = parser.parse_args()
    try:
        config = tomllib.loads(args.profile.read_text(encoding='utf-8'))
        delay, results = measure(config, args.samples, args.repeat)
    except (KeyError, ValueError, IndexError, ZeroDivisionError, OSError) as exc:
        parser.error(str(exc))
    for result in results:
        print('fit %d ms, median residual %.3f deg, %d frames' % result)
    if not args.check_only:
        print(f'frame_delay_ms = {delay}')
