import csv
import json
import math
import statistics
import tomllib
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CAL = ROOT / 'calibration'
FIELD = CAL / 'field-data'
SPEED = FIELD / 'fullcal-eHCjBd'
RUNS = ('grabcal-EejnfO', 'grabcal-macmll', 'grabcal-McEGHg', 'grabcal-MHbOgB', 'grabcal-McaoEm')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def record(name):
    return json.loads((CAL / name).read_text(encoding='utf-8'))


def rows(path):
    with path.open(encoding='utf-8', newline='') as source:
        return list(csv.DictReader(source))


def grips():
    trials, clearance, settled = [], [], []
    for run in RUNS:
        pulses = rows(FIELD / run / 'arm_prad.csv')
        for trial in rows(FIELD / run / 'spot_trials.csv'):
            require(trial['label'].startswith('trigger_') and trial['verdict'] in ('held', 'missed'), run)
            trials.append(trial)
            if trial['verdict'] == 'held':
                lifted = [(int(row['elapsed_ms']) + 20, int(row['p0'])) for row in pulses
                          if row['trial'] == trial['trial'] and row['stage'] == 'lift' and int(row['p0']) > 0]
                clearance.append(min(time for time, pulse in lifted if pulse <= 2204 - .40 * (2204 - 1611)))
                settled.append(min(time for time, pulse in lifted if abs(pulse - 1611) <= 36))
    require((len(trials), len(clearance)) == (52, 32), 'Missing trigger trials')
    return trials, max(clearance), max(settled)


def verify(profile, trials, clear, lifted):
    cfg = tomllib.loads((ROOT / 'profiles' / profile).read_text(encoding='utf-8'))
    body, motor, arm, plan = (cfg[key] for key in ('chassis', 'motor', 'arm', 'planner'))
    reference = record('aka00-20261213.json')
    wheels = reference['wheel_check']
    turns = record(wheels['turn_source'])
    scale = record(wheels['source'])['straight_fit']['shared_mm_per_tick']
    require(math.isclose(math.pi * body['wheel_diameter_mm'] / motor['ppr'], scale, rel_tol=1e-6), 'wheel scale')
    bases = [(row[4] * body['encoder_right_sign'] - row[3] * body['encoder_left_sign'])
             * scale / math.radians(row[2]) for row in turns['samples']]
    require(len(bases) == 5 and round(statistics.median(bases), 4) == body['wheel_base_mm'] == wheels['wheel_base_mm'],
            'powered turns or wheel signs')
    for origin in (reference['measured']['camera'], reference['estimates']['camera'],
                   reference['estimates']['bucket_apparent_size']):
        require(all(cfg['camera'][key] == value for key, value in origin.items()), 'camera geometry')
    require(cfg['camera']['ball_diameter_mm'] == reference['measured']['ball_diameter_mm'], 'ball diameter')

    def pwm(command):
        minimum = motor['min_speed']
        return (minimum + (command - 1) * (100 - minimum) // 99) * motor['speed_scale'] // 100

    cruise = {int(row['pwm']): row for row in rows(SPEED / 'cruise.csv') if row['ok'] == '1'}
    bucket = cfg['bucket']
    far = body['chase_speed_far']
    require(bucket['predictive_approach'] and bucket['approach_speed'] == far, 'bucket and chase speed mismatch')
    # The bench sweep skipped PWM 69. The later field runs cover both legs.
    # Keep those separate from the bench braking and steady speed data.
    if pwm(far) not in cruise:
        measured = {int(r['distance_cm']) for r in rows(CAL / 'field-cruise-20261218.csv')
                    if r['valid'] == 'True' and not r['excluded']
                    and int(r['chase']) == int(r['bucket']) == far and int(r['straight_pwm']) == pwm(far)
                    and min(int(r['chase_cruise_pwm_frames']), int(r['return_full_frames'])) > 0
                    and min(float(r['chase_best5_cm_s']), float(r['return_best5_cm_s'])) > 0}
        require({120, 180, 240} <= measured, 'missing field measurements at the requested far speed')
    require(bucket['area_brake'] == 0.50 and bucket['area_deposit'] == 0.90
            and bucket['brake_speed'] == 20, 'calibrated bucket slowdown thresholds')
    require(bucket['instant_stop_release'] and bucket['min_brake_ms'] >= 100
            and bucket['stop_confirm_timeout_ms'] > max(int(row['brake_ms']) for row in cruise.values()),
            'release requires a fresh stop before the calibrated timeout')
    rotation = [float(row['omega_deg_s']) for row in rows(SPEED / 'turn.csv')
                if int(row['pwm']) == pwm(body['idle_speed']) and row['moved'] == '1']
    require(len(rotation) == 2 and statistics.mean(rotation) == plan['turn_deg_s'], 'spin calibration')
    scan_pwm = pwm(cfg['navigation']['scan_speed'])
    scan = [row for row in rows(SPEED / 'turn.csv') if int(row['pwm']) == scan_pwm and row['moved'] == '1']
    require(len(scan) == 2 and max(float(row['omega_deg_s']) for row in scan) < 80
            and max(int(row['brake_ms']) for row in scan) < 250, 'search step calibration')
    require(float(cruise[pwm(body['chase_speed_mid'])]['v_steady_mm_s']) == plan['travel_mm_s'], 'cruise calibration')
    require(0 < body['brake_decel_mm_s2'] <= min(float(row['decel_mm_s2']) for row in cruise.values()), 'deceleration')
    cold = rows(SPEED / 'stiction.csv')
    for phase, speed in [('fwd_cold', 'chase_speed_near'), ('rev_cold', 'backward_speed')]:
        minimum = min(abs(int(row['pwm'])) for row in cold if row['phase'] == phase and row['moved'] == '1')
        require(pwm(body[speed]) >= minimum, speed)
    actual = rows(SPEED / 'arm_timing.csv')
    for stage, command, wait in [('pre_lower_70', 'lower_time_ms', 'pre_lower_min_ms'),
                                 ('lower_finish_30', 'pre_lower_finish_ms', 'pre_lower_settle_ms'),
                                 ('release_sweep', 'release_time_ms', 'deposit_ms')]:
        measured = max(int(row['actual_ms']) for row in actual if row['stage'] == stage
                       and int(row['cmd_ms']) == arm[command] and row['reached'] == '1')
        require((arm if wait in arm else cfg['bucket'])[wait] >= measured, stage)
    require(arm['lift_turn_delay_ms'] >= clear and arm['grab_settle_lift_ms'] >= lifted, 'loaded lift timing')
    require(all(int(row['close_ms']) == arm['close_time_ms'] for row in trials) and arm['clamp_stable_samples'] >= 3,
            'closure trace mismatch')
    cutoff = arm['pulse_min'] + (arm['id2_angle_close'] + arm['grab_close_tolerance_deg']) * (
        arm['pulse_max'] - arm['pulse_min']) / arm['angle_max']
    require(all((int(row['prad_pulse']) > cutoff) == (row['verdict'] == 'held') for row in trials), 'PRAD cutoff')
    grab = cfg['grab']
    require((body['pd_kp'], body['pd_kd'], body['lane_break_px'], body['turn_pulse_speed_diff'])
            == (42.0, 2.8, 8, 14), 'V4 steering settings')
    require((grab['adjust_confirm_ms'], grab['grab_confirm_ms']) == (55, 105)
            and grab['arc_adjust'] and grab['pre_lower_early'] and arm['pre_lower_min_ms'] >= 550,
            'V4 pickup windows and pre-lower')
    require((body['chase_speed_near'], motor['min_speed'], motor['speed_scale']) == (20, 18, 80),
            'arc drive calibration')
    require(plan.get('carry_guard', False) == (profile == '09-p3.toml'), 'P3 carry guard')
    require(grab['settled_pickup'] and plan['bearing_lock'] and body['explore_drive_ms'] == 0,
            'stationary pickup and visual search guards')
    require(not body['lock_exposure'] and body['cam_exposure_100us'] == 0 and body['cam_auto_wb'],
            'pickup calibration needs automatic exposure and white balance')
    require((grab['grab_offset_px'], grab['settled_width_px'], grab['grab_area'], grab['grab_area_max'])
            == (64, 308, 0.38, 0.43), 'automatic exposure pickup calibration')
    # Only a geometric screen of legacy samples. Motion and stability need a frame sequence.
    accepted = [row for row in trials if grab['grab_area'] <= float(row['eff_area']) < grab['grab_area_max']
                and row['fatal_clip'] == '0' and -4 <= int(float(row['cx'])) - 320 - grab['grab_offset_px'] <= 24
                and abs(math.floor(float(row['w']) + 0.5) - grab['settled_width_px']) <= 12]
    require(cfg['bucket'].get('stop_after_deposit', False) == (profile == '06-p0.toml'), 'stop policy')
    require(cfg['world_map']['assist_only'] and arm['grab_verify'] and arm['verify_after_close'], 'control guards')
    if profile == '08-p2.toml':
        expected = tomllib.loads((ROOT / 'profiles' / '07-p1.toml').read_text(encoding='utf-8'))
        expected['world_map'].update(max_buckets=2, dual_red_buckets=True)
        require(cfg == expected, 'P2 must match P1 except for its dual red bucket settings')
        require(cfg['bucket']['bucket_color'] == 'red'
                and cfg['bucket']['vision_mode'] == 'hsv' and cfg['bucket']['chase_bucket']
                and plan['ball_strategy'] == plan['bucket_strategy'] == 'global',
                'P2 needs two interchangeable red buckets and P1 global planning')
    total_held = sum(row['verdict'] == 'held' for row in trials)
    print(f'{profile} wheel_base={statistics.median(bases):.4f}mm loaded_lift={clear}/{lifted}ms '
          f'cutoff={cutoff:.1f} legacy_in_window={len(accepted)} total_held={total_held}/{len(trials)}')


if __name__ == '__main__':
    samples = grips()
    for name in ('06-p0.toml', '07-p1.toml', '08-p2.toml', '09-p3.toml'):
        verify(name, *samples)
