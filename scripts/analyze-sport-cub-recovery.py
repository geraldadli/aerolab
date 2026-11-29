"""Measure stall-return landmarks in the UAVDB Sport Cub flight archive."""

import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import re
from zipfile import ZipFile

import numpy as np
from scipy.io import loadmat


SOURCE = 'https://uavdb.org/cub-download.php'
GRID_S = .02
HOLD_S = .50
COLUMNS = {
    'Time': 0, 'Euler_Angle_Phi': 1, 'Euler_Angle_Theta': 2, 'Alt': 21,
    'Battery_Current': 23, 'Motor_Rotation_Rate': 24, 'Motor_PWM_Throttle': 25,
    'Elevator_defl': 27, 'Flap_defl': 29, 'Airspeed': 30,
    'Rot_Rate_x_filt': 36, 'Rot_Rate_y_filt': 37, 'Rot_Rate_z_filt': 38, 'alpha_deg': 42,
}


def interpolate(grid, time, values, max_gap, minimum=-np.inf):
    valid = np.isfinite(values) & (values >= minimum)
    time, values = time[valid], values[valid]
    if time.size < 2:
        return np.full_like(grid, np.nan)
    following = np.searchsorted(time, grid, side='right').clip(1, len(time) - 1)
    supported = ((grid >= time[0]) & (grid <= time[-1])
                 & (time[following] - time[following - 1] <= max_gap + 1e-9))
    return np.where(supported, np.interp(grid, time, values), np.nan)


def sustained_index(time, condition, after_s, hold_s):
    start = None
    for i, present in enumerate(condition):
        if time[i] < after_s or not present:
            start = None
        elif start is None:
            start = i
        elif time[i] - time[start] >= hold_s - 1e-9:
            return start, i
    return None


def review_clip(name, raw):
    table = loadmat(BytesIO(raw), variable_names=['data_to_output'])['data_to_output']
    if table.ndim != 2 or table.shape[1] != 44:
        raise ValueError(f'Unexpected data shape in {name}')
    time = table[:, COLUMNS['Time']] - table[0, COLUMNS['Time']]
    if not np.isfinite(time).all() or not np.all(np.diff(time) > 0.):
        raise ValueError(f'Invalid time channel in {name}')
    grid = np.arange(0., time[-1] + 1e-9, GRID_S)

    def channel(key, gap, minimum=-np.inf):
        return interpolate(grid, time, table[:, COLUMNS[key]], gap, minimum)

    height = channel('Alt', .30)
    alpha = channel('alpha_deg', .30)
    speed = channel('Airspeed', .03, 0.)
    roll = channel('Euler_Angle_Phi', .02)
    pitch = channel('Euler_Angle_Theta', .02)
    rates = np.stack([channel(f'Rot_Rate_{axis}_filt', .02) for axis in 'xyz'])
    current = channel('Battery_Current', .03)
    rpm = channel('Motor_Rotation_Rate', .02)
    elevator_samples = table[:, COLUMNS['Elevator_defl']]
    late_trim = float(np.nanmedian(elevator_samples[time >= time[-1] - .5]))
    peak_control = int(np.nanargmax(elevator_samples))
    if elevator_samples[peak_control] < late_trim + 3.:
        raise ValueError(f'Could not distinguish the elevator excursion in {name}')
    elevator = channel('Elevator_defl', .08)
    release = sustained_index(grid, abs(elevator - late_trim) <= 1., time[peak_control], .15)
    if release is None:
        raise ValueError(f'No sustained elevator return in {name}')
    release, _ = release
    entry_speed = float(np.nanmedian(speed[grid <= .5]))
    speed_floor = .9 * entry_speed
    base_gate = ((speed >= speed_floor) & (abs(roll) <= 15.) & (abs(rates[1]) <= 12.)
                 & (abs(rates[0]) <= 20.) & (abs(rates[2]) <= 20.))

    def point(i):
        channels = [grid, height, alpha, speed, roll, pitch, rates[1], elevator, current, rpm]
        keys = ('timeS', 'gpsAltitudeM', 'gpsDerivedAlphaDeg', 'pitotAirspeedMs', 'rollDeg', 'pitchDeg',
                'filteredPitchRateDegS', 'elevatorDeg', 'motorCurrentA', 'propellerRpm')
        return {key: float(a[i]) if np.isfinite(a[i]) else None for key, a in zip(keys, channels)}

    # Close this event at the next distinct elevator input.
    next_input = np.flatnonzero((np.arange(grid.size) > release) & (elevator > late_trim + 3.))
    end = int(next_input[0] - 1) if next_input.size else grid.size - 1

    def score(angle_offset):
        angle = alpha + angle_offset
        gate = base_gate & (angle >= -4.) & (angle <= 8.) & (grid <= grid[end])
        observed = sustained_index(grid, gate, grid[release], HOLD_S)
        if observed is None:
            return {'status': 'window-not-observed', 'secondsObservedAfterRelease': float(grid[end] - grid[release])}
        start, confirmed = observed
        interval = height[release:confirmed + 1]
        loss = max(0., float(height[release] - interval.min())) if np.isfinite(interval).all() else None
        return {'status': 'window-observed', 'windowStart': point(start), 'confirmation': point(confirmed),
                'secondsFromElevatorReturn': float(grid[confirmed] - grid[release]), 'gpsHeightLostM': loss}

    active = slice(release, end + 1)
    pitch_rate = rates[1, active]
    min_q = int(release + np.nanargmin(pitch_rate)) if np.isfinite(pitch_rate).any() else None
    reference = score(0.)
    return {'file': name, 'matSha256': sha256(raw).hexdigest(), 'samples': len(time),
            'elevatorReturn': point(release), 'minimumPitchRate': point(min_q) if min_q is not None else None,
            'analysisEnd': point(end),
            'entryAirspeedMs': entry_speed, 'speedFloorMs': speed_floor,
            'gpsAngleSamples': int(np.isfinite(table[:, COLUMNS['alpha_deg']]).sum()),
            'maxGpsGapS': float(np.diff(time[np.isfinite(table[:, COLUMNS['alpha_deg']])]).max()),
            'maxAirspeedGapS': float(np.diff(time[np.isfinite(table[:, COLUMNS['Airspeed']]) &
                                                      (table[:, COLUMNS['Airspeed']] >= 0.)]).max()),
            'reference': reference, 'angleOffsetSensitivity': {'minus2Deg': score(-2.), 'plus2Deg': score(2.)}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    with ZipFile(args.archive) as archive:
        header = archive.read('header.txt').decode('ascii')
        names = re.findall(r'^\s*([A-Za-z]\w*)\s*,', header, re.MULTILINE)
        if len(names) != 44 or any(names[i] != key for key, i in COLUMNS.items()):
            raise ValueError('Unexpected UAVDB channel definitions.')
        clips = sorted(name for name in archive.namelist() if re.fullmatch(r'data_\d+_[\d_-]+_stall_no_flap\w*\.mat', name))
        if len(clips) != 7:
            raise ValueError('Expected seven clean stall clips in this release.')
        results = [review_clip(name, archive.read(name)) for name in clips]

    report = {'source': SOURCE, 'archiveSha256': sha256(args.archive.read_bytes()).hexdigest(),
              'methodSha256': sha256(Path(__file__).read_bytes()).hexdigest(), 'sourceHeader': names,
              'aircraft': '26% scale Cub Crafters CC11-100 Sport Cub S2', 'matchingTrainerAirframe': False,
              'angleSource': 'published ground-velocity angle from GPS with body axes rotation',
              'timeOrigin': 'first sustained return of logged elevator to within one degree of its late-clip reference',
              'gridS': GRID_S, 'holdS': HOLD_S, 'gpsInterpolationMaxGapS': .30,
              'airspeedInterpolationMaxGapS': .03, 'elevatorHoldS': .15, 'clipResults': results}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
