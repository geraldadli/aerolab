"""Compare a synchronized physical flight recording with the AeroLab trainer replay."""

import argparse
from bisect import bisect_left
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path


DOCS = Path(__file__).resolve().parents[1] / 'docs'
CHANNELS = ('timeS', 'alphaDeg', 'airspeedMs', 'altitudeM',
            'rollRateDegS', 'pitchRateDegS', 'yawRateDegS')


def number(value, label):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError(f'{label} must be a finite number.')
    return value


def sample_at(samples, times, time):
    i = bisect_left(times, time)
    if i < len(times) and times[i] == time:
        return samples[i]
    left, right = samples[i - 1], samples[i]
    fraction = (time - left['timeS']) / (right['timeS'] - left['timeS'])
    return {key: left[key] + fraction * (right[key] - left[key]) for key in CHANNELS}


def measure(samples, trim_s, command_s, max_gap_s, model):
    if len(samples) < 2:
        raise ValueError('At least two synchronized samples are required.')
    for row in samples:
        for key in CHANNELS:
            number(row[key], key)
        if row['airspeedMs'] < 0:
            raise ValueError('Airspeed cannot be negative.')
    times = [row['timeS'] for row in samples]
    if any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError('Sample times must be strictly increasing.')
    if not times[0] <= trim_s <= command_s < times[-1] or max_gap_s <= 0:
        raise ValueError('The recorded trim and command must be ordered and inside the recording. The gap bound must be positive.')

    # Stop at the first unsupported interval that overlaps the comparison. A later
    # sample cannot establish what happened to the aircraft inside that interval.
    gap = next(((a, b) for a, b in zip(times, times[1:])
                if b > trim_s and b - a > max_gap_s + 1e-10), None)
    supported_end = gap[0] if gap else times[-1]
    if supported_end < command_s:
        return {'status': 'gap-before-command', 'gapS': gap}
    trim = sample_at(samples, times, trim_s)
    command = sample_at(samples, times, command_s)
    lowest = min([trim['altitudeM'], command['altitudeM'], *(row['altitudeM'] for row in samples
                 if trim_s < row['timeS'] < command_s)])
    lowest_after_command = command['altitudeM']
    peak_roll, peak_yaw = abs(command['rollRateDegS']), abs(command['yawRateDegS'])
    lower, upper = model['recoveryAlphaBandDeg']
    hold_start, previous = None, None
    for row in samples:
        t = row['timeS']
        if t < command_s:
            continue
        if t > supported_end:
            break
        lowest = min(lowest, row['altitudeM'])
        lowest_after_command = min(lowest_after_command, row['altitudeM'])
        peak_roll = max(peak_roll, abs(row['rollRateDegS']))
        peak_yaw = max(peak_yaw, abs(row['yawRateDegS']))
        if (lower <= row['alphaDeg'] <= upper and row['airspeedMs'] >= model['recoveryMinimumAirspeedMs']
                and abs(row['pitchRateDegS']) <= model['recoveryPitchRateLimitDegS']):
            if hold_start is None:
                hold_start = t
            if t - hold_start >= model['recoveryHoldS'] - 1e-10:
                return {'status': 'window-observed', 'windowStartS': hold_start, 'confirmationS': t,
                        'confirmationSampleSpacingS': t - previous if previous is not None else None,
                        'elapsedFromCommandS': t - command_s, 'heightFromTrimM': trim['altitudeM'] - lowest,
                        'heightFromCommandM': command['altitudeM'] - lowest_after_command,
                        'peakAbsRollRateDegS': peak_roll, 'peakAbsYawRateDegS': peak_yaw,
                        'trim': trim, 'confirmationSample': row}
        else:
            hold_start = None
        previous = t
    return {'status': 'window-unobserved', 'observedUntilS': supported_end, 'gapS': gap, 'trim': trim}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    baseline_path = DOCS / 'trainer-recovery-spanwise-stability.json'
    raw = args.recording.read_bytes()
    model_raw = baseline_path.read_bytes()
    data, model = json.loads(raw), json.loads(model_raw)
    reference_keys = ('recordingReference', 'configurationReference', 'calibrationReference', 'clockSyncReference')
    try:
        for key in reference_keys:
            if not isinstance(data[key], str) or not data[key].strip():
                raise ValueError(f'{key} must identify the corresponding evidence.')
        if data['sourceKind'] != 'physical-flight' or data['alphaReference'] != 'air-relative':
            raise ValueError('Provide a physical flight recording with air-relative angle of attack.')
        trim_t = number(data['trimStartS'], 'trimStartS')
        command_t = number(data['recoveryCommandS'], 'recoveryCommandS')
        result = measure(data['samples'], trim_t, command_t, number(data['maxSampleGapS'], 'maxSampleGapS'), model)
    except (KeyError, TypeError, ValueError) as error:
        parser.error(str(error))

    [baseline] = [run['run']['recovery'] for run in model['runs']
                  if run['mesh'] == 32 and run['run']['stepS'] == .0025]
    report = {'recordingSha256': sha256(raw).hexdigest(), 'baselineSha256': sha256(model_raw).hexdigest(),
              **{key: data[key] for key in reference_keys}, 'maxSampleGapS': data['maxSampleGapS'],
              'matchingReview': 'required',
              'simulatedRecovery': baseline, 'observedRecovery': result}
    if result['status'] == 'window-observed':
        report['observedMinusSimulated'] = {
            'elapsedFromCommandS': result['elapsedFromCommandS'] - baseline['timeFromCommandS'],
            'heightFromTrimM': result['heightFromTrimM'] - baseline['heightLostFromStartM'],
        }
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
