"""Trace the power-off trainer's static trim equations through the 14° solver gap."""

import argparse
from importlib.metadata import version
import json
from pathlib import Path
import runpy

import aerosandbox as asb
import casadi as ca
import numpy as np
from scipy.optimize import root


REPO = Path(__file__).resolve().parents[1]
START = 12.8
TARGETS = (13.0, 13.25, 13.5, 13.75, 14.0, 14.25)
RESIDUAL_LIMIT = 1e-8


def continuous_equations(trim):
    equations, jacobian, check, initial = trim
    # Circulation, log-speed, elevator and incidence use fixed scales across both meshes.
    scales = np.r_[np.ones(initial.size - 2), .1, 5., 1.]
    z = ca.MX.sym('scaled_trim', scales.size)
    physical = z * ca.DM(scales)
    air_state, alpha = physical[:-1], physical[-1]
    balance = equations(air_state, alpha)
    derivative = ca.horzcat(jacobian(air_state, alpha) * ca.repmat(ca.DM(scales[:-1]).T, initial.size, 1),
                            ca.jacobian(balance, z)[:, -1])
    return (ca.Function('balance', [z], [balance]), ca.Function('derivative', [z], [derivative]), check, scales)


def array(value):
    return np.asarray(value, dtype=float)


def correct(model, prediction, tangent):
    balance, derivative, _, _ = model

    def equations(z):
        return np.r_[array(balance(z)).ravel(), np.dot(z - prediction, tangent)]

    def jacobian(z):
        return np.vstack((array(derivative(z)), tangent))

    solved = root(equations, prediction, jac=jacobian, tol=1e-10, options={'maxfev': 55})
    error = float(np.max(abs(equations(solved.x))))
    accepted = np.isfinite(error) and error <= RESIDUAL_LIMIT
    return (solved.x if accepted else None), {
        'evaluations': int(solved.nfev), 'residual': error if np.isfinite(error) else None,
    }


def inspect(model, z, weight, coverage):
    balance, derivative, check, scales = model
    x = z * scales
    full, lift, pitch, angles, reynolds = [array(value).ravel() for value in check(x[:-1], x[-1])]
    force_error, moment, panel_error = float(lift[0] - weight), float(pitch[0]), float(np.max(abs(full)))
    if not np.isfinite(np.r_[x, full, lift, pitch, angles, reynolds]).all():
        raise ValueError('Root contains nonfinite values.')
    if abs(force_error) > 1e-5 or abs(moment) > 1e-5 or panel_error > 1e-7:
        raise ValueError('Converged root failed the original force, moment or panel residual checks.')
    re_bounds, angle_bounds, elevator_bounds = coverage
    angle_range = [float(angles.min()), float(angles.max())]
    re_range = [float(reynolds.min()), float(reynolds.max())]
    supported = (angle_bounds[0] <= angle_range[0] <= angle_range[1] <= angle_bounds[1]
                 and re_bounds[0] <= re_range[0] <= re_range[1] <= re_bounds[1]
                 and elevator_bounds[0] <= x[-2] <= elevator_bounds[1])

    matrix = array(derivative(z))
    _, singular, vectors = np.linalg.svd(matrix)
    tangent = vectors[-1]
    _, fixed_singular, fixed_vectors = np.linalg.svd(matrix[:, :-1])
    panel_mode = fixed_vectors[-1, :-2]
    dominant = int(np.argmax(abs(panel_mode)))
    row = {
        'alphaDeg': float(x[-1]), 'airspeedMs': float(np.exp(x[-3])), 'elevatorDeg': float(x[-2]),
        'liftMinusWeightN': force_error, 'pitchNm': moment, 'maxSectionLiftResidual': panel_error,
        'normalizedResidual': float(np.max(abs(array(balance(z))))),
        'mainWingLocalAlphaDeg': angle_range, 'mainWingLocalReynolds': re_range,
        'supportedBySectionAndElevator': bool(supported),
        'fixedAlphaMinSingularValue': float(fixed_singular[-1]),
        'fixedAlphaConditionNumber': float(fixed_singular[0] / fixed_singular[-1]),
        'freeAlphaMinSingularValue': float(singular[-1]),
        'dominantCirculationComponent': dominant,
    }
    return row, tangent, angles, reynolds


def make_snapshot(model, z, tangent_reference, weight, coverage, centers, right, measured_lift):
    row, tangent, angles, reynolds = inspect(model, z, weight, coverage)
    if np.dot(tangent, tangent_reference) < 0:
        tangent = -tangent
    row['alphaTangent'] = float(tangent[-1])
    panel = right[row['dominantCirculationComponent']]
    row['dominantPanelSpanM'] = float(centers[panel, 1])
    if panel < angles.size:
        local_alpha, re = float(angles[panel]), float(reynolds[panel])
        row['dominantMainWingPanel'] = {
            'localAlphaDeg': local_alpha, 'localReynolds': re,
            'sectionLiftSlopePerDeg': float((measured_lift([local_alpha + .005, re])
                                             - measured_lift([local_alpha - .005, re])) / .01),
        }
    return row, tangent


def march(model, start, step, snapshot):
    z = start
    row, tangent = snapshot(z, np.eye(1, z.size, z.size - 1).ravel())
    rows = [row]
    step_size = step
    minimum_step = step / 32
    for _ in range(190):
        prediction = z + step_size * tangent
        candidate, info = correct(model, prediction, tangent)
        # Reject a distant correction so the algorithm cannot silently jump to a different root.
        if candidate is None or np.linalg.norm(candidate - prediction) > step_size:
            step_size /= 2
            if step_size < minimum_step:
                return {'stop': 'step-limit', 'rows': rows, 'lastFailedCorrection': info}
            continue
        z = candidate
        row, tangent = snapshot(z, tangent)
        rows.append({**row, 'step': step_size, 'correction': info})
        furthest = max(sample['alphaDeg'] for sample in rows)
        if not row['supportedBySectionAndElevator']:
            return {'stop': 'coverage-or-elevator-limit', 'rows': rows}
        if row['alphaDeg'] >= 14.30:
            return {'stop': 'passed-window', 'rows': rows}
        if z[-1] < furthest - .06 and tangent[-1] < 0:
            return {'stop': 'angle-turned-back', 'rows': rows}
        if np.linalg.norm(candidate - prediction) < step_size * .10:
            step_size = min(step, step_size * 1.25)
    return {'stop': 'iteration-limit', 'rows': rows}


def fixed_trials(model, start, snapshot, targets=TARGETS):
    direction = np.eye(1, start.size, start.size - 1).ravel()
    rows = []
    seeds = {START: start}
    z = start
    for alpha in targets:
        prediction = np.r_[z[:-1], alpha]
        corrected, info = correct(model, prediction, direction)
        if corrected is None:
            rows.append({'alphaDeg': alpha, 'status': 'fixed-angle-correction-failed', **info})
            continue
        z = corrected
        row, _ = snapshot(z, direction)
        rows.append({**row, 'status': 'root-found', 'correction': info})
        seeds[alpha] = z
    return rows, seeds


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source_directory', 'replay_directory', 'output'):
        parser.add_argument(name, type=Path)
    parser.add_argument('--mesh', type=int, choices=(4, 8), action='append')
    args = parser.parse_args()
    method = runpy.run_path(str(REPO / 'scripts/analyze-trainer-whole-aircraft-stall.py'))
    polar_method = runpy.run_path(str(REPO / 'scripts/analyze-trainer-measured-polar.py'))
    level_path = REPO / 'scripts/analyze-trainer-level-stall.py'
    level = runpy.run_path(str(level_path))
    evidence = runpy.run_path(str(REPO / 'scripts/verify-sd7037-stall-evidence.py'))
    digest, read_json = method['digest'], level['read_json']
    prior_path = REPO / 'docs/trainer-power-off-level-stall.json'
    prior = read_json(prior_path)
    inputs = {'sectionData': args.source_directory / 'SD7037D.LFT',
              'coordinates': args.source_directory / 'sd7037.dat',
              'trainerTable': args.replay_directory / 's215-c875/high.json',
              'payloadReplay': args.replay_directory / 'nov29-calm.json',
              'measuredPolarMethod': REPO / 'scripts/analyze-trainer-measured-polar.py'}
    hashes = {f'{name}Sha256': digest(path) for name, path in inputs.items()}
    if (any(prior[key] != value for key, value in hashes.items()) or digest(level_path) != prior['methodSha256']
            or any(version(name) != expected for name, expected in prior['versions'].items())):
        raise ValueError('Use the archived 1 g trainer inputs, solver, and environment.')
    weight = prior['weightN']
    craft = read_json(inputs['trainerTable'])['model']
    foil = asb.Airfoil(name='SD7037', coordinates=str(inputs['coordinates'].resolve()))
    shift = np.asarray(craft['momentReferenceBodyM']) - prior['loadedCgBodyM']
    polars, re_bounds, angle_bounds = polar_method['measured_polars'](
        evidence['measured_sweeps'](inputs['sectionData'], include_return=True))
    coverage = re_bounds, angle_bounds[0], prior['elevatorLimitsDeg']
    cases = []
    for mesh in args.mesh or (4, 8):
        archived = next(case for case in prior['cases'] if case['mesh'] == mesh)
        boundary = archived['boundary']
        compiled = polar_method['compile_model'](method, craft, foil, shift, mesh, polars)
        plane, point = method['condition'](craft, foil, boundary['airspeedMs'], START, boundary['elevatorDeg'])
        longitudinal = asb.Airplane(name=plane.name, xyz_ref=plane.xyz_ref, wings=plane.wings[:2],
                                     s_ref=plane.s_ref, b_ref=plane.b_ref, c_ref=plane.c_ref)
        linear = asb.LiftingLine(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                                 spanwise_spacing_function=np.linspace, model_size='small')
        linear.run()
        right = compiled[-1]
        initial = np.r_[array(linear.vortex_strengths).ravel()[right], np.log(boundary['airspeedMs']), boundary['elevatorDeg']]
        trim = level['compile_trim'](compiled, weight, craft['chordM'], initial)
        baseline, seed = level['evaluate_trim'](trim, START, None, weight, coverage)
        if baseline['status'] != 'balanced' or abs(baseline['airspeedMs'] - boundary['airspeedMs']) > .005:
            raise ValueError(f'Could not recover the archived 1 g starting branch for mesh {mesh}.')
        model = continuous_equations(trim)
        start = np.r_[seed, START] / model[-1]

        def snapshot(z, reference):
            return make_snapshot(model, z, reference, weight, coverage, linear.vortex_centers, right, polars[0][0])

        fixed, seeds = fixed_trials(model, start, snapshot)
        baseline_trace = march(model, start, .045, snapshot)
        local_traces = []
        if baseline_trace['stop'] != 'passed-window' and 13.75 in seeds:
            local_traces = [march(model, seeds[13.75], step, snapshot) for step in (.035, .0175)]
        trace = local_traces[-1] if local_traces else baseline_trace
        case = {'mesh': mesh, 'priorFixedAngleStatus': {str(row['alphaDeg']): row['status'] for row in archived['rows']
                                                       if 12.5 <= row['alphaDeg'] <= 14.25},
                'fromBaseline': baseline_trace, 'fixedAngleTrials': fixed, 'from13p75': local_traces}
        print(mesh, 'baseline', baseline_trace['stop'], 'fixed', [(round(row['alphaDeg'], 3), row['status']) for row in fixed],
              'local', trace['stop'], 'largest angle', max(row['alphaDeg'] for row in trace['rows']), flush=True)
        cases.append(case)

    report = {**hashes, 'priorResultsSha256': digest(prior_path), 'methodSha256': digest(Path(__file__)),
              'weightN': weight, 'startingAlphaDeg': START, 'physicalStallValidated': False,
              'dynamicRecoveryTested': False, 'cases': cases}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
