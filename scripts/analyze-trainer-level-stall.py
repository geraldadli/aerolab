"""Find the minimum pitch-balanced 1 g airspeed of the loaded trainer, offline."""

import argparse
from importlib.metadata import version
import json
from pathlib import Path
import runpy

import aerosandbox as asb
import casadi as ca
import numpy as np
from scipy.optimize import brentq, minimize_scalar, root


REPO = Path(__file__).resolve().parents[1]
GRAVITY = 9.80665
STEP_DEG = .25
ANGLES = np.arange(7., 16. + STEP_DEG / 2, STEP_DEG)
CIRCULATION_LIMIT = 1e-7
LIFT_LIMIT_N = 1e-5
PITCH_LIMIT_NM = 1e-5


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def compile_trim(compiled, weight, chord, initial):
    circulation, _, loads, right = compiled
    # Normalize the lift and pitch equations to work on a scale comparable to the panel equations.
    unknowns = ca.MX.sym('trim', right.size + 2)
    alpha = ca.MX.sym('alpha')
    # A logarithmic speed keeps trial evaluations positive during the nonlinear solve.
    inputs = (unknowns[:-2], ca.exp(unknowns[-2]), alpha, unknowns[-1], 0)
    reduced, full = circulation(*inputs)
    lift, pitch, local_angles, reynolds = loads(*inputs)
    equations = ca.vertcat(reduced, (lift - weight) / weight, pitch / (weight * chord))
    return (
        ca.Function('trim_equations', [unknowns, alpha], [equations]),
        ca.Function('trim_jacobian', [unknowns, alpha], [ca.jacobian(equations, unknowns)]),
        ca.Function('check_trim', [unknowns, alpha], [full, lift, pitch, local_angles, reynolds]),
        initial,
    )


def evaluate_trim(trim, alpha, seed, weight, coverage):
    equations, jacobian, check, initial = trim
    row = {'alphaDeg': float(alpha)}
    starting_points = [initial] if seed is None else [seed, initial]
    for starting_point in starting_points:
        result = root(lambda x: np.asarray(equations(x, alpha)).ravel(), starting_point,
                      jac=lambda x: np.asarray(jacobian(x, alpha)), tol=1e-10, options={'maxfev': 65})
        residual = np.asarray(equations(result.x, alpha)).ravel()
        if np.isfinite(residual).all() and np.max(abs(residual)) < 1e-8:
            break
    else:
        return {**row, 'status': 'trim-did-not-converge'}, seed

    circulation, lift, pitch, angles, reynolds = (np.asarray(value).ravel() for value in check(result.x, alpha))
    speed, elevator = float(np.exp(result.x[-2])), float(result.x[-1])
    lift, pitch = float(lift[0]), float(pitch[0])
    panel_error = float(np.max(abs(circulation)))
    if not all(np.isfinite(value).all() for value in (circulation, angles, reynolds, result.x, [speed, lift, pitch])):
        return {**row, 'status': 'nonfinite-trim'}, seed
    if (abs(lift - weight) > LIFT_LIMIT_N or abs(pitch) > PITCH_LIMIT_NM or panel_error > CIRCULATION_LIMIT):
        return {**row, 'status': 'trim-residual-outside-limit'}, seed

    re_bounds, alpha_bounds, elevator_bounds = coverage
    panel_angles = [float(angles.min()), float(angles.max())]
    panel_reynolds = [float(reynolds.min()), float(reynolds.max())]
    row.update(mainWingLocalAlphaDeg=panel_angles, mainWingLocalReynolds=panel_reynolds)
    if (panel_angles[0] < alpha_bounds[0] or panel_angles[1] > alpha_bounds[1]
            or panel_reynolds[0] < re_bounds[0] or panel_reynolds[1] > re_bounds[1]):
        return {**row, 'status': 'outside-measured-section-grid'}, seed
    if not elevator_bounds[0] - 1e-7 <= elevator <= elevator_bounds[1] + 1e-7:
        return {**row, 'status': 'outside-elevator-range', 'requiredElevatorDeg': elevator}, result.x
    return {
        **row, 'status': 'balanced', 'airspeedMs': speed, 'elevatorDeg': elevator,
        'liftN': lift, 'liftMinusWeightN': lift - weight, 'pitchNm': pitch,
        'maxSectionLiftResidual': panel_error,
    }, result.x


def solve_boundary(trim, weight, coverage):
    rows = []
    seeds = {}
    seed = None
    for angle in ANGLES:
        row, seed = evaluate_trim(trim, angle, seed, weight, coverage)
        rows.append(row)
        if row['status'] == 'balanced':
            seeds[angle] = seed

    # Keep the branch reached from the low-angle side. Results beyond a missing point are diagnostics.
    first_gap = next((i for i, row in enumerate(rows) if row['status'] != 'balanced'), len(rows))
    continuous = rows[:first_gap]
    result = {'rows': rows, 'continuousSamples': len(continuous)}
    if not continuous:
        return {**result, 'boundaryStatus': 'no-balanced-entry'}
    index = min(range(len(continuous)), key=lambda i: continuous[i]['airspeedMs'])
    sample = continuous[index]
    if 0 < index < len(continuous) - 1:
        left, right = continuous[index - 1], continuous[index + 1]

        def speed_at_angle(alpha):
            row, _ = evaluate_trim(trim, alpha, seeds[sample['alphaDeg']], weight, coverage)
            if row['status'] != 'balanced':
                raise ValueError(f'Trim unavailable inside stall bracket at {alpha:.5f}°: {row["status"]}.')
            return row['airspeedMs']

        optimum = minimize_scalar(speed_at_angle, bounds=(left['alphaDeg'], right['alphaDeg']),
                                  method='bounded', options={'xatol': .0005})
        if not optimum.success:
            raise ValueError('Minimum-speed refinement did not converge.')
        boundary, _ = evaluate_trim(trim, optimum.x, seeds[sample['alphaDeg']], weight, coverage)
        if (boundary['status'] != 'balanced'
                or not boundary['airspeedMs'] < min(left['airspeedMs'], right['airspeedMs'])):
            raise ValueError('Both sides of the refined speed minimum must have a higher valid speed.')
        return {**result, 'boundaryStatus': 'interior-speed-minimum', 'boundary': boundary,
                'bracket': [left, right]}

    if index == len(continuous) - 1 and first_gap < len(rows) and rows[first_gap]['status'] == 'outside-elevator-range':
        after = rows[first_gap]
        elevator_limit = min(coverage[2], key=lambda limit: abs(limit - after['requiredElevatorDeg']))

        def elevator_gap(alpha):
            row, _ = evaluate_trim(trim, alpha, seeds[sample['alphaDeg']], weight, coverage)
            if row['status'] not in ('balanced', 'outside-elevator-range'):
                raise ValueError(f'Trim unavailable inside the elevator-limit bracket at {alpha:.5f}°.')
            return row.get('requiredElevatorDeg', row.get('elevatorDeg')) - elevator_limit

        alpha = brentq(elevator_gap, sample['alphaDeg'], after['alphaDeg'], xtol=1e-8)
        boundary, _ = evaluate_trim(trim, alpha, seeds[sample['alphaDeg']], weight, coverage)
        if boundary['status'] != 'balanced':
            raise ValueError('Elevator-limit refinement failed the balance check.')
        return {**result, 'boundaryStatus': 'elevator-limit', 'boundary': boundary, 'bracket': [sample, after]}

    return {**result, 'boundaryStatus': 'minimum-not-bracketed', 'lowestContinuousSample': sample}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source_directory', 'replay_directory', 'output'):
        parser.add_argument(name, type=Path)
    parser.add_argument('--mesh', type=int, choices=(4, 8), action='append')
    args = parser.parse_args()
    method = runpy.run_path(str(REPO / 'scripts/analyze-trainer-whole-aircraft-stall.py'))
    measured = runpy.run_path(str(REPO / 'scripts/analyze-trainer-measured-polar.py'))
    evidence = runpy.run_path(str(REPO / 'scripts/verify-sd7037-stall-evidence.py'))
    digest = method['digest']
    baseline = read_json(REPO / 'docs/trainer-whole-aircraft-stall.json')
    prior_path = REPO / 'docs/trainer-measured-polar.json'
    prior = read_json(prior_path)
    inputs = {
        'sectionData': args.source_directory / 'SD7037D.LFT',
        'coordinates': args.source_directory / 'sd7037.dat',
        'trainerTable': args.replay_directory / 's215-c875/high.json',
        'payloadReplay': args.replay_directory / 'nov29-calm.json',
        'measuredPolarMethod': REPO / 'scripts/analyze-trainer-measured-polar.py',
    }
    hashes = {f'{key}Sha256': digest(path) for key, path in inputs.items()}
    expected = {key: prior[key] for key in ('sectionDataSha256', 'coordinatesSha256', 'trainerTableSha256')}
    expected.update(payloadReplaySha256=baseline['payloadReplaySha256'], measuredPolarMethodSha256=prior['methodSha256'])
    versions = {name: version(name) for name in prior['versions']}
    if hashes != expected or versions != prior['versions']:
        raise ValueError('Use the archived inputs and environment of the measured-polar investigation.')

    [replay] = read_json(inputs['payloadReplay'])['cases']
    mass = float(replay['mass']['massKg'])
    cg = replay['mass']['cgBodyM']
    np.testing.assert_allclose(cg, prior['loadedCgBodyM'], atol=1e-12, rtol=0)
    weight = mass * GRAVITY
    model = read_json(inputs['trainerTable'])['model']
    foil = asb.Airfoil(name='SD7037', coordinates=str(inputs['coordinates'].resolve()))
    cg_shift = np.asarray(model['momentReferenceBodyM']) - cg
    sweeps = evidence['measured_sweeps'](inputs['sectionData'], include_return=True)
    polar, re_bounds, alpha_bounds = measured['measured_polars'](sweeps)
    coverage = (re_bounds, alpha_bounds[0], baseline['elevatorSearchBoundsDeg'])

    cases = []
    for mesh in args.mesh or (4, 8):
        compiled = measured['compile_model'](method, model, foil, cg_shift, mesh, polar)
        # Start on the attached-flow branch with a linear circulation estimate at the first angle.
        entry_speed, entry_elevator = 8.9, -1.3
        plane, point = method['condition'](model, foil, entry_speed, ANGLES[0], entry_elevator)
        longitudinal = asb.Airplane(name=plane.name, xyz_ref=plane.xyz_ref, wings=plane.wings[:2],
                                     s_ref=plane.s_ref, b_ref=plane.b_ref, c_ref=plane.c_ref)
        linear = asb.LiftingLine(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                                 spanwise_spacing_function=np.linspace, model_size='small')
        linear.run()
        initial_circulation = np.asarray(linear.vortex_strengths).ravel()[compiled[-1]]
        initial = np.r_[initial_circulation, np.log(entry_speed), entry_elevator]
        trim = compile_trim(compiled, weight, model['chordM'], initial)
        case = solve_boundary(trim, weight, coverage)
        cases.append({'mesh': mesh, **case})
        print(mesh, case['boundaryStatus'], case.get('boundary', case.get('lowestContinuousSample')), flush=True)

    report = {
        **hashes, 'methodSha256': digest(Path(__file__)), 'priorResultsSha256': digest(prior_path),
        'sectionDataSource': prior['sectionDataSource'], 'versions': versions, 'loadedMassKg': mass,
        'weightN': weight, 'loadedCgBodyM': cg, 'densityKgM3': method['DENSITY'],
        'modelScope': 'Power-off, symmetric 1 g snapshot, zero flight-path angle and zero body rates, rising section sweep',
        'elevatorLimitsDeg': coverage[2], 'sectionReynoldsLimits': re_bounds, 'sectionAngleLimitsDeg': alpha_bounds[0],
        'physicalStallValidated': False, 'dynamicRecoveryValidated': False, 'cases': cases,
    }
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
