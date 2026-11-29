"""Use measured SD7037 section lift and moment on the exact trainer offline."""

import argparse
from importlib.metadata import version
import json
from pathlib import Path
import runpy
from unittest.mock import patch

import aerosandbox as asb
import casadi as ca
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import root


REPO = Path(__file__).resolve().parents[1]
SOURCE = 'https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT'
ANGLES = np.arange(8., 18.125, 0.25)


def measured_polars(sweeps):
    """Shape-preserving angle interpolation, with linear interpolation in Reynolds number."""
    runs = sorted(sweeps, key=lambda run: run[0])
    reynolds = np.array([run[0] for run in runs], dtype=float)
    limits = []
    functions = []
    for branch, name in [(2, 'rising'), (3, 'returning')]:
        curves = [run[branch][np.argsort(run[branch][:, 0])] for run in runs]
        low = max(curve[0, 0] for curve in curves)
        high = min(curve[-1, 0] for curve in curves)
        angles = np.linspace(low, high, int(np.ceil((high - low) / .025)) + 1)
        limits.append((low, high))
        coefficients = np.stack([PchipInterpolator(curve[:, 0], curve[:, 1:], axis=0)(angles) for curve in curves], axis=1)
        functions.append([ca.interpolant(f'{name}_{key}', 'linear', [angles, reynolds], coefficients[:, :, i].ravel(order='F'))
                          for i, key in enumerate(('CL', 'CM'))])
    return functions, (float(reynolds[0]), float(reynolds[-1])), limits


def compile_model(method, model, foil, cg_shift, mesh, polar):
    # Keep the finite wing–tail coupling used in the previous longitudinal check.
    speed, alpha, elevator, branch = (ca.MX.sym(name) for name in ('speed', 'alpha', 'elevator', 'branch'))
    plane, point = method['condition'](model, foil, speed, alpha, elevator)
    longitudinal = asb.Airplane(name=plane.name, xyz_ref=plane.xyz_ref, wings=plane.wings[:2],
                                 s_ref=plane.s_ref, b_ref=plane.b_ref, c_ref=plane.c_ref)
    solver = asb.NonlinearLiftingLine(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                                     spanwise_spacing_function=np.linspace)
    main_panel_count = 2 * mesh * (len(plane.wings[0].xsecs) - 1)
    reynolds = []
    original = asb.Airfoil.get_aero_from_neuralfoil

    def section(self, *args, **kwargs):
        kwargs.setdefault('model_size', 'small')
        coefficients = original(self, *args, **kwargs)
        # The main wing uses one SD7037 section throughout. ASB blends the foil names on each panel.
        if 'SD7037' in self.name and polar is not None:
            local_re = kwargs['Re']
            reynolds.append(local_re)
            inputs = ca.vertcat(kwargs['alpha'], local_re)
            for key, rising, returning in zip(('CL', 'CM'), *polar, strict=True):
                coefficients[key] = (1 - branch) * rising(inputs) + branch * returning(inputs)
        return coefficients

    with patch.object(asb.Airfoil, 'get_aero_from_neuralfoil', section):
        result = solver.run(solve=False)
    if polar is not None and len(reynolds) != main_panel_count:
        raise ValueError('All and only the main wing panels must use the SD7037 measurements.')
    buildup = asb.AeroBuildup(airplane=plane, op_point=point)
    fin = buildup.wing_aerodynamics(wing=plane.wings[2], include_induced_drag=False)
    body = buildup.fuselage_aerodynamics(fuselage=plane.fuselages[0], include_induced_drag=False)
    force = ca.vertcat(*fin.F_b) + ca.vertcat(*body.F_b) + ca.vec(result['F_b'])
    pitch = result['M_b'][1] + fin.M_b[1] + body.M_b[1] + ca.cross(ca.DM(cg_shift), force)[1]
    lift = result['L'] + fin.L + body.L
    # Solve the symmetric longitudinal case directly, including equal circulation on mirrored panels.
    centers = solver.vortex_centers
    right = np.flatnonzero(centers[:, 1] > 0)
    mirrored = centers[right] * [1., -1., 1.]
    left = np.argmin(np.linalg.norm(centers[None, :, :] - mirrored[:, None, :], axis=2), axis=1)
    np.testing.assert_allclose(centers[left], mirrored, atol=1e-10)
    np.testing.assert_array_equal(np.sort(np.r_[left, right]), np.arange(solver.n_panels))
    indices = np.empty(solver.n_panels, dtype=int)
    indices[left] = indices[right] = np.arange(right.size)
    original_inputs = [solver.vortex_strengths, speed, alpha, elevator, branch]
    evaluate_loads = ca.Function('all_loads', original_inputs,
                                 [lift, pitch, solver.alphas[:main_panel_count], ca.vertcat(*reynolds)])
    evaluate_residuals = ca.Function('all_residuals', original_inputs, [ca.vec(result['residuals'])])
    gamma = ca.MX.sym('symmetric_circulation', right.size)
    inputs = [gamma, speed, alpha, elevator, branch]
    loads = evaluate_loads(gamma[indices.tolist()], speed, alpha, elevator, branch)
    residual = evaluate_residuals(gamma[indices.tolist()], speed, alpha, elevator, branch)
    reduced = residual[right.tolist()]
    return (
        ca.Function('residual', inputs, [reduced, residual]),
        ca.Function('jacobian', inputs, [ca.jacobian(reduced, gamma)]),
        ca.Function('loads', inputs, list(loads)),
        right,
    )


def evaluate(compiled, speed, angle, elevator, branch, initial, coverage=None):
    residual, jacobian, loads, right = compiled
    args = (speed, angle, elevator, branch)

    def objective(gamma):
        return np.asarray(residual(gamma, *args)[0]).ravel()

    zero = np.zeros(right.size)
    starting_points = [zero] if initial is None else [initial, initial * .85, initial * 1.15, zero]
    best_error = np.inf
    for starting_point in starting_points:
        solution = root(objective, starting_point, jac=lambda gamma: np.asarray(jacobian(gamma, *args)),
                        tol=1e-10, options={'maxfev': 80})
        error = np.max(np.abs(residual(solution.x, *args)[1]))
        if np.isfinite(error):
            best_error = min(error, best_error)
            if error <= 1e-7:
                break
    else:
        return {'aircraftAngleDeg': angle, 'elevatorDeg': elevator, 'supportedBySectionData': False,
                'status': 'no-converged-circulation',
                'maxSectionLiftResidual': None if not np.isfinite(best_error) else float(best_error)}, initial
    lift, pitch, local_angles, local_re = (np.asarray(value).ravel() for value in loads(solution.x, *args))
    if not all(np.isfinite(value).all() for value in (lift, pitch, local_angles, local_re)):
        raise ValueError(f'Nonfinite load at {args}.')
    row = {'aircraftAngleDeg': angle, 'elevatorDeg': elevator, 'maxSectionLiftResidual': float(error),
           'mainWingLocalAlphaDeg': [float(local_angles.min()), float(local_angles.max())]}
    if coverage:
        re_bounds, alpha_bounds = coverage
        re_limits = [float(local_re.min()), float(local_re.max())]
        row['mainWingLocalReynolds'] = re_limits
        if (re_limits[0] < re_bounds[0] or re_limits[1] > re_bounds[1]
                or local_angles.min() < alpha_bounds[0] or local_angles.max() > alpha_bounds[1]):
            # The solver may explore outside the grid. Its loads cannot be used there.
            return {**row, 'supportedBySectionData': False, 'status': 'outside-measured-section-grid'}, solution.x
    return {**row, 'supportedBySectionData': True, 'liftN': float(lift[0]), 'pitchNm': float(pitch[0])}, solution.x


def sweep(compiled, speed, re_bounds, alpha_bounds, commands):
    branches = {}
    branch_seeds = []
    seed = None
    for branch, name in enumerate(('rising', 'returning')):
        coverage = re_bounds, alpha_bounds[branch]
        angles = ANGLES if branch == 0 else ANGLES[::-1]
        rows = []
        seeds = {}
        for angle in angles:
            result, seed = evaluate(compiled, speed, angle, 0., branch, seed, coverage)
            rows.append(result)
            if result['supportedBySectionData']:
                seeds[angle] = seed
        branch_seeds.append(seeds)
        supported = [row for row in rows if row['supportedBySectionData']]
        if not supported:
            raise ValueError(f'No supported section data at {speed:g} m/s, {name}.')
        peak = max(supported, key=lambda row: row['liftN'])
        if not (min(row['aircraftAngleDeg'] for row in supported) < peak['aircraftAngleDeg']
                < max(row['aircraftAngleDeg'] for row in supported)):
            raise ValueError(f'The whole-aircraft lift peak was not bracketed at {speed:g} m/s, {name}.')
        branches[name] = {'peak': peak, 'rows': rows}
    probe_angle = branches['rising']['peak']['aircraftAngleDeg'] + 1.
    for branch, (name, seeds) in enumerate(zip(branches, branch_seeds, strict=True)):
        coverage = re_bounds, alpha_bounds[branch]
        closest = min(seeds, key=lambda angle: abs(angle - probe_angle))
        neutral, seed = evaluate(compiled, speed, probe_angle, 0., branch, seeds[closest], coverage)
        branches[name]['controlProbe'] = [neutral, *[evaluate(compiled, speed, probe_angle, command,
                                                           branch, seed, coverage)[0] for command in commands]]
    return branches


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source_directory', 'replay_directory', 'output'):
        parser.add_argument(name, type=Path)
    parser.add_argument('--meshes', nargs='+', type=int, choices=(4, 8), default=[4, 8])
    parser.add_argument('--speed', type=float, choices=(11., 12., 14.), default=12.)
    args = parser.parse_args()
    method = runpy.run_path(str(REPO / 'scripts/analyze-trainer-whole-aircraft-stall.py'))
    evidence = runpy.run_path(str(REPO / 'scripts/verify-sd7037-stall-evidence.py'))
    digest = method['digest']
    baseline_path = REPO / 'docs/trainer-whole-aircraft-stall.json'
    baseline = json.loads(baseline_path.read_text(encoding='utf-8'))
    source = args.source_directory / 'SD7037D.LFT'
    coordinates = args.source_directory / 'sd7037.dat'
    table = args.replay_directory / 's215-c875/high.json'
    section_evidence = json.loads((REPO / 'docs/trainer-sd7037-stall-evidence.json').read_text(encoding='utf-8'))
    clean = next(entry for entry in section_evidence['sectionComparison'] if entry['sourceUrl'] == SOURCE)
    if (digest(table) != baseline['tableSha256'] or digest(coordinates) != baseline['coordinatesSha256']
            or digest(source) != clean['sha256']
            or any(version(name) != expected for name, expected in baseline['versions'].items())):
        raise ValueError('Use the archived trainer inputs and measured clean UIUC sweeps.')
    model = json.loads(table.read_text(encoding='utf-8'))['model']
    foil = asb.Airfoil(name='SD7037', coordinates=str(coordinates.resolve()))
    shift = np.asarray(model['momentReferenceBodyM']) - baseline['loadedCgBodyM']
    polar, re_bounds, alpha_bounds = measured_polars(evidence['measured_sweeps'](source, include_return=True))
    results = []
    for mesh in args.meshes:
        original = compile_model(method, model, foil, shift, mesh, None)
        plane, point = method['condition'](model, foil, 12., 12., 0.)
        longitudinal = asb.Airplane(name=plane.name, xyz_ref=plane.xyz_ref, wings=plane.wings[:2],
                                     s_ref=plane.s_ref, b_ref=plane.b_ref, c_ref=plane.c_ref)
        linear = asb.LiftingLine(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                                 spanwise_spacing_function=np.linspace, model_size='small')
        linear.run()
        seed = np.asarray(linear.vortex_strengths).ravel()[original[-1]]
        reference, _ = evaluate(original, 12., 12., 0., 0, seed)
        previous = json.loads((REPO / 'docs/trainer-nonlinear-pitch-probe.json').read_text(encoding='utf-8'))
        saved = next(row for row in previous['probes'] if row['mesh'] == mesh)
        np.testing.assert_allclose([reference['liftN'], reference['pitchNm']], [saved['liftN'], saved['pitchNm']], atol=1e-7)
        compiled = compile_model(method, model, foil, shift, mesh, polar)
        branches = sweep(compiled, args.speed, re_bounds, alpha_bounds, baseline['elevatorSearchBoundsDeg'])
        results.append({'mesh': mesh, 'airspeedMs': args.speed, 'branches': branches})
        print(mesh, args.speed, [(name, row['peak']['aircraftAngleDeg'], row['peak']['liftN'])
                                 for name, row in branches.items()], flush=True)
    document = {'sectionDataSource': SOURCE, 'sectionDataSha256': digest(source), 'baselineSha256': digest(baseline_path),
                'sectionReynoldsLimits': re_bounds, 'sectionAngleLimitsDeg': alpha_bounds,
                'trainerTableSha256': digest(table), 'coordinatesSha256': digest(coordinates),
                'methodSha256': digest(Path(__file__)),
                'versions': {name: version(name) for name in ('aerosandbox', 'neuralfoil', 'casadi', 'numpy', 'scipy')},
                'trainerWingAreaM2': model['wingAreaM2'], 'loadedCgBodyM': baseline['loadedCgBodyM'],
                'physicalStallValidated': False, 'dynamicRecoveryValidated': False, 'cases': results}
    args.output.write_text(json.dumps(document, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
