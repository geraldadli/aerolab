"""Integrate a longitudinal power-off stall-boundary recovery offline."""

import argparse
from copy import copy
from importlib.metadata import version
import json
import os
from pathlib import Path
import runpy
import shutil
import subprocess
from tempfile import TemporaryDirectory
from unittest.mock import patch

import aerosandbox as asb
import casadi as ca
import numpy as np
from scipy.optimize import least_squares, root


REPO = Path(__file__).resolve().parents[1]
G = 9.80665
ENTRY_S = .12
END_S = 4.
ENTRY_ELEVATOR_DELTA = -.5
ELEVATOR_RATE = 45.
RECOVERY_ALPHA_BAND = (-4., 8.)
RECOVERY_MINIMUM_SPEED = 8.
RECOVERY_PITCH_RATE = 12.
RECOVERY_HOLD_S = .5
STEPS = (.01, .005, .0025)
PANEL_RESIDUAL_LIMIT = 1e-7
CIRCULATION_JUMP_LIMIT = .10


class FlowLimit(Exception):
    pass


class FixedWakeLiftingLine(asb.NonlinearLiftingLine):
    def get_induced_velocity_at_points(self, points, vortex_strengths=None):
        if (self.align_trailing_vortices_with_wind or points is not self.vortex_centers
                or not isinstance(vortex_strengths, ca.MX)):
            return super().get_induced_velocity_at_points(points, vortex_strengths)

        if not hasattr(self, 'collocation_velocity'):
            # The original AeroSandbox kernel evaluated on unit vortices gives the
            # fixed influence matrix. Differentiate the local section equations
            # before applying this dense matrix so each panel's derivative stays sparse.
            evaluate_influence = super().get_induced_velocity_at_points
            unit_circulations = np.eye(self.n_panels)
            influence = np.column_stack([evaluate_influence(points, unit).ravel(order='F')
                                         for unit in unit_circulations])
            self.wake_influence = ca.DM(influence)
            self.collocation_velocity = ca.MX.sym('collocation_velocity', self.n_panels, 3)
        return self.collocation_velocity


def symmetric_mapping(centers):
    right = np.flatnonzero(centers[:, 1] > 0)
    mirror = centers[right] * [1., -1., 1.]
    left = np.argmin(np.linalg.norm(centers[None, :, :] - mirror[:, None, :], axis=2), axis=1)
    np.testing.assert_allclose(centers[left], mirror, atol=1e-10)
    np.testing.assert_array_equal(np.sort(np.r_[left, right]), np.arange(len(centers)))
    mapping = np.empty(len(centers), dtype=int)
    mapping[left] = mapping[right] = np.arange(right.size)
    return right, mapping.tolist()


def compile_loads(method, model, foil, cg_body, mesh, rising):
    speed, alpha, elevator, pitch_rate = (ca.MX.sym(name) for name in ('speed', 'alpha', 'elevator', 'rate'))
    template, point = method['condition'](model, foil, speed, alpha, elevator)
    point.q = pitch_rate
    # AeroSandbox computes rotational inflow about the geometry origin. Move it to the loaded CG.
    offset = -np.asarray(cg_body) * [-1., 1., -1.]
    plane = asb.Airplane(name=template.name, xyz_ref=[0., 0., 0.],
                          wings=[wing.translate(offset) for wing in template.wings],
                          fuselages=[body.translate(offset) for body in template.fuselages],
                          s_ref=template.s_ref, b_ref=template.b_ref, c_ref=template.c_ref)
    longitudinal = asb.Airplane(name=plane.name, xyz_ref=plane.xyz_ref, wings=plane.wings[:2],
                                 s_ref=plane.s_ref, b_ref=plane.b_ref, c_ref=plane.c_ref)
    solver_type = FixedWakeLiftingLine if mesh >= 32 else asb.NonlinearLiftingLine
    solver = solver_type(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                         spanwise_spacing_function=np.linspace)
    original = asb.Airfoil.get_aero_from_neuralfoil
    cached = {}
    wing_re = []
    coefficient_names = ('CL', 'CD', 'CM')

    def section(f, *, alpha, Re, mach, control_surfaces):
        # Compile each sectional model once. Identical strips then call the same function.
        key = (f.name, f.coordinates.tobytes(), tuple(s.hinge_point for s in control_surfaces))
        is_sd7037 = 'SD7037' in f.name
        modeled_names = ('CD',) if is_sd7037 else coefficient_names
        if key not in cached:
            inputs = ca.MX.sym('section_input', 3 + len(control_surfaces))
            controls = [copy(surface) for surface in control_surfaces]
            for i, control in enumerate(controls):
                control.deflection = inputs[3 + i]
            coefficients = original(f, alpha=inputs[0], Re=inputs[1], mach=inputs[2], model_size='small',
                                    control_surfaces=controls)
            cached[key] = ca.Function(f'section_{len(cached)}', [inputs],
                                      [ca.vertcat(*(coefficients[name] for name in modeled_names))],
                                      {'never_inline': True})
        values = cached[key](ca.vertcat(alpha, Re, mach, *(s.deflection for s in control_surfaces)))
        if is_sd7037:
            wing_re.append(Re)
            # The measured wing lift drives the circulation solve without evaluating modeled drag.
            polar_input = ca.vertcat(alpha, Re)
            return {'CL': rising[0](polar_input), 'CD': values[0], 'CM': rising[1](polar_input)}
        return {name: values[i] for i, name in enumerate(coefficient_names)}

    with patch.object(asb.Airfoil, 'get_aero_from_neuralfoil', section):
        result = solver.run(solve=False)
    wing_panels = 2 * mesh * (len(plane.wings[0].xsecs) - 1)
    if len(wing_re) != wing_panels:
        raise ValueError('Expected SD7037 measurements on every main-wing panel.')
    buildup = asb.AeroBuildup(airplane=plane, op_point=point)
    fin = buildup.wing_aerodynamics(wing=plane.wings[2], include_induced_drag=False)
    body = buildup.fuselage_aerodynamics(fuselage=plane.fuselages[0], include_induced_drag=False)
    right, mirror = symmetric_mapping(solver.vortex_centers)
    gamma = ca.MX.sym('symmetric_gamma', right.size)
    conditions = [speed, alpha, elevator, pitch_rate]
    full_inputs = [solver.vortex_strengths, *conditions]
    reduced_inputs = [gamma, *conditions]
    replacement = [gamma[mirror], *conditions]
    full_residual = ca.vec(result['residuals'])
    if isinstance(solver, FixedWakeLiftingLine):
        induced = solver.collocation_velocity
        symmetry = ca.DM(np.eye(right.size)[mirror])
        wake_derivative = solver.wake_influence @ symmetry
        full_inputs.append(induced)
        replacement.append(ca.reshape(wake_derivative @ gamma, solver.n_panels, 3))
        local_residual = full_residual[right.tolist()]
        partials = ca.Function('local_partials', full_inputs, [ca.jacobian(local_residual, solver.vortex_strengths),
                                                               ca.jacobian(local_residual, induced)])
        direct, through_wake = partials(*replacement)
        jacobian = direct @ symmetry + through_wake @ wake_derivative
    full = ca.Function('full_circulation', full_inputs, [full_residual])(*replacement)
    reduced = full[right.tolist()]
    if not isinstance(solver, FixedWakeLiftingLine):
        jacobian = ca.jacobian(reduced, gamma)
    loads = ca.Function('full_loads', full_inputs, [result['L'] + fin.L + body.L, result['D'] + fin.D + body.D,
                                                    result['M_b'][1] + fin.M_b[1] + body.M_b[1],
                                                    solver.alphas[:wing_panels], ca.vertcat(*wing_re)])(*replacement)
    return [ca.Function('flow_residual', reduced_inputs, [reduced, full]),
            ca.Function('flow_jacobian', reduced_inputs, [jacobian]),
            ca.Function('aircraft_loads', reduced_inputs, list(loads))], right


def native_functions(functions, directory):
    compiler = shutil.which('gcc')
    if compiler is None:
        return functions
    code = ca.CodeGenerator('trainer_loads.c')
    for function in functions:
        code.add(function)
    source = code.generate(os.fspath(directory) + os.sep)
    library = directory / ('trainer_loads.dll' if os.name == 'nt' else 'trainer_loads.so')
    options = ['-shared', '-O1'] if os.name == 'nt' else ['-shared', '-O1', '-fPIC']
    subprocess.run([compiler, *options, source, '-o', str(library), '-lm'], check=True)
    compiled = [ca.external(function.name(), str(library)) for function in functions]
    return compiled


def spanwise_circulation(functions, model, mesh, right, smoothing_m):
    """Add conservative spanwise diffusion to the offline main-wing equations."""
    residual, jacobian, loads = functions
    stations = np.asarray(model['geometry']['wing'])[:, 1]
    edges = np.r_[stations[0], *[np.linspace(a, b, mesh + 1)[1:] for a, b in zip(stations, stations[1:])]]
    widths = np.diff(edges)
    centers = (edges[:-1] + edges[1:]) / 2
    count = len(widths)
    np.testing.assert_array_equal(right[:count], np.arange(count))
    if np.any(widths <= 0.) or stations[0] != 0.:
        raise ValueError('Expected increasing half-wing stations beginning at the centerline.')

    # A flux across each interior face leaves one panel and enters its neighbor.
    # Zero end flux makes the width-weighted span integral of this term zero.
    laplacian = np.zeros((count, count))
    i = np.arange(count - 1)
    # Weaken diffusion toward the tip to retain the rapid circulation drop there.
    tip_fraction = edges[1:-1] / edges[-1]
    face = (1. - tip_fraction**4) / np.diff(centers)
    laplacian[i, i + 1] = face / widths[:-1]
    laplacian[i + 1, i] = face / widths[1:]
    laplacian -= np.diag(laplacian.sum(axis=1))
    np.testing.assert_allclose(widths @ laplacian, 0., atol=1e-10)
    scale = -2 * smoothing_m**2 / model['chordM']
    correction = scale * laplacian

    def corrected_residual(circulation, speed, *args):
        reduced, full = (np.asarray(x).ravel() for x in residual(circulation, speed, *args))
        change = correction @ circulation[:count] / speed
        reduced[:count] += change
        full[:count] += change
        full[count:2 * count] += change
        return reduced, full

    def corrected_jacobian(circulation, speed, *args):
        matrix = np.asarray(jacobian(circulation, speed, *args))
        matrix[:count, :count] += correction / speed
        return matrix

    return corrected_residual, corrected_jacobian, loads


def nearby_roots(residual, jacobian, seed):
    """Find alternate roots near the previous load, without changing the equations."""
    closest = least_squares(residual, seed, jac=jacobian, max_nfev=120,
                            ftol=1e-12, xtol=1e-12, gtol=1e-12).x
    _, _, directions = np.linalg.svd(jacobian(closest))
    guesses = [closest, *(closest + delta * directions[-1]
                         for delta in (.001, -.001, .004, -.004, .012, -.012, .03, -.03, .06, -.06))]
    candidates = []
    for guess in guesses:
        trial = root(residual, guess, jac=jacobian, tol=1e-10, options={'maxfev': 100})
        change = float(np.max(np.abs(trial.x - seed)))
        # A polished root avoids choosing a shallow nonzero residual minimum over an exact solution.
        if change <= CIRCULATION_JUMP_LIMIT and np.max(np.abs(residual(trial.x))) <= 1e-9:
            candidates.append((change, trial.x))
    return [value for _, value in sorted(candidates, key=lambda item: item[0])]


def checked_loads(loads, circulation, args, coverage):
    lift, drag, moment, wing_alpha, wing_re = (np.asarray(value).ravel() for value in loads(circulation, *args))
    if not np.isfinite(np.concatenate([lift, drag, moment, wing_alpha, wing_re])).all() or drag[0] <= 0.:
        raise FlowLimit('nonfinite or nonpositive-drag aerodynamic result')
    reynolds_bounds, alpha_bounds, elevator_bounds = coverage
    elevator = args[2]
    for name, values, bounds in (('Reynolds number', wing_re, reynolds_bounds),
                                 ('airflow angle (deg)', wing_alpha, alpha_bounds)):
        for index in (np.argmin(values), np.argmax(values)):
            if not bounds[0] <= values[index] <= bounds[1]:
                raise FlowLimit(f'main-wing panel {index} {name} {values[index]:.6f} '
                                f'outside supported range [{bounds[0]:g}, {bounds[1]:g}]')
    if not elevator_bounds[0] - 1e-9 <= elevator <= elevator_bounds[1] + 1e-9:
        raise FlowLimit(f'elevator {elevator:.6f} deg outside supported range '
                        f'[{elevator_bounds[0]:g}, {elevator_bounds[1]:g}]')
    return float(lift[0]), float(drag[0]), float(moment[0])


def aerodynamic_conditions(state):
    speed, path, pitch, pitch_rate, _, elevator = state
    if not np.isfinite(state).all() or speed <= 0.:
        raise FlowLimit('nonfinite or nonpositive airspeed')
    return speed, np.rad2deg(pitch - path), elevator, pitch_rate


def compute_loads(functions, state, seed, coverage, limit_jump=True, retry_log=None):
    args = aerodynamic_conditions(state)
    _, alpha, _, pitch_rate = args
    residual, jacobian, loads = functions

    def reduced(circulation):
        return np.asarray(residual(circulation, *args)[0]).ravel()

    def derivative(circulation):
        return np.asarray(jacobian(circulation, *args))

    def full_error(circulation):
        return float(np.max(np.abs(residual(circulation, *args)[1])))

    solution = root(reduced, seed, jac=derivative, tol=1e-9, options={'maxfev': 30})
    circulation = solution.x
    error = full_error(circulation)
    jump = float(np.max(np.abs(circulation - seed)))
    if (retry_log is not None and limit_jump and
            (not np.isfinite(error) or error > PANEL_RESIDUAL_LIMIT or jump > CIRCULATION_JUMP_LIMIT)):
        retry_log['attempted'] += 1
        for candidate in nearby_roots(reduced, derivative, seed):
            residual_at_root = full_error(candidate)
            if not np.isfinite(residual_at_root) or residual_at_root > PANEL_RESIDUAL_LIMIT:
                continue
            try:
                forces = checked_loads(loads, candidate, args, coverage)
            except FlowLimit:
                continue
            retry_log['accepted'].append({'alphaDeg': float(alpha), 'pitchRateDegS': float(np.rad2deg(pitch_rate)),
                                          'maxCirculationChangeM2s': float(np.max(np.abs(candidate - seed))),
                                          'panelResidual': residual_at_root})
            return (*forces, residual_at_root), candidate
    if not np.isfinite(error) or error > PANEL_RESIDUAL_LIMIT:
        raise FlowLimit(f'panel equations failed at aircraft angle {alpha:.4f}° (max residual {error:.2e})')
    if limit_jump and jump > CIRCULATION_JUMP_LIMIT:
        raise FlowLimit(f'circulation changed by {jump:.4f} m²/s in one solve')
    return (*checked_loads(loads, circulation, args, coverage), error), circulation


def advance_circulation(functions, previous, circulation, following, dt, memory_chords, reference_chord, coverage):
    """Implicit trapezoid step for finite-time circulation response to the sectional polar."""
    residual, jacobian, loads = functions
    old_args, args = aerodynamic_conditions(previous), aerodynamic_conditions(following)
    old_speed, speed = old_args[0], args[0]
    # Convert a section lift residual to a circulation correction with 0.5 V c.
    # A response time of memory_chords * c/V cancels the local chord in that correction.
    old_weight, weight = dt * np.square([old_speed, speed]) / (4 * memory_chords)
    old_term = old_weight * np.asarray(residual(circulation, *old_args)[0]).ravel()
    identity = np.eye(circulation.size)
    last_candidate = last_residual = None

    def equation(candidate):
        # MINPACK can repeat the same evaluation during initialization or termination.
        nonlocal last_candidate, last_residual
        if last_candidate is None or not np.array_equal(candidate, last_candidate):
            last_candidate = candidate.copy()
            last_residual = residual(candidate, *args)
        return candidate - circulation + old_term + weight * np.asarray(last_residual[0]).ravel()

    result = root(equation, circulation, jac=lambda candidate: identity + weight * np.asarray(jacobian(candidate, *args)),
                  tol=1e-9, options={'maxfev': 40})
    change = float(np.max(np.abs(result.x - circulation)))
    error = float(np.max(np.abs(equation(result.x))) / (.5 * speed * reference_chord))
    if not np.isfinite(error) or error > PANEL_RESIDUAL_LIMIT:
        raise FlowLimit(f'time-dependent circulation equations failed at {args[1]:.4f}° (max residual {error:.2e})')
    if change > CIRCULATION_JUMP_LIMIT:
        raise FlowLimit(f'circulation changed by {change:.4f} m²/s in one solve')
    forces = checked_loads(loads, result.x, args, coverage)
    steady_error = float(np.max(np.abs(last_residual[1])))
    return (*forces, error), result.x, steady_error


def derivatives(state, loads, mass, inertia_pitch, command):
    speed, flight_path, pitch, pitch_rate, altitude, elevator = state
    lift, drag, moment, _ = loads
    return np.array([-drag / mass - G * np.sin(flight_path),
                     (lift / mass - G * np.cos(flight_path)) / speed,
                     pitch_rate, moment / inertia_pitch, speed * np.sin(flight_path),
                     np.clip((command - elevator) / .05, -ELEVATOR_RATE, ELEVATOR_RATE)])


def elevator_command(state, time, initial_elevator, bounds):
    if time < ENTRY_S - 1e-10:
        return initial_elevator + ENTRY_ELEVATOR_DELTA
    alpha = np.rad2deg(state[2] - state[1])
    rate = np.rad2deg(state[3])
    return float(np.clip(-1.1 + .45 * (alpha - 6.5) + .06 * rate, *bounds))


def sample(time, state, loads):
    speed, flight_path, pitch, pitch_rate, altitude, elevator = state
    lift, drag, moment, error = loads
    return {'timeS': time, 'alphaDeg': float(np.rad2deg(pitch - flight_path)), 'airspeedMs': float(speed),
            'pitchDeg': float(np.rad2deg(pitch)), 'pitchRateDegS': float(np.rad2deg(pitch_rate)),
            'flightPathDeg': float(np.rad2deg(flight_path)), 'heightM': float(altitude), 'elevatorDeg': float(elevator),
            'liftN': lift, 'dragN': drag, 'pitchNm': moment, 'maxPanelResidual': error}


def recovered(row):
    return (RECOVERY_ALPHA_BAND[0] <= row['alphaDeg'] <= RECOVERY_ALPHA_BAND[1]
            and row['airspeedMs'] >= RECOVERY_MINIMUM_SPEED and abs(row['pitchRateDegS']) <= RECOVERY_PITCH_RATE)


def integrate(functions, initial, seed, mass, inertia_pitch, coverage, step, retry_nearby=False,
              memory_chords=None, reference_chord=None):
    state = initial.copy()
    loads, circulation = compute_loads(functions, state, seed, coverage, limit_jump=False)
    np.testing.assert_allclose([loads[0], loads[2]], [mass * G, 0.], atol=1e-6, rtol=0.)
    time = drag_energy = 0.
    rows = [sample(time, state, loads)]
    hold_start = None
    confirmed = None
    stop = 'end-of-window'
    maximum_energy_error = 0.
    retry_log = {'attempted': 0, 'accepted': []} if retry_nearby else None
    if memory_chords is not None:
        rows[0].update(circulationChangeM2s=0., steadyPanelResidual=loads[-1])

    def flow_at(target, dt, seed_for_steady):
        if memory_chords is None:
            new_loads, new_circulation = compute_loads(functions, target, seed_for_steady, coverage, retry_log=retry_log)
            return new_loads, new_circulation, new_loads[-1]
        return advance_circulation(functions, state, circulation, target, dt, memory_chords, reference_chord, coverage)

    while time < END_S - 1e-10:
        # Observe the phase switch at exactly ENTRY_S even when a step has to be shortened.
        ceiling = ENTRY_S if time < ENTRY_S - 1e-10 else END_S
        dt = min(step, ceiling - time)
        last_issue = None
        while dt >= step / 32.:
            midpoint = state + dt / 2 * derivatives(state, loads, mass, inertia_pitch,
                                                     elevator_command(state, time, initial[-1], coverage[2]))
            try:
                middle_loads, middle_circulation, _ = flow_at(midpoint, dt / 2, circulation)
                following = state + dt * derivatives(midpoint, middle_loads, mass, inertia_pitch,
                                                      elevator_command(midpoint, time + dt / 2, initial[-1], coverage[2]))
                end_loads, next_circulation, steady_residual = flow_at(following, dt, middle_circulation)
                if memory_chords is not None:
                    max_change = max(float(np.max(np.abs(new - old))) for new, old in
                                     ((middle_circulation, circulation), (next_circulation, circulation),
                                      (next_circulation, middle_circulation)))
                    if max_change > CIRCULATION_JUMP_LIMIT:
                        raise FlowLimit(f'circulation changed by {max_change:.4f} m²/s between stages')
                break
            except FlowLimit as failure:
                last_issue = str(failure)
                dt /= 2
        else:
            stop = last_issue or 'integration step below the minimum'
            break

        time += dt
        drag_energy += dt * middle_loads[1] * midpoint[0] / mass
        state, loads, circulation = following, end_loads, next_circulation
        energy = .5 * (state[0] ** 2 - initial[0] ** 2) + G * state[4]
        maximum_energy_error = max(maximum_energy_error, abs(energy + drag_energy))
        row = sample(time, state, loads)
        if memory_chords is not None:
            row.update(circulationChangeM2s=max_change, steadyPanelResidual=steady_residual)
        rows.append(row)
        if time < ENTRY_S or not recovered(row):
            hold_start = None
        elif hold_start is None:
            hold_start = row
        elif confirmed is None and time - hold_start['timeS'] >= RECOVERY_HOLD_S - 1e-10:
            confirmed = {'windowStartedS': hold_start['timeS'], 'confirmedS': time,
                         'timeFromCommandS': time - ENTRY_S,
                         'heightLostFromStartM': max(0., -min(s['heightM'] for s in rows))}
            stop = 'recovery-window-confirmed'
            break

    assert maximum_energy_error < .05, 'Power-off energy balance error exceeds 0.05 J/kg.'
    assert all(abs(b['elevatorDeg'] - a['elevatorDeg']) <= ELEVATOR_RATE * (b['timeS'] - a['timeS']) + 1e-8
               for a, b in zip(rows, rows[1:]))
    return {'stepS': step, 'stop': stop, 'recovery': confirmed, 'rows': rows,
            **({'nearbyRootRetry': retry_log} if retry_nearby else {}),
            'peakAlpha': max(rows, key=lambda row: row['alphaDeg']),
            'steepestNoseDown': min(rows, key=lambda row: row['pitchRateDegS']),
            'maxHeightLostM': max(0., -min(row['heightM'] for row in rows)),
            'maxEnergyBalanceErrorJPerKg': maximum_energy_error}


def linear_circulation_seed(method, trainer, foil, speed, alpha, elevator, mesh, right):
    plane, point = method['condition'](trainer, foil, speed, alpha, elevator)
    longitudinal = asb.Airplane(name=plane.name, xyz_ref=plane.xyz_ref, wings=plane.wings[:2],
                                 s_ref=plane.s_ref, b_ref=plane.b_ref, c_ref=plane.c_ref)
    linear = asb.LiftingLine(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                             spanwise_spacing_function=np.linspace, model_size='small')
    linear.run()
    return np.asarray(linear.vortex_strengths).ravel()[right]


def trim_start(functions, seed, entry, target_alpha, mass, chord, coverage):
    """Follow balanced 1 g states up to the prescribed start on a new mesh."""
    residual, _, loads = functions
    weight = mass * G
    x = np.r_[seed, np.log(entry['airspeedMs']), entry['elevatorDeg']]
    alpha, step = entry['alphaDeg'], .05
    trace = []

    def solve_at(angle, guess):
        def equations(unknowns):
            gamma = unknowns[:-2]
            args = (np.exp(unknowns[-2]), angle, unknowns[-1], 0.)
            lift, _, moment, _, _ = loads(gamma, *args)
            return np.r_[np.asarray(residual(gamma, *args)[0]).ravel(),
                         (float(lift) - weight) / weight, float(moment) / (weight * chord)]

        solution = root(equations, guess, tol=1e-10, options={'maxfev': 300})
        error = float(np.max(np.abs(equations(solution.x))))
        if not np.isfinite(error) or error > 1e-9:
            return None
        return solution.x

    def record(angle, unknowns):
        gamma = unknowns[:-2]
        speed, elevator = np.exp(unknowns[-2]), unknowns[-1]
        args = (speed, angle, elevator, 0.)
        lift, _, moment = checked_loads(loads, gamma, args, coverage)
        panel_error = float(np.max(np.abs(residual(gamma, *args)[1])))
        np.testing.assert_allclose([lift, moment], [weight, 0.], rtol=0., atol=1e-6)
        if panel_error > PANEL_RESIDUAL_LIMIT:
            raise FlowLimit('initial trim does not satisfy both wing halves')
        trace.append({'alphaDeg': float(angle), 'airspeedMs': float(speed), 'elevatorDeg': float(elevator),
                      'liftN': lift, 'pitchNm': moment, 'maxPanelResidual': panel_error})

    x = solve_at(alpha, x)
    if x is None:
        raise FlowLimit(f'could not balance lift and pitch at the {alpha:.2f}° trim entry')
    record(alpha, x)
    while alpha < target_alpha - 1e-10:
        trial = min(alpha + step, target_alpha)
        solution = solve_at(trial, x)
        if solution is None or np.max(np.abs(solution[:-2] - x[:-2])) > CIRCULATION_JUMP_LIMIT:
            step /= 2
            if step < .05 / 32:
                raise FlowLimit(f'could not follow balanced circulation to the {target_alpha:.2f}° start')
            continue
        alpha, x = trial, solution
        record(alpha, x)
    row = trace[-1]
    state = np.array([row['airspeedMs'], 0., np.deg2rad(target_alpha), 0., 0., row['elevatorDeg']])
    return state, x[:-2], trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source_directory', 'replay_directory', 'output'):
        parser.add_argument(name, type=Path)
    parser.add_argument('--mesh', type=int, choices=(4, 8, 16, 32), action='append')
    parser.add_argument('--step-ms', type=float, choices=tuple(step * 1000 for step in STEPS), action='append')
    parser.add_argument('--spanwise-smoothing-m', type=float, default=0.,
                        help='numerical circulation smoothing length on the main wing')
    solver_options = parser.add_mutually_exclusive_group()
    solver_options.add_argument('--nearby-root-retry', action='store_true', help='retry failed load solves within the existing limits')
    solver_options.add_argument('--circulation-memory-chords', type=float,
                                help='test time-dependent circulation with this many chord transit times')
    args = parser.parse_args()
    memory_chords = args.circulation_memory_chords
    if memory_chords is not None and (not np.isfinite(memory_chords) or memory_chords <= 0.):
        parser.error('circulation memory must be finite and positive')
    if not np.isfinite(args.spanwise_smoothing_m) or args.spanwise_smoothing_m < 0.:
        parser.error('spanwise smoothing must be finite and nonnegative')
    if args.spanwise_smoothing_m and memory_chords is None:
        parser.error('spanwise smoothing requires time-dependent circulation')
    method = runpy.run_path(str(REPO / 'scripts/analyze-trainer-whole-aircraft-stall.py'))
    measured = runpy.run_path(str(REPO / 'scripts/analyze-trainer-measured-polar.py'))
    evidence = runpy.run_path(str(REPO / 'scripts/verify-sd7037-stall-evidence.py'))
    digest = method['digest']
    read_json = lambda path: json.loads(path.read_text(encoding='utf-8'))
    prior_path = REPO / 'docs/trainer-power-off-level-stall.json'
    continuation_path = REPO / 'docs/trainer-trim-convergence.json'
    prior, continuation = read_json(prior_path), read_json(continuation_path)
    inputs = {'sectionData': args.source_directory / 'SD7037D.LFT', 'coordinates': args.source_directory / 'sd7037.dat',
              'trainerTable': args.replay_directory / 's215-c875/high.json',
              'payloadReplay': args.replay_directory / 'nov29-calm.json',
              'measuredPolarMethod': REPO / 'scripts/analyze-trainer-measured-polar.py'}
    hashes = {f'{name}Sha256': digest(path) for name, path in inputs.items()}
    if (any(prior[key] != value for key, value in hashes.items()) or digest(prior_path) != continuation['priorResultsSha256']
            or any(version(name) != expected for name, expected in prior['versions'].items())):
        raise ValueError('Use the pinned trainer geometry, data and environment of the static study.')
    [replay] = read_json(inputs['payloadReplay'])['cases']
    mass_model = replay['mass']
    mass, inertia_pitch = mass_model['massKg'], mass_model['inertiaBodyKgM2'][1][1]
    np.testing.assert_allclose(mass * G, prior['weightN'], atol=1e-10, rtol=0.)
    np.testing.assert_allclose(mass_model['cgBodyM'], prior['loadedCgBodyM'], atol=1e-12, rtol=0.)
    trainer = read_json(inputs['trainerTable'])['model']
    foil = asb.Airfoil(name='SD7037', coordinates=str(inputs['coordinates'].resolve()))
    polar, re_bounds, alpha_bounds = measured['measured_polars'](
        evidence['measured_sweeps'](inputs['sectionData'], include_return=True))
    coverage = (re_bounds, alpha_bounds[0], prior['elevatorLimitsDeg'])
    steps = STEPS if args.step_ms is None else tuple(step / 1000 for step in args.step_ms)
    cases = []
    for mesh in args.mesh or (4, 8):
        archived = next((case for case in continuation['cases'] if case['mesh'] == mesh), None)
        if archived is None:
            finer_archive = next(case for case in prior['cases'] if case['mesh'] == 8)
            baseline = next(row for row in finer_archive['rows'] if row['alphaDeg'] == 12.5 and row['status'] == 'balanced')
        else:
            baseline = archived['fromBaseline']['rows'][0]
        symbolic, right = compile_loads(method, trainer, foil, mass_model['cgBodyM'], mesh, polar[0])
        speed, alpha, elevator = baseline['airspeedMs'], baseline['alphaDeg'], baseline['elevatorDeg']
        seed = linear_circulation_seed(method, trainer, foil, speed, alpha, elevator, mesh, right)
        with TemporaryDirectory(ignore_cleanup_errors=True) as work:
            functions = native_functions(symbolic, Path(work))
            args_start = (seed, speed, alpha, elevator, 0.)
            for original, native in zip(symbolic, functions, strict=True):
                expected, actual = original(*args_start), native(*args_start)
                if isinstance(expected, tuple):
                    for a, b in zip(expected, actual, strict=True):
                        np.testing.assert_allclose(np.asarray(a), np.asarray(b), atol=1e-10, rtol=1e-10)
                else:
                    np.testing.assert_allclose(np.asarray(expected), np.asarray(actual), atol=1e-10, rtol=1e-10)
            starting_trim = None
            if args.spanwise_smoothing_m:
                functions = spanwise_circulation(functions, trainer, mesh, right, args.spanwise_smoothing_m)
            if archived is None or args.spanwise_smoothing_m:
                start, seed, starting_trim = trim_start(functions, seed, baseline, continuation['startingAlphaDeg'],
                                                        mass, trainer['chordM'], coverage)
                print(mesh, 'balanced new mesh at start', starting_trim[-1], flush=True)
            else:
                start = np.array([speed, 0., np.deg2rad(alpha), 0., 0., elevator])
            runs = []
            for step in steps:
                run = integrate(functions, start, seed, mass, inertia_pitch, coverage, step,
                                retry_nearby=args.nearby_root_retry, memory_chords=memory_chords,
                                reference_chord=trainer['chordM'])
                runs.append(run)
                print(mesh, run['stepS'], run['stop'], run['recovery'], 'last', run['rows'][-1], flush=True)
            del functions, native
        cases.append({'mesh': mesh, **({'startingTrim': starting_trim} if starting_trim is not None else {}), 'runs': runs})
    report = {**hashes, 'methodSha256': digest(Path(__file__)), 'levelStallSha256': digest(prior_path),
              'continuationSha256': digest(continuation_path), 'massKg': mass, 'pitchInertiaKgM2': inertia_pitch,
              'initialHeightReferenceM': 0., 'entryDurationS': ENTRY_S, 'entryElevatorDeltaDeg': ENTRY_ELEVATOR_DELTA,
              'elevatorRateLimitDegS': ELEVATOR_RATE, 'recoveryAlphaBandDeg': RECOVERY_ALPHA_BAND,
              'recoveryMinimumAirspeedMs': RECOVERY_MINIMUM_SPEED, 'recoveryPitchRateLimitDegS': RECOVERY_PITCH_RATE,
              'recoveryHoldS': RECOVERY_HOLD_S, 'massModel': 'archived loaded aft-centerline case',
              'unsteadySeparationValidated': False, 'physicalRecoveryValidated': False,
              'sectionModel': 'steady UIUC increasing-angle lift and moment, modeled section drag and tail', 'cases': cases}
    if args.nearby_root_retry:
        report['nearbyRootRetry'] = {'panelResidualLimit': PANEL_RESIDUAL_LIMIT,
                                     'maximumCirculationChangeM2s': CIRCULATION_JUMP_LIMIT}
    if memory_chords is not None:
        report['circulationMemory'] = {'chordTransitTimes': memory_chords, 'referenceChordM': trainer['chordM'],
                                       'equationResidualLimit': PANEL_RESIDUAL_LIMIT,
                                       'maximumCirculationChangeM2s': CIRCULATION_JUMP_LIMIT,
                                       'maxPanelResidualField': 'normalized trapezoid defect except at initial steady root',
                                       'calibratedToTrainer': False}
    if args.spanwise_smoothing_m:
        report['spanwiseSmoothing'] = {'lengthM': args.spanwise_smoothing_m, 'calibratedToTrainer': False,
                                       'tipTaper': '1 - (spanStation / semispan)^4',
                                       'boundary': 'zero flux at the main-wing centerline and tip'}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
