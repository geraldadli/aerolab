"""Independent reference: AeroSandbox body/Euler EOM + SciPy DOP853.

No import/translation of the JavaScript kernel. Synthetic free-body cases only.
Run with the existing pinned Python environment; normal npm tests use this fixture.
"""
from pathlib import Path
import hashlib
import inspect
import importlib.metadata as metadata
import json
import numpy as np
import aerosandbox as asb
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
STATE_KEYS = ['x_e', 'y_e', 'z_e', 'u_b', 'v_b', 'w_b', 'phi', 'theta', 'psi', 'p', 'q', 'r']
TENSOR = [[.24, .012, -.018], [.012, .31, .009], [-.018, .009, .4]]
ZERO = [0., 0., 0.]
CASES = [
    dict(id='coupled-free', durationS=4., massKg=2., inertiaBodyKgM2=TENSOR,
         eulerRad=[.23, -.31, .44], velocityWorldMs=[12., -1., -.4], angularVelocityBodyRadS=[.35, -.12, .18],
         loads=dict(forceBodyN=ZERO, forceWorldN=ZERO, momentBodyNm=ZERO)),
    dict(id='body-force-world-gravity', durationS=3., massKg=2., inertiaBodyKgM2=TENSOR,
         eulerRad=[.2, -.15, .3], velocityWorldMs=[8., .5, -1.], angularVelocityBodyRadS=[.12, .08, -.09],
         loads=dict(forceBodyN=[1., .2, -.5], forceWorldN=[0., 0., 19.6133], momentBodyNm=[.01, -.008, .015])),
    dict(id='smooth-state-dependent', durationS=3., massKg=2., inertiaBodyKgM2=TENSOR,
         eulerRad=[-.16, .21, -.32], velocityWorldMs=[9., -.4, -1.2], angularVelocityBodyRadS=[.2, -.15, .12],
         loads=dict(forceBodyN=[2., .2, -.4], forceWorldN=[.15, -.2, 19.6133], momentBodyNm=[.012, -.008, .01],
                    forceAmplitudeN=[.3, .1, -.15], momentAmplitudeNm=[.02, -.01, .008], frequencyRadS=.7,
                    linearDragNsM=.06, angularDampingNms=.003)),
]

def rotation(phi, theta, psi):
    return Rotation.from_euler('ZYX', [psi, theta, phi])

def model(case):
    a = np.asarray(case['inertiaBodyKgM2'])
    return asb.MassProperties(mass=case['massKg'], Ixx=a[0, 0], Iyy=a[1, 1], Izz=a[2, 2],
                              Ixy=a[0, 1], Ixz=a[0, 2], Iyz=a[1, 2])

def rhs(case, mass_props, time, state):
    dynamics = asb.DynamicsRigidBody3DBodyEuler(mass_props=mass_props, **dict(zip(STATE_KEYS, state)))
    spec = case['loads']
    wave = np.sin(spec.get('frequencyRadS', 0) * time)
    fb = (np.array(spec['forceBodyN']) + np.array(spec.get('forceAmplitudeN', ZERO)) * wave
          - spec.get('linearDragNsM', 0) * np.array(state[3:6]))
    mb = (np.array(spec['momentBodyNm']) + np.array(spec.get('momentAmplitudeNm', ZERO)) * wave
          - spec.get('angularDampingNms', 0) * np.array(state[9:12]))
    dynamics.add_force(*fb, axes='body')
    dynamics.add_force(*spec['forceWorldN'], axes='earth')
    dynamics.add_moment(*mb, axes='body')
    derivative = dynamics.state_derivatives()
    return [float(derivative[key]) for key in STATE_KEYS]

def build():
    if metadata.version('aerosandbox') != '4.2.10':
        raise RuntimeError('Use the pinned AeroSandbox 4.2.10 environment.')
    cases = []
    for case in CASES:
        rot = rotation(*case['eulerRad'])
        initial = [1., -2., -10., *rot.inv().apply(case['velocityWorldMs']),
                   *case['eulerRad'], *case['angularVelocityBodyRadS']]
        props = model(case)
        times = np.linspace(0, case['durationS'], round(case['durationS'] / .1) + 1)
        solutions = []
        # A second, tighter solve bounds reference integration error itself.
        for rtol, atol, max_step in [(1e-11, 1e-13, .02), (2e-13, 2e-14, .01)]:
            solution = solve_ivp(lambda t, y: rhs(case, props, t, y), [0, case['durationS']], initial,
                                 method='DOP853', t_eval=times, rtol=rtol, atol=atol, max_step=max_step)
            if not solution.success or not np.isfinite(solution.y).all():
                raise RuntimeError(solution.message)
            if np.max(np.abs(solution.y[7])) > 1.45:
                raise RuntimeError('Euler reference approaches its singularity; use a different fixture.')
            solutions.append(solution)
        delta = float(np.max(np.abs(solutions[0].y - solutions[1].y)))
        if delta > 1e-8:
            raise RuntimeError(f'Reference did not converge: {delta}')
        samples = []
        for t, y in zip(times, solutions[-1].y.T):
            rot = rotation(*y[6:9])
            x, yq, z, w = rot.as_quat()
            samples.append(dict(timeS=float(t), positionWorldM=y[:3].tolist(),
                velocityWorldMs=rot.apply(y[3:6]).tolist(), orientationBodyToWorld=[w, x, yq, z],
                angularVelocityBodyRadS=y[9:12].tolist()))
        cases.append({**case, 'initial': samples[0], 'samples': samples,
                      'referenceRefinementMaxAbsoluteDelta': delta})
        print(f'{case["id"]}: {len(samples)} samples, reference refinement delta {delta:.3g}', flush=True)
    source = Path(inspect.getfile(asb.DynamicsRigidBody3DBodyEuler))
    result = dict(schemaVersion=1, id='rigid-body-reference-v1', cases=cases,
                  provenance=dict(aerosandbox=metadata.version('aerosandbox'), scipy=metadata.version('scipy'),
                  numpy=metadata.version('numpy'), method='AeroSandbox Euler/body equations; SciPy DOP853',
                  rtol=2e-13, atol=2e-14, maxStepS=.01,
                  generatorSha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  upstreamDynamicsSha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  repository='https://github.com/peterdsharpe/AeroSandbox',
                  scope='Synthetic numerical reference, not aircraft validation or NASA check-case execution.'))
    (ROOT / 'tests/fixtures/rigid-body-reference-v1.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n', encoding='utf-8')

if __name__ == '__main__':
    build()
