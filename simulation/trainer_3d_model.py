"""Stage 1C: original-span trainer revision with explicit lateral controls/inertia.

All component dimensions/distributions are assumptions, not measured trainer data.
No changes to aircraft_model.py or the production model. Geometry axes: aft/right/up.
"""
from copy import deepcopy
import numpy as np
import aerosandbox as asb
from aircraft_model import aircraft as legacy_aircraft, COMPONENTS, ReferenceAir

MODEL_ID = 'trainer-3d-v1'
FIELDS = ['CX_body', 'CY_body', 'CZ_body', 'Cl_body', 'Cm_body', 'Cn_body']
PERTURBATIONS = ['betaDeg', 'aileronDeg', 'rudderDeg', 'pHat', 'qHat', 'rHat']
LIMITS = dict(reynolds=[100000., 800000.], alphaDeg=[-4., 8.], elevatorDeg=[-12., 5.],
              betaDeg=[-3., 3.], aileronDeg=[-4., 4.], rudderDeg=[-4., 4.],
              pHat=[-.01, .01], qHat=[-.003, .003], rHat=[-.01, .01], airspeedMs=[8., 30.])

def mass_properties():
    # Uniform rectangular equivalent masses centred at existing component positions.
    # This replaces the old single Iyy assumption with three finite dimensions.
    dimensions = [[.30, 1.80, .04], [1.30, .12, .12], [.55, .70, .27],
                  [.15, .045, .045], [.09, .10, .10], [.06, .30, .18], [.08, .05, .025]]
    parts, total = [], []
    for source, dims in zip(COMPONENTS, dimensions):
        m = source['mass']; x, y, z = dims
        diag = [m*(y*y+z*z)/12, m*(x*x+z*z)/12, m*(x*x+y*y)/12]
        # Absolute CG in body-oriented coordinates relative to geometry origin.
        cg = [-source['x'], 0., -source['z']]
        tensor = np.diag(diag).tolist()
        parts.append(dict(name=source['name'], massKg=m, cgBodyM=cg, dimensionsM=dims,
                          inertiaBodyKgM2=tensor, distribution='uniform equivalent cuboid', evidence='assumed'))
        total.append(asb.MassProperties(mass=m, x_cg=cg[0], y_cg=cg[1], z_cg=cg[2],
                                        Ixx=diag[0], Iyy=diag[1], Izz=diag[2]))
    combined = sum(total)
    return dict(massKg=float(combined.mass), cgBodyM=[float(combined.x_cg), float(combined.y_cg), float(combined.z_cg)],
                inertiaBodyKgM2=np.asarray(combined.inertia_tensor).tolist(), components=parts,
                evidence='Masses/CG retained from illustrative trainer; dimensions and uniform distributions assumed. No measured inertia.')

MASS = mass_properties()
CG_GEOMETRY = [-MASS['cgBodyM'][0], MASS['cgBodyM'][1], -MASS['cgBodyM'][2]]

def aircraft(elevator=0., aileron=0., rudder=0.):
    plane = deepcopy(legacy_aircraft(elevator))
    # Positive aileron command: right trailing edge UP, left DOWN => right bank.
    controls = [asb.ControlSurface(name='Aileron', symmetric=False, hinge_point=.75, deflection=-aileron)]
    plane.wings[0].xsecs = [
        asb.WingXSec(xyz_le=[0, 0, .05], chord=.34, twist=2, airfoil=asb.Airfoil('naca2412')),
        asb.WingXSec(xyz_le=[.02, .45, .075], chord=.30, twist=2, airfoil=asb.Airfoil('naca2412'), control_surfaces=controls),
        asb.WingXSec(xyz_le=[.04, .9, .10], chord=.26, twist=2, airfoil=asb.Airfoil('naca2412'), control_surfaces=controls),
    ]
    for section in plane.wings[2].xsecs:
        section.control_surfaces = [asb.ControlSurface(name='Rudder', symmetric=True, hinge_point=.70, deflection=rudder)]
    # Reconstruct to recompute reference area/span/chord after segmentation.
    return asb.Airplane(name='AeroLab Trainer 3D v1', xyz_ref=CG_GEOMETRY, wings=plane.wings, fuselages=plane.fuselages)

def evaluate(reynolds, alphaDeg, elevatorDeg=0., betaDeg=0., aileronDeg=0., rudderDeg=0., pHat=0., qHat=0., rHat=0.):
    plane = aircraft(elevatorDeg, aileronDeg, rudderDeg)
    velocity = 20.
    result = asb.AeroBuildup(airplane=plane, xyz_ref=CG_GEOMETRY, op_point=asb.OperatingPoint(
        atmosphere=ReferenceAir(reynolds, plane.c_ref), velocity=velocity, alpha=alphaDeg, beta=betaDeg,
        p=pHat*2*velocity/plane.b_ref, q=qHat*2*velocity/plane.c_ref, r=rHat*2*velocity/plane.b_ref)).run()
    qS = .5*1.225*velocity**2*plane.s_ref
    values = [*result['F_b'], *result['M_b']]
    divisors = [qS, qS, qS, qS*plane.b_ref, qS*plane.c_ref, qS*plane.b_ref]
    return np.stack(np.broadcast_arrays(*[np.asarray(v/d, dtype=float) for v, d in zip(values, divisors)]), axis=-1)

def model_metadata():
    plane = aircraft()
    return dict(id=MODEL_ID, massProperties=MASS, momentReferenceBodyM=MASS['cgBodyM'],
                wingAreaM2=float(plane.s_ref), spanM=float(plane.b_ref), chordM=float(plane.c_ref),
                controls=dict(elevator='degrees; positive trailing edge down, nominal nose-down moment',
                    aileron='degrees; positive right trailing edge up / left down, nominal right-roll moment',
                    rudder='degrees; positive AeroSandbox vertical-tail deflection gives nominal nose-right yaw',
                    hingeFractions=dict(elevator=.70, aileron=.75, rudder=.70),
                    aileronSemispanM=[.45,.90], actuatorDynamics='Not implemented; inputs are achieved surface positions.'),
                geometry=dict(wing=[[float(v) for v in [*s.xyz_le, s.chord, s.twist]] for s in plane.wings[0].xsecs]),
                limitations=['New trainer revision: extra wing segmentation and explicit lateral control surfaces can change neutral coefficients.',
                    'Mass/inertia assumptions are not measurements; control servo mass is included in existing component budgets, not separately measured.',
                    'Rigid incompressible AeroBuildup; no landing-gear aerodynamic increment, propwash, propeller torque or thrust model in stage 1C.',
                    'Small-disturbance bounded aero surrogate; no stall, reverse flow, ground contact or actuator/controller model.'])
