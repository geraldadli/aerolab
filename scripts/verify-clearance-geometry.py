"""Check the declared bounds against pinned AeroSandbox surface meshes.

This is a source-geometry consistency check, not measured aircraft validation.
mesh_body does not apply ControlSurface deflections: explicitly deform each
section's coordinates first. Check both signs to cover mirrored ailerons.
"""
from pathlib import Path
import sys, json, hashlib, itertools
import numpy as np
import aerosandbox as asb
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'simulation'))
from trainer_3d_model import aircraft, MASS

report = json.loads((ROOT / 'docs/flight-climb-verification.json').read_text(encoding='utf-8'))
envelope = report['runs'][0]['envelope']
parts = {p['id']: p for p in envelope['parts']}
checks = []
for elevator, aileron, rudder in itertools.product([-12, 0, 5], [-4, 0, 4], [-4, 0, 4]):
    plane = aircraft(elevator, aileron, rudder)
    for wing in plane.wings:
        for section in wing.xsecs:
            for control in section.control_surfaces:
                section.airfoil = section.airfoil.add_control_surface(
                    deflection=control.deflection, hinge_point_x=control.hinge_point,
                    modify_coordinates=True, modify_polars=False)
    for name, body in zip(['main-wing', 'horizontal-tail', 'vertical-tail', 'fuselage'], [*plane.wings, *plane.fuselages]):
        points, _ = body.mesh_body(**({'chordwise_resolution': 200} if isinstance(body, asb.Wing) else {'tangential_resolution': 360}))
        body_points = np.asarray(points) * [-1, 1, -1] - np.asarray(MASS['cgBodyM'])
        part = parts[name]
        margin = np.asarray(part['halfSizeM']) - np.abs(body_points - np.asarray(part['centerBodyM']))
        checks.append(dict(component=name, controls=[elevator, aileron, rudder], points=len(points), minimumBoxMarginM=float(margin.min()), passes=bool(np.all(margin >= -1e-12))))
paths = ['simulation/aircraft_model.py', 'simulation/trainer_3d_model.py', 'simulation/runtime/aircraft-clearance.js', 'scripts/verify-clearance-geometry.py']
result = dict(passes=all(c['passes'] for c in checks), aerosandboxVersion=asb.__version__, checks=checks,
    sourceSha256={p: hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths},
    limits='Dense mesh consistency, not proof of measured shape. Clearance is exact for the declared conservative boxes, wheel spheres and swept disk; flexible geometry and landing-gear deflection are not modelled.')
(ROOT/'docs/flight-clearance-geometry-verification.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
print(json.dumps(dict(passes=result['passes'], checks=len(checks), minimumMarginM=min(c['minimumBoxMarginM'] for c in checks))))
if not result['passes']: sys.exit(1)
