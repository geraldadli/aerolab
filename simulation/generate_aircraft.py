"""Generate the reproducible whole-aircraft coefficient grid for the browser solver."""
from pathlib import Path
import argparse, hashlib, importlib.metadata, json
from datetime import datetime, timezone
import numpy as np
from aircraft_model import coefficients, metadata

def build():
    re = [10000,25000,50000,75000,100000,150000,225000,350000,550000,850000,1300000]
    alpha = np.arange(-8, 14.001, .5).tolist()
    elevator = np.arange(-25, 25.001, 2.5).tolist()
    aa, ee = np.meshgrid(alpha, elevator, indexing='ij')
    grid = []
    for r in re:
        aero = coefficients(r, aa.ravel(), ee.ravel())
        values = np.stack([aero[k].reshape(len(alpha),len(elevator)) for k in ['CL','CD','Cm']], axis=-1)
        if not np.isfinite(values).all() or (values[:,:,1] <= 0).any():
            raise ValueError('Nonphysical or nonfinite aerodynamic grid')
        grid.append(values.round(8).tolist())
        print(f'Generated Re {r:,}', flush=True)
    base = coefficients(350000, 4, 0, 0)
    rate = coefficients(350000, 4, 0, .1)
    model = metadata()
    cmq = float((rate['Cm'] - base['Cm']).item()) / (.1 * model['chordM'] / 40)
    model['pitchDampingCmq'] = cmq
    return dict(schemaVersion=1, generatedAt=datetime.now(timezone.utc).isoformat(),
        model=model, axes=dict(reynolds=re,alphaDeg=alpha,elevatorDeg=elevator),
        fields=['CL','CD','Cm'], coefficients=grid,
        provenance=dict(aerosandboxVersion=importlib.metadata.version('aerosandbox'),
            neuralfoilVersion=importlib.metadata.version('neuralfoil'),
            repository='https://github.com/peterdsharpe/AeroSandbox',
            example='https://github.com/peterdsharpe/AeroSandbox/blob/master/docs/book/06-aircraft-aerodynamics.qmd',
            modelSourceSha256=hashlib.sha256(Path(__file__).with_name('aircraft_model.py').read_bytes()).hexdigest(),
            solver='AeroBuildup; incompressible whole-aircraft coefficients; log(Re)/angle/elevator interpolation'),
        limits=dict(alphaWorkingDeg=[-6,12], elevatorDeg=[-25,25], altitudeM=[0,3000],
                    temperatureC=[-10,40], headwindMs=[-6,8], payloadKg=[0,1.2], airspeedMs=[8,30]),
        assumptions=[
            'Illustrative trainer, not a reproduction of a measured aircraft; no flight-test validation.',
            'Payload is secured at the empty-aircraft CG; its addition does not change the CG.',
            'Fixed NACA 2412 wing, NACA 0012 tails, fuselage and explicit component masses.',
            'Incompressible AeroBuildup coefficients; supported user speeds are below Mach 0.1.',
            'Dry, level, paved runway; rolling coefficient 0.035; extra gear CD 0.012.',
            'Ideal actuator-disk propeller with fixed efficiency factors; no measured motor/prop map.',
            'Takeoff includes pitch motion and bounded elevator control in a 2D rigid-body model.',
            'Steady runway-aligned wind only; no crosswind, gusts, ground effect, propwash or structural flexibility.',
            'Pitch damping uses one nominal AeroBuildup derivative; other unsteady aerodynamic effects are omitted.',
            'Working-angle limit is an application policy, not an experimentally established stall boundary.',
        ])

if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',default=str(Path(__file__).resolve().parents[1]/'dist/aircraft-data/trainer-v1.json'))
    args=parser.parse_args()
    output=Path(args.output); output.parent.mkdir(parents=True,exist_ok=True)
    data=build(); output.write_text(json.dumps(data,separators=(',',':'),allow_nan=False),encoding='utf-8')
    print(f'Wrote {output} ({output.stat().st_size:,} bytes)')
