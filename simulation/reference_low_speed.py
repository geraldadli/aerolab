"""Compare the assumed low-speed model against direct AeroBuildup, not measurements.

This fixture is a discrepancy ledger, NOT a passing accuracy test. The browser
approximation is deliberately independent and does not fit these sample values.
"""
from pathlib import Path
import hashlib
import json
import importlib.metadata as metadata
import numpy as np
from trainer_3d_model import evaluate, model_metadata

ROOT = Path(__file__).resolve().parents[1]

def build():
    if metadata.version('aerosandbox') != '4.2.10':
        raise RuntimeError('Use pinned AeroSandbox 4.2.10.')
    model = model_metadata()
    rho, mu = 1.225, 1.789e-5
    points = []
    for speed in [1., 2., 4., 6., 8., 9., 10.]:
        for alpha in [0., 4.]:
            re = rho * speed * model['chordM'] / mu
            c = evaluate(re, alpha).reshape(6)
            qs = .5 * rho * speed**2 * model['wingAreaM2']
            points.append(dict(speedMs=speed, alphaDeg=alpha, reynolds=re,
                forceBodyN=(c[:3]*qs).tolist(),
                momentBodyNm=(c[3:]*qs*np.array([model['spanM'], model['chordM'], model['spanM']])).tolist()))
    paths=['simulation/reference_low_speed.py','simulation/trainer_3d_model.py','simulation/aircraft_model.py']
    result=dict(schemaVersion=1,aerosandboxVersion=metadata.version('aerosandbox'),densityKgM3=rho,dynamicViscosityPaS=mu,
        sourceSha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths},points=points,
        scope='Discrepancy ledger only. Direct AeroBuildup at low Reynolds number is not measured low-speed validation. No accuracy pass/fail gate.')
    (ROOT/'tests/fixtures/low-speed-model-comparison-v1.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(f'Generated {len(points)} direct low-speed comparison points.')

if __name__=='__main__':build()
