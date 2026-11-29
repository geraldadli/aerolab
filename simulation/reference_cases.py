"""Direct AeroSandbox evaluations, independent of the browser interpolation.

Run after modifying the aircraft, then run npm test. These are numerical
cross-checks against the upstream solver, not measurements or validation flights.
"""
from pathlib import Path
import hashlib
import json
import numpy as np
from aircraft_model import coefficients

cases = [(120000,-2.3,1.2),(175000,1.1,-.8),(280000,4.3,-4.2),
         (410000,7.2,-7.7),(640000,10.2,-10.1),(790000,-1.2,2.3),
         (200000,2.7,-3.3),(325000,5.6,-6.4)]
values = np.array(cases)
aero = coefficients(values[:,0], values[:,1], values[:,2])
output = dict(modelSourceSha256=hashlib.sha256(Path(__file__).with_name('aircraft_model.py').read_bytes()).hexdigest(),
    description='Direct AeroSandbox evaluations at off-grid points, without the extra landing gear CD.',
    cases=[dict(reynolds=r,alphaDeg=a,elevatorDeg=e,**{k:float(aero[k][i]) for k in aero}) for i,(r,a,e) in enumerate(cases)])
target=Path(__file__).resolve().parents[1]/'tests/fixtures/aircraft-reference.json'
target.parent.mkdir(exist_ok=True)
target.write_text(json.dumps(output,indent=2),encoding='utf-8')
print(f'Wrote {len(cases)} direct AeroSandbox reference cases.')
