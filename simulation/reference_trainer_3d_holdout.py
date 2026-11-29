"""Recheck initial validation plus a fresh batch after Reynolds-grid refinement."""
from pathlib import Path
import hashlib
import json
import numpy as np
from trainer_3d_model import LIMITS, evaluate
from generate_trainer_3d import source_hashes, GATES

ROOT=Path(__file__).resolve().parents[1]

def build():
    points=[]
    for i in range(1000):
        if i in (0,500): rng=np.random.default_rng(20261117 + i//500)
        values={k:float(rng.uniform(*bounds)) for k,bounds in LIMITS.items() if k!='airspeedMs'}
        values['reynolds']=float(np.exp(rng.uniform(np.log(100000),np.log(800000))))
        points.append(dict(id=f'fresh-{i:03}',input=values))
    values=evaluate(**{k:np.array([p['input'][k] for p in points]) for k in points[0]['input']}).reshape(-1,6)
    for point,coefficients in zip(points,values):point['coefficients']=coefficients.tolist()
    result=dict(schemaVersion=1,id='trainer-3d-v1',seeds=[20261117,20261118],recheckedPoints=500,freshPoints=500,gates=GATES,sourceSha256=source_hashes(),
        generatorSha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),points=points,
        scope='First 500 rechecked after Reynolds-grid refinement; second 500 fresh validation. Not physical measurements.')
    (ROOT/'tests/fixtures/trainer-3d-holdout-v1.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(f'Generated {len(points)} direct checks: 500 rechecked and 500 fresh.')

if __name__=='__main__':build()
