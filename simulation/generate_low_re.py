"""Versioned low-Re extension. Never rewrites stage 1C data or source.

Same 85-term representation, directly sampled from AeroBuildup. Reference cases
are separate evaluations, not interpolation outputs or coefficient fit targets.
"""
from pathlib import Path
import hashlib
import importlib.metadata as metadata
import itertools
import json
import numpy as np
from trainer_3d_model import FIELDS, PERTURBATIONS, LIMITS, evaluate, model_metadata
from generate_trainer_3d import TERMS, PAIRS, SCALES, GATES

ROOT=Path(__file__).resolve().parents[1]
RE_NODES=[20000.,25000.,31500.,40000.,50000.,63000.,80000.,100000.]
AXES=dict(reynolds=sorted(RE_NODES+[float(np.sqrt(a*b)) for a,b in zip(RE_NODES,RE_NODES[1:])]),
          alphaDeg=np.arange(-4,8.01,.5).tolist(),elevatorDeg=np.arange(-12,5.01,1).tolist())
BOUNDS={**{k:v for k,v in LIMITS.items() if k!='airspeedMs'},'reynolds':[20000.,100000.]}
MODEL_ID='trainer-low-re-v1'

def hashes():
    paths=['simulation/generate_low_re.py','simulation/trainer_3d_model.py','simulation/generate_trainer_3d.py','simulation/aircraft_model.py']
    return {p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}

def build():
    if metadata.version('aerosandbox')!='4.2.10':raise RuntimeError('Use AeroSandbox 4.2.10.')
    aa,ee=np.meshgrid(AXES['alphaDeg'],AXES['elevatorDeg'],indexing='ij');grids=[]
    for re in AXES['reynolds']:
        def run(patch):return evaluate(re,aa.ravel(),ee.ravel(),**patch).reshape(*aa.shape,6)
        base=run({});values={():base};odd={};even={}
        for key in PERTURBATIONS:
            plus=run({key:SCALES[key]});minus=run({key:-SCALES[key]})
            hp=run({key:SCALES[key]/2});hm=run({key:-SCALES[key]/2})
            odd[key]=(plus-minus)/2;even[key]=(plus+minus)/2-base
            cubic=(odd[key]-(hp-hm))*4/3;quartic=(even[key]-4*((hp+hm)/2-base))*4/3
            values[(key,)]=odd[key]-cubic;values[(key,key)]=even[key]-quartic
            values[(key,)*3]=cubic;values[(key,)*4]=quartic
        for a,b in PAIRS:
            pp=run({a:SCALES[a],b:SCALES[b]});pm=run({a:SCALES[a],b:-SCALES[b]})
            mp=run({a:-SCALES[a],b:SCALES[b]});mm=run({a:-SCALES[a],b:-SCALES[b]})
            values[(a,b)]=(pp-pm-mp+mm)/4
            values[(a,a,b)]=(pp-pm+mp-mm)/4-odd[b]
            values[(a,b,b)]=(pp+pm-mp-mm)/4-odd[a]
            values[(a,a,b,b)]=(pp+pm+mp+mm)/4-base-even[a]-even[b]
        grid=np.stack([values[tuple(t)] for t in TERMS],axis=-2)
        if not np.isfinite(grid).all():raise RuntimeError('Nonfinite low-Re coefficients.')
        grids.append(grid.round(12).tolist());print(f'Generated low-Re {re:g}',flush=True)
    data=dict(schemaVersion=1,id=MODEL_ID,fields=FIELDS,axes=AXES,terms=TERMS,scales=SCALES,limits=BOUNDS,
        model=model_metadata(),coefficients=grids,verificationGates=GATES,
        provenance=dict(aerosandboxVersion=metadata.version('aerosandbox'),neuralfoilVersion=metadata.version('neuralfoil'),
            sourceSha256=hashes(),repository='https://github.com/peterdsharpe/AeroSandbox',
            scope='Direct AeroBuildup low-Re extension; numerical agreement, not measured validation.'))
    path=ROOT/'simulation/data/trainer-low-re-v1.json';path.write_text(json.dumps(data,separators=(',',':'),allow_nan=False)+'\n',encoding='utf-8')
    references();print(f'Wrote {path.stat().st_size:,} bytes.',flush=True)

def references(seed=20261119,filename='trainer-low-re-reference-v1.json',corners=True):
    rng=np.random.default_rng(seed);points=[];keys=[k for k in BOUNDS if k!='airspeedMs']
    for i in range(500):
        p={k:float(rng.uniform(*BOUNDS[k])) for k in keys}
        p['reynolds']=float(np.exp(rng.uniform(np.log(20000),np.log(100000))))
        points.append(dict(id=f'random-{seed}-{i}',input=p))
    if corners:
        for i,sides in enumerate(itertools.product([0,1],repeat=len(keys))):
            points.append(dict(id=f'corner-{i}',input={k:BOUNDS[k][side] for k,side in zip(keys,sides)}))
    values=evaluate(**{k:np.array([p['input'][k] for p in points]) for k in keys}).reshape(-1,6)
    for p,c in zip(points,values):p['coefficients']=c.tolist()
    out=dict(schemaVersion=1,id=MODEL_ID,seed=seed,sourceSha256=hashes(),gates=GATES,points=points)
    (ROOT/'tests/fixtures'/filename).write_text(json.dumps(out,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(f'Generated {len(points)} direct checks, seed {seed}.',flush=True)

if __name__=='__main__':build()
