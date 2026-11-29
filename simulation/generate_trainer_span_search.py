"""Build independent AeroSandbox inputs for the offline trainer geometry searches."""
import argparse
from copy import deepcopy
import hashlib
import importlib.metadata as version
from pathlib import Path
import json

import aerosandbox as asb
import numpy as np

from aircraft_model import ReferenceAir
from generate_designs import model_for
from generate_trainer_3d import AXES, FIELDS, GATES, LIMITS, PAIRS, PERTURBATIONS, SCALES, TERMS
from generate_low_re import AXES as LOW_AXES, BOUNDS
from trainer_3d_model import aircraft as trainer_aircraft, model_metadata

ROOT = Path(__file__).resolve().parents[1]
CANDIDATES = {'span-195': (1.95, .9), 'span-200': (2., .9), 'span-205': (2.05, .9)}
for span in (205, 210, 215):
    for chord in (875, 900, 925):
        if (span, chord) != (205, 900):
            CANDIDATES[f's{span}-c{chord}'] = (span / 100, chord / 1000)
RATING = 450


def make_candidate(name):
    span, chord_scale = CANDIDATES[name]
    span_scale = span / 1.8
    horizontal = np.sqrt(span_scale * chord_scale ** 2)
    vertical = np.sqrt(span_scale ** 2 * chord_scale)
    legacy = model_for(span, chord_scale, RATING)
    meta = deepcopy(model_metadata())
    mass = meta['massProperties']
    distributions = mass['components']
    scales = ([chord_scale, span_scale, chord_scale], [1, 1, 1],
              [max(horizontal, vertical), horizontal, vertical], [1, 1, 1],
              [1, 1, 1], [1, 1, 1], [1, 1, 1])
    components = []
    for part, properties, factors in zip(distributions, legacy['components'], scales, strict=True):
        m = properties['mass']
        x, y, z = np.asarray(part['dimensionsM']) * factors
        cg = [-properties['x'], 0, -properties['z']]
        diag = m / 12 * np.array([y*y+z*z, x*x+z*z, x*x+y*y])
        part.update(massKg=m, cgBodyM=cg, dimensionsM=[x, y, z], inertiaBodyKgM2=np.diag(diag).tolist())
        components.append(asb.MassProperties(mass=m, x_cg=cg[0], y_cg=0, z_cg=cg[2],
                                             Ixx=diag[0], Iyy=diag[1], Izz=diag[2]))
    total = sum(components)
    cg = [float(total.x_cg), float(total.y_cg), float(total.z_cg)]
    mass.update(massKg=float(total.mass), cgBodyM=cg,
                inertiaBodyKgM2=np.asarray(total.inertia_tensor).tolist(),
                evidence='Rebuilt component masses, battery placement and assumed uniform-cuboid inertia.')
    origin = [-cg[0], cg[1], -cg[2]]

    def airplane(elevator=0., aileron=0., rudder=0.):
        plane = trainer_aircraft(elevator, aileron, rudder)
        for section in plane.wings[0].xsecs:
            section.xyz_le[1] *= span_scale
            section.chord *= chord_scale
        for section in plane.wings[1].xsecs:
            section.xyz_le[1] *= horizontal
            section.chord *= horizontal
        for section in plane.wings[2].xsecs:
            section.xyz_le[2] = .03 + (section.xyz_le[2] - .03) * vertical
            section.chord *= vertical
        return asb.Airplane(name=name, xyz_ref=origin, wings=plane.wings, fuselages=plane.fuselages)

    neutral = airplane()
    structure = legacy['structure']
    # Same screening calculation as the catalogue under uniform half-wing loading.
    spar_stress = structure['loadFactor'] * total.mass * 9.80665 * neutral.b_ref / 8 / structure['sectionModulusM3']
    meta.update(id='trainer-span-search-v1', momentReferenceBodyM=cg, wingAreaM2=float(neutral.s_ref),
                spanM=float(neutral.b_ref), chordM=float(neutral.c_ref),
                geometry={key: [[float(v) for v in [*s.xyz_le, s.chord, s.twist]] for s in wing.xsecs]
                          for key, wing in zip(['wing','horizontalTail','verticalTail'],neutral.wings,strict=True)},
                search=dict(candidateId=name, nominalSpanM=span, spanScale=span_scale, chordScale=chord_scale,
                            horizontalScale=float(horizontal), verticalScale=float(vertical), ratedElectricalPowerW=RATING,
                            batteryPlacementOK=bool(legacy['batteryPlacementOK']), assumedSparStressPa=float(spar_stress),
                            assumedSparStressLimitPa=structure['allowableStressPa']))
    meta['controls']['aileronSemispanM'] = [.45*span_scale,.90*span_scale]

    def evaluate(reynolds, alphaDeg, elevatorDeg=0., betaDeg=0., aileronDeg=0., rudderDeg=0., pHat=0., qHat=0., rHat=0.):
        plane = airplane(elevatorDeg, aileronDeg, rudderDeg)
        speed = 20.
        result = asb.AeroBuildup(airplane=plane, xyz_ref=origin, op_point=asb.OperatingPoint(
            atmosphere=ReferenceAir(reynolds, plane.c_ref), velocity=speed, alpha=alphaDeg, beta=betaDeg,
            p=pHat*2*speed/plane.b_ref, q=qHat*2*speed/plane.c_ref, r=rHat*2*speed/plane.b_ref)).run()
        qS = .5 * 1.225 * speed**2 * plane.s_ref
        divisors = [qS, qS, qS, qS*plane.b_ref, qS*plane.c_ref, qS*plane.b_ref]
        return np.stack(np.broadcast_arrays(*[np.asarray(value/d, dtype=float)
            for value, d in zip([*result['F_b'], *result['M_b']], divisors, strict=True)]),axis=-1)

    return meta, evaluate


def generate_grid(evaluate, axes):
    shape = tuple(len(axis) for axis in axes.values())
    re, alpha, elevator = (value.ravel() for value in np.meshgrid(*axes.values(), indexing='ij'))

    def run(**patch):
        return evaluate(re, alpha, elevator, **patch).reshape(*shape, 6)

    base = run()
    terms = {(): base}
    odd, even = {}, {}
    for key in PERTURBATIONS:
        scale = SCALES[key]
        plus, minus = run(**{key:scale}), run(**{key:-scale})
        hp, hm = run(**{key:scale/2}), run(**{key:-scale/2})
        odd[key], even[key] = (plus-minus)/2, (plus+minus)/2-base
        cubic = (odd[key]-(hp-hm))*4/3
        quartic = (even[key]-4*((hp+hm)/2-base))*4/3
        terms[(key,)] = odd[key]-cubic
        terms[(key,key)] = even[key]-quartic
        terms[(key,)*3] = cubic
        terms[(key,)*4] = quartic
    print('  sampled single-input terms',flush=True)
    for a,b in PAIRS:
        sa,sb = SCALES[a],SCALES[b]
        pp,pm,mp,mm = (run(**{a:sa*i,b:sb*j}) for i,j in [(1,1),(1,-1),(-1,1),(-1,-1)])
        terms[(a,b)] = (pp-pm-mp+mm)/4
        terms[(a,a,b)] = (pp-pm+mp-mm)/4-odd[b]
        terms[(a,b,b)] = (pp+pm-mp-mm)/4-odd[a]
        terms[(a,a,b,b)] = (pp+pm+mp+mm)/4-base-even[a]-even[b]
    return np.stack([terms[tuple(term)] for term in TERMS],axis=-2).round(12)


def build(name, destination):
    if version.version('aerosandbox') != '4.2.10' or version.version('neuralfoil') != '0.3.3':
        raise RuntimeError('Use the pinned AeroSandbox / NeuralFoil environment.')
    meta, evaluate = make_candidate(name)
    files = ['generate_trainer_span_search.py','generate_designs.py','trainer_3d_model.py',
             'aircraft_model.py','generate_trainer_3d.py','generate_low_re.py']
    provenance = dict(aerosandboxVersion=version.version('aerosandbox'), neuralfoilVersion=version.version('neuralfoil'),
                      sourceSha256={'simulation/'+p:hashlib.sha256((ROOT/'simulation'/p).read_bytes()).hexdigest() for p in files})
    destination.mkdir(parents=True, exist_ok=True)
    candidate = destination/name
    candidate.mkdir(exist_ok=True)
    rng = np.random.default_rng(20261117)
    for regime, axes, bounds, identity in [('high', AXES, LIMITS, 'trainer-span-search-v1'),
                                           ('low', LOW_AXES, BOUNDS, 'trainer-low-re-v1')]:
        print(f'{name}, {regime}: {meta["massProperties"]["massKg"]:.4f} kg',flush=True)
        grid = generate_grid(evaluate, axes)
        data = dict(schemaVersion=1,id=identity,fields=FIELDS,axes=axes,terms=TERMS,scales=SCALES,
                    limits=bounds,model=meta,verificationGates=GATES,provenance=provenance,coefficients=grid.tolist())
        (candidate/f'{regime}.json').write_text(json.dumps(data,separators=(',',':'),allow_nan=False),encoding='utf-8')
        points = {key:rng.uniform(*bounds[key],size=160) for key in ['alphaDeg','elevatorDeg',*PERTURBATIONS]}
        points['reynolds'] = np.exp(rng.uniform(*np.log(bounds['reynolds']),size=160))
        expected = evaluate(**points)
        held_out = [dict(point={key:float(value[i]) for key,value in points.items()},coefficients=expected[i].tolist())
                    for i in range(len(expected))]
        (candidate/f'{regime}-holdout.json').write_text(json.dumps(held_out,separators=(',',':'),allow_nan=False),encoding='utf-8')
        print(f'{name}, {regime}: saved grid and {len(expected)} held-out checks',flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate', choices=CANDIDATES)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    build(args.candidate,args.destination)
