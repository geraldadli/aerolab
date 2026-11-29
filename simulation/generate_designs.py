"""Reproducible trainer design library; discrete optimization runs in the browser.

Each geometry gets its own AeroBuildup grid, never a rescaled baseline polar.
The original aircraft_model.py and trainer-v1.json remain unchanged.
"""
from pathlib import Path
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
import numpy as np
import aerosandbox as asb
from aircraft_model import aircraft, metadata, ReferenceAir, CG

ROOT = Path(__file__).resolve().parents[1]
BASE = json.loads((ROOT / 'dist/aircraft-data/trainer-v1.json').read_text())


def plane_for(span, chord_scale, elevator=0):
    original = aircraft(elevator)
    wing = original.wings[0]
    for section in wing.xsecs:
        section.xyz_le[1] *= span / 1.8
        section.chord *= chord_scale
    # Keep tail volume approximately constant as wing area/span/chord change.
    area_ratio = (span / 1.8) * chord_scale
    for section in original.wings[1].xsecs:
        section.xyz_le[1] *= np.sqrt(area_ratio * chord_scale)
        section.chord *= np.sqrt(area_ratio * chord_scale)
    for section in original.wings[2].xsecs:
        section.xyz_le[2] = .03 + (section.xyz_le[2] - .03) * np.sqrt(area_ratio * span / 1.8)
        section.chord *= np.sqrt(area_ratio * span / 1.8)
    return asb.Airplane(name='AeroLab trainer candidate', xyz_ref=CG,
                        wings=original.wings, fuselages=original.fuselages)


def aero(span, chord_scale, reynolds, alpha, elevator, q=0):
    plane = plane_for(span, chord_scale, elevator)
    return asb.AeroBuildup(airplane=plane, op_point=asb.OperatingPoint(
        atmosphere=ReferenceAir(reynolds, plane.c_ref), velocity=20, alpha=alpha, q=q)).run()


def model_for(span, chord_scale, power):
    plane = plane_for(span, chord_scale)
    m = deepcopy(BASE['model'])
    area_ratio = float(plane.s_ref) / BASE['model']['wingAreaM2']
    outer, inner, density = .014, .012, 1500
    spar_per_m = np.pi / 4 * (outer**2 - inner**2) * density
    parts = m['components']
    parts[0]['mass'] = (.55 - spar_per_m * 1.8) * area_ratio + spar_per_m * span
    parts[2]['mass'] = .13 * area_ratio * chord_scale
    # Conservative motor allowance: larger motor/ESC has proportionally more mass.
    parts[4]['mass'] = .18 * power / 350
    # Move the same battery inside the fuselage to retain the original CG.
    battery = parts[3]
    for axis, index in [('x', 0), ('z', 2)]:
        battery[axis] = CG[index] - sum(p['mass'] * (p[axis] - CG[index])
                                        for p in parts if p is not battery) / battery['mass']
    for p, base in zip(parts, BASE['model']['components']):
        p['iyy'] = base['iyy'] * p['mass'] / base['mass']
    m.update(emptyMassKg=sum(p['mass'] for p in parts), spanM=float(plane.b_ref),
             chordM=float(plane.c_ref), wingAreaM2=float(plane.s_ref), maxElectricalPowerW=power)
    m['pitchInertiaKgM2'] = sum(p['iyy'] + p['mass'] * ((p['x']-CG[0])**2 + (p['z']-CG[2])**2) for p in parts)
    for key, wing in zip(['wing', 'horizontalTail', 'verticalTail'], plane.wings):
        m['geometry'][key] = [[*map(float, s.xyz_le), float(s.chord)] for s in wing.xsecs]
    # Uniform half-wing loading, no inertial relief. This is a simple bending check,
    # not a buckling, joint, fatigue or aeroelastic certification model.
    m['structure'] = dict(loadFactor=3.8, allowableStressPa=200e6,
                           sparOuterM=outer, sparInnerM=inner,
                           sectionModulusM3=float(np.pi/64*(outer**4-inner**4)/(outer/2)))
    m['batteryPlacementOK'] = -.25 <= battery['x'] <= .20 and -.06 <= battery['z'] <= .04
    return m


def build():
    axes = BASE['axes']
    aa, ee = np.meshgrid(axes['alphaDeg'], axes['elevatorDeg'], indexing='ij')
    geometries, candidates, checks = {}, [], []
    for span in [1.6, 1.8, 2.0]:
        for chord_scale in [.9, 1., 1.1]:
            key = f's{span:.1f}-c{chord_scale:.1f}'
            is_base = span == 1.8 and chord_scale == 1
            grid = BASE['coefficients'] if is_base else []
            if not is_base:
                for re in axes['reynolds']:
                    values = aero(span, chord_scale, re, aa.ravel(), ee.ravel())
                    values = np.stack([np.asarray(values[k]).reshape(aa.shape) for k in ['CL','CD','Cm']], axis=-1)
                    assert np.isfinite(values).all() and (values[:,:,1] > 0).all()
                    grid.append(values.round(8).tolist())
            ref = aero(span, chord_scale, 350000, 4, 0)
            rate = aero(span, chord_scale, 350000, 4, 0, .1)
            chord = float(plane_for(span, chord_scale).c_ref)
            cmq = float(np.asarray(rate['Cm']-ref['Cm']).item()) / (.1*chord/40)
            plane = plane_for(span, chord_scale)
            stability = asb.AeroBuildup(airplane=plane, op_point=asb.OperatingPoint(
                atmosphere=ReferenceAir(350000, chord), velocity=20,
                alpha=np.array([-6,0,6,12]))).run_with_stability_derivatives(alpha=False,beta=True,p=False,q=False,r=False)
            geometries[key] = dict(coefficients=grid, pitchDampingCmq=cmq,
                                   minimumCnb=float(np.min(stability['Cnb'])))
            for power in [300,350,450]:
                model = model_for(span, chord_scale, power)
                model['pitchDampingCmq'] = cmq
                model['minimumCnb'] = geometries[key]['minimumCnb']
                ident = 'original' if is_base and power == 350 else f'{key}-p{power}'
                model['name'] = 'Original trainer' if ident == 'original' else f'Trainer {span:.1f} m / {power} W'
                candidates.append(dict(id=ident, geometryId=key, model=model))
            # Independent off-grid checks for every generated geometry.
            for re, alpha, elevator in [(180000,3.2,-4.3),(410000,7.7,-10.6)]:
                direct = aero(span,chord_scale,re,alpha,elevator)
                checks.append(dict(geometryId=key,reynolds=re,alphaDeg=alpha,elevatorDeg=elevator,
                                   **{k:float(np.asarray(direct[k]).item()) for k in ['CL','CD','Cm']}))
            print(f'Generated {key}, Cnb min {geometries[key]["minimumCnb"]:.4f}', flush=True)
    result = dict(schemaVersion=1, caseId='trainer-takeoff', generatedAt=datetime.now(timezone.utc).isoformat(),
                  axes=axes, fields=BASE['fields'], provenance={**BASE['provenance'],
                  'designSourceSha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()},
                  geometries=geometries, candidates=candidates,
                  assumptions=BASE['assumptions'] + [
                      'Discrete search of 27 designs: 3 spans, 3 chord scales, 3 motor ratings; not a continuous/global aircraft optimum.',
                      '74 Wh battery and 12-inch propeller fixed; tail area follows wing sizing, battery is repositioned to maintain CG.',
                      'Illustrative 14/12 mm carbon tube, density 1500 kg/m3, allowable bending stress 200 MPa at 3.8 g.',
                      'No spar joints, buckling, torsion, fatigue or dynamic stability validation. Cnb sampled at four angles at Re 350000.'
                  ])
    output = ROOT/'dist/aircraft-data/trainer-designs-v1.json'
    output.write_text(json.dumps(result,separators=(',',':'),allow_nan=False),encoding='utf-8')
    (ROOT/'tests/fixtures/trainer-design-reference.json').write_text(json.dumps(checks),encoding='utf-8')
    print(f'Wrote {len(candidates)} candidates; {output.stat().st_size:,} bytes')


if __name__ == '__main__':
    build()
