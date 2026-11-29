"""Check an illustrative bonded joiner and four-bolt trainer root flange."""

import argparse
from hashlib import sha256
import json
from math import hypot, isclose, pi, sqrt
from pathlib import Path


REPO = Path(__file__).resolve().parents[1]
LAYOUT = {
    'stubDiameterM': .0116,
    'sparInnerDiameterM': .012,
    'sparOuterDiameterM': .014,
    'bondOverlapM': .075,
    'flangeWidthM': .040,
    'flangeHeightM': .036,
    'flangeThicknessM': .005,
    'backingThicknessM': .004,
    'boltPitchChordM': .028,
    'boltPitchVerticalM': .024,
    'boltDiameterM': .003,
    'holeDiameterM': .0034,
    'flangeStripWidthM': .012,
}
MATERIALS = {
    'aluminum': '6061-T6, representative bar and plate',
    'aluminumYieldReferencePa': 240e6,
    'fastener': 'M3 x 0.5 A2-70 stainless through bolts and full-height nuts',
    'fastenerProofStressPa': 450e6,
    'fastenerThreadStressAreaM2': 5.03e-6,
    'bond': 'DP420-type structural epoxy, demand only for this interface',
}
SHOULDER_MULTIPLIERS = (1., 1.5, 2.)
REFERENCE_SHOULDER_MULTIPLIER = 1.5
EXTRA_LOAD_FACTOR = 1.5
SOURCES = {
    'aluminum': 'https://www.hydro.com/globalassets/01-products--services/extruded-profiles/americas/ena-resources/alloy-data-sheets/hydro_2019_data_sheet_6061.pdf',
    'fastener': 'https://media.bossard.com/global-en/-/media/bossard-group/website/documents/technical-resources/en/f-021-en.pdf',
    'fastenerStressArea': 'https://www.jungkum.com/en/tech/a2-strength-grades',
    'bond': 'https://www.3m.com/mws/media/66998O/microsoft-word-97106-doc.pdf',
    'boltGroup': 'https://ntrs.nasa.gov/citations/19900009424',
}


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def bond_demand(force, bending, torque, diameter, overlap):
    # A linear spanwise transfer represents radial bearing and tension around
    # the bonded cylinder. Integrating the line load returns the given root wrench.
    gradient = 12*(bending-force*overlap/2)/overlap**3
    inner = force/overlap-gradient*overlap/2
    outer = inner+gradient*overlap
    assert isclose((inner+outer)*overlap/2, force, abs_tol=1e-9)
    assert isclose(inner*overlap**2/2+gradient*overlap**3/3, bending, abs_tol=1e-9)
    radius = diameter/2
    # A cosine around the perimeter has an integrated vertical component of pi*r.
    radial = max(abs(inner), abs(outer))/(pi*radius)
    torsional_shear = abs(torque)/(2*pi*radius**2*overlap)
    return dict(inboardTransferNPerM=inner, outboardTransferNPerM=outer,
                peakNominalRadialTractionPa=radial, nominalTorsionalShearPa=torsional_shear)


def bolt_group(force, bending, torque, layout):
    x_pitch, z_pitch = layout['boltPitchChordM'], layout['boltPitchVerticalM']
    positions = [(x, z) for x in (-x_pitch/2, x_pitch/2) for z in (-z_pitch/2, z_pitch/2)]
    polar_sum = sum(x*x+z*z for x, z in positions)
    tension_each = abs(bending)/(2*z_pitch)
    tension_z = -z_pitch/2 if bending >= 0 else z_pitch/2
    stress_area = MATERIALS['fastenerThreadStressAreaM2']
    diameter = layout['boltDiameterM']
    backing = layout['backingThicknessM']
    edge = min(layout['flangeWidthM']-x_pitch, layout['flangeHeightM']-z_pitch)/2
    ligament = edge-layout['holeDiameterM']/2
    assert ligament > 0
    bolts = []
    for x, z in positions:
        sx = torque*z/polar_sum
        sz = force/4-torque*x/polar_sum
        tension = tension_each if z == tension_z else 0.
        shear = hypot(sx, sz)
        equiv_stress = hypot(tension, sqrt(3)*shear)/stress_area
        lever = hypot(x, z)-layout['stubDiameterM']/2
        flange_stress = 6*tension*lever/(layout['flangeStripWidthM']*layout['flangeThicknessM']**2)
        bolts.append(dict(chordwiseM=x, verticalM=z, shearChordwiseN=sx, shearVerticalN=sz,
                          tensionN=tension, totalShearN=shear, equivalentStressPa=equiv_stress,
                          backingHoleBearingPa=shear/(backing*diameter),
                          backingEdgeShearPa=shear/(2*backing*ligament),
                          nominalFlangeStripBendingPa=flange_stress))
    compression = 2*tension_each
    compression_z = -tension_z
    assert isclose(sum(row['tensionN'] for row in bolts), compression, abs_tol=1e-9)
    assert isclose(-sum(row['verticalM']*row['tensionN'] for row in bolts)+compression_z*compression,
                   bending, abs_tol=1e-9)
    assert isclose(sum(row['shearChordwiseN'] for row in bolts), 0., abs_tol=1e-9)
    assert isclose(sum(row['shearVerticalN'] for row in bolts), force, abs_tol=1e-9)
    assert isclose(sum(row['verticalM']*row['shearChordwiseN']-row['chordwiseM']*row['shearVerticalN']
                       for row in bolts), torque, abs_tol=1e-9)
    return dict(bolts=bolts, flangeCompressionN=compression, flangeCompressionAtVerticalM=compression_z,
                peakTensionN=tension_each, **{key: max(row[field] for row in bolts) for key, field in (
                    ('peakShearN', 'totalShearN'), ('peakEquivalentStressPa', 'equivalentStressPa'),
                    ('peakBackingHoleBearingPa', 'backingHoleBearingPa'),
                    ('peakBackingEdgeShearPa', 'backingEdgeShearPa'),
                    ('peakNominalFlangeStripBendingPa', 'nominalFlangeStripBendingPa'))})


def analyze_root(loads, layout):
    force, bending, torque = (loads[key] for key in ('rootShearN', 'rootBendingNm', 'rootTorqueNm'))
    diameter, overlap = layout['stubDiameterM'], layout['bondOverlapM']
    assert force > 0 and 2*bending >= force*overlap  # This load range has peak bending at the shoulder.
    bending_stress = 32*bending/(pi*diameter**3)
    torsion_stress = 16*abs(torque)/(pi*diameter**3)
    transverse_shear_bound = 4*force/(3*pi*(diameter/2)**2)
    # Adding the two shear maxima is an envelope for the circular section.
    nominal = hypot(bending_stress, sqrt(3)*(torsion_stress+transverse_shear_bound))
    shoulder = REFERENCE_SHOULDER_MULTIPLIER*nominal
    flange_bending = bending+force*layout['flangeThicknessM']
    bolts = bolt_group(force, flange_bending, torque, layout)
    aluminum_yield = MATERIALS['aluminumYieldReferencePa']
    bolt_proof = MATERIALS['fastenerProofStressPa']
    ratios = {
        'joinerShoulder': shoulder/aluminum_yield,
        'fastener': bolts['peakEquivalentStressPa']/bolt_proof,
        'flangeStrip': bolts['peakNominalFlangeStripBendingPa']/aluminum_yield,
        # Compare nominal hole-bearing stress to the uniaxial yield reference as a screen.
        'backingHoleBearing': bolts['peakBackingHoleBearingPa']/aluminum_yield,
        'backingEdgeShear': sqrt(3)*bolts['peakBackingEdgeShearPa']/aluminum_yield,
    }
    return dict(input=dict(wingNormalForceN=force, bendingNm=bending, twistNm=torque),
                joiner=dict(nominalBendingPa=bending_stress, nominalTorsionalShearPa=torsion_stress,
                            nominalTransverseShearBoundPa=transverse_shear_bound, nominalEquivalentBoundPa=nominal,
                            shoulderEquivalentBoundPa=shoulder,
                            shoulderEquivalentAtExtraLoadPa=shoulder*EXTRA_LOAD_FACTOR,
                            multiplierAtYield=aluminum_yield/nominal,
                            shoulderSensitivity=[dict(multiplier=k, stressPa=k*nominal) for k in SHOULDER_MULTIPLIERS]),
                bond=bond_demand(force, bending, torque, diameter, overlap),
                flangeBendingAtBoltPlaneNm=flange_bending, flange=bolts, metalDemandRatios=ratios,
                largestMetalDemand=max(ratios, key=ratios.get))


def verify():
    layout = LAYOUT
    shear = bolt_group(40., 0., 0., layout)
    assert all(row['tensionN'] == 0 and row['totalShearN'] == 10 for row in shear['bolts'])
    bending = bolt_group(0., 24., 0., layout)
    assert isclose(bending['peakTensionN'], 500.) and bending['peakShearN'] == 0
    torque = bolt_group(0., 0., 2., layout)
    assert all(isclose(row['totalShearN'], torque['peakShearN']) for row in torque['bolts'])
    length = layout['bondOverlapM']
    bond = bond_demand(30., 30.*length/2, 1., layout['stubDiameterM'], length)
    assert isclose(bond['inboardTransferNPerM'], 30./length)
    assert isclose(bond['outboardTransferNPerM'], 30./length)


def study(twist):
    assert twist['candidateId'] == 's215-c875' and twist['rootStationFromCentrelineM'] == .06
    assert [row['windMs'] for row in twist['departures']] == [0., -.1, .1]
    assert twist['static']['referenceLoadFactor'] == 3.8
    cases = []
    for row in [*twist['departures'], twist['static']]:
        halves = {side: analyze_root(row['halves'][side], LAYOUT) for side in ('left', 'right')}
        cases.append(dict(name=row['name'], halves=halves))
    assert cases[-1]['halves']['left'] == cases[-1]['halves']['right']
    layout = {**LAYOUT, 'radialBondThicknessM': (LAYOUT['sparInnerDiameterM']-LAYOUT['stubDiameterM'])/2}
    return dict(schemaVersion=1, candidateId=twist['candidateId'], geometry=layout, materialAssumptions=MATERIALS,
                rootStationFromCentrelineM=twist['rootStationFromCentrelineM'],
                referenceShoulderMultiplier=REFERENCE_SHOULDER_MULTIPLIER, extraLoadFactor=EXTRA_LOAD_FACTOR,
                sources=SOURCES, cases=cases)


def plot(report, path):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    layout = report['geometry']
    fig, (span, face) = plt.subplots(1, 2, figsize=(9.4, 4.4), layout='constrained',
                                    gridspec_kw={'width_ratios': [1.5, 1]})
    fig.suptitle('2.15 m trainer · modeled root attachment', fontsize=15, fontweight='bold')
    length = layout['bondOverlapM']*1000
    flange = layout['flangeThicknessM']*1000
    backing = layout['backingThicknessM']*1000
    rod_radius = layout['stubDiameterM']*500
    tube_radius = layout['sparOuterDiameterM']*500
    span.add_patch(Rectangle((-flange-backing, -18), backing, 36, color='#b9c3ce'))
    span.add_patch(Rectangle((-flange, -18), flange, 36, color='#28678f'))
    span.add_patch(Rectangle((0, -rod_radius), length, 2*rod_radius, color='#28678f'))
    span.add_patch(Rectangle((0, -6), length, 12, fill=False, edgecolor='#bd611e', linewidth=1.7))
    span.hlines([-tube_radius, tube_radius], 0, 90, color='#334155', linewidth=2)
    span.annotate('Bond overlap · 75 mm', xy=(length/2, 6), xytext=(length/2, 20), ha='center',
                  arrowprops={'arrowstyle': '-', 'color': '#855121'})
    span.annotate('11.6 mm aluminum stub', xy=(40, 0), xytext=(40, -24), ha='center',
                  arrowprops={'arrowstyle': '-', 'color': '#334155'})
    span.text(-9, 25, 'Fuselage', fontsize=9); span.text(76, 11, 'Spar tube', fontsize=9)
    span.set(title='Spanwise section', xlim=(-16, 97), ylim=(-29, 32), aspect='equal')
    face.add_patch(Rectangle((-20, -18), 40, 36, fc='#e5edf4', ec='#334155', lw=1.2))
    face.add_patch(Circle((0, 0), rod_radius, color='#28678f'))
    x_pitch, z_pitch = (layout[key]*500 for key in ('boltPitchChordM', 'boltPitchVerticalM'))
    for x in (-x_pitch, x_pitch):
        for z in (-z_pitch, z_pitch):
            face.add_patch(Circle((x, z), layout['holeDiameterM']*500, color='#334155'))
    face.text(0, -23, '4 × M3 · 28 × 24 mm pattern', ha='center', fontsize=9)
    face.set(title='Flange face', xlim=(-24, 24), ylim=(-27, 23), aspect='equal')
    for axis in (span, face):
        axis.axis('off')
    fig.savefig(path, dpi=175)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('diagram', type=Path)
    args = parser.parse_args()
    verify()
    loads_file = REPO/'docs/trainer-wing-twist-results.json'
    earlier = json.loads(loads_file.read_text(encoding='utf-8'))
    for name, expected in earlier['sourceSha256'].items():
        assert digest(REPO/name) == expected, name
    report = study(earlier)
    report.update(sourceSha256={str(file.relative_to(REPO).as_posix()): digest(file)
                                for file in (Path(__file__).resolve(), loads_file)})
    plot(report, args.diagram)
    args.results.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print('Verified direct shear, pure bending, pure torque, and bond equilibrium.')
