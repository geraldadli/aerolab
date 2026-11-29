"""Resolve the winning trainer's wing loads and model spar bending offline."""
import argparse
import hashlib
from importlib.metadata import version
import json
from pathlib import Path

import aerosandbox as asb
import numpy as np

from generate_designs import model_for
from trainer_3d_model import aircraft


GRAVITY = 9.80665
RESOLUTIONS = (16, 32, 64)
MODULUS_PA = 110e9
LOWER_STIFFNESS_PA = 64e9
MATERIAL_SOURCE = 'https://fibrolux.com/en/products/grp-profiles/carbon-profiles/pultruded-carbon.html'
LOWER_STIFFNESS_SOURCE = 'https://media.easycomposites.co.uk/datasheets/EC-TDS-Carbon-Fibre-Woven-Finish-Tube.pdf'
SOLVER_SOURCE = 'https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/lifting_line.py'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class StudyAir(asb.Atmosphere):
    def __init__(self, density, viscosity):
        super().__init__(altitude=0)
        self.rho = density
        self.mu = viscosity

    def density(self):
        return self.rho

    def dynamic_viscosity(self):
        return self.mu

    def speed_of_sound(self):
        return 1e9


def operating_point(model, snapshot):
    controls = snapshot['conditions']
    template = aircraft(controls['elevatorDeg'], controls['aileronDeg'], controls['rudderDeg'])
    for wing, geometry_key in zip(template.wings, ('wing', 'horizontalTail', 'verticalTail'), strict=True):
        for section, row in zip(wing.xsecs, model['geometry'][geometry_key], strict=True):
            section.xyz_le = np.asarray(row[:3])
            section.chord, section.twist = row[3:]
    cg = np.asarray(model['momentReferenceBodyM']) * [-1, 1, -1]
    plane = asb.Airplane(name='s215-c875', xyz_ref=cg, wings=template.wings, fuselages=template.fuselages)
    np.testing.assert_allclose([plane.s_ref, plane.b_ref, plane.c_ref],
                               [model['wingAreaM2'], model['spanM'], model['chordM']], rtol=1e-12)
    p, q, r = snapshot['bodyRatesRadS']
    op = asb.OperatingPoint(atmosphere=StudyAir(snapshot['densityKgM3'], snapshot['dynamicViscosityPaS']),
                            velocity=snapshot['airspeedMs'], alpha=controls['alphaDeg'],
                            beta=controls['betaDeg'], p=p, q=q, r=r)
    return plane, op


def strip_forces(plane, op, resolution):
    analysis = asb.LiftingLine(airplane=plane, op_point=op, spanwise_resolution=resolution,
                               spanwise_spacing_function=np.linspace)
    result = analysis.run()
    centers = analysis.vortex_centers
    velocity = analysis.get_velocity_at_points(centers, analysis.vortex_strengths)
    # Use the circulation component for the shape and check the amount of
    # body-normal profile drag omitted. The strip sum is matched separately.
    circulation = np.asarray(analysis.vortex_strengths).reshape(-1, 1)
    forces = op.atmosphere.density() * np.cross(velocity, analysis.vortex_bound_leg) * circulation
    total_normal = np.asarray(result['wing_aero'].F_g[2]).item()
    assert abs(forces[:, 2].sum()-total_normal) < .01*abs(total_normal)
    wing_count = (len(plane.wings[0].xsecs) - 1) * resolution * 2
    left_y = analysis.left_vortex_vertices[:wing_count, 1]
    right_y = analysis.right_vortex_vertices[:wing_count, 1]
    assert np.all(left_y * right_y >= -1e-12), 'Main-wing strip crossed the centreline.'
    lo = np.minimum(abs(left_y), abs(right_y))
    hi = np.maximum(abs(left_y), abs(right_y))
    sections = plane.wings[0].subdivide_sections(ratio=resolution, spacing_function=analysis.spanwise_spacing_function)
    edges = np.array([section.xyz_le[1] for section in sections.xsecs])
    halves = {}
    for side, sign in [('left', -1), ('right', 1)]:
        indices = np.flatnonzero(sign * centers[:wing_count, 1] > 0)
        order = indices[np.argsort(lo[indices])]
        assert len(order) == wing_count//2
        np.testing.assert_allclose(hi[order[:-1]], lo[order[1:]], atol=1e-12)
        np.testing.assert_allclose(lo[order], edges[:-1], atol=.001)
        np.testing.assert_allclose(hi[order], edges[1:], atol=.001)
        halves[side] = (edges, forces[order, 2])
    return halves


def cantilever(edges, force_per_m, stiffness):
    """Exact integration within each constant-load strip, positive upward."""
    widths = np.diff(edges)
    force = force_per_m * widths
    shear = np.r_[np.cumsum(force[::-1])[::-1], 0.]
    moment_increments = (shear[1:] + force/2)*widths
    moment = np.r_[np.cumsum(moment_increments[::-1])[::-1], 0.]
    np.testing.assert_allclose(moment[0], np.dot(force, (edges[1:] + edges[:-1])/2), atol=1e-10)
    angle = np.r_[0., np.cumsum((moment[:-1]*widths - shear[:-1]*widths**2/2 + force_per_m*widths**3/6)/stiffness)]
    displacement = np.r_[0., np.cumsum(angle[:-1]*widths + (moment[:-1]*widths**2/2 -
                              shear[:-1]*widths**3/6 + force_per_m*widths**4/24)/stiffness)]
    return shear, moment, angle, displacement


def check_beam():
    length, load, stiffness = 1.075, 20., 95.
    edges = np.r_[0., .017, .21, .7, length]
    shear, moment, angle, displacement = cantilever(edges, np.full(len(edges)-1, load), stiffness)
    np.testing.assert_allclose(shear, load*(length-edges), atol=1e-13)
    np.testing.assert_allclose(moment, load*(length-edges)**2/2, atol=1e-13)
    np.testing.assert_allclose(angle[-1], load*length**3/(6*stiffness))
    np.testing.assert_allclose(displacement[-1], load*length**4/(8*stiffness))


def response(halves, total_target, inertia_per_m, inertia, modulus=MODULUS_PA):
    raw_force = sum(forces.sum() for _, forces in halves.values())
    assert raw_force > 0 and total_target > 0
    scale = total_target/raw_force
    output = {}
    for side, (edges, forces) in halves.items():
        aero = forces * scale / np.diff(edges)
        net = aero - inertia_per_m
        shear, moment, angle, bend = cantilever(edges, net, modulus*inertia)
        radius = .007  # Outer radius follows the existing 14 mm design.
        midpoint = (edges[:-1]+edges[1:])/2
        output[side] = dict(
            aeroForceN=float(np.dot(aero, np.diff(edges))), rootShearN=float(shear[0]),
            rootMomentNm=float(moment[0]), rootStressPa=float(moment[0]*radius/inertia),
            peakAbsBendingStressPa=float(np.max(abs(moment))*radius/inertia),
            tipBendM=float(bend[-1]), tipSlopeDeg=float(np.rad2deg(angle[-1])),
            tipBendAt64GPaM=float(bend[-1]*modulus/LOWER_STIFFNESS_PA),
            inboardHalfLoadFraction=float(np.dot(aero, np.clip(edges[-1]/2-edges[:-1], 0, np.diff(edges))) /
                                           np.dot(aero, np.diff(edges))),
            loadCentroidFromRootM=float(np.dot(aero*np.diff(edges), midpoint)/np.dot(aero, np.diff(edges))),
            edgesM=edges.tolist(), aerodynamicNPerM=aero.tolist(), netNPerM=net.tolist(),
            shearN=shear.tolist(), momentNm=moment.tolist(), bendM=bend.tolist())
    np.testing.assert_allclose(sum(side['aeroForceN'] for side in output.values()), total_target, atol=1e-9)
    return dict(inputStripForceSumN=float(raw_force), appliedScale=float(scale),
                mainWingLoadN=float(total_target), inertiaNPerM=float(inertia_per_m), halves=output)


def study(data):
    assert data['candidateId'] == 's215-c875'
    assert [row['windMs'] for row in data['snapshots']] == [0., -.1, .1]
    model = data['model']
    mass = model['massProperties']['massKg']
    wing_mass = model['massProperties']['components'][0]['massKg']
    span = 2*model['geometry']['wing'][-1][1]
    spar = model_for(2.15, .875, 450)['structure']
    outer, inner = spar['sparOuterM'], spar['sparInnerM']
    inertia = spar['sectionModulusM3'] * outer/2
    limit = spar['loadFactor']
    assert outer == .014 and inner == .012
    results = []
    for snapshot in data['snapshots']:
        plane, op = operating_point(model, snapshot)
        direct = asb.AeroBuildup(airplane=plane, op_point=op).run()
        total_aero = np.asarray(direct['F_g'][2]).item()
        wing_aero = np.asarray(direct['wing_aero_components'][0].F_g[2]).item()
        whole_aero = snapshot['wholeAircraftAirNormalN']
        np.testing.assert_allclose(total_aero, whole_aero, rtol=.002)
        # Allocate the trajectory's aerodynamic force using the direct model's component share.
        target = whole_aero * wing_aero/total_aero
        inertial_density = wing_mass/span * snapshot['normalSpecificForceMs2']
        mesh = [strip_forces(plane, op, n) for n in RESOLUTIONS]
        runs = [response(halves, target, inertial_density, inertia) for halves in mesh]
        convergence = {key: max(abs(runs[-1]['halves'][side][key]-runs[-2]['halves'][side][key])
                               for side in ('left', 'right')) for key in ('rootMomentNm', 'tipBendM')}
        if convergence['rootMomentNm'] > .02 or convergence['tipBendM'] > .0002:
            raise RuntimeError(f'Wing strip refinement exceeds 0.02 N m or 0.2 mm: {convergence}')
        row = dict(snapshot=snapshot, normalLoadFactor=snapshot['normalSpecificForceMs2']/GRAVITY,
                   directAeroBuildupWholeAircraftNormalN=total_aero, directAeroBuildupMainWingNormalN=wing_aero,
                   meshFineVsMedium=convergence, **runs[-1])
        results.append(row)
        if snapshot['windMs'] == 0:
            edges, left = mesh[-1]['left']
            right_edges, right = mesh[-1]['right']
            np.testing.assert_array_equal(edges, right_edges)
            symmetric = {side: (edges, (left+right)/2) for side in ('left', 'right')}
            structural_reference = response(symmetric, limit*mass*GRAVITY, 0, inertia)

    # Reproduce the catalogue calculation with its dihedral-inclusive reference span.
    length = model['spanM']/2
    uniform = response({side: (np.array([0., length]), np.array([limit*mass*GRAVITY/2])) for side in ('left', 'right')},
                       limit*mass*GRAVITY, 0, inertia)
    uniform_root = uniform['halves']['right']
    np.testing.assert_allclose(uniform_root['rootStressPa'], model['search']['assumedSparStressPa'], rtol=1e-12)
    return dict(candidateId=data['candidateId'], massKg=mass, wingMassKg=wing_mass,
                mainWingSpanM=span, aeroReferenceSpanM=model['spanM'], sources=dict(liftingLine=SOLVER_SOURCE,
                    material=MATERIAL_SOURCE, modulusSensitivity=LOWER_STIFFNESS_SOURCE),
                stripCountsPerHalf=[2*n for n in RESOLUTIONS],
                spar=dict(outerM=outer, innerM=inner, secondMomentM4=inertia, flexuralModulusPa=MODULUS_PA,
                         alternativeAxialModulusPa=LOWER_STIFFNESS_PA, stiffnessNm2=MODULUS_PA*inertia),
                referenceLoadFactor=limit, departures=results, distributed3p8gReference=structural_reference,
                legacyUniform3p8gReference=uniform)


def plot(report, path):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt

    peak = max(report['departures'], key=lambda row: max(half['tipBendM'] for half in row['halves'].values()))
    side = max(peak['halves'], key=lambda key: peak['halves'][key]['tipBendM'])
    half = peak['halves'][side]
    reference = report['distributed3p8gReference']['halves'][side]
    fig, (load, bend) = plt.subplots(2, 1, figsize=(9, 6.4), sharex=True, layout='constrained')
    fig.suptitle('2.15 m trainer · wing load and spar bending', fontsize=16, fontweight='bold')
    load.stairs(half['aerodynamicNPerM'], half['edgesM'], baseline=None, color='#1169a3', lw=2, label='Air load')
    load.stairs(half['netNPerM'], half['edgesM'], baseline=None, color='#924514', lw=2, label='Net bending load')
    load.set_title(f'{side.capitalize()} wing · peak sampled departure case', loc='left')
    load.set_ylabel('Load per metre (N/m)')
    load.axhline(0, color='#777', lw=.8)
    load.legend(frameon=False)
    bend.plot(half['edgesM'], np.asarray(half['bendM'])*1000, color='#924514', lw=2, label='Departure')
    bend.plot(reference['edgesM'], np.asarray(reference['bendM'])*1000, color='#562da8', lw=2,
              ls='--', label="3.8 g reference")
    bend.set_xlabel('Distance from centreline (m)')
    bend.set_ylabel('Upward spar bend (mm)')
    bend.legend(frameon=False)
    for axis in (load, bend):
        axis.grid(alpha=.25)
        axis.set_xlim(0, report['mainWingSpanM']/2)
        axis.spines[['top', 'right']].set_visible(False)
    fig.savefig(path, dpi=175)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshots', type=Path)
    parser.add_argument('report', type=Path)
    parser.add_argument('plot', type=Path)
    args = parser.parse_args()
    assert version('AeroSandbox') == '4.2.10' and version('NeuralFoil') == '0.3.3'
    check_beam()
    report = study(json.loads(args.snapshots.read_text(encoding='utf-8')))
    report.update(schemaVersion=1, aeroSandboxVersion=version('AeroSandbox'), neuralFoilVersion=version('NeuralFoil'),
                  snapshotsSha256=digest(args.snapshots), sourceSha256=digest(Path(__file__)))
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    plot(report, args.plot)
    print('Beam reference, load balance and finer-mesh checks passed.')
