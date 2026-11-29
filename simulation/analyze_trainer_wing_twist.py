"""Estimate wing twist and root-attachment loads from the saved trainer strip loads."""
import argparse
from importlib.metadata import version
import json
from pathlib import Path

import aerosandbox as asb
import numpy as np

from analyze_trainer_wing_bending import SOLVER_SOURCE, digest, operating_point


SPAR_FRACTION = .30
SHEAR_MODULUS_PA = 5.33e9
MODULUS_EXAMPLES_PA = (3e9, 8e9)
PITCH_JOINT_STIFFNESS_NM_RAD = 100.
TORSION_SOURCE = 'https://mechref.engr.illinois.edu/sol/torsion.html'
MATERIAL_SOURCE = 'https://doi.org/10.3390/cryst12060850'
REPO = Path(__file__).resolve().parents[1]
NAMES = ('Calm', 'Wind from right', 'Wind from left', '3.8 g static')
SIDES = ('left', 'right')


def pitching_strips(model, snapshot, resolution):
    """Recover the pinned lifting-line solver's section moments about the quarter chord."""
    plane, op = operating_point(model, snapshot)
    ll = asb.LiftingLine(airplane=plane, op_point=op, spanwise_resolution=resolution,
                         spanwise_spacing_function=np.linspace)
    aero = ll.run()['wing_aero']
    centers = ll.vortex_centers
    induced = ll.get_induced_velocity_at_points(centers)
    velocity = ll.get_velocity_at_points(centers)
    normal = ll.normal_directions
    freestream = ll.steady_freestream_direction
    alpha = np.rad2deg(np.arcsin(normal @ freestream) + np.sum(induced*normal, axis=1)/op.velocity)
    sweep_factor = -ll.local_forward_direction @ freestream
    reynolds = op.velocity * ll.chords / op.atmosphere.kinematic_viscosity() * sweep_factor
    mach = op.mach() * sweep_factor
    coefficients = []
    for i, airfoil in enumerate(ll.airfoils):
        section = airfoil.get_aero_from_neuralfoil(alpha[i], reynolds[i], mach=mach[i],
                                                  control_surfaces=ll.control_surfaces[i], model_size=ll.model_size)
        coefficients.append([np.asarray(section[key]).item() for key in ('CD', 'CM')])
    cd, cm = np.asarray(coefficients).T
    rho = op.atmosphere.density()
    speed = np.linalg.norm(velocity, axis=1)
    bound_leg = ll.vortex_bound_leg
    force = rho * np.cross(velocity, bound_leg) * np.asarray(ll.vortex_strengths).reshape(-1, 1)
    force += (.5*rho*speed*cd*ll.areas)[:, None]*velocity
    intrinsic = (.5*rho*speed**2*cm*ll.chords**2)[:, None]*bound_leg*[0, 1, 1]
    moment = np.cross(centers-ll.xyz_ref, force)+intrinsic
    np.testing.assert_allclose(moment.sum(axis=0), np.asarray(aero.M_g).reshape(3), rtol=1e-8, atol=1e-8)

    wing = plane.wings[0]
    count = (len(wing.xsecs)-1)*resolution
    edges = np.array([s.xyz_le[1] for s in wing.subdivide_sections(
        ratio=resolution, spacing_function=ll.spanwise_spacing_function).xsecs])
    result = {}
    for side, sign in zip(SIDES, (-1, 1), strict=True):
        indices = np.flatnonzero(sign*centers[:2*count, 1] > 0)
        order = indices[np.argsort(abs(centers[indices, 1]))]
        assert len(order) == count and np.all(bound_leg[order, 1] > 0)
        np.testing.assert_allclose(abs(centers[order, 1]), (edges[:-1]+edges[1:])/2, atol=.001)
        result[side] = dict(edges=edges, pitch_per_m=intrinsic[order, 1]/np.diff(edges),
                            chord_x=ll.chord_vectors[order, 0])
    return result


def outboard(edges, station):
    index = np.searchsorted(edges, station, side='right')-1
    return index, np.r_[station, edges[index+1:]]


def twist(edges, torque_per_m, rigidity):
    widths = np.diff(edges)
    torque = np.r_[np.cumsum((torque_per_m*widths)[::-1])[::-1], 0.]
    radians = np.r_[0., np.cumsum((torque[:-1]+torque[1:])*widths/(2*rigidity))]
    return torque, radians


def attachment(edges, force_per_m):
    widths = np.diff(edges)
    force = force_per_m*widths
    bending = np.dot(force, (edges[:-1]+edges[1:])/2-edges[0])
    return float(force.sum()), float(bending)


def check_mechanics():
    # A constant distributed torque has a linear internal torque and an exact quadratic twist.
    edges = np.array([0., .10, .47, 1.05])
    i, exposed = outboard(edges, .06)
    load = np.full(len(edges)-1, -2.)
    torque, radians = twist(exposed, load[i:], 10.)
    length = edges[-1]-.06
    np.testing.assert_allclose(torque, -2.*(edges[-1]-exposed))
    np.testing.assert_allclose(radians[-1], -2.*length**2/(2*10.))
    np.testing.assert_allclose(attachment(exposed, load[i:]), [-2.*length, -2.*length**2/2])
    assert radians[0] == 0 and torque[-1] == 0


def half_response(load, section, wing_inertia, mass_fraction, root, polar_moment, radius):
    edges = np.asarray(load['edgesM'])
    np.testing.assert_allclose(section['edges'], edges, atol=1e-12)
    air = np.asarray(load['aerodynamicNPerM'])
    net = np.asarray(load['netNPerM'])
    np.testing.assert_allclose(air-net, wing_inertia, atol=1e-12)
    index, exposed = outboard(edges, root)
    chord_x = section['chord_x']
    intrinsic = section['pitch_per_m']

    def torque_density(spar_fraction):
        # +y is nose-up in geometry and body axes on both wings.
        lift_arm = chord_x*(spar_fraction-.25)*air
        inertia_arm = -chord_x*(spar_fraction-mass_fraction)*wing_inertia
        return intrinsic+lift_arm+inertia_arm

    density = torque_density(SPAR_FRACTION)
    rigidity = SHEAR_MODULUS_PA*polar_moment
    torque, radians = twist(exposed, density[index:], rigidity)
    shear, bending = attachment(exposed, net[index:])
    center_shear, center_bending = attachment(edges, net)
    np.testing.assert_allclose([center_shear, center_bending], [load['rootShearN'], load['rootMomentNm']], atol=1e-9)
    widths = np.diff(exposed)
    lift_arm_density = chord_x*(SPAR_FRACTION-.25)*air
    inertia_arm_density = -chord_x*(SPAR_FRACTION-mass_fraction)*wing_inertia
    pitch_parts = {key: float(np.dot(values[index:], widths)) for key, values in (
        ('airfoilPitchNm', intrinsic), ('liftOffsetNm', lift_arm_density), ('massOffsetNm', inertia_arm_density))}
    np.testing.assert_allclose(sum(pitch_parts.values()), torque[0], atol=1e-10)
    spring_rotation = np.rad2deg(torque[0]/PITCH_JOINT_STIFFNESS_NM_RAD).item()
    location_sweep = []
    for fraction in (.25, .30, .35, .40):
        alternate_torque, alternate_twist = twist(exposed, torque_density(fraction)[index:], rigidity)
        location_sweep.append(dict(sparChordFraction=fraction, rootTorqueNm=alternate_torque[0].item(),
                                   tipTwistDeg=np.rad2deg(alternate_twist[-1]).item()))
    return dict(rootShearN=shear, rootBendingNm=bending, rootTorqueNm=torque[0].item(),
                rootTorqueParts=pitch_parts, peakTubeTorsionalShearPa=(np.max(abs(torque))*radius/polar_moment).item(),
                tipTwistDeg=np.rad2deg(radians[-1]).item(), rootTorqueAtCentrelineNm=float(np.dot(density, np.diff(edges))),
                centrelineShearN=center_shear, centrelineBendingNm=center_bending,
                rootRotationAtExampleStiffnessDeg=spring_rotation,
                tipRotationWithExampleJointDeg=np.rad2deg(radians[-1]).item()+spring_rotation,
                tipTwistByShearModulus=[dict(modulusPa=g, twistDeg=np.rad2deg(radians[-1]*SHEAR_MODULUS_PA/g).item())
                                        for g in MODULUS_EXAMPLES_PA],
                sparPositionSensitivity=location_sweep, stationsM=exposed.tolist(),
                torqueNm=torque.tolist(), twistDeg=np.rad2deg(radians).tolist(),
                distributedTorqueNmPerM=density[index:].tolist())


def pitch_mesh_check(fine, coarse):
    # Retain the saved lift profile and vary only the resolution of the pitching moments.
    np.testing.assert_allclose(fine['edges'][::2], coarse['edges'], atol=1e-12)
    return {**fine, 'pitch_per_m': np.repeat(coarse['pitch_per_m'], 2)}


def compare(bending, ranking):
    assert bending['candidateId'] == ranking['winner'] == 's215-c875'
    candidate = next(entry for entry in ranking['candidates'] if entry['id'] == ranking['winner'])
    model = candidate['model']
    wing, fuselage = model['massProperties']['components'][:2]
    assert wing['name'] == 'Wing' and fuselage['name'] == 'Fuselage'
    root = fuselage['dimensionsM'][1]/2
    polar_moment = 2*bending['spar']['secondMomentM4']
    radius = bending['spar']['outerM']/2
    geometry = np.asarray(model['geometry']['wing'])
    span = geometry[-1, 1]
    assert root < span
    mean_le = np.trapezoid(geometry[:, 0], geometry[:, 1])/span
    mean_chord_x = np.trapezoid(geometry[:, 3]*np.cos(np.deg2rad(geometry[:, 4])), geometry[:, 1])/span
    mass_fraction = (-wing['cgBodyM'][0]-mean_le)/mean_chord_x
    assert 0 < mass_fraction < 1
    fine = bending['stripCountsPerHalf'][-1]//(len(geometry)-1)

    departures = []
    for name, run, saved in zip(NAMES[:3], bending['departures'], candidate['cases'], strict=True):
        sample = run['snapshot']
        assert sample['windMs'] == saved['wind'] and sample['clearanceDistanceM'] == saved['distanceTo15mM']
        strips = pitching_strips(model, sample, fine)
        coarse = pitching_strips(model, sample, fine//2)
        halves = {side: half_response(run['halves'][side], strips[side], run['inertiaNPerM'], mass_fraction,
                                      root, polar_moment, radius) for side in SIDES}
        coarse_halves = {side: half_response(run['halves'][side], pitch_mesh_check(strips[side], coarse[side]),
                                             run['inertiaNPerM'], mass_fraction, root, polar_moment, radius)
                         for side in SIDES}
        mesh_change = {key: max(abs(halves[side][key]-coarse_halves[side][key]) for side in SIDES)
                       for key in ('tipTwistDeg', 'rootTorqueNm')}
        departures.append(dict(name=name, windMs=sample['windMs'], sampleTimeS=sample['timeS'],
                               mainWingLoadN=run['mainWingLoadN'], pitchMeshChange64To128=mesh_change, halves=halves))
        if sample['windMs'] == 0:
            calm_strips = strips
            calm_coarse = coarse
            calm_load_n = run['mainWingLoadN']

    reference = bending['distributed3p8gReference']
    ratio = reference['mainWingLoadN']/calm_load_n
    np.testing.assert_array_equal(calm_strips['left']['edges'], calm_strips['right']['edges'])
    symmetric = dict(edges=calm_strips['left']['edges'],
                     chord_x=(calm_strips['left']['chord_x']+calm_strips['right']['chord_x'])/2,
                     pitch_per_m=(calm_strips['left']['pitch_per_m']+calm_strips['right']['pitch_per_m'])*ratio/2)
    static_halves = {side: half_response(reference['halves'][side], symmetric, 0., mass_fraction,
                                         root, polar_moment, radius) for side in SIDES}
    assert static_halves['left'] == static_halves['right']
    symmetric_coarse = dict(edges=calm_coarse['left']['edges'],
                            pitch_per_m=(calm_coarse['left']['pitch_per_m']+calm_coarse['right']['pitch_per_m'])*ratio/2)
    static_coarse = half_response(reference['halves']['left'], pitch_mesh_check(symmetric, symmetric_coarse),
                                  0., mass_fraction, root, polar_moment, radius)
    static_change = {key: abs(static_halves['left'][key]-static_coarse[key]) for key in ('tipTwistDeg', 'rootTorqueNm')}
    static = dict(name=NAMES[-1], referenceLoadFactor=bending['referenceLoadFactor'],
                  mainWingLoadN=reference['mainWingLoadN'], pitchMeshChange64To128=static_change, halves=static_halves)
    for case in [*departures, static]:
        left, right = (case['halves'][side] for side in SIDES)
        case['faceAttachmentLoadsTotal'] = dict(outerPanelsVerticalN=left['rootShearN']+right['rootShearN'],
                                                outerPanelsPitchTorqueNm=left['rootTorqueNm']+right['rootTorqueNm'])
    return dict(candidateId=bending['candidateId'], sparChordFraction=SPAR_FRACTION, wingMassChordFraction=mass_fraction,
                rootStationFromCentrelineM=root, polarSecondMomentM4=polar_moment, shearModulusPa=SHEAR_MODULUS_PA,
                rigidityNm2=polar_moment*SHEAR_MODULUS_PA, exampleJointPitchStiffnessNmPerRad=PITCH_JOINT_STIFFNESS_NM_RAD,
                sources=dict(liftingLine=SOLVER_SOURCE, shaftTorsion=TORSION_SOURCE, shearModulus=MATERIAL_SOURCE),
                departures=departures, static=static)


def plot(result, path):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt

    departures = result['departures']
    static = result['static']['halves']['left']
    all_departure_halves = [half for row in departures for half in row['halves'].values()]
    span = static['stationsM']
    family = np.asarray([half['twistDeg'] for half in all_departure_halves])
    fig, (angles, loads) = plt.subplots(2, 1, figsize=(8.3, 7), layout='constrained')
    fig.suptitle('2.15 m trainer · wing twist and attachment loads', fontsize=15, fontweight='bold')
    angles.fill_between(span, family.min(axis=0), family.max(axis=0), color='#1d6297', alpha=.26)
    angles.plot(span, family.mean(axis=0), color='#1d6297', lw=2, label='Three departures · both wings')
    angles.plot(span, static['twistDeg'], color='#592b83', lw=2, ls='--', label='3.8 g static')
    angles.set(xlabel='Distance from centerline (m)', ylabel='Twist (°), nose-down negative', xlim=(span[0], span[-1]))
    angles.legend(frameon=False)
    cases = [*departures, result['static']]
    x = np.arange(len(cases))
    bending = [max(abs(h['rootBendingNm']) for h in case['halves'].values()) for case in cases]
    torsion = [max(abs(h['rootTorqueNm']) for h in case['halves'].values()) for case in cases]
    bars = loads.bar(x-.16, bending, .32, color='#1d6297', label='Bending')
    loads.bar_label(bars, fmt='%.2f', fontsize=9, padding=3)
    bars = loads.bar(x+.16, torsion, .32, color='#9a4b1b', label='Twisting')
    loads.bar_label(bars, fmt='%.2f', fontsize=9, padding=3)
    loads.set_xticks(x, [c['name'] for c in cases])
    loads.set(ylabel='Larger root moment (N·m)', ylim=(0, 22))
    loads.legend(frameon=False)
    for axis in (angles, loads):
        axis.grid(axis='y', alpha=.24)
        axis.set_axisbelow(True)
        axis.spines[['top', 'right']].set_visible(False)
    fig.savefig(path, dpi=175)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('plot', type=Path)
    args = parser.parse_args()
    assert version('AeroSandbox') == '4.2.10' and version('NeuralFoil') == '0.3.3'
    check_mechanics()
    bending_path = REPO/'docs/trainer-wing-bending-results.json'
    ranking_path = REPO/'docs/trainer-climb-limit-ranking.json'
    bending_source = REPO/'simulation/analyze_trainer_wing_bending.py'
    bending, ranking = (json.loads(file.read_text(encoding='utf-8')) for file in (bending_path, ranking_path))
    assert bending['sourceSha256'] == digest(bending_source)
    report = compare(bending, ranking)
    plot(report, args.plot)
    report.update(schemaVersion=1, aeroSandboxVersion=version('AeroSandbox'), neuralFoilVersion=version('NeuralFoil'),
                  sourceSha256={str(file.relative_to(REPO).as_posix()): digest(file) for file in
                                (Path(__file__).resolve(), bending_source, bending_path, ranking_path)})
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print('Verified the shaft solution, reconstructed pitching moments, and root load balance.')
