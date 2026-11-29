"""Estimate local load transfer in the trainer's cylindrical bond and summarize metal checks."""

import argparse
import json
from dataclasses import dataclass
from itertools import product
from math import pi
from pathlib import Path
from collections.abc import Callable

import numpy as np
from scipy.integrate import solve_bvp
from scipy.optimize import brentq

from analyze_trainer_root_attachment import MATERIALS, REPO, bond_demand, digest


ATTACHMENT = REPO / 'docs/trainer-root-attachment-results.json'
THICKNESS = REPO / 'docs/trainer-thicker-plate-sensitivity-results.json'
FLEXIBLE = REPO / 'docs/trainer-flexible-flange-results.json'
ALUMINUM_E_PA = 69e9
ALUMINUM_G_PA = ALUMINUM_E_PA / (2 * (1 + .33))
CARBON_E_PA = (64e9, 110e9)
CARBON_G_PA = (3e9, 5.33e9, 8e9)
ADHESIVE_E_PA = (.75e9, 1.5e9, 3e9)
ADHESIVE_POISSON = .35
SOURCES = {
    'torsion': 'https://doi.org/10.1243/0309324011512577',
    'bondFailureModes': 'https://ntrs.nasa.gov/citations/19740012451',
    'adhesiveExample': 'https://multimedia.3m.com/mws/media/2522969O/3m-scotch-weld-epoxy-adhesive-dp420-black.pdf',
}
REFERENCE = (CARBON_E_PA[-1], CARBON_G_PA[1], ADHESIVE_E_PA[1])
QUADRATURE = {n: np.polynomial.legendre.leggauss(n) for n in (64, 128)}
QUADRATURE = {n: ((t + 1) / 2, w / 2) for n, (t, w) in QUADRATURE.items()}


def radial_only_transfer(length, radial_stiffness, inner_ei, outer_ei, force, moment):
    """Two Euler–Bernoulli beams on a common radial spring layer.

    Coordinate t runs from the tube lip to the aluminum tip, normalized by overlap.
    q is the signed load per metre transferred from the tube to the stub.
    """
    angle = (radial_stiffness * (1 / inner_ei + 1 / outer_ei) * length**4 / 4)**.25
    waves = angle * np.array([-1 + 1j, 1 + 1j])
    ends = np.array([0., 1.])

    def basis(t, order):
        phasors = np.exp((np.asarray(t)[..., None] - ends) * waves) * waves**order
        return np.stack((phasors.real, phasors.imag), axis=-1).reshape(*phasors.shape[:-1], 4)

    end_curvature = radial_stiffness * length**2 * np.array(
        [-moment / inner_ei, (moment - force * length) / outer_ei])
    end_gradient = radial_stiffness * length**3 * np.array([force / inner_ei, -force / outer_ei])
    system = np.vstack([basis(ends, 2) / angle**2, basis(ends, 3) / angle**3])
    boundary = np.r_[end_curvature / angle**2, end_gradient / angle**3]
    weights = np.linalg.solve(system, boundary)

    def line_load(t, order=0):
        return basis(t, order) @ weights

    return line_load


def coupled_transverse_transfer(length, stiffness, rotation_stiffness, inner_ei, outer_ei, force, moment):
    """Include transverse shear and a distributed bending couple from glue shear."""
    compliance = 1 / inner_ei + 1 / outer_ei
    angle = (stiffness * compliance * length**4 / 4)**.25
    coupling = rotation_stiffness * compliance * length**2 / angle**2
    boundary = np.r_[
        stiffness * length**2 / angle**2 * np.array([-moment / inner_ei, (moment - force * length) / outer_ei]),
        stiffness * length**3 / angle**3 * np.array([force / inner_ei, -force / outer_ei]),
    ]
    scale = max(1., np.max(abs(boundary)))
    mesh = np.linspace(0, 1, 65)

    def rhs(_t, y):
        return angle * np.vstack((y[1:], coupling * y[2] - 4 * y[0]))

    def end_values(start, end):
        return np.r_[start[2], end[2], start[3] - coupling * start[1],
                     end[3] - coupling * end[1]] - boundary / scale

    solution = solve_bvp(rhs, end_values, mesh, np.zeros((4, len(mesh))), tol=3e-9, max_nodes=9000)
    assert solution.success, solution.message

    def line_load(t, order=0):
        return scale * angle**order * solution.sol(t)[order]

    return line_load



def torsion_transfer(length, torsion_stiffness, inner_gj, outer_gj, torque, t):
    """Elastic torque transfer per metre through a concentric annular bond."""
    decay = (torsion_stiffness * (1 / inner_gj + 1 / outer_gj))**.5
    rate = decay * length

    def end_profile(t):
        return (np.exp(-rate * t) + np.exp(-rate * (2 - t))) / -np.expm1(-2 * rate)

    return torsion_stiffness * torque / decay * (end_profile(t) / inner_gj + end_profile(1 - t) / outer_gj)


@dataclass(frozen=True)
class BondFields:
    radius: float
    length: float
    radial_fraction: float
    transverse: Callable
    twisting: Callable
    radial_only_comparison: float | None

    def tractions(self, t):
        """Normal, translation shear, bending shear, and torsional shear in Pa."""
        line_load = self.transverse(t) / (pi * self.radius)
        shear_fraction = 1 - self.radial_fraction
        return (self.radial_fraction * line_load, shear_fraction * line_load,
                shear_fraction * self.transverse(t, 1) / (pi * self.length),
                self.twisting(t) / (2 * pi * self.radius**2))


def bond_fields(layout, setback, loads, materials, *, check_bvp=False):
    carbon_e, carbon_g, adhesive_e = materials
    inner, bore, outer = (layout[key] / 2 for key in ('stubDiameterM', 'sparInnerDiameterM', 'sparOuterDiameterM'))
    length = layout['bondOverlapM']
    layer = bore - inner
    assert 0 < inner < bore < outer
    inner_i, outer_i = pi / 4 * inner**4, pi / 4 * (outer**4 - bore**4)
    adhesive_g = adhesive_e / (2 * (1 + ADHESIVE_POISSON))
    translation_stiffness = pi * inner * (adhesive_e + adhesive_g) / layer
    rotation_stiffness = pi * inner**3 * adhesive_g / layer
    torsion_stiffness = 4 * pi * adhesive_g / (1 / inner**2 - 1 / bore**2)
    force, root_moment, torque = loads
    moment = root_moment - force * setback
    inner_ei, outer_ei = ALUMINUM_E_PA * inner_i, carbon_e * outer_i
    transverse = coupled_transverse_transfer(
        length, translation_stiffness, rotation_stiffness, inner_ei, outer_ei, force, moment)
    radial_fraction = adhesive_e / (adhesive_e + adhesive_g)
    comparison_peak = None
    if check_bvp:
        radial_stiffness = pi * inner * adhesive_e / layer
        independent = radial_only_transfer(length, radial_stiffness, inner_ei, outer_ei, force, moment)
        radial_only = coupled_transverse_transfer(length, radial_stiffness, 0., inner_ei, outer_ei, force, moment)
        stations, _ = QUADRATURE[128]
        np.testing.assert_allclose(independent(stations), radial_only(stations), rtol=2e-7, atol=.002)
        comparison_peak = float(np.max(abs(independent(np.linspace(0, 1, 513)))) / (pi * inner * 1e6))

    def twisting(t):
        return torsion_transfer(length, torsion_stiffness, 2 * ALUMINUM_G_PA * inner_i,
                                2 * carbon_g * outer_i, torque, t)

    return BondFields(inner, length, radial_fraction, transverse, twisting, comparison_peak)


def bond_response(layout, setback, loads, materials, *, check_bvp=False):
    fields = bond_fields(layout, setback, loads, materials, check_bvp=check_bvp)
    inner, length, radial_fraction = fields.radius, fields.length, fields.radial_fraction
    transverse, twisting = fields.transverse, fields.twisting
    force, root_moment, torque = loads
    moment = root_moment - force * setback
    # The distributed bending couple is the integral of rotation stiffness
    # times relative slope, so its contribution follows from the end values.
    glue_couple = inner**2 * (1 - radial_fraction) * (transverse(1.) - transverse(0.))

    def transfer_balance(count):
        stations, weights = QUADRATURE[count]
        return np.array([length * np.dot(weights, transverse(stations)),
                         length**2 * np.dot(weights, stations * transverse(stations)) + glue_couple,
                         length * np.dot(weights, twisting(stations))])

    recovered = transfer_balance(128)
    np.testing.assert_allclose(recovered, [force, moment, torque], atol=8e-6, rtol=5e-7)
    if check_bvp:
        np.testing.assert_allclose(transfer_balance(64), recovered, atol=8e-6, rtol=5e-7)

    grid = np.linspace(0, 1, 257)
    extrema = [0., 1.]
    gradient = transverse(grid, 1)
    brackets = gradient[:-1] * gradient[1:] < 0
    for left, right in zip(grid[:-1][brackets], grid[1:][brackets], strict=True):
        extrema.append(brentq(lambda t: transverse(t, 1), left, right))
    radial_pa = radial_fraction * transverse(np.asarray(extrema)) / (pi * inner)
    peak = int(np.argmax(abs(radial_pa)))
    shear_pa = twisting(np.array([0., 1.])) / (2 * pi * inner**2)
    # For a torque of one sign the sum of the two positive cosh profiles is convex,
    # so the angular shear magnitude attains its maximum at an overlap end.
    twist_peak = int(np.argmax(abs(shear_pa)))

    def interface_shear(t):
        # With s = sin(azimuth), the squared magnitude is
        # axial^2 * (1 - s^2) + (torsion + transverse * s)^2.
        _, tangential, axial, torsional = map(abs, fields.tractions(t))
        curvature = axial**2 - tangential**2
        product = torsional * tangential
        azimuth_sine = np.divide(product, curvature, out=np.ones_like(axial), where=curvature > product)
        return np.hypot(axial * np.sqrt(1 - azimuth_sine**2), torsional + tangential * azimuth_sine)

    shear_stations = np.linspace(0, 1, 1025)
    total_shear = interface_shear(shear_stations)
    max_shear = int(np.argmax(total_shear))
    np.testing.assert_allclose(np.max(total_shear[::2]), total_shear[max_shear], rtol=2e-4, atol=1500.)
    return dict(radialPeakMPa=float(abs(radial_pa[peak]) / 1e6), radialPeakDistanceFromLipMm=1e3 * length * extrema[peak],
                radialEndsSignedMPa=(radial_pa[:2] / 1e6).tolist(),
                radialOnlyComparisonMPa=fields.radial_only_comparison, transferredBendingCoupleNm=float(glue_couple),
                torsionShearPeakMPa=float(abs(shear_pa[twist_peak]) / 1e6),
                torsionShearPeakDistanceFromLipMm=1e3 * length * twist_peak,
                torsionShearEndsSignedMPa=(shear_pa / 1e6).tolist(),
                combinedShearPeakMPa=float(total_shear[max_shear] / 1e6),
                combinedShearPeakDistanceFromLipMm=float(1e3 * length * shear_stations[max_shear]),
                equilibriumResidual=(recovered - [force, moment, torque]).tolist())


def metal_envelope(thickness):
    candidate, = [c for c in thickness['candidates'] if (c['nominalFlangeMm'], c['nominalBackingMm']) == (7, 4)]
    remesh, = [r for r in thickness['independentFineMeshChecks'] if r['flangeMm'] == 6.8]
    rows = []
    for run in [*candidate['runs'], remesh]:
        for support in run['mesh']['supportCases']:
            for case in support['flexible']:
                rows.append(dict(runId=run['id'], flangeMm=run['flangeMm'], backingMm=run['backingMm'],
                                 supportNPerMm3=support['normalSupportStiffnessNPerMm3'],
                                 preloadSettingN=case['freeShorteningPreloadN'],
                                 shoulderMPa=case['peakShoulderMPa'], backingMPa=case['backingVolume']['peakMPa'],
                                 aluminumMPa=case['peakAluminumMPa'],
                                 boltEquivalentMPa=case['peakBoltEquivalentMPa'],
                                 jointOpeningMm=case['maxFaceOpeningMm'],
                                 supportTravelMm=case['maxNormalSupportTravelMm']))
    limits = dict(aluminumMPa=thickness['aluminumYieldMPa'], backingMPa=thickness['aluminumYieldMPa'],
                  boltEquivalentMPa=MATERIALS['fastenerProofStressPa'] / 1e6)
    peaks = {key: max(rows, key=lambda row: row[key]) for key in [*limits, 'jointOpeningMm', 'supportTravelMm']}
    assert len(rows) == 22 and all(peaks[key][key] < limit for key, limit in limits.items())
    return dict(solvedCases=len(rows), limitsMPa=limits, peaks=peaks)


def study():
    attachment, thickness, flexible = [json.loads(p.read_text(encoding='utf-8')) for p in (ATTACHMENT, THICKNESS, FLEXIBLE)]
    assert attachment['candidateId'] == thickness['candidateId'] == flexible['candidateId'] == 's215-c875'
    layout = attachment['geometry']
    setback = thickness['setbackMm'] / 1000
    assert layout['bondOverlapM'] == thickness['overlapMm'] / 1000
    input_keys = ('wingNormalForceN', 'bendingNm', 'twistNm')
    cases = []
    for index, case in enumerate(attachment['cases']):
        factors = (1., thickness['loadFactor']) if index == len(attachment['cases']) - 1 else (1.,)
        for factor, (side, half) in product(factors, case['halves'].items()):
            loads = [half['input'][key] * factor for key in input_keys]
            force, moment, torque = loads
            if factor == thickness['loadFactor']:
                np.testing.assert_allclose(loads, [flexible['targetForceN'], flexible['targetBendingNmm'] / 1e3,
                                                   flexible['targetTorqueNmm'] / 1e3], rtol=1e-12)
            previously = bond_demand(force, moment - force * setback, torque,
                                     layout['stubDiameterM'], layout['bondOverlapM'])
            reference = bond_response(layout, setback, loads, REFERENCE, check_bvp=True)
            rows = []
            for values in product(CARBON_E_PA, CARBON_G_PA, ADHESIVE_E_PA):
                response = bond_response(layout, setback, loads, values)
                rows.append(dict(carbonFlexuralModulusPa=values[0], carbonShearModulusPa=values[1],
                                 assumedAdhesiveModulusPa=values[2], **response))
            cases.append(dict(case=case['name'], half=side, factor=factor,
                              loads=dict(zip(input_keys, loads, strict=True)),
                              earlierSmoothTransferMPa=dict(radial=previously['peakNominalRadialTractionPa'] / 1e6,
                                                            torsionShear=previously['nominalTorsionalShearPa'] / 1e6),
                              reference=reference, materialSensitivity=rows))

    # An equal-stiffness torsion joint has equal end peaks. In the weak-bond
    # limit the stress distribution reduces to uniform torque transfer.
    t = np.array([0., .5, 1.])
    equal = torsion_transfer(.075, 2e6, 8., 8., 3., t)
    assert equal[0] > equal[1]
    np.testing.assert_allclose(equal[0], equal[-1])
    np.testing.assert_allclose(torsion_transfer(.075, 1e-5, 8., 8., 3., t), 3. / .075, rtol=1e-8)
    zero = bond_response(layout, setback, [0, 0, 0], REFERENCE)
    assert zero['radialPeakMPa'] == zero['torsionShearPeakMPa'] == 0
    return dict(schemaVersion=1, candidateId=attachment['candidateId'],
                geometry={**layout, 'flangeThicknessM': .007, 'backingThicknessM': .004, 'tubeSetbackM': setback},
                materials=dict(aluminumFlexuralModulusPa=ALUMINUM_E_PA, aluminumShearModulusPa=ALUMINUM_G_PA,
                               carbonFlexuralModulusPa=CARBON_E_PA, carbonShearModulusPa=CARBON_G_PA,
                               assumedAdhesiveModulusPa=ADHESIVE_E_PA, assumedAdhesivePoisson=ADHESIVE_POISSON,
                               referenceCarbonFlexuralModulusPa=REFERENCE[0],
                               referenceCarbonShearModulusPa=REFERENCE[1],
                               referenceAssumedAdhesiveModulusPa=REFERENCE[2],
                               bondStatus='demand only'),
                cases=cases, metalScreen=metal_envelope(thickness), sources=SOURCES,
                sourceSha256={p.relative_to(REPO).as_posix(): digest(p) for p in
                              (ATTACHMENT, THICKNESS, FLEXIBLE, Path(__file__).resolve(),
                               Path(__file__).with_name('analyze_trainer_root_attachment.py').resolve())})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    args = parser.parse_args()
    report = study()
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(f"Verified load balance and independent radial solutions for {len(report['cases'])} half-wing cases.")
