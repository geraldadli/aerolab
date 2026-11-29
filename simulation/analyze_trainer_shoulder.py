"""Elastic fillet sweep of the trainer's aluminum joiner in N, mm and MPa."""

import argparse
from hashlib import sha256
from importlib.metadata import version
import json
from pathlib import Path

import gmsh
import numpy as np
from scipy.sparse.linalg import splu
from skfem import Basis, BilinearForm, ElementTriP2, ElementVector, FacetBasis, LinearForm, MeshTri, asm


ROOT = Path(__file__).resolve().parents[1]
ELASTIC_MODULUS = 69_000.
POISSON = .33
SHEAR = ELASTIC_MODULUS/(2*(1+POISSON))
LAME = 2*SHEAR*POISSON/(1-2*POISSON)
# Radius and physical tube-end setback from the shoulder face, in mm.
CASES = ((.05, 0.), (.10, 0.), (.15, 0.), (.60, .80), (1.20, 1.40), (2., 2.20), (3., 3.20))
REFINEMENTS = (7, 12, 19)


def mesh_model(shaft, plate, thickness, radius, start, end, refinement):
    gmsh.clear()
    gmsh.model.add('joiner')
    model = gmsh.model
    geo = model.geo
    points = [(0, -thickness), (plate, -thickness), (plate, 0), (shaft+radius, 0),
              (shaft, radius)]
    if start > radius:
        points.append((shaft, start))
    points += [(shaft, end), (0, end)]
    tags = [geo.addPoint(r, s, 0, 1.3) for r, s in points]
    center = geo.addPoint(shaft+radius, radius, 0)
    curves = []
    for i, (a, b) in enumerate(zip(tags, tags[1:]+tags[:1], strict=True)):
        edge = geo.addCircleArc(a, center, b) if i == 3 else geo.addLine(a, b)
        curves.append(edge)
    geo.addPlaneSurface([geo.addCurveLoop(curves)])
    geo.synchronize()
    fields = model.mesh.field
    distance = fields.add('Distance')
    fields.setNumbers(distance, 'CurvesList', [curves[3]])
    fields.setNumber(distance, 'Sampling', 60)
    ramp = fields.add('Threshold')
    fields.setNumber(ramp, 'InField', distance)
    fields.setNumber(ramp, 'SizeMin', radius/refinement)
    fields.setNumber(ramp, 'SizeMax', 1.3)
    fields.setNumber(ramp, 'DistMin', .3*radius)
    fields.setNumber(ramp, 'DistMax', 2.0+4*radius)
    fields.setAsBackgroundMesh(ramp)
    model.mesh.generate(2)

    ids, coordinates, _ = model.mesh.getNodes()
    connectivity = model.mesh.getElementsByType(2)[1].reshape(-1, 3)
    used = np.unique(connectivity)
    positions = coordinates.reshape(-1, 3)[np.argsort(ids)][np.searchsorted(np.sort(ids), used), :2]
    mesh = MeshTri(positions.T.copy(), np.searchsorted(used, connectivity).T.copy())
    edge_indices = {tuple(sorted(facet)): i for i, facet in enumerate(mesh.facets.T)}

    def facets(curve):
        nodes = model.mesh.getElements(1, curve)[2][0].reshape(-1, 2)
        return np.array([edge_indices[tuple(sorted(pair))] for pair in np.searchsorted(used, nodes)])

    return mesh, {name: facets(curve) for name, curve in (
        ('back', curves[0]), ('fillet', curves[3]), ('bond', curves[-3]), ('axis', curves[-1]))}


def bend_strain(u, r):
    # m=1 Fourier amplitudes. Store U, H=U+V and W, with V circumferential.
    g = u.grad
    return np.array([g[0, 0], u[1]/r, g[2, 1], g[1, 0]-g[0, 0]-u[1]/r,
                     g[0, 1]+g[2, 0], g[1, 1]-g[0, 1]-u[2]/r])


def twist_strain(u, r):
    # m=0 circumferential displacement.
    return np.array([u.grad[0]-u/r, u.grad[1]])


@BilinearForm
def bend_stiffness(u, v, w):
    a, b = (bend_strain(field, w.x[0]) for field in (u, v))
    return pi_weight(w) * (LAME*a[:3].sum(axis=0)*b[:3].sum(axis=0) +
                           2*SHEAR*np.sum(a[:3]*b[:3], axis=0) + SHEAR*np.sum(a[3:]*b[3:], axis=0))


def pi_weight(w):
    return np.pi*w.x[0]


@BilinearForm
def twist_stiffness(u, v, w):
    a, b = (twist_strain(field, w.x[0]) for field in (u, v))
    return 2*pi_weight(w)*SHEAR*np.sum(a*b, axis=0)


def solve(basis, form, fixed, forces):
    stiffness = asm(form, basis).tocsr()
    free = np.setdiff1d(np.arange(basis.N), fixed)
    solution = np.zeros_like(forces)
    solution[free] = splu(stiffness[free][:, free].tocsc()).solve(forces[free])
    residual = stiffness@solution-forces
    np.testing.assert_allclose(residual[free], 0., atol=1e-6)
    return solution, residual


def verify_straight_shaft():
    # Pure bending and twist have exact quadratic displacement fields.
    radius, length = 4., 20.
    mesh = MeshTri.init_tensor(np.linspace(0, radius, 8), np.linspace(0, length, 13))
    faces = mesh.facets_satisfying(lambda p: np.isclose(p[1], 0.) | np.isclose(p[1], length))
    element = ElementTriP2()
    vector = ElementVector(element, dim=3)
    bend = Basis(mesh, vector, intorder=6)
    tor = Basis(mesh, element, intorder=6)
    curvature = 1/(ELASTIC_MODULUS*np.pi*radius**4/4)
    twist_rate = 1/(SHEAR*np.pi*radius**4/2)
    u, h, w = bend.split_indices()
    r, s = bend.doflocs
    exact = np.zeros(bend.N)
    exact[u] = curvature*(s[u]**2+POISSON*r[u]**2)/2
    exact[h] = curvature*POISSON*r[h]**2
    exact[w] = -curvature*r[w]*s[w]

    @LinearForm
    def exact_bend_traction(v, w):
        return pi_weight(w)*(-ELASTIC_MODULUS*curvature*w.x[0])*w.n[1]*v[2]

    @LinearForm
    def exact_twist_traction(v, w):
        return 2*pi_weight(w)*SHEAR*twist_rate*w.x[0]*w.n[1]*v

    bend_rhs = asm(exact_bend_traction, FacetBasis(mesh, vector, facets=faces, intorder=8))
    tor_rhs = asm(exact_twist_traction, FacetBasis(mesh, element, facets=faces, intorder=8))
    np.testing.assert_allclose(asm(bend_stiffness, bend)@exact, bend_rhs, atol=1e-10)
    np.testing.assert_allclose(asm(twist_stiffness, tor)@(twist_rate*np.prod(tor.doflocs, axis=0)), tor_rhs, atol=1e-10)


def basis_responses(shaft, plate, thickness, radius, start, end, refinement):
    mesh, edges = mesh_model(shaft, plate, thickness, radius, start, end, refinement)
    quadratic = ElementTriP2()
    vector = ElementVector(quadratic, dim=3)
    bend = Basis(mesh, vector, intorder=6)
    tor = Basis(mesh, quadratic, intorder=6)
    overlap = end-start
    bond_bend = FacetBasis(mesh, vector, facets=edges['bond'], intorder=8)
    bond_tor = FacetBasis(mesh, quadratic, facets=edges['bond'], intorder=8)

    @LinearForm
    def load_bending(v, w):
        arm = w.x[1]-start-overlap/2
        # q integrated along the bond gives F. Its first moment about the fillet face gives M.
        return (w.force/overlap + 12*(w.moment-w.force*(start+overlap/2))*arm/overlap**3)*v[0]

    @LinearForm
    def load_torsion(v, w):
        return v/(shaft*overlap)

    bend_rhs = np.column_stack([asm(load_bending, bond_bend, force=f, moment=m) for f, m in [(1., 0.), (0., 1.)]])
    tor_rhs = asm(load_torsion, bond_tor)
    upright, hoop, axial = bend.split_indices()
    axis = bend.get_dofs(facets=edges['axis'])
    fixed = np.union1d(bend.get_dofs(facets=edges['back']).all(), axis.all(['u^2', 'u^3']))
    u, reactions = solve(bend, bend_stiffness, fixed, bend_rhs)
    phi, tor_reactions = solve(tor, twist_stiffness, tor.get_dofs(facets=np.r_[edges['axis'], edges['back']]).all(), tor_rhs)
    translation = np.zeros(bend.N)
    translation[upright] = 1.
    rotation = np.zeros(bend.N)
    rotation[upright] = bend.doflocs[1, upright]
    rotation[axial] = -bend.doflocs[0, axial]
    np.testing.assert_allclose([translation@bend_rhs, rotation@bend_rhs], np.eye(2), atol=1e-8)
    np.testing.assert_allclose([translation@reactions, rotation@reactions], -np.eye(2), atol=2e-7)
    np.testing.assert_allclose(tor.doflocs[0]@tor_rhs, 1., atol=1e-8)
    np.testing.assert_allclose(tor.doflocs[0]@tor_reactions, -1., atol=1e-7)
    fillet_bend = FacetBasis(mesh, vector, facets=edges['fillet'], intorder=8)
    fillet_tor = FacetBasis(mesh, quadratic, facets=edges['fillet'], intorder=8)
    pos = fillet_bend.global_coordinates()
    normals = []
    for i in range(2):
        strain = bend_strain(fillet_bend.interpolate(u[:, i]), pos[0])
        normals.append(np.concatenate([2*SHEAR*strain[:3]+LAME*strain[:3].sum(axis=0),
                                       SHEAR*strain[3:]]).reshape(6, -1))
    torsion = (SHEAR*twist_strain(fillet_tor.interpolate(phi), pos[0])).reshape(2, -1)
    return normals, torsion, pos.reshape(2, -1), mesh.nelements


def peak_response(solution, force, moment, torque):
    bending, torsion, positions, _ = solution
    angle = np.linspace(0, 2*np.pi, 144, endpoint=False)
    cos, sin = np.cos(angle), np.sin(angle)
    spatial = (force*bending[0]+moment*bending[1])[:, :, None]
    stress = spatial*np.array([cos, cos, cos, sin, cos, sin])[:, None, :]
    stress[[3, 5]] += (torque*torsion)[:, :, None]
    normal_a, normal_b, normal_c = stress[:3]
    vm = np.sqrt(.5*((normal_a-normal_b)**2+(normal_b-normal_c)**2+(normal_c-normal_a)**2)
                 + 3*np.sum(stress[3:]**2, axis=0))
    index, azimuth = np.unravel_index(vm.argmax(), vm.shape)
    return dict(peakVonMisesMPa=vm[index, azimuth].item(), peakAxialStationMm=positions[1, index].item())


def study(previous):
    assert previous['candidateId'] == 's215-c875' and len(previous['cases']) == 4
    geometry = previous['geometry']
    shaft = geometry['stubDiameterM']*500
    bore = geometry['sparInnerDiameterM']*1000
    overlap = geometry['bondOverlapM']*1000
    plate = min(geometry['flangeWidthM'], geometry['flangeHeightM'])*500
    thick = geometry['flangeThicknessM']*1000
    yield_mpa = previous['materialAssumptions']['aluminumYieldReferencePa']/1e6
    minimum_bore = 11.80  # Illustrative tolerance case, not a measurement.
    diameter_high = 2*shaft+.02
    rows = []
    for radius, setback in CASES:
        # The shoulder arc ends at the straight shank after one radius.
        added_radius = radius-np.sqrt(radius**2-(radius-min(radius, setback))**2)
        nominal_gap = bore/2-shaft-added_radius
        illustrative_gap = (minimum_bore-diameter_high)/2-added_radius
        assert nominal_gap > 0
        start = max(setback, radius)
        end = setback+overlap
        meshes = []
        for refinement in REFINEMENTS:
            solution = basis_responses(shaft, plate, thick, radius, start, end, refinement)
            cases = []
            for saved in previous['cases']:
                halves = {}
                for side, prior in saved['halves'].items():
                    load = prior['input']
                    root = peak_response(solution, load['wingNormalForceN'], load['bendingNm']*1000, load['twistNm']*1000)
                    root['peakAtExtraLoadMPa'] = root['peakVonMisesMPa']*previous['extraLoadFactor']
                    halves[side] = root
                cases.append(dict(name=saved['name'], halves=halves))
            meshes.append(dict(elements=solution[-1], division=refinement, cases=cases))
        fine, mid = meshes[-1], meshes[-2]
        mesh_delta = max(abs(fine_case['halves'][side]['peakVonMisesMPa']/
                             mid_case['halves'][side]['peakVonMisesMPa']-1)
                         for fine_case, mid_case in zip(fine['cases'], mid['cases'], strict=True)
                         for side in ('left', 'right'))
        assert mesh_delta < .04, (radius, mesh_delta)
        rows.append(dict(radiusMm=radius, tubeSetbackMm=setback, minNominalGapMm=nominal_gap.item(),
                         minIllustrativeGapMm=illustrative_gap.item(), effectiveStraightOverlapMm=end-start,
                         fineVsMediumPeakRelative=mesh_delta, meshes=meshes))
        print(f'R {radius:.2f} mm / setback {setback:.2f} mm: '
              f'{fine["cases"][-1]["halves"]["left"]["peakVonMisesMPa"]:.2f} MPa, mesh shift {mesh_delta:.2%}', flush=True)
    return dict(schemaVersion=1, candidateId=previous['candidateId'], aluminumYieldMPa=yield_mpa,
                extraLoadFactor=previous['extraLoadFactor'], aluminumYoungMPa=ELASTIC_MODULUS,
                poisson=POISSON, roundFlangeDiameterMm=2*plate, flangeThicknessMm=thick,
                illustrativeMinBoreMm=minimum_bore, illustrativeMaxStubDiameterMm=diameter_high, options=rows)


def plot(report, destination):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt

    static = [option['meshes'][-1]['cases'][-1]['halves']['left'] for option in report['options']]
    x = np.arange(len(static))
    fig, axis = plt.subplots(figsize=(9.4, 4.7), layout='constrained')
    axis.bar(x-.18, [item['peakVonMisesMPa'] for item in static], .36, color='#26678e', label='3.8 g static load')
    axis.bar(x+.18, [item['peakAtExtraLoadMPa'] for item in static], .36, color='#ac572f', label='1.5× static load')
    axis.axhline(report['aluminumYieldMPa'], color='#6d2748', ls='--', label='6061-T6 yield reference')
    labels = [f'{item["radiusMm"]:.2f} mm\n'+('Flush' if not item['tubeSetbackMm'] else
                                              f'{item["tubeSetbackMm"]:.2f} mm') for item in report['options']]
    axis.set(title='2.15 m trainer · shoulder fillet comparison', ylabel='Elastic peak stress (MPa)',
             xlabel='Fillet radius (top) and tube setback (bottom)')
    axis.set_xticks(x, labels)
    axis.legend(frameon=False)
    axis.grid(axis='y', alpha=.23)
    axis.set_axisbelow(True)
    axis.spines[['top', 'right']].set_visible(False)
    fig.savefig(destination, dpi=170)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('chart', type=Path)
    args = parser.parse_args()
    loads = ROOT/'docs/trainer-root-attachment-results.json'
    earlier = json.loads(loads.read_text(encoding='utf-8'))
    for name, expected in earlier['sourceSha256'].items():
        assert sha256((ROOT/name).read_bytes()).hexdigest() == expected, name
    verify_straight_shaft()
    gmsh.initialize()
    gmsh.option.setNumber('General.Terminal', 0)
    try:
        report = study(earlier)
    finally:
        gmsh.finalize()
    report['solverVersions'] = {name: version(name) for name in ('gmsh', 'scikit-fem', 'scipy', 'numpy')}
    report['sourceSha256'] = {str(p.relative_to(ROOT).as_posix()): sha256(p.read_bytes()).hexdigest()
                              for p in (Path(__file__).resolve(), loads)}
    plot(report, args.chart)
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
