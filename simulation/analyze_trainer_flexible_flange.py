"""3D elastic shoulder check with flexible plates, bolt springs and face contact."""

import argparse
from hashlib import sha256
from itertools import product
import json
from pathlib import Path

import gmsh
import numpy as np
from scipy.sparse import block_diag, coo_matrix, diags, triu
from scipy.sparse.linalg import LinearOperator, cg, splu
from skfem import Basis, BilinearForm, ElementTetP2, ElementVector, FacetBasis, LinearForm, MeshTet, asm
from skfem.helpers import sym_grad
from skfem.models.elasticity import linear_elasticity
from skfem.models.poisson import mass

from analyze_trainer_shoulder import ELASTIC_MODULUS, LAME, SHEAR


ROOT = Path(__file__).resolve().parents[1]
FILLET, SETBACK, OVERLAP = 3., 3.2, 75.
SHAFT = 5.8
MESH_SIZES = ((2.8, .82), (2.25, .61), (1.8, .46))
BOLT_AREA = 5.03
BOLT_MODULUS, BOLT_SHEAR = 193_000., 74_000.
PRELOADS = (0., 600.)
WASHER_RADIUS = 3.35
EDGE_BAND = 2.


def geometry(layout, global_size, fillet_size):
    gmsh.clear()
    gmsh.model.add('flexible-root')
    model, occ = gmsh.model, gmsh.model.occ
    width, height, flange, backing, dx, dy, bore = (1000*layout[k] for k in
        ('flangeWidthM', 'flangeHeightM', 'flangeThicknessM', 'backingThicknessM',
         'boltPitchChordM', 'boltPitchVerticalM', 'holeDiameterM'))
    centres = list(product((-dx/2, dx/2), (-dy/2, dy/2)))
    end = SETBACK+OVERLAP
    coords = [(0., 0.), (SHAFT+FILLET, 0.), (SHAFT, FILLET), (SHAFT, SETBACK),
              (SHAFT, end), (0., end)]
    points = [occ.addPoint(r, 0, z) for r, z in coords]
    arc_centre = occ.addPoint(SHAFT+FILLET, 0, FILLET)
    curves = [occ.addCircleArc(a, arc_centre, b) if i == 1 else occ.addLine(a, b)
              for i, (a, b) in enumerate(zip(points, points[1:]+points[:1], strict=True))]
    meridian = occ.addPlaneSurface([occ.addCurveLoop(curves)])
    spun = occ.revolve([(2, meridian)], 0, 0, 0, 0, 0, 1, 2*np.pi)
    shaft = next(entity for entity in spun if entity[0] == 3)
    face_plate = occ.addBox(-width/2, -height/2, -flange, width, height, flange)
    joiner, _ = occ.fuse([shaft], [(3, face_plate)])
    both = []
    for base, bottom, depth in ((joiner[0], -flange, flange),
                               (None, -flange-backing, backing)):
        if base is None:
            base = (3, occ.addBox(-width/2, -height/2, bottom, width, height, depth))
        holes = [(3, occ.addCylinder(x, y, bottom, 0, 0, depth, bore/2)) for x, y in centres]
        cut, _ = occ.cut([base], holes)
        both.append(cut[0])
    _, fragments = occ.fragment(both[:1], both[1:])
    joiner, rear = (group[0] for group in fragments)
    occ.synchronize()
    # Discard the auxiliary plane and arc used to create the solid of revolution.
    boundary = {tag for _, tag in model.getBoundary([joiner, rear], combined=False, oriented=False)}
    occ.remove([(2, tag) for _, tag in model.getEntities(2) if tag not in boundary], recursive=False)
    occ.synchronize()
    gmsh.option.setNumber('Mesh.CharacteristicLengthMax', global_size)
    gmsh.option.setNumber('Mesh.MeshSizeFromPoints', 0)
    gmsh.option.setNumber('Mesh.MeshSizeExtendFromBoundary', 0)
    gmsh.option.setNumber('Mesh.Algorithm3D', 1)

    def surfaces(volume, z0, z1):
        return [tag for _, tag in model.getBoundary([volume], oriented=False)
                if np.allclose(np.array(model.getBoundingBox(2, tag))[[2, 5]], [z0, z1], atol=3e-5)]

    joiner_surfaces = [tag for _, tag in model.getBoundary([joiner], oriented=False)]
    fillet = [tag for tag in joiner_surfaces if model.getType(2, tag) == 'Torus']
    bond = [tag for tag in joiner_surfaces if model.getType(2, tag) == 'Cylinder' and
            np.isclose(occ.getMass(2, tag), 2*np.pi*SHAFT*(end-FILLET))]
    names = {'fillet': fillet, 'bond': bond,
             'front': surfaces(joiner, 0, 0), 'contact': surfaces(joiner, -flange, -flange),
             'rear': surfaces(rear, -flange-backing, -flange-backing)}
    assert all(names.values()), (names, [(tag, model.getType(2, tag), occ.getMass(2, tag)) for tag in joiner_surfaces])
    field = model.mesh.field
    dist = field.add('Distance')
    field.setNumbers(dist, 'SurfacesList', names['fillet'])
    field.setNumber(dist, 'Sampling', 35)
    near = field.add('Threshold')
    for key, value in dict(InField=dist, SizeMin=fillet_size, SizeMax=global_size, DistMin=.35, DistMax=4.).items():
        field.setNumber(near, key, value)
    field.setAsBackgroundMesh(near)
    model.mesh.generate(3)
    return joiner[1], rear[1], names, centres, width, height, flange+backing


def mesh_part(volume, surfaces):
    ids, xyz, _ = gmsh.model.mesh.getNodes()
    order = np.argsort(ids)
    tetra = gmsh.model.mesh.getElementsByType(4, volume)[1].reshape(-1, 4)
    used = np.unique(tetra)
    points = xyz.reshape(-1, 3)[order[np.searchsorted(ids[order], used)]]
    mesh = MeshTet(points.T.copy(), np.searchsorted(used, tetra).T.copy())
    facet_index = {tuple(sorted(row)): i for i, row in enumerate(mesh.facets.T)}
    boundary = {}
    for name, tags in surfaces.items():
        triangles = np.concatenate([gmsh.model.mesh.getElementsByType(2, tag)[1] for tag in tags]).reshape(-1, 3)
        boundary[name] = np.array([facet_index[tuple(sorted(row))] for row in np.searchsorted(used, triangles)])
    return mesh, boundary


def gap_columns(mesh_a, mesh_b, face_a, face_b, n_a, n_total):
    scalar = ElementTetP2()
    a = FacetBasis(mesh_a, scalar, facets=face_a, intorder=5)
    b = FacetBasis(mesh_b, scalar, facets=face_b, intorder=5)
    a_nodes = a.get_dofs(facets=face_a).all()
    b_nodes = b.get_dofs(facets=face_b).all()
    locations = {tuple(np.round(b.doflocs[:, i], 8)): i for i in b_nodes}
    match = [locations[tuple(np.round(a.doflocs[:, i], 8))] for i in a_nodes]
    assert len(match) == len(b_nodes) == len(set(match))
    area = asm(mass, a).diagonal()[a_nodes]
    area *= a.dx.sum()/area.sum()
    assert np.all(area > 0)
    # Each column returns an axial separation. Contact can carry compression only.
    idx = np.arange(len(a_nodes))
    gaps = coo_matrix((np.r_[np.ones(len(idx)), -np.ones(len(idx))],
                       (np.r_[3*a_nodes+2, n_a+3*np.asarray(match)+2], np.r_[idx, idx])),
                      shape=(n_total, len(idx))).tocsc()
    return gaps, area


def washer_weights(basis, cx, cy):
    @LinearForm
    def footprint(v, w):
        radius = np.hypot(w.x[0]-cx, w.x[1]-cy)
        return v*(radius <= WASHER_RADIUS)

    weights = asm(footprint, basis)
    assert weights.sum() > 15.  # An annular washer should have about 26 mm² footprint.
    weights /= weights.sum()
    # Correct quadrature of the cut annulus to its known centroid.
    moments = np.vstack((np.ones(len(weights)), basis.doflocs[0]-cx, basis.doflocs[1]-cy))
    weighted = moments*abs(weights)
    target = np.array([1., 0., 0.])
    weights += weighted.T@np.linalg.solve(weighted@moments.T, target-moments@weights)
    np.testing.assert_allclose(moments@weights, target, atol=1e-9)
    return weights


def bolt_columns(a, b, centres, n_a, n_total):
    rows, cols, values = [], [], []
    for i, (cx, cy) in enumerate(centres):
        a_weights, b_weights = washer_weights(a, cx, cy), washer_weights(b, cx, cy)
        for scalar_weights, offset, sign in ((a_weights, 0, 1), (b_weights, n_a, -1)):
            indices = np.flatnonzero(scalar_weights)
            for dim in range(3):
                rows.extend(offset+3*indices+dim)
                cols.extend([3*i+dim]*len(indices))
                values.extend(sign*scalar_weights[indices])
    return coo_matrix((values, (rows, cols)), shape=(n_total, 3*len(centres))).tocsc()


def load_vector(basis, force, bending, torque):
    @LinearForm
    def bond(v, w):
        x, y, z = w.x
        arm = z-SETBACK-OVERLAP/2
        q = w.force/OVERLAP + 12*(w.moment-w.force*(SETBACK+OVERLAP/2))*arm/OVERLAP**3
        other = w.other_force/OVERLAP + 12*(w.other_moment-w.other_force*(SETBACK+OVERLAP/2))*arm/OVERLAP**3
        r = np.hypot(x, y)
        nx, ny = x/r, y/r
        pressure = (q*ny+other*nx)/(np.pi*SHAFT)
        shear = w.torque/(2*np.pi*SHAFT**2*OVERLAP)
        return (z >= SETBACK)*((pressure*nx-shear*ny)*v[0]+(pressure*ny+shear*nx)*v[1])

    bases = np.column_stack([asm(bond, basis, force=f, moment=m, torque=t, other_force=g, other_moment=n)
                             for f, m, t, g, n in np.eye(5)])
    xyz = basis.doflocs[:, ::3].T

    def wrench(values):
        vectors = values.reshape(-1, 3)
        return np.r_[vectors.sum(axis=0), np.cross(xyz, vectors).sum(axis=0)]

    indices = [1, 3, 5, 0, 4]
    transform = np.column_stack([wrench(col)[indices] for col in bases.T])
    target = [force, -bending, torque, 0., 0.]
    vector = bases@np.linalg.solve(transform, target)
    recovered = wrench(vector)
    np.testing.assert_allclose(recovered[indices], target, rtol=1e-10, atol=1e-10)
    np.testing.assert_allclose(recovered[2], 0., atol=1e-10)
    return vector, wrench


def factorize(k):
    return splu(k.tocsc(), permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0.,
                options={'SymmetricMode': True})


def direct_solve(k, rhs, backend):
    if backend == 'mkl':
        from pypardiso import PyPardisoSolver
        solver = PyPardisoSolver(mtype=2)
        try:
            return solver.solve(triu(k, format='csr'), rhs)
        finally:
            solver.free_memory(everything=True)
    return factorize(k).solve(rhs)


def joint_solve(k, contact, bolt_axial, contact_k, axial_k, loads, preload, backend, preconditioner,
                initial=None, *, tangent_solver=None):
    # Semismooth Newton on compression-only contact and tension-only bolts.
    u = np.zeros(k.shape[0]) if initial is None else initial.copy()
    free_extension = preload/axial_k

    def terms(current):
        gaps = contact.T@current
        elongation = bolt_axial.T@current+free_extension
        n = np.maximum(elongation, 0.)*axial_k
        p = np.minimum(gaps, 0.)*contact_k
        return gaps, elongation, n, p, k@current+bolt_axial@n+contact@p-loads

    for step in range(32):
        gaps, elongation, bolt_load, contact_load, residual = terms(u)
        norm = np.linalg.norm(residual)
        if norm < 2e-5:
            return u, gaps, bolt_load, contact_load, step
        active, taut = gaps <= 1e-12, elongation >= -1e-12
        contacts = contact[:, active]
        bolts = bolt_axial[:, taut]
        system = k+(contacts.multiply(contact_k[active]))@contacts.T+(bolts*axial_k)@bolts.T
        if tangent_solver is not None:
            increment = tangent_solver(system, -residual)
        elif preconditioner is None:
            increment = direct_solve(system, -residual, backend)
        else:
            increment, status = cg(system, -residual, M=preconditioner, rtol=1e-9, maxiter=650)
            if status:
                increment = direct_solve(system, -residual, backend)
        # Minimize the convex strain energy along the Newton direction. An
        # interface change can raise the force residual while reducing energy.
        gap_step = contact.T@increment
        bolt_step = bolt_axial.T@increment
        slope = (k@u-loads)@increment
        curvature = increment@(k@increment)

        def derivative(t):
            return (slope+curvature*t + (contact_k*np.minimum(gaps+t*gap_step, 0.))@gap_step
                    + (axial_k*np.maximum(elongation+t*bolt_step, 0.))@bolt_step)

        fraction = 1.
        if derivative(fraction) > 0.:
            lower, upper = 0., 1.
            for _ in range(28):
                mid = (lower+upper)/2
                if derivative(mid) > 0.:
                    upper = mid
                else:
                    lower = mid
            fraction = (upper+lower)/2
        u += fraction*increment
    raise RuntimeError(f'Contact did not converge, residual {norm:.4g} N')


def fillet_stress(basis, displacement, key='peakShoulderMPa'):
    eps = sym_grad(basis.interpolate(displacement))
    stress = 2*SHEAR*eps+LAME*np.eye(3)[:, :, None, None]*np.einsum('ii...->...', eps)
    dev = stress-np.eye(3)[:, :, None, None]*np.einsum('ii...->...', stress)/3
    vm = np.sqrt(1.5*np.sum(dev**2, axis=(0, 1)))
    loc = np.unravel_index(vm.argmax(), vm.shape)
    return {key: float(vm[loc]), 'positionMm': basis.global_coordinates()[:, loc[0], loc[1]].tolist()}


def backing_support(mesh, rear_faces, width, height, offset, total):
    """Normal springs distributed over the existing perimeter footprint."""
    face = FacetBasis(mesh, ElementTetP2(), facets=rear_faces, intorder=5)
    nodes = face.get_dofs(facets=rear_faces).all()

    def on_band(x, y):
        return (np.abs(x) >= width/2-EDGE_BAND-1e-8) | (np.abs(y) >= height/2-EDGE_BAND-1e-8)

    @BilinearForm
    def band_mass(u, v, w):
        return u*v*on_band(w.x[0], w.x[1])

    selected = nodes[on_band(*face.doflocs[:2, nodes])]
    weights = asm(band_mass, face).diagonal()[selected]
    assert np.all(weights > 0)
    area = width*height-(width-2*EDGE_BAND)*(height-2*EDGE_BAND)
    normal = offset+3*selected+2
    diagonal = np.zeros(total)
    diagonal[normal] = area*weights/weights.sum()
    np.testing.assert_allclose(diagonal.sum(), area, atol=1e-10)
    return normal, diagonal, area


def mesh_assembly(layout, bulk_size, fillet_size):
    front, rear, faces, centres, width, height, grip = geometry(layout, bulk_size, fillet_size)
    ma, fa = mesh_part(front, {k: faces[k] for k in ('fillet', 'bond', 'front', 'contact')})
    mb, fb = mesh_part(rear, {k: faces[k] for k in ('contact', 'rear')})
    return ma, fa, mb, fb, centres, width, height, grip


def run_mesh(layout, load, bulk_size, fillet_size, preloads, backend, *,
             check_rigid=True, check_volumes=False, tangent_solver=None, support_stiffnesses=(None,),
             assembled_mesh=None, load_builder=load_vector):
    ma, fa, mb, fb, centres, width, height, grip = (
        mesh_assembly(layout, bulk_size, fillet_size) if assembled_mesh is None else assembled_mesh)
    scalar, vector = ElementTetP2(), ElementVector(ElementTetP2())
    a, b = Basis(ma, vector, intorder=4), Basis(mb, vector, intorder=4)
    print(f'Mesh {ma.nelements+mb.nelements:,} elements, {a.N+b.N:,} DOFs', flush=True)
    elasticity = linear_elasticity(LAME, SHEAR)
    if tangent_solver is not None:
        elasticity.nthreads = 2
    ka, kb = (asm(elasticity, basis) for basis in (a, b))
    resultant, wrench = load_builder(FacetBasis(ma, vector, facets=fa['bond'], intorder=6), *load)
    target = wrench(resultant)
    fillet = FacetBasis(ma, vector, facets=fa['fillet'], intorder=6)

    baseline = None
    if check_rigid:
        rigid = a.get_dofs(facets=fa['contact']).all()
        free_rigid = np.setdiff1d(np.arange(a.N), rigid)
        fixed_result = np.zeros(a.N)
        fixed_result[free_rigid] = direct_solve(ka.tocsc()[free_rigid][:, free_rigid], resultant[free_rigid], backend)
        np.testing.assert_allclose(wrench(ka@fixed_result-resultant), -target, atol=.003, rtol=1e-6)
        baseline = fillet_stress(fillet, fixed_result)
        print(f'  Rigid rectangular shoulder {baseline["peakShoulderMPa"]:.2f} MPa', flush=True)

    pair, area = gap_columns(ma, mb, fa['contact'], fb['contact'], a.N, a.N+b.N)
    ax = bolt_columns(FacetBasis(ma, scalar, facets=fa['front'], intorder=7),
                     FacetBasis(mb, scalar, facets=fb['rear'], intorder=7), centres, a.N, a.N+b.N)[:, 2::3]
    bearing = bolt_columns(FacetBasis(ma, scalar, facets=fa['contact'], intorder=7),
                          FacetBasis(mb, scalar, facets=fb['contact'], intorder=7), centres, a.N, a.N+b.N)
    shear = bearing[:, [i for i in range(bearing.shape[1]) if i%3 != 2]]
    k_s = BOLT_SHEAR*BOLT_AREA/grip
    k_n = BOLT_MODULUS*BOLT_AREA/grip
    k = block_diag((ka, kb), format='csr')+(shear*k_s)@shear.T
    rhs = np.r_[resultant, np.zeros(b.N)]
    back = b.get_dofs(facets=fb['rear']).all()
    r, z = b.doflocs[:2, back]
    support = (abs(r) >= width/2-EDGE_BAND-1e-8) | (abs(z) >= height/2-EDGE_BAND-1e-8)
    restrained = a.N+back[support]
    supported_normals = a.N+back[support & (back%3 == 2)]
    spring_area = None
    if any(value is not None for value in support_stiffnesses):
        normals, area_per_dof, spring_area = backing_support(mb, fb['rear'], width, height, a.N, a.N+b.N)
        np.testing.assert_array_equal(normals, supported_normals)
    contact_k = area*ELASTIC_MODULUS
    xyz_total = np.hstack((a.doflocs, b.doflocs))[:, ::3].T
    results = []
    warm = {}
    for modulus in support_stiffnesses:
        fixed = restrained if modulus is None else np.setdiff1d(restrained, supported_normals)
        free = np.setdiff1d(np.arange(a.N+b.N), fixed)
        stiffness = k[free][:, free].tocsr()
        spring = None
        label = 'rigid'
        if modulus is not None:
            assert np.isfinite(modulus) and modulus > 0
            spring = area_per_dof*modulus
            stiffness += diags(spring[free], format='csr')
            label = f'{modulus:g} N/mm³'
        reduced_pair, reduced_ax = pair[free], ax[free]
        preconditioner = None
        if backend == 'scipy' and tangent_solver is None:
            closed = stiffness+(reduced_pair.multiply(contact_k))@reduced_pair.T+(reduced_ax*k_n)@reduced_ax.T
            preconditioner = LinearOperator(stiffness.shape, matvec=factorize(closed).solve)

        cases = []
        for preload in preloads:
            installed_init, loaded_init = warm.get((len(free), preload), (None, None))
            installed, _, fitted, _, iterations = joint_solve(
                stiffness, reduced_pair, reduced_ax, contact_k, k_n, np.zeros(len(free)), preload,
                backend, preconditioner, installed_init, tangent_solver=tangent_solver)
            displacement, gaps, pull, pressure, count = joint_solve(
                stiffness, reduced_pair, reduced_ax, contact_k, k_n, rhs[free], preload,
                backend, preconditioner, installed if loaded_init is None else loaded_init, tangent_solver=tangent_solver)
            warm[len(free), preload] = (installed, displacement)
            iterations += count
            all_u = np.zeros(a.N+b.N)
            all_u[free] = displacement
            residual = k@all_u+ax@pull+pair@pressure-rhs
            constrained_reactions = np.zeros_like(residual) if spring is None else -spring*all_u
            constrained_reactions[fixed] = residual[fixed]
            np.testing.assert_allclose(residual-constrained_reactions, 0., atol=2e-5)
            reactions = constrained_reactions.reshape(-1, 3)
            global_reaction = np.r_[reactions.sum(axis=0), np.cross(xyz_total, reactions).sum(axis=0)]
            np.testing.assert_allclose(global_reaction, -target, atol=.015, rtol=5e-6)
            stress = fillet_stress(fillet, all_u[:a.N])
            if check_volumes:
                stress['joinerVolume'] = fillet_stress(a, all_u[:a.N], 'peakMPa')
                stress['backingVolume'] = fillet_stress(b, all_u[a.N:], 'peakMPa')
            bolt_shear = (k_s*shear.T@all_u).reshape(-1, 2)
            eqv = np.sqrt(pull**2+3*np.sum(bolt_shear**2, axis=1))/BOLT_AREA
            cases.append(dict(freeShorteningPreloadN=preload, installedBoltTensionN=fitted.tolist(),
                              peakLoadedBoltTensionN=float(max(pull)), peakBoltEquivalentMPa=float(max(eqv)),
                              contactAreaFraction=float(area[gaps < 0].sum()/area.sum()),
                              maxFaceOpeningMm=float(max(0., gaps.max())),
                              maxAxialBackingDeflectionMm=float(max(abs(all_u[a.N+back[back%3 == 2]]))),
                              maxNormalSupportTravelMm=float(max(abs(all_u[supported_normals]))),
                              maxPenaltyPenetrationMm=float(max(0., -gaps.min())), newtonIterations=iterations, **stress))
            print(f'  {label}, preload {preload:.0f} N: shoulder {stress["peakShoulderMPa"]:.2f} MPa, '
                  f'opening {max(gaps):.4f} mm, {iterations} Newton steps', flush=True)
        results.append(dict(normalSupportStiffnessNPerMm3=modulus, sprungAreaMm2=spring_area, flexible=cases))
    return dict(bulkMeshMm=bulk_size, filletMeshMm=fillet_size, elements=int(ma.nelements+mb.nelements),
                degreesOfFreedom=int(a.N+b.N), rigidBack=baseline, flexible=results[0]['flexible'],
                supportCases=results)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--preview', action='store_true')
    parser.add_argument('--backend', choices=('scipy', 'mkl'), default='scipy')
    parser.add_argument('--refined-only', action='store_true', help='Run the two finer meshes.')
    args = parser.parse_args()
    root_path = ROOT/'docs/trainer-root-attachment-results.json'
    shoulder_path = ROOT/'docs/trainer-shoulder-results.json'
    previous, shoulder = (json.loads(p.read_text(encoding='utf-8')) for p in (root_path, shoulder_path))
    assert previous['candidateId'] == shoulder['candidateId'] == 's215-c875'
    for study in (previous, shoulder):
        for item, expected in study['sourceSha256'].items():
            assert digest(ROOT/item) == expected, item
    root = previous['cases'][-1]['halves']['left']['input']
    factor = previous['extraLoadFactor']
    load = [factor*root[key]*unit for key, unit in [('wingNormalForceN', 1), ('bendingNm', 1000), ('twistNm', 1000)]]
    assert previous['geometry']['bondOverlapM']*1000 == OVERLAP
    gmsh.initialize()
    gmsh.option.setNumber('General.Terminal', 0)
    try:
        meshes = (MESH_SIZES[0],) if args.preview else MESH_SIZES[:0:-1] if args.refined_only else MESH_SIZES
        results = [run_mesh(previous['geometry'], load, *size, (0.,) if args.preview else PRELOADS, args.backend)
                   for size in meshes]
        results.sort(key=lambda row: -row['filletMeshMm'])
    finally:
        gmsh.finalize()
    prior = next(item for item in shoulder['options'] if item['radiusMm'] == FILLET and item['tubeSetbackMm'] == SETBACK)
    rigid = prior['meshes'][-1]['cases'][-1]['halves']['left']['peakAtExtraLoadMPa']
    report = dict(candidateId=shoulder['candidateId'], filletRadiusMm=FILLET, setbackMm=SETBACK, overlapMm=OVERLAP,
                  circularRigidBackReferenceMPa=rigid, aluminumYieldMPa=shoulder['aluminumYieldMPa'],
                  loadFactor=factor, targetForceN=load[0], targetBendingNmm=load[1], targetTorqueNmm=load[2],
                  washerRadiusMm=WASHER_RADIUS, edgeSupportBandMm=EDGE_BAND, meshes=results, preview=args.preview,
                  sparseBackend=args.backend,
                  sourceSha256={p.relative_to(ROOT).as_posix(): digest(p) for p in
                                (Path(__file__).resolve(), root_path, shoulder_path)})
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
