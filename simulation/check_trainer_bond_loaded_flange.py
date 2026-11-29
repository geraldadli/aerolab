"""Check the trainer's aluminum shoulder with the elastic bond traction applied."""

import argparse
from functools import partial
import json
from pathlib import Path

import gmsh
import numpy as np
from skfem.quadrature import get_quadrature_tri

from analyze_trainer_bond_transfer import REFERENCE, bond_fields
from analyze_trainer_flexible_flange import FILLET, MESH_SIZES, PRELOADS, SETBACK, run_mesh
from check_trainer_plate_sensitivity import SupportTangents, matched_assembly
from sweep_trainer_plate_thickness import BASELINE, LOADS, ROOT, digest, inputs


THICKNESS = ROOT / 'docs/trainer-thicker-plate-sensitivity-results.json'


def bond_quadrature(basis):
    """Integrate each flat face only on the bonded side of the tube lip."""
    mesh = basis.mesh
    faces = mesh.facets[:, basis.find].T
    vertices = mesh.p[:, faces].transpose(1, 2, 0)
    heights = vertices[:, :, 2] - SETBACK
    identity = np.eye(3)
    full = np.flatnonzero(np.all(heights >= 0., axis=1)).tolist()
    face_ids = full.copy()
    fragments = [identity] * len(full)
    for face in np.flatnonzero(np.any(heights > 0., axis=1) & np.any(heights < 0., axis=1)):
        polygon = []
        for first, second in ((0, 1), (1, 2), (2, 0)):
            start, end = heights[face, [first, second]]
            if start >= 0.:
                polygon.append(identity[first])
            if start * end < 0.:
                ratio = start / (start - end)
                polygon.append((1 - ratio) * identity[first] + ratio * identity[second])
        for index in range(1, len(polygon) - 1):
            face_ids.append(face)
            fragments.append([polygon[0], polygon[index], polygon[index + 1]])

    fragments = np.asarray(fragments)
    points, weights = get_quadrature_tri(8)
    local = np.vstack((1 - points.sum(axis=0), points))
    barycentric = fragments.transpose(0, 2, 1) @ local
    mapped = fragments @ vertices[face_ids]
    positions = vertices[face_ids].transpose(0, 2, 1) @ barycentric
    x, y, _ = positions.transpose(1, 0, 2)
    u, v = mapped[:, 1] - mapped[:, 0], mapped[:, 2] - mapped[:, 0]
    # Map the facet to the true cylinder for dA = R dtheta dz. The nodal
    # reactions still use the actual flat-element coordinates.
    dtheta_du = (x * u[:, 1, None] - y * u[:, 0, None]) / (x**2 + y**2)
    dtheta_dv = (x * v[:, 1, None] - y * v[:, 0, None]) / (x**2 + y**2)
    radius = np.median(np.hypot(vertices[:, :, 0], vertices[:, :, 1]))
    weights = radius * abs(dtheta_du * v[:, 2, None] - dtheta_dv * u[:, 2, None]) * weights
    a, b, c = barycentric.transpose(1, 0, 2)
    shape = np.stack((a * (2 * a - 1), b * (2 * b - 1), c * (2 * c - 1), 4 * a * b, 4 * b * c, 4 * c * a), axis=1)

    edge_index = {tuple(sorted(edge)): index for index, edge in enumerate(mesh.edges.T)}
    edges = [[edge_index[tuple(sorted((nodes[i], nodes[j])))] for i, j in ((0, 1), (1, 2), (2, 0))]
             for nodes in faces]
    indices = np.concatenate((basis.nodal_dofs[:, faces], basis.edge_dofs[:, edges]), axis=-1)
    indices = indices[:, face_ids].transpose(1, 2, 0)
    return positions.transpose(1, 0, 2), shape, weights, indices


def elastic_load(layout, projection, basis, force, bending, torque):
    force_load = bond_fields(layout, SETBACK / 1000, (1., 0., 0.), REFERENCE)
    bending_load = bond_fields(layout, SETBACK / 1000, (0., 1., 0.), REFERENCE)
    twist_load = bond_fields(layout, SETBACK / 1000, (0., 0., 1.), REFERENCE)
    (x, y, z), shape, weights, indices = bond_quadrature(basis)
    r = np.hypot(x, y)
    nx, ny = x / r, y / r
    zero = np.zeros_like(nx)
    t = (z - SETBACK) / (1000 * force_load.length)
    assert np.all(t >= -1e-12) and np.all(t <= 1 + 1e-12)
    t = np.clip(t, 0., 1.)

    def assemble(x_traction, y_traction, z_traction):
        traction = np.stack((x_traction, y_traction, z_traction), axis=1)
        nodal_loads = np.einsum('fcq,fkq,fq->fkc', traction, shape, weights)
        vector = np.zeros(basis.N)
        np.add.at(vector, indices.reshape(-1), nodal_loads.reshape(-1))
        return vector

    def components(fields):
        return [a.reshape(t.shape) / 1e6 for a in fields.tractions(t.ravel())]

    def transverse(fields):
        normal, slide, tilt, _ = components(fields)
        xy = (normal - slide) * nx * ny
        return (assemble(xy, normal * ny**2 + slide * nx**2, -tilt * ny),
                assemble(normal * nx**2 + slide * ny**2, xy, -tilt * nx))

    force_y, force_x = transverse(force_load)
    bending_y, bending_x = transverse(bending_load)
    twist = components(twist_load)[-1]
    radius, length = 1000 * force_load.radius, 1000 * force_load.length
    values = np.column_stack([force_y, bending_y, assemble(-twist * ny, twist * nx, zero),
                              force_x, bending_x, assemble(zero, zero, np.full_like(zero, 1 / (2 * np.pi * radius * length)))])
    xyz = basis.doflocs[:, ::3].T

    def wrench(assembled):
        vectors = assembled.reshape(-1, 3)
        return np.r_[vectors.sum(axis=0), np.cross(xyz, vectors).sum(axis=0)]

    indices = [1, 3, 5, 0, 4, 2]
    units = np.array([1., -1000., 1000., 1., 1000., 1.])
    transform = np.column_stack([wrench(col)[indices] / units for col in values.T])
    target = np.array([force, bending / 1000, torque / 1000, 0., 0., 0.])
    correction = np.linalg.solve(transform, target)
    np.testing.assert_allclose(correction, target, rtol=.035, atol=.35)
    projection.update(targetNAndNm=target.tolist(), correctionsNAndNm=(correction - target).tolist(),
                      uncorrectedNAndNm=(transform @ target).tolist())
    result = values @ correction
    np.testing.assert_allclose(wrench(result)[indices] / units, target, atol=1e-10)
    return result, wrench


def evaluate(report, mesh_path):
    geometry, material, load = inputs()
    previous = json.loads(THICKNESS.read_text(encoding='utf-8'))
    assert previous['filletMm'] == FILLET and previous['setbackMm'] == SETBACK
    assert previous['lightestImprovedSharedMeshPairMm'] == [6.5, 4.]
    layout = {**geometry, 'flangeThicknessM': .0068, 'backingThicknessM': .004}
    matched = None if mesh_path is None else matched_assembly(mesh_path, 6.8, 4., 2)
    projection = {}
    tangent = SupportTangents()
    gmsh.initialize()
    gmsh.option.setNumber('General.Terminal', 0)
    gmsh.option.setNumber('General.NumThreads', 2)
    try:
        result = run_mesh(layout, load, *MESH_SIZES[2], PRELOADS, 'mkl', check_rigid=False,
                          check_volumes=True, tangent_solver=tangent, assembled_mesh=matched,
                          load_builder=partial(elastic_load, layout, projection))
    finally:
        tangent.close()
        gmsh.finalize()
    result.pop('supportCases')
    for run in result['flexible']:
        peak = max(run['peakShoulderMPa'], run['joinerVolume']['peakMPa'], run['backingVolume']['peakMPa'])
        run['peakAluminumMPa'] = peak
        run['marginMPa'] = material['aluminumYieldMPa'] - peak
    paths = [Path(__file__).resolve(), Path(__file__).with_name('analyze_trainer_bond_transfer.py').resolve(),
             Path(__file__).with_name('analyze_trainer_flexible_flange.py').resolve(), BASELINE, LOADS, THICKNESS]
    output = dict(schemaVersion=1, flangeMm=6.8, backingMm=4., rigidSupport=True,
                  filletMm=FILLET, setbackMm=SETBACK, overlapMm=1000 * layout['bondOverlapM'],
                  loadFactor=material['loadFactor'], referenceBondModuliPa=REFERENCE, loadProjection=projection,
                  matchedMeshSha256=None if mesh_path is None else digest(mesh_path), mesh=result,
                  sourceSha256={path.relative_to(ROOT).as_posix(): digest(path) for path in paths})
    report.write_text(json.dumps(output, allow_nan=False, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--matched-mesh', type=Path)
    args = parser.parse_args()
    evaluate(args.output, args.matched_mesh)
