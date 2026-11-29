"""Check plate tolerances and normal mount stiffness at the saved static load."""

import argparse
import json
from pathlib import Path

import gmsh
import numpy as np
from skfem import MeshTet

from analyze_trainer_flexible_flange import FILLET, SETBACK, OVERLAP, MESH_SIZES, PRELOADS, mesh_assembly, run_mesh
from sweep_trainer_plate_thickness import ROOT, LOADS, BASELINE, RepeatedTangents, digest, inputs


RANKING = ROOT/'docs/trainer-plate-sweep-results.json'


class SupportTangents(RepeatedTangents):
    def __call__(self, matrix, rhs):
        if self.solver is not None and self.matrix.shape != matrix.shape:
            self.close()
        return super().__call__(matrix, rhs)


def save_reference_mesh(path, mesh):
    layout, _, _ = inputs()
    layout.update(flangeThicknessM=.006, backingThicknessM=.004)
    gmsh.initialize()
    gmsh.option.setNumber('General.Terminal', 0)
    gmsh.option.setNumber('General.NumThreads', 1)
    try:
        ma, fa, mb, fb, centres, width, height, grip = mesh_assembly(layout, *MESH_SIZES[mesh])
    finally:
        gmsh.finalize()
    np.savez_compressed(path, ap=ma.p, at=ma.t, bp=mb.p, bt=mb.t, centres=centres,
                        width=width, height=height, grip=grip, mesh=mesh,
                        **{f'a_{key}': value for key, value in fa.items()},
                        **{f'b_{key}': value for key, value in fb.items()})


def matched_assembly(path, flange, backing, mesh):
    with np.load(path, allow_pickle=False) as data:
        assert int(data['mesh']) == mesh and float(data['grip']) == 10.
        ap, bp = data['ap'], data['bp']
        original_a, original_b = MeshTet(ap.copy(), data['at']), MeshTet(bp.copy(), data['bt'])
        ap[2] = np.where(ap[2] < 0, ap[2]*flange/6, ap[2])
        bp[2] = -flange+(bp[2]+6)*backing/4
        ma, mb = MeshTet(ap, data['at']), MeshTet(bp, data['bt'])
        point = np.full((3, 1), .25)
        for initial, morphed in ((original_a, ma), (original_b, mb)):
            np.testing.assert_array_equal(initial.facets, morphed.facets)
            old = initial.mapping().detDF(point)
            new = morphed.mapping().detDF(point)
            assert np.all(new/old > .9), 'A matched tetrahedron lost orientation or too much volume.'
        fa = {key[2:]: data[key] for key in data.files if key.startswith('a_')}
        fb = {key[2:]: data[key] for key in data.files if key.startswith('b_')}
        return ma, fa, mb, fb, data['centres'].tolist(), float(data['width']), float(data['height']), flange+backing


def evaluate(flange, backing, stiffnesses, mesh, output, matched_mesh=None):
    nominal, baseline, load = inputs()
    ranking = json.loads(RANKING.read_text(encoding='utf-8'))
    assert (ranking['winner']['flangeMm'], ranking['winner']['backingMm']) == (6., 4.)
    assert len(stiffnesses) == len(set(stiffnesses))
    layout = {**nominal, 'flangeThicknessM': flange/1000, 'backingThicknessM': backing/1000}
    tangent = SupportTangents()
    gmsh.initialize()
    gmsh.option.setNumber('General.Terminal', 0)
    gmsh.option.setNumber('General.NumThreads', 2)
    try:
        result = run_mesh(layout, load, *MESH_SIZES[mesh], PRELOADS, 'mkl', check_rigid=False,
                          check_volumes=True, tangent_solver=tangent, support_stiffnesses=stiffnesses,
                          assembled_mesh=(None if matched_mesh is None else matched_assembly(matched_mesh, flange, backing, mesh)))
    finally:
        tangent.close()
        gmsh.finalize()
    result.pop('flexible')  # Each row already lives under its support condition.
    threshold = baseline['aluminumYieldMPa']
    for support in result['supportCases']:
        for case in support['flexible']:
            peak = max(case['peakShoulderMPa'], case['joinerVolume']['peakMPa'], case['backingVolume']['peakMPa'])
            case.update(peakAluminumMPa=peak, marginMPa=threshold-peak)
        support['bothBelowYield'] = all(case['marginMPa'] > 0 for case in support['flexible'])
    sources = (Path(__file__).resolve(), ROOT/'simulation/analyze_trainer_flexible_flange.py',
               ROOT/'simulation/sweep_trainer_plate_thickness.py', LOADS, BASELINE, RANKING)
    report = dict(schemaVersion=1, candidateId=ranking['candidateId'], flangeMm=flange, backingMm=backing,
                  filletMm=FILLET, setbackMm=SETBACK, overlapMm=OVERLAP, loadFactor=baseline['loadFactor'],
                  aluminumYieldMPa=threshold, mesh=result,
                  sourceSha256={p.relative_to(ROOT).as_posix(): digest(p) for p in sources})
    if matched_mesh is not None:
        report['matchedMeshSha256'] = digest(matched_mesh)
    output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')


def support_value(text):
    if text == 'rigid':
        return None
    value = float(text)
    if not 0 < value < float('inf'):
        raise argparse.ArgumentTypeError('Choose a positive stiffness or rigid.')
    return value


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('flange', type=float)
    parser.add_argument('backing', type=float)
    parser.add_argument('output', type=Path)
    parser.add_argument('support', nargs='+', type=support_value)
    parser.add_argument('--fine', action='store_true')
    parser.add_argument('--matched-mesh', type=Path)
    args = parser.parse_args()
    evaluate(args.flange, args.backing, args.support, 2 if args.fine else 1, args.output, args.matched_mesh)
