"""Rank flange and backing pairs under the saved 1.5× static load."""

import argparse
from hashlib import sha256
import json
from pathlib import Path

import gmsh
import numpy as np
from scipy.sparse import csr_matrix, triu

from analyze_trainer_flexible_flange import FILLET, SETBACK, OVERLAP, MESH_SIZES, PRELOADS, run_mesh


ROOT = Path(__file__).resolve().parents[1]
LOADS = ROOT/'docs/trainer-root-attachment-results.json'
BASELINE = ROOT/'docs/trainer-flexible-flange-results.json'
ALUMINUM_G_MM3 = .00270


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


class RepeatedTangents:
    """Reuse the MKL symbolic analysis across changes to contact and bolt state."""

    def __init__(self):
        self.solver = None

    @staticmethod
    def keys(matrix):
        size = matrix.shape[0]
        rows = np.repeat(np.arange(size, dtype=np.int64), np.diff(matrix.indptr))
        return rows*size+matrix.indices

    def __call__(self, matrix, rhs):
        from pypardiso import PyPardisoSolver

        upper = triu(matrix, format='csr')
        upper.sort_indices()
        keys = self.keys(upper)
        positions = np.searchsorted(self.pattern, keys) if self.solver is not None else None
        if positions is None or np.any(positions == self.pattern.size) or not np.array_equal(self.pattern[positions], keys):
            pattern = keys if self.solver is None else np.union1d(self.pattern, keys)
            self.close()
            width = matrix.shape[0]
            counts = np.bincount(pattern//width, minlength=width)
            ptr = np.r_[0, np.cumsum(counts)].astype(np.int32)
            cols = (pattern % width).astype(np.int32)
            self.solver = PyPardisoSolver(mtype=2)
            self.pattern = pattern
            self.matrix = csr_matrix((np.zeros(len(pattern)), cols, ptr), shape=matrix.shape)
            positions = np.searchsorted(pattern, keys)
            self.matrix.data[positions] = upper.data
            self.solver._check_A(self.matrix)
            self.solver.set_phase(11)
            self.solver._call_pardiso(self.matrix, np.zeros_like(rhs))
        else:
            self.matrix.data.fill(0.)
            self.matrix.data[positions] = upper.data
        self.solver.set_phase(23)
        result = self.solver._call_pardiso(self.matrix, np.ascontiguousarray(rhs))
        np.testing.assert_allclose(matrix@result, rhs, rtol=1e-7, atol=2e-6)
        return result

    def close(self):
        if self.solver is not None:
            self.solver.free_memory(everything=True)
            self.solver = None


def inputs():
    root, flex = (json.loads(p.read_text(encoding='utf-8')) for p in (LOADS, BASELINE))
    assert root['candidateId'] == flex['candidateId'] == 's215-c875'
    for item, expected in root['sourceSha256'].items():
        assert digest(ROOT/item) == expected, item
    assert (flex['filletRadiusMm'], flex['setbackMm'], flex['overlapMm']) == (FILLET, SETBACK, OVERLAP)
    assert flex['loadFactor'] == 1.5
    root_load = root['cases'][-1]['halves']['left']['input']
    load = [1.5*root_load[key]*unit for key, unit in [('wingNormalForceN', 1), ('bendingNm', 1000), ('twistNm', 1000)]]
    np.testing.assert_allclose(load, [flex['targetForceN'], flex['targetBendingNmm'], flex['targetTorqueNmm']], rtol=1e-11)
    return root['geometry'], flex, load


def evaluate(flange_mm, backing_mm, mesh, output):
    initial, flex, load = inputs()
    old_flange = initial['flangeThicknessM']*1000
    old_backing = initial['backingThicknessM']*1000
    if flange_mm < old_flange or backing_mm < old_backing:
        raise ValueError('Thickness candidates must be at least as thick as the reference plates.')
    layout = {**initial, 'flangeThicknessM': flange_mm/1000, 'backingThicknessM': backing_mm/1000}
    area = (initial['flangeWidthM']*initial['flangeHeightM'] -
            4*np.pi*(initial['holeDiameterM']/2)**2)*1e6
    assembly_g = ALUMINUM_G_MM3*area*(flange_mm+backing_mm)
    added_g = ALUMINUM_G_MM3*area*(flange_mm+backing_mm-old_flange-old_backing)
    fast = RepeatedTangents()
    gmsh.initialize()
    gmsh.option.setNumber('General.Terminal', 0)
    gmsh.option.setNumber('General.NumThreads', 2)
    try:
        result = run_mesh(layout, load, *MESH_SIZES[mesh], PRELOADS, 'mkl', check_rigid=False,
                          check_volumes=True, tangent_solver=fast)
    finally:
        fast.close()
        gmsh.finalize()
    yield_stress = flex['aluminumYieldMPa']
    for row in result['flexible']:
        row['peakAluminumMPa'] = max(row['peakShoulderMPa'], row['joinerVolume']['peakMPa'],
                                   row['backingVolume']['peakMPa'])
    worst = max(row['peakAluminumMPa'] for row in result['flexible'])
    report = dict(schemaVersion=1, candidateId=flex['candidateId'], flangeMm=flange_mm, backingMm=backing_mm,
                  filletMm=FILLET, tubeSetbackMm=SETBACK, bondOverlapMm=OVERLAP, loadFactor=flex['loadFactor'],
                  plateMassPerRootG=assembly_g, addedPlateMassPerRootG=added_g, aluminumYieldMPa=yield_stress,
                  peakAluminumMPa=worst, bothCasesBelowYield=worst<yield_stress, mesh=result,
                  sourceSha256={p.relative_to(ROOT).as_posix(): digest(p) for p in (
                      Path(__file__).resolve(), ROOT/'simulation/analyze_trainer_flexible_flange.py', LOADS, BASELINE)})
    output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print(f'{flange_mm:g}/{backing_mm:g} mm: {worst:.2f} MPa maximum aluminum stress', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('flange', type=float)
    parser.add_argument('backing', type=float)
    parser.add_argument('output', type=Path)
    parser.add_argument('--fine', action='store_true')
    args = parser.parse_args()
    evaluate(args.flange, args.backing, 2 if args.fine else 1, args.output)
