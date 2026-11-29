"""Compare distributed static spar loads for the nine trainer candidates."""

import argparse
import json
from pathlib import Path

import numpy as np

from analyze_trainer_root_attachment import REPO, digest
from analyze_trainer_wing_bending import GRAVITY, check_beam, response


RANKING = REPO / 'docs/trainer-climb-limit-ranking.json'
BENDING = REPO / 'docs/trainer-wing-bending-results.json'
STRIP_COUNTS = (128, 256)
REFERENCE = 'https://ntrs.nasa.gov/citations/19930094469'


def blended_strips(geometry, resolution):
    stations, chords = np.asarray(geometry)[:, [1, 3]].T
    assert stations[0] == 0 and np.all(np.diff(stations) > 0) and np.all(chords > 0)
    edges = np.unique(np.r_[np.linspace(0, stations[-1], resolution + 1), stations])
    edge_chords = np.interp(edges, stations, chords)
    strips = (edge_chords[:-1] + edge_chords[1:]) * np.diff(edges) / 2
    position = edges / stations[-1]
    # Integrate each elliptical strip exactly before averaging with the chord profile.
    ellipse = 2 / np.pi * (np.arcsin(position) + position * np.sqrt(1 - position**2))
    fractions = (strips / strips.sum() + np.diff(ellipse)) / 2
    np.testing.assert_allclose(fractions.sum(), 1., atol=1e-12)
    assert np.all(fractions > 0)
    return edges, fractions


def screen(ranking, bending):
    assert ranking['winner'] == bending['candidateId']
    spar = bending['spar']
    factor = bending['referenceLoadFactor']
    inertia = spar['secondMomentM4']
    candidates = []
    for candidate in ranking['candidates']:
        model = candidate['model']
        if candidate['id'] == 'original':
            continue
        search = model['search']
        wing_load = factor * model['massProperties']['massKg'] * GRAVITY
        original_stress = wing_load * model['spanM'] / 8 * (spar['outerM'] / 2) / inertia
        np.testing.assert_allclose(original_stress, search['assumedSparStressPa'], rtol=1e-12)
        runs = []
        for resolution in STRIP_COUNTS:
            edges, fractions = blended_strips(model['geometry']['wing'], resolution)
            halves = {side: (edges, fractions * wing_load / 2) for side in ('left', 'right')}
            runs.append(response(halves, wing_load, 0., inertia)['halves']['left'])
        medium, fine = runs
        refinement = {key: abs(fine[key] - medium[key]) for key in ('rootMomentNm', 'tipBendM')}
        assert refinement['rootMomentNm'] < .02 and refinement['tipBendM'] < .0002, (candidate['id'], refinement)
        limit = search['assumedSparStressLimitPa']
        passes = [r['peakAbsBendingStressPa'] <= limit for r in runs]
        assert passes[0] == passes[1]
        accepted = all(case['accepted'] and row['comparison']['passed']
                       for case, row in zip(candidate['cases'], candidate['refinement'], strict=True))
        candidates.append(dict(id=candidate['id'], spanM=search['nominalSpanM'], chordScale=search['chordScale'],
                               totalWingReferenceLoadN=wing_load, legacyUniformStressMPa=original_stress / 1e6,
                               distributedStressMPa=fine['peakAbsBendingStressPa'] / 1e6,
                               assumedStressLimitMPa=limit / 1e6, rootMomentNm=fine['rootMomentNm'],
                               tipBendMm=fine['tipBendM'] * 1e3, stripCountPerHalf=len(fine['netNPerM']),
                               meshChange=refinement, sparScreenPassed=passes[-1], flightAccepted=accepted,
                               worstClearanceDistanceM=(max(case['distanceTo15mM'] for case in candidate['cases'])
                                                        if accepted else None)))
    assert len(candidates) == 9
    ordered = [row['id'] for row in sorted(
        (row for row in candidates if row['sparScreenPassed'] and row['flightAccepted']),
        key=lambda row: row['worstClearanceDistanceM'])]
    previous = [score['id'] for score in ranking['scores'] if score['id'] != 'original' and score['eligible']]
    winner, = [item for item in candidates if item['id'] == ranking['winner']]
    prior_bending = bending['distributed3p8gReference']['halves']['left']
    return dict(schemaVersion=1, sparOuterM=spar['outerM'], sparInnerM=spar['innerM'],
                referenceLoadFactor=factor, wingMassReliefIncluded=False, baseStripCountsPerHalf=STRIP_COUNTS,
                method='Chord and ellipse blend for an untwisted wing, scaled to the saved static load',
                methodSource=REFERENCE, assumptions=['Uses planform geometry', 'Omits geometric twist and airplane interference'],
                referenceMaterialSource=bending['sources']['material'], candidateResults=candidates,
                winnerComparison=dict(id=ranking['winner'], priorLiftingLineStressMPa=prior_bending['rootStressPa'] / 1e6,
                                      priorLiftingLineTipBendMm=prior_bending['tipBendM'] * 1e3,
                                      geometryOnlyStressMPa=winner['distributedStressMPa'],
                                      geometryOnlyTipBendMm=winner['tipBendMm']),
                priorAcceptedOrder=previous, acceptedOrderWithStaticSparScreen=ordered,
                sourceSha256={p.relative_to(REPO).as_posix(): digest(p) for p in
                              (RANKING, BENDING, Path(__file__).resolve(),
                               Path(__file__).with_name('analyze_trainer_wing_bending.py').resolve())})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    args = parser.parse_args()
    check_beam()
    ranking, bending = [json.loads(path.read_text(encoding='utf-8')) for path in (RANKING, BENDING)]
    result = screen(ranking, bending)
    args.report.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(f"Verified the beam reference and screened {len(result['candidateResults'])} candidate spar loads.")
