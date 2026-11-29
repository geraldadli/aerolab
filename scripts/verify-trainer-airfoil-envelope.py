"""Check that the SD7037 wing fits inside the trainer trial's clearance box."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import aerosandbox as asb
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'simulation'))
from generate_trainer_airfoil_trial import CANDIDATE, COORDINATE_SHA256
from trainer_3d_model import aircraft


def verify(coordinates, baseline):
    coordinate_hash = sha256(coordinates.read_bytes()).hexdigest()
    if coordinate_hash != COORDINATE_SHA256 or baseline['id'] != CANDIDATE:
        raise ValueError('Expected the Airfoil Lab SD7037 and the ranked 2.15 m trainer.')
    model = baseline['model']
    box = next(part for part in baseline['envelope']['parts'] if part['id'] == 'main-wing')
    foil = asb.Airfoil('sd7037', coordinates=str(coordinates.resolve()))
    cg = np.asarray(model['massProperties']['cgBodyM'])
    checks = []
    for aileron in np.linspace(-4, 4, 33):
        wing = aircraft(aileron=aileron).wings[0]
        for section, dimensions in zip(wing.xsecs, model['geometry']['wing'], strict=True):
            section.xyz_le = np.asarray(dimensions[:3])
            section.chord, section.twist = dimensions[3:]
            section.airfoil = foil
            for control in section.control_surfaces:
                section.airfoil = section.airfoil.add_control_surface(
                    deflection=control.deflection, hinge_point_x=control.hinge_point,
                    modify_coordinates=True, modify_polars=False)
        points, _ = wing.mesh_body(chordwise_resolution=200)
        body_points = np.asarray(points) * [-1, 1, -1] - cg
        margin = np.asarray(box['halfSizeM']) - np.abs(body_points - np.asarray(box['centerBodyM']))
        checks.append({'aileronDeg': float(aileron), 'points': len(points),
                       'minimumBoxMarginM': float(margin.min())})
    margin = min(check['minimumBoxMarginM'] for check in checks)
    return {'coordinateSha256': coordinate_hash, 'candidateId': CANDIDATE,
            'box': box, 'minimumBoxMarginM': margin, 'checks': checks, 'passed': margin >= -1e-12}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('coordinates', type=Path)
    parser.add_argument('baseline', type=Path, help='Original envelope input or the trial result JSON.')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    source = json.loads(args.baseline.read_text(encoding='utf-8'))
    if isinstance(source, list):
        baseline = next(candidate for candidate in source if candidate['id'] == CANDIDATE)
    else:
        baseline = {**source['baseline'], 'envelope': source['baseline']['cases'][0]['envelope']}
    result = verify(args.coordinates, baseline)
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(f"{len(result['checks'])} sampled aileron settings. Minimum box margin: {result['minimumBoxMarginM']:.6f} m.")
    if not result['passed']:
        sys.exit(1)
