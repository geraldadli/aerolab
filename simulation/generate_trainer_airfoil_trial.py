"""Rebuild the 2.15 m trainer's aerodynamic tables with the Airfoil Lab's SD7037."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from unittest.mock import patch

import aerosandbox as asb

import generate_trainer_span_search as span_search


CANDIDATE = 's215-c875'
COORDINATE_SHA256 = '58dc2b375e8c96c4b2ad7acd2968de9d69334ec80c656da10a022981e470784f'


def build(coordinates, destination):
    digest = sha256(coordinates.read_bytes()).hexdigest()
    if digest != COORDINATE_SHA256:
        raise ValueError('Use the same SD7037 coordinate file as the Airfoil Lab.')
    foil = asb.Airfoil('sd7037', coordinates=str(coordinates.resolve()))
    original_aircraft = span_search.trainer_aircraft

    def with_sd7037(elevator=0., aileron=0., rudder=0.):
        plane = original_aircraft(elevator, aileron, rudder)
        for section in plane.wings[0].xsecs:
            section.airfoil = foil
        return plane

    # Scope the section replacement to this offline build. Reuse the original
    # grid, coefficient fit and holdout generator with the same candidate ID.
    with patch.object(span_search, 'trainer_aircraft', with_sd7037):
        span_search.build(CANDIDATE, destination)
    evidence = {
        'candidateId': CANDIDATE,
        'originalMainWing': 'NACA 2412',
        'mainWing': 'SD7037',
        'coordinateSha256': digest,
        'generatorSha256': sha256(Path(__file__).read_bytes()).hexdigest(),
        'aerodynamicSha256': [
            sha256((destination / CANDIDATE / name).read_bytes()).hexdigest()
            for name in ('high.json', 'low.json')
        ],
    }
    (destination / 'airfoil-input.json').write_text(json.dumps(evidence, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('coordinates', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    build(args.coordinates, args.destination)
