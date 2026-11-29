"""Screen and rebuild SD7037 trainer data for a lower main-wing mounting angle."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import importlib.metadata as version
from pathlib import Path
import json
from unittest.mock import patch

import aerosandbox as asb
import numpy as np

import generate_trainer_span_search as span_search
from generate_trainer_airfoil_trial import CANDIDATE, COORDINATE_SHA256


def file_hash(file):
    return sha256(file.read_bytes()).hexdigest()


def mount(coordinates, delta_deg):
    if file_hash(coordinates) != COORDINATE_SHA256:
        raise ValueError('Use the same SD7037 coordinate file as AeroLab.')
    foil = asb.Airfoil('sd7037', coordinates=str(coordinates.resolve()))
    reference = span_search.trainer_aircraft

    def aircraft(*controls):
        plane = reference(*controls)
        for section in plane.wings[0].xsecs:
            section.airfoil = foil
            section.twist += delta_deg
        return plane

    return patch.object(span_search, 'trainer_aircraft', aircraft)


def screen(coordinates, output):
    # Use the same sea-level reference density and viscosity as the ground roll.
    speed = 11.0
    rho, mu = 1.225, 1.789e-5
    rows = []
    for delta in (0, -.25, -.5, -.75, -1, -1.25):
        with mount(coordinates, delta):
            meta, evaluate = span_search.make_candidate(CANDIDATE)
            re = rho * speed * meta['chordM'] / mu
            q_area = .5 * rho * speed ** 2 * meta['wingAreaM2']
            weight = meta['massProperties']['massKg'] * 9.80665
            alphas, elevators = (axis.ravel() for axis in np.meshgrid((0, .25, .5), (-1, 0, 1), indexing='ij'))
            for alpha, elevator, values in zip(alphas, elevators, evaluate(re, alphas, elevators), strict=True):
                cx, _, cz, _, cm, _ = values
                angle = np.deg2rad(alpha)
                up = float(q_area * (cx * np.sin(angle) - cz * np.cos(angle)))
                rows.append(dict(incidenceDeltaDeg=delta, airspeedMs=speed, alphaDeg=float(alpha),
                                 elevatorDeg=float(elevator), upN=up, weightN=weight,
                                 supportBeforeThrustN=weight-up,
                                 pitchMomentNm=float(cm*q_area*meta['chordM'])))
    output.write_text(json.dumps(rows, indent=2) + '\n', encoding='utf-8')
    print(f'{len(rows)} direct whole-aircraft force checks at 11 m/s.', flush=True)


def build_regime(coordinates, delta_deg, destination, regime):
    high = regime == 'high'
    axes = span_search.AXES if high else span_search.LOW_AXES
    bounds = span_search.LIMITS if high else span_search.BOUNDS
    identity = 'trainer-span-search-v1' if high else 'trainer-low-re-v1'
    with mount(coordinates, delta_deg):
        meta, evaluate = span_search.make_candidate(CANDIDATE)
        grid = span_search.generate_grid(evaluate, axes)
        rng = np.random.default_rng(20261123 + int(high))
        points = {key: rng.uniform(*bounds[key], size=160)
                  for key in ('alphaDeg', 'elevatorDeg', *span_search.PERTURBATIONS)}
        points['reynolds'] = np.exp(rng.uniform(*np.log(bounds['reynolds']), size=160))
        holdout = [dict(point={key: float(values[i]) for key, values in points.items()},
                        coefficients=expected.tolist())
                   for i, expected in enumerate(evaluate(**points))]
    folder = Path(__file__).resolve().parent
    sources = ('generate_trainer_sd7037_incidence.py', 'generate_trainer_airfoil_trial.py',
               'generate_trainer_span_search.py', 'generate_designs.py', 'trainer_3d_model.py',
               'aircraft_model.py', 'generate_trainer_3d.py', 'generate_low_re.py')
    provenance = dict(aerosandboxVersion=version.version('aerosandbox'),
                      neuralfoilVersion=version.version('neuralfoil'),
                      airfoil='SD7037', incidenceDeltaDeg=delta_deg,
                      coordinateSha256=COORDINATE_SHA256,
                      sourceSha256={'simulation/' + name: file_hash(folder / name) for name in sources})
    data = dict(schemaVersion=1, id=identity, fields=span_search.FIELDS, axes=axes, terms=span_search.TERMS,
                scales=span_search.SCALES, limits=bounds, model=meta, verificationGates=span_search.GATES,
                provenance=provenance, coefficients=grid.tolist())
    table = destination / f'{regime}.json'
    table.write_text(json.dumps(data, separators=(',', ':'), allow_nan=False), encoding='utf-8')
    reference = destination / f'{regime}-holdout.json'
    reference.write_text(json.dumps(holdout, separators=(',', ':'), allow_nan=False), encoding='utf-8')
    print(f'{regime}: saved table and 160 held-out points.', flush=True)
    return dict(tableSha256=file_hash(table), holdoutSha256=file_hash(reference))


def build(coordinates, delta_deg, destination):
    if not np.isfinite(delta_deg) or not -1.5 <= delta_deg < 0:
        raise ValueError('The mounting-angle trial requires a reduction up to 1.5 degrees.')
    if version.version('aerosandbox') != '4.2.10' or version.version('neuralfoil') != '0.3.3':
        raise RuntimeError('Use AeroSandbox 4.2.10 and NeuralFoil 0.3.3.')
    candidate = destination / CANDIDATE
    candidate.mkdir(parents=True, exist_ok=True)
    print(f'SD7037 mounting angle {2 + delta_deg:g} degrees. Building both regimes.', flush=True)
    with ProcessPoolExecutor(max_workers=2) as executor:
        jobs = {regime: executor.submit(build_regime, coordinates, delta_deg, candidate, regime)
                for regime in ('high', 'low')}
        tables = {regime: job.result() for regime, job in jobs.items()}
    evidence = dict(candidateId=CANDIDATE, mainWing='SD7037', incidenceDeltaDeg=delta_deg,
                    coordinateSha256=COORDINATE_SHA256,
                    generatorSha256=file_hash(Path(__file__)), tables=tables)
    (destination / 'incidence-input.json').write_text(json.dumps(evidence, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('coordinates', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--delta-deg', type=float)
    args = parser.parse_args()
    if args.delta_deg is None:
        screen(args.coordinates, args.output)
    else:
        build(args.coordinates, args.delta_deg, args.output)
