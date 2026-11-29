"""Generate geometry and local polar inputs for the trainer's tail and axial wake study."""

import argparse
import hashlib
import json
from pathlib import Path

import aerosandbox as asb
import numpy as np
from scipy.special import roots_legendre

from generate_trainer_ground_effect import HEIGHTS, RANKING, ROOT, wing_coefficients


WING_TABLE = ROOT / "simulation/data/trainer-ground-effect-v1.json"


def polar(name, reynolds):
    foil = asb.Airfoil(name)
    alpha = np.linspace(-5., 7., 13)
    result = foil.get_aero_from_neuralfoil(alpha=alpha, Re=reynolds, model_size="large")
    a0, intercept = np.polyfit(np.deg2rad(alpha), result["CL"], 1)
    zero = np.rad2deg(-intercept / a0)
    cd0 = foil.get_aero_from_neuralfoil(alpha=zero, Re=reynolds, model_size="large")["CD"].item()
    assert 4 < a0 < 9 and .004 < cd0 < .04, (name, reynolds, a0, cd0)
    return float(a0), float(zero), float(cd0)


def strips(geometry, cg, vertical=False):
    nodes, weights = roots_legendre(18)
    result = []
    span_axis = 2 if vertical else 1
    for left, right in zip(geometry[:-1], geometry[1:]):
        for node, weight in zip(nodes, weights, strict=True):
            v = (node + 1) / 2
            x, y, z, chord, twist = left + v * (right - left)
            pos = [-x - .25 * chord * np.cos(np.deg2rad(twist)) - cg[0],
                   y - cg[1], -z + .25 * chord * np.sin(np.deg2rad(twist)) - cg[2]]
            area = float(weight * (right[span_axis] - left[span_axis]) * chord / 2)
            result.append(dict(pointM=pos, areaM2=area, incidenceDeg=twist))
            if not vertical:
                result.append(dict(pointM=[pos[0], -pos[1], pos[2]], areaM2=area, incidenceDeg=twist))
    return result


def wing_circulation(chord, span, height, slope):
    strips = len(chord)
    edges = np.linspace(-span / 2, span / 2, strips + 1)
    centers = (edges[1:] + edges[:-1]) / 2
    d = centers[:, None] - edges
    trail = 1 / d
    if height is not None:
        trail -= d / (d*d + 4*height**2)
    wake = (trail[:, :-1] - trail[:, 1:]) / (4*np.pi)
    gamma = np.linalg.solve(wake + np.diag(2/(slope*chord)), np.ones(strips))
    np.testing.assert_allclose(gamma, gamma[::-1], rtol=1e-10)
    assert np.all(gamma>0)
    return edges, gamma


def wing_wake_profiles(geo, reference):
    span = reference["projectedSpanM"]
    slope = reference["section"]["liftSlopePerRad"]
    area = reference["wingAreaM2"]
    strips = 40
    centers = -span/2 + (np.arange(strips)+.5)*span/strips
    chord = np.interp(abs(centers),geo[:, 1],geo[:, 3])
    edges, free = wing_circulation(chord,span,None,slope)
    lift = 2*sum(free)*span/strips/area
    np.testing.assert_allclose(lift,reference["freeLiftSlopePerRad"],rtol=.012)
    rows = []
    for h in HEIGHTS:
        _, gamma = wing_circulation(chord,span,h*span,slope)
        w = np.clip(h-1,0.,1.)
        faded = free+(gamma-free)*(1-w*w*(3-2*w))
        rows.append([h,*faded.tolist()])
    return dict(stripEdgesM=edges.tolist(),freeCirculationPerSpeedPerRadM=free.tolist(),circulationRows=rows)



def generate():
    ranking, wing_table = [json.loads(p.read_text(encoding="utf-8")) for p in (RANKING, WING_TABLE)]
    winner = next(c for c in ranking["candidates"] if c["id"] == ranking["winner"])
    model = winner["model"]
    assert winner["id"] == wing_table["candidateId"]
    geo = {key: np.array(value) for key, value in model["geometry"].items()}
    cg = model["momentReferenceBodyM"]
    w0 = polar("naca2412", 300_000)
    t0 = polar("naca0012", 120_000)
    surfaces = {}
    for key, section in (("wing", w0), ("horizontalTail", t0), ("verticalTail", t0)):
        vertical = key == "verticalTail"
        samples = strips(geo[key], cg, vertical)
        area = sum(row["areaM2"] for row in samples)
        span = geo[key][-1, 2] - geo[key][0, 2] if vertical else 2 * geo[key][-1, 1]
        if vertical:
            # The reflected fin represents the root plane in the same strip model.
            span *= 2
        edges = np.linspace(-span / 2, span / 2, 121)
        centers = (edges[:-1] + edges[1:]) / 2
        index = 2 if vertical else 1
        chord = np.interp(abs(centers) + (geo[key][0, 2] if vertical else 0), geo[key][:, index], geo[key][:, 3])
        ref_area = (2 if vertical else 1) * area
        free = wing_coefficients(edges, chord, ref_area, section[0])
        surfaces[key] = dict(stations=samples, areaM2=area, spanM=span, liftSlopePerRad=free[0],
                             zeroLiftDeg=section[1], profileDrag=section[2],
                             inducedDragFactor=free[1] / free[0]**2)
        if key == "horizontalTail":
            values = np.array([wing_coefficients(edges, chord, ref_area, section[0], span*h) for h in HEIGHTS]) / free
            x = np.clip(np.asarray(HEIGHTS) - 1, 0, 1)
            values = 1 + (values - 1) * (1 - x*x*(3-2*x))[:, None]
            assert all(np.diff(values[:, 0]) <= 0) and all(np.diff(values[:, 1]) >= 0)
            point = sum((np.array(row["pointM"]) * row["areaM2"] for row in samples), np.zeros(3)) / area
            surfaces[key].update(pointM=point.tolist(),
                                 heights=[[*pair] for pair in zip(HEIGHTS, values[:, 0], values[:, 1], strict=True)])
    sources = (RANKING, WING_TABLE, Path(__file__).resolve(), ROOT/"simulation/generate_trainer_ground_effect.py")
    return dict(schemaVersion=1, version="trainer-tail-axial-wake-1", candidateId=winner["id"],
                geometry=model["geometry"], momentReferenceBodyM=cg,
                wingWake={key: wing_table[key] for key in ("pointBodyM","projectedSpanM","wingIncidenceDeg",
                                                          "sectionZeroLiftDeg","wingAreaM2")} |
                         wing_wake_profiles(geo["wing"], wing_table),
                hinges=model["controls"]["hingeFractions"], surfaces=surfaces,
                modelSources=dict(tail="https://ntrs.nasa.gov/citations/19930084873",
                                  wake="https://ntrs.nasa.gov/citations/19760004918",
                                  propTailMeasurements="https://ntrs.nasa.gov/citations/19930091767"),
                sourceSha256={p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(generate(), indent=2, allow_nan=False) + "\n", encoding="utf-8")
