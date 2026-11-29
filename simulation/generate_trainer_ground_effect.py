"""Generate a wing-only image-wake ground-effect correction for the winning trainer."""

import argparse
import hashlib
import json
from importlib.metadata import version
from pathlib import Path

import aerosandbox as asb
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
RANKING = ROOT / "docs/trainer-climb-limit-ranking.json"
HEIGHTS = (.025, .035, .05, .075, .1, .125, .15, .175, .2, .25, .3, .4,
           .5, .65, .8, 1., 1.25, 1.5, 1.75, 2.)
SECTION_RE = 300_000
STRIP_COUNTS = (80, 160)
SOURCES = {
    "imageMethod": "https://web.mit.edu/drela/Public/web/aswing/ASWING_Extended_User_Manual.pdf",
    "wingTrend": "https://ntrs.nasa.gov/citations/19700009363",
    "finiteWingDrag": "https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/induced-drag-coefficient/",
}


def wing_coefficients(edges, chord, area, section_slope, height=None):
    """Lift and induced drag for one radian of section incidence above zero lift."""
    centers = (edges[1:] + edges[:-1]) / 2
    distance = centers[:, None] - edges[None, :]
    trail = 1 / distance
    if height is not None:
        # The wake is mirrored across a flat slip wall with opposite circulation.
        trail -= distance / (distance**2 + (2 * height)**2)
    downwash_kernel = (trail[:, :-1] - trail[:, 1:]) / (4 * np.pi)
    # Unknowns are strip circulation divided by freestream speed, in metres.
    # Lift slope uses the local incidence reduced by the induced downwash angle.
    circulation = np.linalg.solve(downwash_kernel + np.diag(2 / (section_slope * chord)),
                                 np.ones(len(chord)))
    downwash = downwash_kernel @ circulation
    widths = np.diff(edges)
    return np.array([2 * (circulation @ widths) / area,
                     2 * (circulation * downwash @ widths) / area])


def generate():
    assert version("aerosandbox") == "4.2.10"
    ranking = json.loads(RANKING.read_text(encoding="utf-8"))
    candidate = next(row for row in ranking["candidates"] if row["id"] == ranking["winner"])
    model = candidate["model"]
    wing = np.array(model["geometry"]["wing"])
    span = 2 * wing[-1, 1]
    area = model["wingAreaM2"]
    assert np.all(wing[:, 4] == wing[0, 4]), "This correction assumes the same wing incidence along the span."
    alpha_deg = np.arange(-5., 11.)
    polar = asb.Airfoil("naca2412").get_aero_from_neuralfoil(alpha=alpha_deg, Re=SECTION_RE, model_size="large")
    section_lift = np.asarray(polar["CL"])
    alpha_rad = np.deg2rad(alpha_deg)
    slope, intercept = np.polyfit(alpha_rad, section_lift, 1)
    residual = np.max(abs(section_lift - (slope * alpha_rad + intercept)))
    assert 5.5 < slope < 7.5 and residual < .12
    zero_lift_deg = float(np.rad2deg(-intercept / slope))

    # Chord-weighted point on the quarter-chord line, measured from CG.
    y = np.linspace(0, span / 2, 257)
    chord = np.interp(y, wing[:, 1], wing[:, 3])
    leading_x = np.interp(y, wing[:, 1], wing[:, 0])
    leading_z = np.interp(y, wing[:, 1], wing[:, 2])
    incidence = np.deg2rad(wing[0, 4])
    chord_area = np.trapezoid(chord, y)
    cg = model["momentReferenceBodyM"]
    point = [float(-np.trapezoid(chord * (leading_x + .25 * chord * np.cos(incidence)), y) / chord_area - cg[0]),
             0., float(-np.trapezoid(chord * (leading_z - .25 * chord * np.sin(incidence)), y) / chord_area - cg[2])]

    discrepancies = []
    for strips in STRIP_COUNTS:
        # Uniform strip interfaces with collocation at their midpoints.
        edges = np.linspace(-span / 2, span / 2, strips + 1)
        centers = (edges[1:] + edges[:-1]) / 2
        chord = np.interp(abs(centers), wing[:, 1], wing[:, 3])
        free = wing_coefficients(edges, chord, area, slope)
        coeffs = np.array([wing_coefficients(edges, chord, area, slope, span * fraction) for fraction in HEIGHTS])
        # Ramp the already small correction smoothly to exact free air above two spans.
        fraction = np.clip(np.asarray(HEIGHTS) - 1., 0., 1.)
        fade = 1 - fraction**2 * (3 - 2 * fraction)
        values = 1 + (coeffs / free - 1) * fade[:, None]
        discrepancies.append(values)
    fine = discrepancies[-1]
    error = np.max(abs(fine - discrepancies[-2]), axis=0)
    assert np.all(error < .012), error
    assert np.all(np.diff(fine[:, 0]) <= 0) and np.all(np.diff(fine[:, 1]) >= 0), fine
    assert np.all(fine[:, 1] >= 0) and np.all(fine[:, 1] <= 1)

    # Independent free-air span check. For elliptical chord the circulation is
    # elliptical and lift-curve slope and induced-drag factor have closed forms.
    aspect = 8.
    ref_span = 2.
    ref_area = ref_span**2 / aspect
    edges = np.linspace(-ref_span / 2, ref_span / 2, STRIP_COUNTS[-1] + 1)
    centers = (edges[1:] + edges[:-1]) / 2
    ellipse_chord = 4 * ref_area / (np.pi * ref_span) * np.sqrt(1 - (2 * centers / ref_span)**2)
    lift, drag = wing_coefficients(edges, ellipse_chord, ref_area, slope)
    exact_lift = slope / (1 + slope / (np.pi * aspect))
    exact_drag = exact_lift**2 / (np.pi * aspect)
    np.testing.assert_allclose([lift, drag], [exact_lift, exact_drag], rtol=.012)

    return dict(schemaVersion=1, version="trainer-image-wake-ground-effect-1", candidateId=candidate["id"],
                wingGeometry=model["geometry"]["wing"], momentReferenceBodyM=cg, projectedSpanM=span,
                referenceSpanM=model["spanM"], wingAreaM2=area, chordM=model["chordM"], pointBodyM=point,
                wingIncidenceDeg=wing[0, 4], sectionZeroLiftDeg=zero_lift_deg,
                freeLiftSlopePerRad=free[0], freeInducedDragPerRad2=free[1],
                heightTable=[dict(heightOverSpan=h, liftFactor=row[0], inducedDragFactor=row[1])
                             for h, row in zip(HEIGHTS, fine, strict=True)],
                verification=dict(stripCounts=STRIP_COUNTS, maxFactorDifferences=error.tolist(),
                                  ellipticalWingBuiltInRelativeErrors=(abs(np.array([lift, drag]) /
                                                                           [exact_lift, exact_drag] - 1)).tolist()),
                section=dict(airfoil="NACA 2412", aerosandboxVersion=version("aerosandbox"), reynolds=SECTION_RE,
                             fittedAngleRangeDeg=[int(alpha_deg[0]), int(alpha_deg[-1])],
                             liftSlopePerRad=slope, maxLiftFitResidual=residual),
                sources=SOURCES, sourceSha256={path.relative_to(ROOT).as_posix():
                                               hashlib.sha256(path.read_bytes()).hexdigest()
                                               for path in (RANKING, Path(__file__).resolve())})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    data = generate()
    parser.parse_args().output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(data["verification"])
