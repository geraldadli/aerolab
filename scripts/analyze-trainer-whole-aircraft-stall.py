"""Investigate steady lift and pitch balance beyond the SD7037 departure table offline."""

import argparse
import json
import sys
from importlib.metadata import version
from pathlib import Path

import aerosandbox as asb
import numpy as np


REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "simulation"))
from analyze_trainer_wing_bending import SOLVER_SOURCE, digest, operating_point


SOURCE = "https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/aero_buildup.py"
DENSITY = 1.225
VISCOSITY = 1.789e-5
SPEEDS = (11, 12, 16)
ALPHAS = np.arange(-4, 24.25, 0.25)
COMPONENTS = ("mainWing", "horizontalTail", "verticalTail", "fuselage")


def condition(model, foil, speed, alpha, elevator):
    plane, point = operating_point(model, {
        "conditions": {"alphaDeg": alpha, "betaDeg": 0, "elevatorDeg": elevator, "aileronDeg": 0, "rudderDeg": 0},
        "airspeedMs": speed, "densityKgM3": DENSITY, "dynamicViscosityPaS": VISCOSITY,
        "bodyRatesRadS": [0, 0, 0],
    })
    for section in plane.wings[0].xsecs:
        section.airfoil = foil
    return plane, point


def analyze(model, foil, speed, alpha, elevator, cg_shift):
    alpha, elevator = np.broadcast_arrays(np.asarray(alpha, float), np.asarray(elevator, float))
    plane, point = condition(model, foil, speed, alpha, elevator)
    result = asb.AeroBuildup(airplane=plane, op_point=point).run()

    force = np.stack(np.broadcast_arrays(*result["F_b"]), axis=-1)
    moment = np.stack(np.broadcast_arrays(*result["M_b"]), axis=-1)
    loaded = moment + np.cross(cg_shift, force)
    components = {}
    component_forces = []
    for name, component in zip(COMPONENTS, result["wing_aero_components"] + result["fuselage_aero_components"], strict=True):
        component_force = np.stack(np.broadcast_arrays(*component.F_b), axis=-1)
        component_forces.append(component_force)
        components[name] = {"liftN": component.L,
                            "pitchNm": component.M_b[1] + np.cross(cg_shift, component_force)[..., 1]}
    drag_force = force - sum(component_forces)
    induced_drag_shift = np.cross(cg_shift, drag_force)[..., 1]
    np.testing.assert_allclose(sum(part["liftN"] for part in components.values()), result["L"], atol=1e-9)
    np.testing.assert_allclose(sum(part["pitchNm"] for part in components.values()) + induced_drag_shift,
                               loaded[..., 1], atol=1e-9)
    if not np.isfinite(force).all() or not np.isfinite(loaded).all():
        raise ValueError("The research sweep produced nonfinite forces or moments.")
    return {"liftN": result["L"], "dragN": result["D"], "pitchNm": loaded[..., 1], "referencePitchNm": moment[..., 1],
            "liftCoefficient": result["CL"], "components": components, "inducedDragShiftPitchNm": induced_drag_shift,
            "referenceCoefficients": np.concatenate((force, moment), axis=-1) /
                                     (point.dynamic_pressure() * model["wingAreaM2"] * np.array([1, 1, 1, model["spanM"],
                                                                                            model["chordM"], model["spanM"]]))}


def check_reference_table(table, foil):
    assert table["terms"][0] == []
    model = table["model"]
    # All three comparisons are exact nodes of the archived coefficient grid.
    comparisons = []
    for re, alpha, elevator in ((183711.73070873835, -4, -12), (225000, 0, 0), (280624.3040080456, 8, 5)):
        speed = re * VISCOSITY / (DENSITY * model["chordM"])
        expected = table["coefficients"][table["axes"]["reynolds"].index(re)][table["axes"]["alphaDeg"].index(alpha)][
            table["axes"]["elevatorDeg"].index(elevator)][0]
        actual = analyze(model, foil, speed, alpha, elevator, [0, 0, 0])["referenceCoefficients"].reshape(6)
        np.testing.assert_allclose(actual, expected, atol=1e-10, rtol=1e-10)
        comparisons.append({"reynolds": re, "alphaDeg": alpha, "elevatorDeg": elevator,
                            "maxCoefficientDifference": float(np.max(abs(actual - expected)))})
    return comparisons


def pitch_balance(evaluate, bounds):
    lower, upper = bounds
    grid = np.arange(lower, upper + 0.25, 0.25)
    alpha_grid, elevator_grid = np.meshgrid(ALPHAS, grid, indexing="ij")
    moment = evaluate(alpha_grid.ravel(), elevator_grid.ravel())["pitchNm"].reshape(alpha_grid.shape)
    monotonic = np.all(np.diff(moment, axis=1) < 0, axis=1)
    # Search every sign change. Endpoint signs alone can miss two roots on a curved response.
    indices, intervals = np.nonzero(moment[:, :-1] * moment[:, 1:] < 0)
    alphas = ALPHAS[indices]
    lo, hi = grid[intervals], grid[intervals + 1]
    lower_positive = moment[indices, intervals] > 0
    for _ in range(26):
        mid = (lo + hi) / 2
        on_lower_side = (evaluate(alphas, mid)["pitchNm"] > 0) == lower_positive
        lo, hi = np.where(on_lower_side, mid, lo), np.where(on_lower_side, hi, mid)
    exact_alpha, exact_elevator = np.nonzero(moment == 0)
    alphas = np.r_[alphas, ALPHAS[exact_alpha]]
    elevator = np.r_[(lo + hi) / 2, grid[exact_elevator]]
    trim = evaluate(alphas, elevator)
    np.testing.assert_allclose(trim["pitchNm"], 0, atol=1e-6)
    h = 0.05
    slope = (evaluate(alphas + h, elevator)["pitchNm"] - evaluate(alphas - h, elevator)["pitchNm"]) / (2 * h)
    plus, minus = np.minimum(elevator + h, upper), np.maximum(elevator - h, lower)
    control_slope = (evaluate(alphas, plus)["pitchNm"] - evaluate(alphas, minus)["pitchNm"]) / (plus - minus)
    roots = {float(alpha): [] for alpha in ALPHAS}
    for alpha, e, lift, pitch, derivative, effectiveness in zip(alphas, elevator, trim["liftN"], trim["pitchNm"],
                                                               slope, control_slope, strict=True):
        roots[float(alpha)].append({"elevatorDeg": float(e), "liftN": float(lift), "pitchNm": float(pitch),
                                   "fixedElevatorPitchSlopeNmPerDeg": float(derivative),
                                   "elevatorPitchSlopeNmPerDeg": float(effectiveness)})
    return roots, moment, monotonic


def sweep(model, foil, speed, cg_shift, limits, elevator_bounds):
    def evaluate(alpha, elevator):
        return analyze(model, foil, speed, alpha, elevator, cg_shift)

    neutral = evaluate(ALPHAS, 0)
    trims, moments, monotonic = pitch_balance(evaluate, elevator_bounds)
    rows = []
    for i, alpha in enumerate(ALPHAS):
        alpha = float(alpha)
        ordinary = [root for root in trims[alpha] if root["elevatorPitchSlopeNmPerDeg"] < 0]
        primary = min(ordinary, key=lambda root: abs(root["elevatorDeg"]), default=None)
        rows.append({"aircraftAngleDeg": alpha, "insideFlightAngleTable": limits[0] <= alpha <= limits[1],
                     "neutral": {key: float(neutral[key][i]) for key in ("liftN", "liftCoefficient", "dragN", "pitchNm", "referencePitchNm")},
                     "componentsAtNeutral": {name: {key: float(values[i]) for key, values in metrics.items()}
                                             for name, metrics in neutral["components"].items()},
                     "inducedDragShiftPitchNm": float(neutral["inducedDragShiftPitchNm"][i]),
                     "pitchNmAtElevatorLimits": [float(moments[i, 0]), float(moments[i, -1])],
                     "sampledElevatorResponseMonotonic": bool(monotonic[i]), "pitchBalanceRoots": trims[alpha],
                     "pitchBalanced": primary})
    neutral_peak = int(np.argmax(neutral["liftN"]))
    if not 0 < neutral_peak < len(rows) - 1:
        raise ValueError(f"The neutral-elevator peak is not bracketed at {speed} m/s.")
    trim_peak = max((row for row in rows if row["pitchBalanced"]), key=lambda row: row["pitchBalanced"]["liftN"])
    return {"airspeedMs": speed, "rows": rows,
            "neutralPeakSampleAngleDeg": rows[neutral_peak]["aircraftAngleDeg"],
            "pitchBalancedPeakSampleAngleDeg": trim_peak["aircraftAngleDeg"]}


def compare_methods(model, foil, cg_shift, main_sweep):
    comparisons = []
    for alpha in (8, 11.5, 12, 14):
        plane, point = condition(model, foil, 12, alpha, 0)
        original = next(row["neutral"] for row in main_sweep["rows"] if row["aircraftAngleDeg"] == alpha)
        meshes = []
        for mesh in (16, 32):
            result = asb.LiftingLine(airplane=plane, op_point=point, spanwise_resolution=mesh,
                                     spanwise_spacing_function=np.linspace, model_size="small").run()
            force = np.asarray(result["F_b"]).reshape(3)
            moment = np.asarray(result["M_b"]).reshape(3) + np.cross(cg_shift, force)
            meshes.append({"subdivisionsPerSegment": mesh, "liftN": np.asarray(result["L"]).item(), "pitchNm": float(moment[1])})
        comparisons.append({"aircraftAngleDeg": alpha, "aeroBuildup": {"liftN": original["liftN"], "pitchNm": original["pitchNm"]},
                            "liftingLine": meshes})
    return comparisons


def plot(report, output):
    import matplotlib.pyplot as plt

    plt.style.use("dark_background")
    fig, (left, right) = plt.subplots(1, 2, figsize=(12.5, 4.7), layout="constrained")
    fig.patch.set_facecolor("#101820")
    run = next(case for case in report["sweeps"] if case["airspeedMs"] == 12)
    rows = run["rows"]
    alpha = [row["aircraftAngleDeg"] for row in rows]
    limit = report["flightAngleLimitsDeg"][1]
    for ax in (left, right):
        ax.set_facecolor("#101820")
        ax.axvspan(limit, max(alpha), color="#ffb86b", alpha=.16, label="Outside flight table")
        ax.axvline(limit, color="#ffb86b", linestyle="--", linewidth=1.2)
        ax.axvspan(*report["wingOnlySectionReferenceBracketDeg"], color="#8bbdfd", alpha=.22,
                   label="Earlier wing-section reference")
        ax.grid(alpha=.17)
        ax.set_xlabel("Aircraft angle of attack (°)")
    left.plot(alpha, [row["neutral"]["liftN"] for row in rows], color="#80baff", label="Full aircraft · neutral elevator")
    left.plot(alpha, [row["pitchBalanced"]["liftN"] if row["pitchBalanced"] else np.nan for row in rows],
              color="#b6f35c", linestyle="--", label="Pitch balanced · ordinary elevator response")
    left.axhline(report["loadedWeightN"], linestyle=":", color="#eee8df", label="Loaded weight")
    left.set(ylabel="Lift (N)", title="Lift in steady airflow")
    right.plot(alpha, [row["neutral"]["pitchNm"] for row in rows], color="#80baff", label="Full aircraft · neutral elevator")
    right.plot(alpha, [row["componentsAtNeutral"]["mainWing"]["pitchNm"] for row in rows], color="#b6f35c",
               linestyle="--", label="Main wing contribution")
    right.plot(alpha, [row["componentsAtNeutral"]["horizontalTail"]["pitchNm"] for row in rows], color="#ff9f85",
               linestyle="--", label="Horizontal tail contribution")
    right.axhline(0, color="#eee8df", linestyle=":")
    right.set(ylabel="Pitch moment (N·m) · positive is nose-up", title="What pitches the nose")
    comparison = report["neutralMethodComparisonAt12Ms"]
    for ax, key in ((left, "liftN"), (right, "pitchNm")):
        ax.scatter([row["aircraftAngleDeg"] for row in comparison], [row["liftingLine"][-1][key] for row in comparison],
                   color="#f7d17c", marker="D", s=25, zorder=4, label="LiftingLine · neutral elevator")
    for ax in (left, right):
        ax.legend(loc="best", fontsize=8)
    fig.suptitle("SD7037 trainer at 12 m/s · steady power-off research", fontsize=15)
    fig.savefig(output, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("coordinates", type=Path)
    parser.add_argument("replays", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("figure", type=Path)
    args = parser.parse_args()
    wing_path = REPO / "docs" / "trainer-sd7037-wing-envelope.json"
    wing = json.loads(wing_path.read_text(encoding="utf-8"))
    trial_path = args.replays / "incidence-input.json"
    trial = json.loads(trial_path.read_text(encoding="utf-8"))
    versions = {name: version(name) for name in wing["versions"]}
    table_path = args.replays / trial["candidateId"] / "high.json"
    if (versions != wing["versions"] or digest(args.coordinates) != trial["coordinateSha256"]
            or digest(table_path) != wing["tableSha256"] or digest(table_path) != trial["tables"]["high"]["tableSha256"]):
        raise ValueError("Use the pinned SD7037 trainer inputs from the wing study.")
    table = json.loads(table_path.read_text(encoding="utf-8"))
    replay_path = args.replays / "nov29-calm.json"
    if digest(replay_path) != wing["replaySha256"][replay_path.name]:
        raise ValueError("Use the same accepted payload replay as the wing study.")
    [loaded] = json.loads(replay_path.read_text(encoding="utf-8"))["cases"]
    model = table["model"]
    # Shift the same body-axis forces from the original reference point to the loaded CG.
    offset = np.asarray(model["momentReferenceBodyM"]) - loaded["mass"]["cgBodyM"]
    foil = asb.Airfoil(name="SD7037", coordinates=str(args.coordinates.resolve()))
    check = check_reference_table(table, foil)
    limits = table["limits"]["alphaDeg"]
    cases = [sweep(model, foil, speed, offset, limits, table["limits"]["elevatorDeg"]) for speed in SPEEDS]
    first_peak = next(i for i, row in enumerate(wing["calm12MsSweep"]) if row["closestCoveredSection"]["differenceToPeakDeg"] <= 0)
    bracket = [row["bodyAngleDeg"] for row in wing["calm12MsSweep"][first_peak-1:first_peak+1]]
    comparison = compare_methods(model, foil, offset, next(case for case in cases if case["airspeedMs"] == 12))
    report = {"schemaVersion": 1, "solver": SOURCE, "comparisonSolver": SOLVER_SOURCE,
              "versions": versions, "methodSha256": digest(Path(__file__)),
              "tableSha256": digest(table_path), "wingStudySha256": digest(wing_path), "payloadReplaySha256": digest(replay_path),
              "coordinatesSha256": digest(args.coordinates), "flightAngleLimitsDeg": limits,
              "elevatorSearchBoundsDeg": table["limits"]["elevatorDeg"], "loadedCgBodyM": loaded["mass"]["cgBodyM"],
              "payloadKg": loaded["payload"]["massKg"], "loadedWeightN": loaded["static"]["weightN"],
              "wingOnlySectionReferenceBracketDeg": bracket, "referenceTableChecks": check,
              "measuredWholeAircraftStall": False, "sweeps": cases, "neutralMethodComparisonAt12Ms": comparison}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    plot(report, args.figure)
    print(f"Checked {len(check)} flight-table nodes and calculated {len(ALPHAS) * len(cases)} whole-aircraft conditions.")


if __name__ == "__main__":
    main()
