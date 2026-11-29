"""Screen finite-wing flow against SD7037 section measurements, offline."""

import argparse
import json
import sys
from importlib.metadata import version
from pathlib import Path

import aerosandbox as asb
import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "simulation"))
from analyze_trainer_wing_bending import SOLVER_SOURCE, StudyAir, digest


def evaluate_wing(plane, air, speed, alpha, beta, mesh, peak_re, peak_alpha):
    point = asb.OperatingPoint(atmosphere=air, velocity=speed, alpha=alpha, beta=beta)
    solver = asb.LiftingLine(airplane=plane, op_point=point, spanwise_resolution=mesh,
                             spanwise_spacing_function=np.linspace, model_size="small")
    solver.run()
    centers = solver.vortex_centers
    normal = solver.normal_directions
    direction = solver.steady_freestream_direction
    # Recover the same geometric and induced angles used by AeroSandbox's section calls.
    geometric = np.rad2deg(np.arcsin(normal @ direction))
    induced = np.rad2deg(np.sum(solver.get_induced_velocity_at_points(centers) * normal, axis=1) / speed)
    local_alpha = geometric + induced
    local_re = speed * solver.chords / air.kinematic_viscosity() * (-solver.local_forward_direction @ direction)
    peak = np.interp(np.log(local_re), np.log(peak_re), peak_alpha, left=np.nan, right=np.nan)
    margin = peak - local_alpha
    valid = np.isfinite(margin)
    if not np.isfinite(local_alpha).all():
        raise ValueError("Nonfinite local airflow angle.")
    if beta == 0:
        left, right = np.flatnonzero(centers[:, 1] < 0), np.flatnonzero(centers[:, 1] > 0)
        left = left[np.argsort(abs(centers[left, 1]))]
        right = right[np.argsort(centers[right, 1])]
        np.testing.assert_allclose(local_alpha[left], local_alpha[right], atol=1e-8)
        np.testing.assert_allclose(local_re[left], local_re[right], rtol=1e-10)
    if valid.any():
        critical = int(np.nanargmin(margin))
        closest = {"stationM": float(abs(centers[critical, 1])), "localAngleDeg": float(local_alpha[critical]),
                   "angleBeforeDownwashDeg": float(geometric[critical]), "downwashAngleChangeDeg": float(induced[critical]),
                   "localReynolds": float(local_re[critical]), "peakReferenceDeg": float(peak[critical]),
                   "differenceToPeakDeg": float(margin[critical])}
    else:
        closest = None
    return {"airspeedMs": speed, "bodyAngleDeg": alpha, "sideslipDeg": beta,
            "reynoldsRange": [float(local_re.min()), float(local_re.max())], "sections": len(centers),
            "sectionsWithMeasurementCoverage": int(valid.sum()), "closestCoveredSection": closest}, {
        "spanM": centers[:, 1], "effectiveDeg": local_alpha, "peakDeg": peak,
    }


def plot_demo(path, sweep, profiles, body_limit):
    import matplotlib.pyplot as plt

    plt.style.use("dark_background")
    fig, (wing, angle) = plt.subplots(1, 2, figsize=(12.4, 4.8), layout="constrained")
    fig.patch.set_facecolor("#101820")
    for axis in (wing, angle):
        axis.set_facecolor("#101820")
        axis.grid(alpha=0.17)
    for label, values, color in profiles:
        mask = values["spanM"] > 0
        x, y = values["spanM"][mask], values["effectiveDeg"][mask]
        order = np.argsort(x)
        wing.plot(x[order], y[order], color=color, label=label, linewidth=2)
    ref = profiles[-1][1]
    mask = ref["spanM"] > 0
    x, y = ref["spanM"][mask], ref["peakDeg"][mask]
    order = np.argsort(x)
    wing.plot(x[order], y[order], "--", color="#eee8df", label="UIUC section peak reference")
    wing.set(title="What the wing sections see", xlabel="Distance from centerline (m)", ylabel="Local airflow angle (°)")
    wing.legend(loc="lower left", fontsize=8)
    x = np.array([row["bodyAngleDeg"] for row in sweep])
    y = np.array([row["closestCoveredSection"]["differenceToPeakDeg"] for row in sweep])
    angle.axvspan(body_limit, max(x), color="#ffb86b", alpha=.18, label="Outside flight table")
    angle.axvline(body_limit, color="#ffb86b", linestyle="--", linewidth=1.2)
    angle.axhline(0, color="#eee8df", linestyle=":", label="Section peak reference reached")
    supported = x <= body_limit
    research = x >= body_limit
    angle.plot(x[supported], y[supported], "o-", color="#a9d86d", linewidth=2, markersize=4,
               label="Closest covered section")
    angle.plot(x[research], y[research], "o-", color="#ffb86b", linewidth=2, markersize=4,
               label="Research only")
    angle.set(title="How close the wing gets at 12 m/s", xlabel="Aircraft angle of attack (°)",
              ylabel="Degrees below section peak reference")
    angle.legend(loc="upper right", fontsize=8)
    fig.suptitle("SD7037 trainer wing · steady offline analysis", fontsize=16)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_directory", type=Path)
    parser.add_argument("replay_directory", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("figure", type=Path)
    args = parser.parse_args()
    evidence_path = REPO / "docs" / "trainer-sd7037-stall-evidence.json"
    evidence = json.loads(evidence_path.read_text(encoding="utf-8"))
    versions = {name: version(name) for name in evidence["versions"]}
    if versions != evidence["versions"]:
        raise ValueError("Use the pinned trainer environment.")
    coordinates = args.source_directory / "sd7037.dat"
    tunnel_file = args.source_directory / "SD7037D.LFT"
    clean = next(item for item in evidence["sectionComparison"] if item["surface"] == "clean")
    if digest(coordinates) != evidence["coordinateSha256"] or digest(tunnel_file) != clean["sha256"]:
        raise ValueError("Airfoil coordinates or tunnel data differ from the archived benchmark.")
    peaks = [(row["reynolds"], min(row["measuredPeakAlphaDeg"])) for row in clean["sweeps"]]
    peak_re, peak_angles = np.asarray(sorted(peaks)).T
    trial = json.loads((args.replay_directory / "incidence-input.json").read_text(encoding="utf-8"))
    table = args.replay_directory / trial["candidateId"] / "high.json"
    if digest(table) != trial["tables"]["high"]["tableSha256"] or trial["coordinateSha256"] != evidence["coordinateSha256"]:
        raise ValueError("Trainer coefficient data do not match the archived inputs.")
    model = json.loads(table.read_text(encoding="utf-8"))
    foil = asb.Airfoil(name="SD7037", coordinates=str(coordinates.resolve()))
    wing = asb.Wing(name="SD7037 main wing", symmetric=True, xsecs=[
        asb.WingXSec(xyz_le=row[:3], chord=row[3], twist=row[4], airfoil=foil)
        for row in model["model"]["geometry"]["wing"]])
    plane = asb.Airplane(wings=[wing])
    np.testing.assert_allclose(plane.s_ref, model["model"]["wingAreaM2"], rtol=1e-12)
    air = StudyAir(1.225, 1.789e-5)
    airframe_limit = model["limits"]["alphaDeg"][1]

    def sample(speed, alpha, beta=0, mesh=32):
        return evaluate_wing(plane, air, speed, alpha, beta, mesh, peak_re, peak_angles)

    # These are steady wing reconstructions at selected recorded conditions, with neutral controls.
    snapshots = []
    demo_profile = None
    raw_digests = {}
    for case, wind in (("calm", 0), ("right", -.1), ("left", .1)):
        path = args.replay_directory / f"nov29-{case}.json"
        raw_digests[path.name] = digest(path)
        raw = json.loads(path.read_text(encoding="utf-8"))
        [chosen] = raw["cases"]
        if (raw["input"] != trial or raw["rotationTriggerMs"] != 11 or raw.get("crosswindMs", 0) != wind
                or raw["packageMassKg"] != .25 or chosen["stationFromEmptyCgM"] != -.15 or chosen["lateralFromCenterlineM"] != 0
                or not chosen["refinement"]["passed"] or chosen["refinement"]["clearanceDistanceM"] > .05):
            raise ValueError(f"Reference replay {case} is not the verified trainer case.")
        for replay in chosen["rows"]:
            if not replay["accepted"] or replay["heightAtClearanceM"] < 15:
                raise ValueError(f"Reference replay {case} was not accepted.")
            in_air = [row for row in replay["airflow"] if row["phase"] in ("rotation", "liftoff", "climb")]
            highest_angle = max(in_air, key=lambda row: row["alphaDeg"])
            fastest = max(in_air, key=lambda row: row["airspeedMs"])
            for kind, row in (("highest-angle", highest_angle), ("highest-speed", fastest)):
                result, profile = sample(row["airspeedMs"], row["alphaDeg"], row["betaDeg"])
                if case == "calm" and kind == "highest-angle" and demo_profile is None:
                    demo_profile = profile
                snapshots.append({"windFrom": case, "step": replay["integration"], "condition": kind,
                                  "timeS": row["timeS"], "phase": row["phase"], **result})

    sweep_angles = (0, 2, 4, 6, 8, 9, 10, 11, 11.5, 12, 12.5, 13, 13.5, 14, 15, 16)
    sweep, profiles = [], {}
    for alpha in sweep_angles:
        result, profiles[alpha] = sample(12., alpha)
        if result["sectionsWithMeasurementCoverage"] != result["sections"]:
            raise ValueError("The controlled sweep requires complete measurement coverage.")
        sweep.append({**result, "withinAircraftAngleRange": model["limits"]["alphaDeg"][0] <= alpha <= airframe_limit})
    first_peak = next(row for row in sweep if row["closestCoveredSection"]["differenceToPeakDeg"] <= 0)
    below_peak = sweep[sweep.index(first_peak) - 1]
    comparison = []
    for alpha in (airframe_limit, below_peak["bodyAngleDeg"], first_peak["bodyAngleDeg"]):
        comparison.append({"bodyAngleDeg": alpha, "meshes": [
            {"subdivisionsPerSegment": mesh, **sample(12., alpha, mesh=mesh)[0]["closestCoveredSection"]}
            for mesh in (16, 32, 64)]})
    report = {"schemaVersion": 1, "method": "Steady main-wing AeroSandbox LiftingLine; compare computed local angle to earliest measured section peak interpolated in log Reynolds number",
              "versions": versions, "airframeAngleLimitsDeg": model["limits"]["alphaDeg"], "tableSha256": digest(table),
              "methodSha256": digest(Path(__file__)), "sectionEvidenceSha256": digest(evidence_path),
              "replaySha256": raw_digests, "cleanSectionSource": clean["sourceUrl"], "liftingLineSource": SOLVER_SOURCE,
              "cleanSectionPeakReference": [{"reynolds": re, "earliestPeakAngleDeg": angle} for re, angle in sorted(peaks)],
              "snapshotAssumptions": "Main wing only; steady flow at recorded speed, angle and sideslip; neutral controls and zero body rates",
              "wholeAircraftStallMeasured": False, "sweepSubdivisionsPerSegment": 32, "snapshots": snapshots,
              "calm12MsSweep": sweep, "meshComparison": comparison}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    plot_demo(args.figure, sweep, [("Calm replay near liftoff", demo_profile, "#80baff"),
              ("8° aircraft angle at 12 m/s", profiles[airframe_limit], "#a9d86d"),
              (f"{first_peak['bodyAngleDeg']:g}° offline probe at 12 m/s", profiles[first_peak["bodyAngleDeg"]], "#ffb86b")], airframe_limit)
    print(f"Screened {len(snapshots)} flight snapshots and {len(sweep)} steady angle probes.")


if __name__ == "__main__":
    main()
