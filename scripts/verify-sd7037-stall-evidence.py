"""Compare the trainer's section model with published UIUC lift and moment tests."""

import argparse
import hashlib
import json
import re
from importlib.metadata import version
from pathlib import Path

import aerosandbox as asb
import numpy as np


UIUC = "https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/"
FILES = {"SD7037D.LFT": "clean", "SD7037D2.LFT": "upper surface covering"}
WINDS = {"calm": 0, "right": -0.1, "left": 0.1}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def measured_sweeps(path, include_return=False):
    text = path.read_text(encoding="ascii")
    blocks = re.findall(r"Average Reynolds #:\s*(\d+)\s*Number of angles of attack:\s*(\d+)\s*"
                        r"alpha\s*/\s*Cl\s*/\s*Cm\s*([\s\S]+?)\nTabulated from data in file\s+(\S+)", text)
    count = re.search(r"Number of Reynolds #'s:\s*(\d+)", text)
    if count is None or len(blocks) != int(count[1]):
        raise ValueError(f"Unexpected number of sweep blocks in {path.name}.")
    for reynolds, count, points, run_id in blocks:
        rows = np.array([list(map(float, line.split())) for line in points.strip().splitlines()])
        if rows.shape != (int(count), 3) or not np.isfinite(rows).all():
            raise ValueError(f"Invalid measured points in {run_id}.")
        # Retain data in acquisition order. The first declining angle starts the return sweep.
        reversals = np.flatnonzero(np.diff(rows[:, 0]) < 0)
        if not reversals.size:
            raise ValueError(f"No return sweep in {run_id}.")
        peak_index = reversals[0]
        increasing = rows[:peak_index + 1]
        if include_return:
            # The highest-angle point is the common endpoint of both sweeps.
            decreasing = rows[peak_index:]
            yield int(reynolds), run_id, increasing, decreasing
        else:
            yield int(reynolds), run_id, increasing


def compare_section(foil, reynolds, run_id, rows):
    alpha, lift, moment = rows.T
    predicted = foil.get_aero_from_neuralfoil(alpha=alpha, Re=reynolds, model_size="small")
    predicted_lift, predicted_moment = np.asarray(predicted["CL"]), np.asarray(predicted["CM"])
    if not np.isfinite([predicted_lift, predicted_moment]).all():
        raise ValueError(f"Nonfinite predicted coefficients in {run_id}.")
    peak = int(np.argmax(lift))
    peak_samples = np.flatnonzero(lift == lift[peak])
    after_peak = int(peak_samples[-1]) + 1
    predicted_peak = int(np.argmax(predicted_lift))
    overlap = (alpha >= -4) & (alpha <= 8)
    above = alpha > 8
    return {
        "reynolds": reynolds, "runId": run_id, "increasingSweepPoints": len(rows),
        "measuredPeakAlphaDeg": alpha[peak_samples].tolist(), "measuredPeakCl": float(lift[peak]),
        "firstSampleAfterPeak": {"alphaDeg": float(alpha[after_peak]), "cl": float(lift[after_peak])},
        "predictedPeakSampleAlphaDeg": float(alpha[predicted_peak]),
        "predictedPeakSampleCl": float(predicted_lift[predicted_peak]),
        "sampledPeakClBias": float(predicted_lift[predicted_peak] - lift[peak]),
        "liftRmseFromMinus4To8Deg": float(np.sqrt(np.mean((predicted_lift[overlap] - lift[overlap]) ** 2))),
        "liftRmseAbove8Deg": float(np.sqrt(np.mean((predicted_lift[above] - lift[above]) ** 2))),
        "momentRmseAbove8Deg": float(np.sqrt(np.mean((predicted_moment[above] - moment[above]) ** 2))),
    }


def departure_benchmark(directory, previous):
    phases = {"rotation", "liftoff", "climb"}
    replays = []
    for side, wind in WINDS.items():
        raw = json.loads((directory / f"nov29-{side}.json").read_text(encoding="utf-8"))
        original = next(run for run in previous["replays"] if run["crosswindMs"] == wind)
        [case] = raw["cases"]
        if (raw["input"] != previous["trainer"] or raw["controllers"] != previous["controllers"]
                or raw.get("crosswindMs", 0) != wind or raw["packageMassKg"] != 0.25
                or case["stationFromEmptyCgM"] != -0.15 or case["lateralFromCenterlineM"] != 0
                or raw["rotationTriggerMs"] != 11 or raw["refinementLimits"]["clearanceDistanceM"] != 0.05
                or len(case["rows"]) != 2 or case["refinement"] != original["refinement"]):
            raise ValueError(f"Changed replay setup or refinement for {side}.")
        if not case["refinement"]["passed"] or case["refinement"]["clearanceDistanceM"] > 0.05:
            raise ValueError(f"Clearance refinement failed for {side}.")
        for row, saved in zip(case["rows"], original["rows"], strict=True):
            for field in ("integration", "accepted", "gates", "rotationAirspeedMs", "liftoffDistanceM",
                          "distanceTo15mM", "energyTo15mWh", "heightAtClearanceM"):
                if row[field] != saved[field]:
                    raise ValueError(f"Changed {field} in {side} replay.")
            samples = [item for item in row["airflow"] if item["phase"] in phases]
            if not (samples and row["accepted"] and row["rotationAirspeedMs"] >= 11
                    and row["heightAtClearanceM"] >= 15 and all(item["calibrationWeight"] == 1 for item in samples)):
                raise ValueError(f"Accepted departure required in {side} replay.")
            replays.append({"windFrom": side, "integration": row["integration"],
                            "airspeedAtRotationMs": row["rotationAirspeedMs"],
                            "clearanceDistanceM": row["distanceTo15mM"],
                            "clearanceStepDifferenceM": case["refinement"]["clearanceDistanceM"],
                            "reynoldsRange": [min(item["reynolds"] for item in samples), max(item["reynolds"] for item in samples)]})
    return replays


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_directory", type=Path, help="UIUC test files and archived sd7037.dat")
    parser.add_argument("replay_directory", type=Path, help="Three new --airflow-audit replay files")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    versions = {package: version(package) for package in ("aerosandbox", "neuralfoil")}
    if versions != {"aerosandbox": "4.2.10", "neuralfoil": "0.3.3"}:
        raise ValueError("Use the trainer's pinned AeroSandbox and NeuralFoil environment.")
    previous_path = Path(__file__).resolve().parents[1] / "docs" / "trainer-airflow-envelope-audit.json"
    previous = json.loads(previous_path.read_text(encoding="utf-8"))
    coordinates = args.source_directory / "sd7037.dat"
    if digest(coordinates) != previous["trainer"]["coordinateSha256"]:
        raise ValueError("Use the same SD7037 coordinates as the trainer coefficient tables.")
    foil = asb.Airfoil(name="SD7037", coordinates=str(coordinates))
    evidence = [{"sourceUrl": UIUC + name, "sha256": digest(args.source_directory / name), "surface": surface,
                 "sweeps": [compare_section(foil, *sweep) for sweep in measured_sweeps(args.source_directory / name)]}
                for name, surface in FILES.items()]
    departures = departure_benchmark(args.replay_directory, previous)
    re_range = [min(row["reynoldsRange"][0] for row in departures), max(row["reynoldsRange"][1] for row in departures)]
    report = {"schemaVersion": 1, "evidenceSource": "UIUC Low-Speed Airfoil Test program, Volume 3",
              "sourceTerms": "https://m-selig.ae.illinois.edu/pd.html", "versions": versions,
              "coordinateSha256": digest(coordinates), "aircraftAuditSha256": digest(previous_path),
              "methodSha256": digest(Path(__file__)), "sectionModel": "NeuralFoil small, steady 2D, natural transition, Mach 0",
              "trainerWholeAircraftStallMeasured": False, "sectionComparison": evidence,
              "rotationToClimbReynoldsRange": re_range, "replays": departures}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Compared {sum(len(item['sweeps']) for item in evidence)} tunnel sweeps. Verified {len(departures)} departures.")


if __name__ == "__main__":
    main()
