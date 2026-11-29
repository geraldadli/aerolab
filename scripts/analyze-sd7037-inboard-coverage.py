"""Read Figure 20's SD7037 F lift peaks and check the trainer's inboard coverage."""

import argparse
import hashlib
import json
import runpy
from importlib.metadata import version
from pathlib import Path


REPO = Path(__file__).resolve().parents[1]
PAPER = "https://m-selig.ae.illinois.edu/pubs/McGranahanSelig-2003-AIAA-2003-4067-LRN-Airfoils.pdf"
PAPER_HASH = "40cce5d795ebd0667ce632d71c930fdfc654be7f412adaf74696d77aeece4fae"
REYNOLDS = (200000, 350000, 500000)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, report):
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def figure_peaks(pdf, output):
    import pdfplumber

    if digest(pdf) != PAPER_HASH:
        raise ValueError("Use the archived UIUC PDF. The vector extraction is specific to this edition.")
    with pdfplumber.open(pdf) as doc:
        plot = doc.pages[11].crop((395, 112, 520, 319))
        lines, curves, rectangles = plot.lines, plot.curves, plot.rects
    verticals = [line for line in lines if line["width"] == 0 and line["height"] > 200]
    xmin, xmax = min(line["x0"] for line in verticals), max(line["x0"] for line in verticals)
    top, bottom = min(line["top"] for line in verticals), max(line["bottom"] for line in verticals)
    if not 122 < xmax - xmin < 123 or not 204 < bottom - top < 205:
        raise ValueError("Unexpected axes for the Figure 20 lift plot.")

    def identify_marker(x, y):
        # The paper legend uses a dotted square, downward triangle, and crossed square.
        triangles = [item for item in curves if item["stroke"] and len(item["pts"]) == 4 and 4.2 < item["width"] < 4.4]
        for item in triangles:
            vertices = item["pts"][:3]
            if abs(sum(v[0] for v in vertices) / 3 - x) < .03 and abs(sum(v[1] for v in vertices) / 3 - y) < .03:
                return 350000
        squares = [item for item in rectangles if item["stroke"] and 3 < item["width"] < 3.1 and
                   abs((item["x0"] + item["x1"]) / 2 - x) < .03 and abs((item["top"] + item["bottom"]) / 2 - y) < .03]
        if not squares:
            raise ValueError("No legend marker matched the peak of a measured series.")
        crossed = any(line["width"] == 0 and 3 < line["height"] < 3.1 and abs(line["x0"] - x) < .03 and
                      abs((line["top"] + line["bottom"]) / 2 - y) < .03 for line in lines)
        return 500000 if crossed else 200000

    series = [curve["pts"] for curve in curves if 18 <= len(curve["pts"]) <= 22 and
              all(second[0] > first[0] for first, second in zip(curve["pts"], curve["pts"][1:]))]
    if len(series) != 3:
        raise ValueError("Expected three increasing-angle traces in Figure 20.")
    peaks = []
    for points in series:
        i = min(range(len(points)), key=lambda j: points[j][1])
        if not 0 < i < len(points)-1:
            raise ValueError("A reported peak must have samples on either side.")
        alpha = [-10 + 30 * (x - xmin) / (xmax - xmin) for x, _ in points]
        lift = [-.5 + 2.5 * (bottom - y) / (bottom - top) for _, y in points]
        # Use the paper's stated lift uncertainty to describe the sampled near-peak plateau.
        near_peak = [a for a, cl in zip(alpha, lift, strict=True) if cl >= lift[i] * .985]
        peaks.append({"reynolds": identify_marker(*points[i]), "sampleCount": len(points),
                      "peakSampleAlphaDeg": alpha[i], "peakSampleCl": lift[i],
                      "nearPeakSampleAngleRangeDeg": [min(near_peak), max(near_peak)]})
    peaks.sort(key=lambda row: row["reynolds"])
    if tuple(row["reynolds"] for row in peaks) != REYNOLDS:
        raise ValueError("The traces did not match all three legend markers.")
    write(output, {"sourceUrl": PAPER, "sourceSha256": PAPER_HASH, "figure": 20, "pdfPage": 12,
                   "model": "SD7037 (F)", "origin": "Lift-curve coordinates extracted from PDF vectors",
                   "reportedLiftUncertaintyFraction": .015, "peakSamples": peaks})
    print("Matched and digitized all three measured lift-curve peaks from Figure 20.")


def wing_coverage(args):
    import aerosandbox as asb
    import numpy as np

    wing_script = REPO / "scripts" / "analyze-sd7037-wing-envelope.py"
    method = runpy.run_path(str(wing_script))
    old_path = REPO / "docs" / "trainer-sd7037-wing-envelope.json"
    old = read(old_path)
    figure = read(args.peaks)
    if (figure["sourceSha256"] != PAPER_HASH or figure["figure"] != 20 or figure["model"] != "SD7037 (F)"
            or tuple(row["reynolds"] for row in figure["peakSamples"]) != REYNOLDS
            or any(version(name) != expected for name, expected in old["versions"].items())):
        raise ValueError("Use the verified Figure 20 peaks and the pinned AeroSandbox environment.")
    trial = read(args.replays / "incidence-input.json")
    table = args.replays / trial["candidateId"] / "high.json"
    if digest(table) != old["tableSha256"] or digest(args.coordinates) != trial["coordinateSha256"]:
        raise ValueError("The SD7037 trainer inputs differ from the wing study.")
    geometry = read(table)["model"]["geometry"]["wing"]
    foil = asb.Airfoil(name="SD7037", coordinates=str(args.coordinates.resolve()))
    wing = asb.Wing(name="SD7037", symmetric=True, xsecs=[
        asb.WingXSec(xyz_le=row[:3], chord=row[3], twist=row[4], airfoil=foil) for row in geometry])
    plane = asb.Airplane(wings=[wing])
    air = method["StudyAir"](1.225, 1.789e-5)
    original = old["cleanSectionPeakReference"]
    d_re, d_peak = np.array([(row["reynolds"], row["earliestPeakAngleDeg"]) for row in original]).T
    f_peak = np.array([row["peakSampleAlphaDeg"] for row in figure["peakSamples"]])
    f_lower, f_upper = np.array([row["nearPeakSampleAngleRangeDeg"] for row in figure["peakSamples"]]).T

    def evaluate(snapshot, re, peaks):
        return method["evaluate_wing"](plane, air, snapshot["airspeedMs"], snapshot["bodyAngleDeg"], snapshot["sideslipDeg"],
                                      old["sweepSubdivisionsPerSegment"], re, peaks)

    comparisons = []
    plot_data = None
    for snapshot in old["snapshots"]:
        if snapshot["condition"] != "highest-speed":
            continue
        old_row, d_profile = evaluate(snapshot, d_re, d_peak)
        row, f_profile = evaluate(snapshot, REYNOLDS, f_peak)
        np.testing.assert_array_equal(d_profile["spanM"], f_profile["spanM"])
        np.testing.assert_array_equal(d_profile["effectiveDeg"], f_profile["effectiveDeg"])
        np.testing.assert_allclose(old_row["reynoldsRange"], snapshot["reynoldsRange"], rtol=1e-12)
        d_covered = np.isfinite(d_profile["peakDeg"])
        f_covered = np.isfinite(f_profile["peakDeg"])
        added = f_covered & ~d_covered
        if d_covered.sum() != snapshot["sectionsWithMeasurementCoverage"] or not f_covered.all() or not added.any():
            raise ValueError("The two references did not reproduce and close the expected Reynolds coverage gap.")
        d_local = d_profile["peakDeg"][d_covered]
        f_local = f_profile["peakDeg"][d_covered]
        gap = f_profile["peakDeg"] - f_profile["effectiveDeg"]
        comparisons.append({"windFrom": snapshot["windFrom"], "step": snapshot["step"], "timeS": snapshot["timeS"],
                            **row, "originalCoveredStrips": int(d_covered.sum()), "additionalCoveredStrips": int(added.sum()),
                            "farthestNewStripCenterM": float(np.max(abs(f_profile["spanM"][added]))),
                            "closestNewStripToFPeakDeg": float(np.min(gap[added])),
                            "peakAngleDifferenceInOverlapDeg": [float(np.min(f_local-d_local)), float(np.max(f_local-d_local))]})
        if plot_data is None:
            plot_data = (f_profile, d_profile, added)

    sweep = []
    for alpha in (8, 10, 11, 11.5, 12, 12.5, 13, 14):
        snapshot = {"airspeedMs": 15.96, "bodyAngleDeg": alpha, "sideslipDeg": 0}
        low, _ = evaluate(snapshot, REYNOLDS, f_lower)
        high, _ = evaluate(snapshot, REYNOLDS, f_upper)
        row = low["closestCoveredSection"]
        sweep.append({**low, "insideFlightAngleRange": alpha <= old["airframeAngleLimitsDeg"][1],
                      "closestGapToNearPeakAngleRangeDeg": [row["differenceToPeakDeg"], high["closestCoveredSection"]["differenceToPeakDeg"]]})
    report = {"schemaVersion": 1, "versions": old["versions"], "method": "Steady wing; alternate tunnel model kept separate",
              "figureEvidence": figure, "wingStudySha256": digest(old_path), "wingMethodSha256": digest(wing_script),
              "analysisSha256": digest(Path(__file__)), "peakInputSha256": digest(args.peaks),
              "originalCleanTestRange": [int(d_re[0]), int(d_re[-1])], "fastestClimbSnapshots": comparisons,
              "constantSpeedProbes": sweep, "airframeAngleLimitsDeg": old["airframeAngleLimitsDeg"],
              "wholeAircraftStallMeasured": False}
    write(args.output, report)
    plot_coverage(args.figure, *plot_data, comparisons[0], sweep)
    print(f"Checked {len(comparisons)} fastest climb snapshots and {len(sweep)} steady angle probes.")


def plot_coverage(output, f_profile, d_profile, added, calm, sweep):
    import matplotlib.pyplot as plt
    import numpy as np

    plt.style.use("dark_background")
    fig, (span, angle) = plt.subplots(1, 2, figsize=(12, 4.6), layout="constrained")
    fig.patch.set_facecolor("#101820")
    for ax in (span, angle):
        ax.set_facecolor("#101820")
        ax.grid(alpha=.19)
    positive = np.flatnonzero(f_profile["spanM"] > 0)
    order = positive[np.argsort(f_profile["spanM"][positive])]
    stations = f_profile["spanM"][order]
    boundary = (max(stations[added[order]]) + min(stations[~added[order]])) / 2
    span.axvspan(0, boundary, color="#f8bc72", alpha=.20, label="Newly covered by model F")
    span.plot(stations, f_profile["peakDeg"][order], color="#f8bc72", linewidth=2, label="Model F section peak")
    span.plot(stations, d_profile["peakDeg"][order], color="#b6f35c", linestyle="--", label="Model D section peak")
    span.plot(stations, f_profile["effectiveDeg"][order], color="#80baff", linewidth=2, label="Calculated local angle")
    span.set(title=f"Fastest calm climb · {calm['airspeedMs']:.2f} m/s", xlabel="Distance from centerline (m)", ylabel="Local angle (°)")
    span.legend(loc="center right", fontsize=8)
    angles = [row["bodyAngleDeg"] for row in sweep]
    low, high = np.array([row["closestGapToNearPeakAngleRangeDeg"] for row in sweep]).T
    angle.axvspan(8, max(angles), color="#ffb86b", alpha=.13, label="Outside flight table")
    angle.axvline(8, color="#ffb86b", linestyle="--", linewidth=1)
    angle.axhline(0, color="#eee8df", linestyle=":")
    angle.fill_between(angles, low, high, color="#80baff", alpha=.3, label="Near-peak reference range")
    angle.plot(angles, low, "o-", color="#80baff", linewidth=1.5, markersize=4)
    angle.set(title="Research sweep · 15.96 m/s", xlabel="Aircraft angle of attack (°)", ylabel="Gap to reference (°)")
    angle.legend(loc="upper right", fontsize=8)
    fig.suptitle("SD7037 inboard wing · expanded section evidence", fontsize=15)
    fig.savefig(output, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    extract = commands.add_parser("extract-figure")
    extract.add_argument("pdf", type=Path)
    extract.add_argument("output", type=Path)
    check = commands.add_parser("check-wing")
    for argument in ("peaks", "coordinates", "replays", "output", "figure"):
        check.add_argument(argument, type=Path)
    args = parser.parse_args()
    if args.command == "extract-figure":
        figure_peaks(args.pdf, args.output)
    else:
        wing_coverage(args)
