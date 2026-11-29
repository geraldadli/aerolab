"""Build the NACA 2412 section table used by the offline swirl sensitivity check."""

import argparse
import hashlib
import json
from importlib.metadata import version
from pathlib import Path

import aerosandbox as asb
import numpy as np


def generate():
    assert version("aerosandbox") == "4.2.10"
    reynolds = [20_000, 50_000, 100_000, 200_000, 300_000, 500_000, 750_000]
    angles = np.arange(-30., 31.)
    fit = (angles >= -5.) & (angles <= 7.)
    foil = asb.Airfoil("naca2412")
    rows = []
    for re in reynolds:
        polar = foil.get_aero_from_neuralfoil(alpha=angles, Re=re, model_size="large")
        lift, drag, confidence = (np.asarray(polar[key]) for key in ("CL", "CD", "analysis_confidence"))
        slope = np.polyfit(np.deg2rad(angles[fit]), lift[fit], 1)[0]
        assert 2. < slope < 9.
        assert np.all(np.isfinite([lift, drag, confidence])) and np.all(drag > 0)
        rows.append(dict(sectionSlopePerRad=float(slope), samples=np.c_[lift, drag, confidence].tolist()))
    return dict(schemaVersion=1, airfoil="NACA 2412", aerosandboxVersion=version("aerosandbox"),
                neuralfoilVersion=version("neuralfoil"), reynolds=reynolds, alphaDeg=angles.tolist(),
                rows=rows, generatorSha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.parse_args().output.write_text(json.dumps(generate(), indent=2, allow_nan=False) + "\n", encoding="utf-8")

