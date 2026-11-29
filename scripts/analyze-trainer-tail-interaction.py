"""Explain the trainer's near-stall pitch disagreement with a controlled tail-flow comparison."""

import argparse
import json
import runpy
from importlib.metadata import version
from pathlib import Path
from unittest.mock import patch

import aerosandbox as asb
import numpy as np


REPO = Path(__file__).resolve().parents[1]
NAMES = ("mainWing", "horizontalTail", "verticalTail")
SPEED = 12.
NONLINEAR_SOURCE = "https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/nonlinear_lifting_line.py"


def pitch_components(plane, point, cg_shift, mesh):
    solver = asb.LiftingLine(airplane=plane, op_point=point, spanwise_resolution=mesh,
                             spanwise_spacing_function=np.linspace, model_size="small")
    result = solver.run()
    centers, normals, direction = solver.vortex_centers, solver.normal_directions, solver.steady_freestream_direction
    induced = solver.get_induced_velocity_at_points(centers)
    velocity = solver.get_velocity_at_points(centers)
    alpha = np.rad2deg(np.arcsin(normals @ direction) + np.sum(induced * normals, axis=1) / point.velocity)
    sweep = -solver.local_forward_direction @ direction
    reynolds = point.velocity * solver.chords / point.atmosphere.kinematic_viscosity() * sweep
    coefficients = []
    for i, foil in enumerate(solver.airfoils):
        polar = foil.get_aero_from_neuralfoil(alpha[i], reynolds[i], mach=point.mach() * sweep[i],
                                              control_surfaces=solver.control_surfaces[i], model_size=solver.model_size)
        coefficients.append([np.asarray(polar[key]).item() for key in ("CD", "CM")])
    cd, cm = np.asarray(coefficients).T
    rho, speeds = point.atmosphere.density(), np.linalg.norm(velocity, axis=1)
    legs = solver.vortex_bound_leg
    force = rho * np.cross(velocity, legs) * np.asarray(solver.vortex_strengths).reshape(-1, 1)
    force += (.5 * rho * speeds * cd * solver.areas)[:, None] * velocity
    intrinsic = (.5 * rho * speeds**2 * cm * solver.chords**2)[:, None] * legs * [0, 1, 1]
    moment = np.cross(centers - solver.xyz_ref, force) + intrinsic
    np.testing.assert_allclose(force.sum(axis=0), np.asarray(result["wing_aero"].F_g).reshape(3), atol=1e-9)
    np.testing.assert_allclose(moment.sum(axis=0), np.asarray(result["wing_aero"].M_g).reshape(3), atol=1e-9)
    moment += np.cross(cg_shift * [-1, 1, -1], force)
    splits = np.cumsum([0, *[(len(wing.xsecs) - 1) * mesh * (2 if wing.symmetric else 1) for wing in plane.wings]])
    assert splits[-1] == len(centers)
    parts = {name: float(moment[start:end, 1].sum()) for name, start, end in zip(NAMES, splits[:-1], splits[1:], strict=True)}
    fuse, = result["fuselage_aero_components"]
    parts["fuselage"] = float(np.asarray(fuse.M_b[1]).item() + np.cross(cg_shift, np.asarray(fuse.F_b).reshape(3))[1])
    total = np.asarray(result["M_b"]).reshape(3) + np.cross(cg_shift, np.asarray(result["F_b"]).reshape(3))
    np.testing.assert_allclose(sum(parts.values()), total[1], atol=1e-9)

    tail = slice(splits[1], splits[2])
    wing_strengths = np.zeros_like(solver.vortex_strengths)
    wing_strengths[:splits[1]] = solver.vortex_strengths[:splits[1]]
    wing_flow = solver.get_induced_velocity_at_points(centers[tail], wing_strengths)
    effective_tail = np.average(wing_flow + solver.steady_freestream_velocity, weights=solver.areas[tail], axis=0)
    return {"pitchNm": float(total[1]), "partsPitchNm": parts,
            "tailFlowFromWingAndFreestreamGeometryMs": effective_tail.tolist(),
            "tailPanelAngleRangeDeg": [float(np.min(alpha[tail])), float(np.max(alpha[tail]))]}


def with_tail_flow(plane, point, velocity, cg_shift):
    tail_point = asb.OperatingPoint(atmosphere=point.atmosphere, velocity=np.hypot(velocity[0], velocity[2]),
                                    alpha=np.rad2deg(np.arctan2(velocity[2], velocity[0])))
    tail = asb.AeroBuildup(airplane=plane, op_point=tail_point).wing_aerodynamics(wing=plane.wings[1], include_induced_drag=False)
    pitch = np.asarray(tail.M_b[1]).item() + np.cross(cg_shift, np.asarray(tail.F_b).reshape(3))[1]
    return {"tailInflowAngleDeg": float(tail_point.alpha), "tailPitchNm": float(pitch)}


def evaluate(method, model, foil, cg_shift, alpha, mesh):
    plane, point = method["condition"](model, foil, SPEED, alpha, 0)
    result = method["analyze"](model, foil, SPEED, alpha, 0, cg_shift)
    ordinary = {name: np.asarray(part["pitchNm"]).item() for name, part in result["components"].items()}
    ordinary["inducedDragShift"] = np.asarray(result["inducedDragShiftPitchNm"]).item()
    baseline_pitch = np.asarray(result["pitchNm"]).item()
    coupled = pitch_components(plane, point, cg_shift, mesh)
    free = np.array([np.cos(np.deg2rad(alpha)), 0., np.sin(np.deg2rad(alpha))]) * SPEED
    np.testing.assert_allclose(with_tail_flow(plane, point, free, cg_shift)["tailPitchNm"], ordinary["horizontalTail"], atol=1e-9)
    wing_flow = np.asarray(coupled["tailFlowFromWingAndFreestreamGeometryMs"]) - free
    unchanged = baseline_pitch - ordinary["horizontalTail"]
    sensitivity = []
    for scale in (0., .25, .5, .75, 1.):
        # Only the horizontal-tail inflow changes in this sensitivity calculation.
        tail = with_tail_flow(plane, point, free + scale * wing_flow, cg_shift)
        sensitivity.append({"wingFlowFraction": scale, **tail, "totalPitchNm": unchanged + tail["tailPitchNm"]})
    return {"aircraftAngleDeg": alpha, "mesh": mesh, "aeroBuildupPitchNm": baseline_pitch,
            "aeroBuildupPartsPitchNm": ordinary, "liftingLine": coupled, "tailInflowSensitivity": sensitivity}


def nonlinear_probe(method, model, foil, cg_shift, mesh):
    import casadi as ca
    from scipy.optimize import root

    plane, point = method["condition"](model, foil, SPEED, 12., 0)
    # Match the section model used by both previous solvers. NonlinearLiftingLine defaults to large.
    original_polar = asb.Airfoil.get_aero_from_neuralfoil

    def small_polar(self, *args, **kwargs):
        kwargs.setdefault("model_size", "small")
        return original_polar(self, *args, **kwargs)

    # This is a symmetric pitch-only probe. The isolated vertical fin and fuselage
    # use AeroBuildup, leaving the main wing and horizontal tail to interact.
    longitudinal = asb.Airplane(name=plane.name, xyz_ref=plane.xyz_ref, wings=plane.wings[:2],
                                 s_ref=plane.s_ref, b_ref=plane.b_ref, c_ref=plane.c_ref)
    solver = asb.NonlinearLiftingLine(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                                     spanwise_spacing_function=np.linspace)
    linear = asb.LiftingLine(airplane=longitudinal, op_point=point, spanwise_resolution=mesh,
                             spanwise_spacing_function=np.linspace, model_size="small")
    linear.run()
    with patch.object(asb.Airfoil, "get_aero_from_neuralfoil", small_polar):
        result = solver.run(solve=False)
    # Seed the same nonlinear equations with the linear circulation. This avoids relying on
    # a zero-circulation optimizer initialization near the peak of the lift curve.
    gamma = solver.vortex_strengths
    residual = ca.vec(result["residuals"])
    evaluate_residual = ca.Function("section_lift_residual", [gamma], [residual])
    jacobian = ca.Function("section_lift_jacobian", [gamma], [ca.jacobian(residual, gamma)])
    solution = root(lambda values: np.asarray(evaluate_residual(values)).ravel(),
                    np.asarray(linear.vortex_strengths).ravel(), jac=lambda values: np.asarray(jacobian(values)))
    error = float(np.max(np.abs(evaluate_residual(solution.x))))
    assert error < 1e-6, f"Nonlinear circulation did not converge: {error}"
    evaluate_loads = ca.Function("coupled_loads", [gamma], [ca.vec(result["F_b"]), ca.vec(result["M_b"]), result["L"]])
    wing_force, wing_moment, wing_lift = evaluate_loads(solution.x)
    # Add the independently evaluated fin and body forces about the same reference point.
    fuselage, = plane.fuselages
    buildup = asb.AeroBuildup(airplane=plane, op_point=point)
    body = buildup.fuselage_aerodynamics(fuselage=fuselage, include_induced_drag=False)
    fin = buildup.wing_aerodynamics(wing=plane.wings[2], include_induced_drag=False)
    force = np.asarray(wing_force).reshape(3) + sum(np.asarray(part.F_b).reshape(3) for part in (fin, body))
    moment = np.asarray(wing_moment).reshape(3) + sum(np.asarray(part.M_b).reshape(3) for part in (fin, body)) + np.cross(cg_shift, force)
    return {"mesh": mesh, "liftN": float(np.asarray(wing_lift).item() + sum(np.asarray(part.L).item() for part in (fin, body))),
            "pitchNm": float(moment[1]), "maxSectionLiftResidual": error}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("coordinates", "replay_directory", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--nonlinear-mesh", type=int, choices=(4, 8))
    args = parser.parse_args()
    method_path = REPO / "scripts" / "analyze-trainer-whole-aircraft-stall.py"
    method = runpy.run_path(str(method_path))
    digest = method["digest"]
    baseline_path = REPO / "docs" / "trainer-whole-aircraft-stall.json"
    baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
    table = args.replay_directory / "s215-c875" / "high.json"
    if (digest(method_path) != baseline["methodSha256"] or digest(table) != baseline["tableSha256"]
            or digest(args.coordinates) != baseline["coordinatesSha256"]
            or any(version(name) != expected for name, expected in baseline["versions"].items())):
        raise ValueError("The pinned trainer inputs must match the archived whole-aircraft study.")
    model = json.loads(table.read_text(encoding="utf-8"))["model"]
    foil = asb.Airfoil(name="SD7037", coordinates=str(args.coordinates.resolve()))
    offset = np.asarray(model["momentReferenceBodyM"]) - baseline["loadedCgBodyM"]
    if args.nonlinear_mesh:
        probe = nonlinear_probe(method, model, foil, offset, args.nonlinear_mesh)
        output = {"airspeedMs": SPEED, "aircraftAngleDeg": 12, "elevatorDeg": 0, "sectionModel": "NeuralFoil small",
                  "method": "Nonlinear wing and horizontal tail coupling; isolated fin and fuselage from AeroBuildup",
                  "source": NONLINEAR_SOURCE, "baselineSha256": digest(baseline_path), "methodSha256": digest(Path(__file__)), **probe}
        args.output.write_text(json.dumps(output, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(json.dumps(probe))
        return
    cases = [evaluate(method, model, foil, offset, alpha, mesh) for alpha in (8, 11.5, 12, 14) for mesh in (16, 32)]
    for case in cases:
        saved = next(row for row in baseline["neutralMethodComparisonAt12Ms"] if row["aircraftAngleDeg"] == case["aircraftAngleDeg"])
        original = next(row for row in saved["liftingLine"] if row["subdivisionsPerSegment"] == case["mesh"])
        np.testing.assert_allclose([case["aeroBuildupPitchNm"], case["liftingLine"]["pitchNm"]],
                                   [saved["aeroBuildup"]["pitchNm"], original["pitchNm"]], atol=1e-9)
    output = {"airspeedMs": SPEED, "baselineSha256": digest(baseline_path), "methodSha256": digest(Path(__file__)),
              "flightAngleLimitsDeg": baseline["flightAngleLimitsDeg"], "validatedWholeAircraftStall": False, "cases": cases}
    args.output.write_text(json.dumps(output, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Reproduced {len(cases)} whole-aircraft comparisons and resolved their pitch contributions.")


if __name__ == "__main__":
    main()
