"""Run real CAD curvature segmentation, viewpoints and workstation round trip.

Run in the same configured Python/OCC environment as app_bootstrap.py.
Example: python scripts/validate_curvature_segmentation.py model.igs --output-dir diagnostics/curvature
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from runtime_environment import configure_runtime
configure_runtime()

from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.TopAbs import TopAbs_IN, TopAbs_ON
from cad_io import load_cad_shape
from curvature_segmentation import segment_curvature_adaptive, recommend_curvature_config
from geometry import calculate_face_normal
from planning import solve_greedy_open_path, calculate_path_length
from reachability_repair import build_viewpoint_records
from state import AppState
from viewpoints import build_center_viewpoints, build_candidate_viewpoints
from workstation_io import capture_workstation, load_workstation, save_workstation


def validate(path, output, target_count=None, exact_count=False):
    started = time.perf_counter()
    shape = load_cad_shape(str(path))
    patches, diagnostics = segment_curvature_adaptive(
        shape, target_region_count=target_count, exact_count=exact_count)
    invalid_centers = sum(BRepClass_FaceClassifier(p.source_face, p.center, 1e-6).State()
                          not in (TopAbs_IN, TopAbs_ON) for p in patches)
    invalid_normals = sum(abs(p.normal.Magnitude() - 1) > 1e-6 for p in patches)
    centers, normals = [p.center for p in patches], [calculate_face_normal(p) for p in patches]
    central = build_center_viewpoints(None, patches, centers, normals, render=False)
    candidates = build_candidate_viewpoints(None, patches, centers, normals, render=False)
    path_indices, matrix = solve_greedy_open_path(central[0])
    state = AppState(current_shape=shape, current_faces=patches, surface_patches=patches,
                     face_centers=centers, face_normals=normals)
    state.segmentation_parameters = dict(diagnostics["parameters"], strategy="curvature_adaptive")
    state.curvature_segmentation_parameters = {"target": -1, "values": diagnostics["parameters"]}
    if target_count is not None:
        state.curvature_segmentation_parameters.update(
            mode="target_count", target_region_count=target_count, exact_count=exact_count,
            values=asdict(recommend_curvature_config(shape)), auto_values=diagnostics["parameters"])
    state.center_view_points, state.center_view_points_with_pose = central[:2]
    state.view_points, state.view_points_with_pose = candidates[:2]
    state.viewpoint_records = build_viewpoint_records(candidates[1], len(patches), 6)
    state.optimal_viewpoints, state.optimal_viewpoints_with_pose = central[:2]
    state.optimal_path = path_indices
    state.last_path_algorithm = "greedy"
    state.last_path_length = calculate_path_length(path_indices, matrix)
    archive, _ = save_workstation(output / (path.stem + ".swstation"), capture_workstation(state))
    restored = load_workstation(archive).state
    round_trip = (len(restored.current_faces) == len(patches)
                  and restored.optimal_path == path_indices
                  and len(restored.viewpoint_records) == len(candidates[0])
                  and all(p.boundary_segments == q.boundary_segments
                          and p.center.Distance(q.center) < 1e-7
                          for p, q in zip(patches, restored.current_faces)))
    summary = {
        "file": str(path.resolve()), "diagnostics": diagnostics,
        "invalid_centers": invalid_centers, "invalid_normals": invalid_normals,
        "center_viewpoints": len(central[0]), "candidate_viewpoints": len(candidates[0]),
        "path_points": len(path_indices), "path_length_mm": state.last_path_length,
        "workstation_round_trip": round_trip, "total_seconds": time.perf_counter() - started,
        "passed": not invalid_centers and not invalid_normals and round_trip
                  and diagnostics["status"] == "complete" and len(path_indices) == len(patches),
    }
    (output / (path.stem + ".json")).write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", nargs="+", type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--target-count", type=int)
    parser.add_argument("--exact-count", action="store_true")
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    results = [validate(path, args.output_dir, args.target_count, args.exact_count) for path in args.models]
    print(json.dumps(results, indent=2, ensure_ascii=False))
    return 0 if all(result["passed"] for result in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
