#!/usr/bin/env python3
"""Run one or more full OmniVLA predictions without Isaac Sim or ROS.

Run from the OmniVLA source directory. Import the model only after validating
arguments so --help and input errors work without a CUDA environment.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path


# Direct script execution puts only inference/ on sys.path. The model code also
# imports the sibling prismatic/ package from this source root.
SOURCE_ROOT = str(Path(__file__).resolve().parents[1])
if SOURCE_ROOT not in sys.path:
    sys.path.insert(0, SOURCE_ROOT)


MODES = ("pose", "pose_image", "image", "language", "language_pose")
POSE_MODES = {"pose", "pose_image", "language_pose"}
IMAGE_MODES = {"pose_image", "image"}
LANGUAGE_MODES = {"language", "language_pose"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-path", type=Path, required=True,
                        help="Local full OmniVLA checkpoint directory")
    parser.add_argument("--resume-step", type=int, default=120000)
    parser.add_argument("--current-image", type=Path, required=True)
    parser.add_argument("--mode", choices=MODES, required=True)
    parser.add_argument("--goal-image", type=Path)
    parser.add_argument("--forward-m", type=float,
                        help="Pose goal displacement forward in robot frame, metres")
    parser.add_argument("--left-m", type=float,
                        help="Pose goal displacement left in robot frame, metres")
    parser.add_argument("--goal-yaw-deg", type=float, default=0.0)
    parser.add_argument("--language", type=str)
    parser.add_argument("--waypoint-spacing", type=float, default=0.1,
                        help="Metres per normalized waypoint unit (default: 0.1)")
    parser.add_argument("--runs", type=int, default=1,
                        help="Repeat prediction to measure warm inference latency")
    parser.add_argument("--output", type=Path,
                        help="Also save the prediction and timing data as JSON")
    args = parser.parse_args()

    if not (args.model_path / "config.json").is_file():
        parser.error(f"Checkpoint config.json missing in {args.model_path}")
    head = args.model_path / f"action_head--{args.resume_step}_checkpoint.pt"
    pose_heads = (
        args.model_path / f"pose_projector--{args.resume_step}_checkpoint.pt",
        args.model_path / f"proprio_projector--{args.resume_step}_checkpoint.pt",
    )
    if not head.is_file() or not any(path.is_file() for path in pose_heads):
        parser.error(f"Action head or pose projector for step {args.resume_step} missing in {args.model_path}")
    if not args.current_image.is_file():
        parser.error(f"Current image not found: {args.current_image}")
    if args.mode in IMAGE_MODES and (args.goal_image is None or not args.goal_image.is_file()):
        parser.error(f"{args.mode} requires an existing --goal-image")
    if args.mode in POSE_MODES and (args.forward_m is None or args.left_m is None):
        parser.error(f"{args.mode} requires --forward-m and --left-m")
    if args.mode in LANGUAGE_MODES and not (args.language or "").strip():
        parser.error(f"{args.mode} requires a nonempty --language")
    if args.runs < 1:
        parser.error("--runs must be at least 1")
    if not math.isfinite(args.waypoint_spacing) or args.waypoint_spacing <= 0:
        parser.error("--waypoint-spacing must be finite and positive")
    if any(value is not None and not math.isfinite(value)
           for value in (args.forward_m, args.left_m, args.goal_yaw_deg)):
        parser.error("Pose goal values must be finite")
    return args


def main() -> None:
    args = parse_args()

    import torch
    if not torch.cuda.is_available():
        raise SystemExit("Full OmniVLA inference requires a CUDA-enabled PyTorch installation and GPU")

    from inference.omnivla_predictor import OmniVLAPredictor

    torch.cuda.reset_peak_memory_stats()
    load_start = time.perf_counter()
    predictor = OmniVLAPredictor(str(args.model_path), args.resume_step)
    torch.cuda.synchronize()
    load_seconds = time.perf_counter() - load_start

    goal_pose = None
    if args.mode in POSE_MODES:
        goal_pose = predictor.make_goal_pose(
            args.forward_m, args.left_m, args.goal_yaw_deg,
            waypoint_spacing=args.waypoint_spacing,
        )

    prediction_seconds = []
    trajectory = None
    for _ in range(args.runs):
        torch.cuda.synchronize()
        start = time.perf_counter()
        trajectory = predictor.predict(
            current_image=args.current_image,
            goal_image=args.goal_image if args.mode in IMAGE_MODES else None,
            modality=args.mode,
            goal_pose=goal_pose,
            language=args.language if args.mode in LANGUAGE_MODES else None,
        )
        torch.cuda.synchronize()
        prediction_seconds.append(time.perf_counter() - start)

    result = {
        "model_path": str(args.model_path.resolve()),
        "resume_step": args.resume_step,
        "mode": args.mode,
        "modality_id": predictor.last_modality_id,
        "load_seconds": load_seconds,
        "prediction_seconds": prediction_seconds,
        "cuda_peak_allocated_gib": torch.cuda.max_memory_allocated() / 2**30,
        "cuda_peak_reserved_gib": torch.cuda.max_memory_reserved() / 2**30,
        "trajectory": [
            {
                "forward_m": float(point[0] * args.waypoint_spacing),
                "left_m": float(point[1] * args.waypoint_spacing),
                "heading_x": float(point[2]),
                "heading_y": float(point[3]),
            }
            for point in trajectory
        ],
    }
    encoded = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded + "\n", encoding="utf-8")
    print(encoded)


if __name__ == "__main__":
    main()
