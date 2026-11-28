import argparse
import json
from pathlib import Path
import sys
from time import perf_counter

import cv2
import numpy as np

from .detectors import DETECTORS
from .geometry import Calibration, fit_pose
from .progress import Progress, associate, project_targets


ROOT = Path(__file__).resolve().parents[2]
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".webp", ".tiff", ".tif"}


def image_paths(source):
    files = sorted(source.iterdir()) if source.is_dir() else [source]
    paths = [path for path in files if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES]
    if not paths:
        raise ValueError(f"no supported images at {source}")
    return paths


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def draw(image, quad, color):
    points = np.rint(quad).astype(np.int32)
    cv2.polylines(image, [points], True, color, 2, cv2.LINE_AA)


def layout_from(path):
    # Use the simulator's layout parser and target IDs directly.
    sys.path.insert(0, str(ROOT / "husky-gofa" / "pick_and_place"))
    from layout import DEFAULT_LAYOUT, Layout

    return Layout(path or DEFAULT_LAYOUT)


def ground_truth(path, paths, layout):
    frames = read_json(path)
    if not isinstance(frames, dict) or not frames or set(frames) - {image.name for image in paths}:
        raise ValueError("labels must map input filenames to lists of aligned slot IDs")
    if any(not isinstance(ids, list) or any(slot not in layout.slots for slot in ids)
           for ids in frames.values()):
        raise ValueError("labels contain invalid slot IDs")
    return {name: set(ids) for name, ids in frames.items()}


def evaluate(expected, observed):
    return {"true_positives": len(expected & observed), "false_positives": len(observed - expected),
            "false_negatives": len(expected - observed), "absolute_count_error": abs(len(expected) - len(observed))}


def run(args):
    paths = image_paths(args.source)
    calibration = Calibration(args.calibration) if args.calibration else None
    layout = layout_from(args.layout) if calibration else None
    if calibration and calibration.frame_id != layout.frame_id:
        raise ValueError("calibration frame_id differs from layout frame_id")
    targets = project_targets(layout, calibration) if calibration else {}
    labels = ground_truth(args.labels, paths, layout) if args.labels else {}
    for path, expected in labels.items():
        if not expected <= targets.keys():
            raise ValueError(f"{path} has labeled targets outside the calibrated region")
    models = dict.fromkeys(args.detector or ["gray"])
    args.output.mkdir(parents=True, exist_ok=False)
    summary = {"image_count": len(paths), "models": {}, "calibration": str(args.calibration) if calibration else None}
    if layout:
        summary.update(frame_id=layout.frame_id, layout_revision=layout.revision,
                       brick_top_z_m=calibration.top_z, confirmations=args.confirmations,
                       match_radius_m=args.match_radius, center_tolerance_m=args.center_tolerance,
                       yaw_tolerance_deg=args.yaw_tolerance, relative_size_tolerance=args.size_tolerance)
    for name in models:
        folder = args.output / name
        folder.mkdir()
        progress = Progress(args.confirmations)
        comparisons = []
        frames = []
        for index, path in enumerate(paths, start=1):
            image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError(f"cannot decode {path}")
            if calibration:
                calibration.validate_image(image)
            started = perf_counter()
            quads = DETECTORS[name](image)
            elapsed = (perf_counter() - started) * 1000
            detections = [{"quad_px": quad.tolist(), "pose": fit_pose(quad, calibration, layout, args.size_tolerance)
                           if calibration else None} for quad in quads]
            prefix = f"{index:04d}-{path.stem}"
            frame = {"source": path.name, "detector": name, "detector_ms": elapsed,
                     "detections": detections}
            if calibration:
                matches = associate(detections, targets, args.match_radius, args.center_tolerance,
                                    args.yaw_tolerance)
                frame["slots"] = matches
                frame["covered_slot_ids"] = sorted(targets)
                frame["progress"] = progress.update(matches, targets, len(layout.slots))
                for _, pixels in targets.values():
                    draw(image, pixels, (255, 150, 30))
                if path.name in labels:
                    expected = labels[path.name]
                    aligned = {key for key, value in matches.items() if value["status"] == "aligned"}
                    frame["evaluation"] = evaluate(expected, aligned)
                    comparisons.append(frame["evaluation"])
            for quad in quads:
                draw(image, quad, (0, 190, 255))
            for match in frame.get("slots", {}).values():
                color = (20, 220, 20) if match["status"] == "aligned" else (45, 45, 240)
                draw(image, quads[match["detection_index"]], color)
            ok, encoded = cv2.imencode(".jpg", image)
            if not ok:
                raise ValueError(f"cannot encode overlay for {path}")
            (folder / f"{prefix}.jpg").write_bytes(encoded.tobytes())
            write_json(folder / f"{prefix}.json", frame)
            frames.append({"source": path.name, "report": f"{prefix}.json",
                           "detections": len(quads), "detector_ms": elapsed,
                           "verified_slots": len(frame["progress"]["verified_slot_ids"]) if layout else None})
        summary["models"][name] = {"frames": frames}
        if comparisons:
            metrics = {key: sum(row[key] for row in comparisons) for key in comparisons[0]}
            tp, fp, fn = (metrics[key] for key in ("true_positives", "false_positives", "false_negatives"))
            summary["models"][name]["evaluation"] = {
                "labeled_images": len(comparisons),
                "precision": tp / (tp + fp) if tp + fp else None,
                "recall": tp / (tp + fn) if tp + fn else None,
                "mean_absolute_count_error": metrics["absolute_count_error"] / len(comparisons),
                **metrics,
            }
    write_json(args.output / "summary.json", summary)
    print(f"Processed {len(paths)} images using {', '.join(models)}. Summary: {args.output / 'summary.json'}")


def main():
    parser = argparse.ArgumentParser(description="Compare brick detectors on a photo or ordered image folder.")
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", required=True, type=Path, help="New directory for reports and overlays")
    parser.add_argument("--detector", action="append", choices=DETECTORS, help="Repeat to compare detectors")
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--layout", type=Path)
    parser.add_argument("--labels", type=Path)
    parser.add_argument("--confirmations", type=int, default=1, help="Consecutive aligned frames needed")
    parser.add_argument("--match-radius", type=float, default=0.045, help="Association radius in metres")
    parser.add_argument("--center-tolerance", type=float, default=0.015, help="Alignment tolerance in metres")
    parser.add_argument("--yaw-tolerance", type=float, default=12, help="Alignment tolerance in degrees")
    parser.add_argument("--size-tolerance", type=float, default=0.13, help="Relative tolerance per brick dimension")
    args = parser.parse_args()
    if not args.calibration and (args.layout or args.labels or args.confirmations != 1):
        parser.error("--layout, --labels and temporal confirmation require --calibration")
    if (args.confirmations < 1 or not 0 < args.center_tolerance <= args.match_radius < float("inf")
            or not 0 <= args.yaw_tolerance <= 90 or not 0 < args.size_tolerance < 1):
        parser.error("invalid confirmation count or placement tolerances")
    try:
        run(args)
    except (OSError, ValueError, TypeError, KeyError, np.linalg.LinAlgError, cv2.error) as error:
        parser.exit(1, f"brick-vision: {error}\n")


if __name__ == "__main__":
    main()
