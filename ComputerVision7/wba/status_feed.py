"""Compact pickup status from the latest frozen wrist-camera capture."""

from datetime import datetime, timezone
import math


def iso_time(timestamp):
    return datetime.fromtimestamp(timestamp, timezone.utc).isoformat()


def vector(value):
    return (isinstance(value, (tuple, list)) and len(value) == 3
            and all(type(item) in (int, float) and math.isfinite(item) for item in value))


def pickup_status(capture, base_frame):
    status = {"state": "awaiting_capture", "base_delta": None, "relative_alignment": None}
    if capture is None:
        return status

    source = capture.frame.source
    status.update(state="awaiting_correction", capture_id=capture.id, source=source,
                  captured_at=iso_time(capture.captured_at),
                  measured_at=iso_time(capture.frame.timestamp if source == "live" else capture.captured_at),
                  selected_index=capture.selected)
    if capture.result is None:
        return status

    result = capture.result
    correction = result.get("correction") or {}
    delta = correction.get("delta_base") or {}
    translation, rotation = delta.get("translation_mm"), delta.get("rotation_vector_deg")
    if vector(translation) and vector(rotation):
        status["base_delta"] = {
            "frame_id": base_frame, "reference_point": "tcp",
            "translation_mm": translation, "rotation_vector_deg": rotation,
            "flange_posx_at_capture": correction.get("inputs", {}).get("flange_posx_at_capture"),
            "suitable": correction.get("suitable") is True, "flags": correction.get("flags", []),
        }

    relative = result.get("camera_only") or {}
    stages = []
    for stage in relative.get("stages", []):
        move = stage["relative_flange_move"]
        frame = stage["moveit_relative_flange_goal"]["header"]["frame_id"]
        if vector(move.get("translation_mm")) and vector(move.get("rpy_deg")):
            stages.append({"stage": stage["stage"], "frame_id": frame,
                           "translation_mm": move["translation_mm"], "rpy_deg": move["rpy_deg"],
                           "ok_to_review": stage["ok_to_review"], "limits": stage.get("limits", [])})
    if stages and len(stages) == len(relative["stages"]):
        status["relative_alignment"] = {
            "stages": stages, "flags": relative.get("flags", []),
            "suitable": not relative.get("flags") and not relative.get("refused")
            and all(stage["ok_to_review"] for stage in stages),
        }

    status["base_refused"] = result.get("refused") or []
    status["relative_refused"] = relative.get("refused") or []
    proposals = [value for value in (status["base_delta"], status["relative_alignment"]) if value is not None]
    if not proposals:
        status["state"] = "refused"
    elif source == "live" and any(proposal["suitable"] for proposal in proposals):
        status["state"] = "ready"
    else:
        status["state"] = "review"
    return status
