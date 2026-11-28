"""Match one brick per paving target and track consecutive observations."""

from collections import Counter
import math

def project_targets(layout, calibration):
    targets = {}
    for slot in layout.slots.values():
        pixels = calibration.target_pixels(slot.footprint())
        if pixels is not None:
            targets[slot.id] = (slot, pixels)
    return targets


def associate(detections, targets, match_radius, center_tolerance, yaw_tolerance):
    candidates = {}
    for index, detection in enumerate(detections):
        pose = detection["pose"]
        if pose is None or not targets:
            continue
        center = pose["center_xy_m"]
        slot, _ = min(targets.values(), key=lambda target: math.dist(center, target[0].center[:2]))
        distance = math.dist(center, slot.center[:2])
        if distance > match_radius:
            continue
        period = 90 if slot.brick_type == "square" else 180
        yaw_delta = pose["yaw_deg"] - math.degrees(slot.yaw)
        yaw_error = abs((yaw_delta + period / 2) % period - period / 2)
        kind_matches = pose["brick_type"] == slot.brick_type
        aligned = kind_matches and distance <= center_tolerance and yaw_error <= yaw_tolerance
        rank = (not aligned, not kind_matches, distance, yaw_error)
        if slot.id not in candidates or rank < candidates[slot.id][0]:
            candidates[slot.id] = (rank, {
                "status": "aligned" if aligned else "misaligned",
                "detection_index": index, "center_error_m": distance, "yaw_error_deg": yaw_error,
            })
    return {slot_id: result for slot_id, (_, result) in candidates.items()}


class Progress:
    def __init__(self, confirmations):
        self.confirmations = confirmations
        self.streaks = Counter()

    def update(self, matches, covered, total):
        self.streaks = Counter({key: self.streaks[key] + 1 for key, value in matches.items()
                                if value["status"] == "aligned"})
        verified = sorted(key for key, count in self.streaks.items() if count >= self.confirmations)
        misaligned = sorted(key for key, value in matches.items() if value["status"] == "misaligned")
        return {"verified_slot_ids": verified, "misaligned_slot_ids": misaligned,
                "covered_slot_count": len(covered), "total_slot_count": total,
                "unknown_slot_count": total - len(verified) - len(misaligned),
                "verified_fraction": len(verified) / total}
