"""The laying sequence, robot command handoff, and depth verification."""

from dataclasses import dataclass
from enum import StrEnum
from uuid import uuid4

from .plan import brick_type, next_placement, placement_order, placement_target


class SlotStatus(StrEnum):
    EMPTY = "empty"
    NEXT_UP = "next_up"
    IN_TRANSIT = "in_transit"
    PLACED = "placed"
    MISPLACED = "misplaced"
    BLOCKED = "blocked"
    ROUND_REVIEW = "round_review"
    MANUAL_PLACING_NEEDED = "manual_placing_needed"


DEPTH_RESULTS = {status.value: status for status in
                 (SlotStatus.EMPTY, SlotStatus.PLACED, SlotStatus.MISPLACED, SlotStatus.BLOCKED)}


@dataclass
class SlotProgress:
    plan: dict
    step: int
    status: SlotStatus = SlotStatus.EMPTY
    observation: str = "unknown"
    positioning_quality_score: float | None = None

    def summary(self):
        target = placement_target(self.plan)
        return {"id": self.plan["id"], "step": self.step, "status": self.status, "observation": self.observation,
                "brick_type": brick_type(self.plan),
                "positioning_quality_score": self.positioning_quality_score,
                "height_m": self.plan["height_m"], **target}


@dataclass
class RobotJob:
    id: str
    worker: str
    slot: SlotProgress
    command_id: str
    phase: str = "pick"
    stage: str = "claimed"
    verify_after: int = 0
    verify_depth_id: int | None = None


class SlotScheduler:
    """One robot and one work area. The workflow serializes all mutations."""

    def __init__(self, plan):
        self.plan = plan
        self.slots = {slot["id"]: SlotProgress(slot, step)
                      for step, slot in enumerate(placement_order(plan["slots"]), start=1)}
        self.running = False
        self.job = None
        self.checked_capture = None
        self.latest_evaluation = 0
        self.last_error = None
        self.acknowledged = set()
        self.round_review = set()
        self.manual_slots = set()

    def invalidate_check(self):
        self.checked_capture = None
        self._select_next()

    def reset(self):
        self.job = None
        self.acknowledged.clear()
        self.round_review.clear()
        self.manual_slots.clear()
        for slot in self.slots.values():
            slot.status, slot.observation = SlotStatus.EMPTY, "unknown"
        self.running = False
        self.last_error = None
        self.latest_evaluation = 0
        self.invalidate_check()

    def set_running(self, running):
        if running and self.checked_capture is None:
            raise ValueError("Capture and evaluate the layout before starting the scheduler.")
        self.running = running
        if running:
            self.last_error = None
        self._select_next()

    def _first_pending(self, *, skip_active=False):
        return next((slot for slot_id, slot in self.slots.items()
                     if slot_id not in self.manual_slots
                     and (slot.status != SlotStatus.PLACED or slot_id in self.round_review)
                     and (not skip_active or self.job is None or slot is not self.job.slot)), None)

    def _clear_target(self, slot):
        slot_id = slot.plan["id"]
        return (self.checked_capture is not None and slot.observation == "empty"
                and slot_id not in self.manual_slots and slot_id not in self.round_review)

    def set_round_exclusions(self, manual_slots, review_slots):
        restored = self.manual_slots - manual_slots
        self.manual_slots = manual_slots
        self.round_review = review_slots - manual_slots
        if restored:
            self.invalidate_check()
        else:
            self._select_next()

    def _reported_status(self, slot_id, slot):
        if slot_id in self.manual_slots:
            return SlotStatus.MANUAL_PLACING_NEEDED
        if slot_id in self.round_review:
            return SlotStatus.ROUND_REVIEW
        return slot.status

    def _select_next(self):
        for slot in self.slots.values():
            if slot.status == SlotStatus.NEXT_UP and (self.job is None or slot is not self.job.slot):
                slot.status = SlotStatus.EMPTY
        candidate = self._first_pending(skip_active=True)
        if candidate is not None and candidate.status == SlotStatus.EMPTY and self._clear_target(candidate):
            candidate.status = SlotStatus.NEXT_UP
        if candidate is None and self.job is None:
            self.running = False

    def observe(self, capture_id, depth_frame_id, observations, *, round_review=()):
        if capture_id <= self.latest_evaluation:
            return
        self.latest_evaluation = capture_id
        self.checked_capture = capture_id
        self.round_review = set(round_review) - self.manual_slots
        self.last_error = None
        job = self.job
        verifies = (job is not None and job.phase == "verify" and capture_id > job.verify_after
                    and (job.verify_depth_id is None or depth_frame_id != job.verify_depth_id))
        by_id = {item["id"]: item["state"] for item in observations}
        for slot_id, slot in self.slots.items():
            slot.observation = by_id.get(slot_id, "unknown")
            if job is not None and slot is job.slot:
                if verifies and slot.observation in DEPTH_RESULTS:
                    slot.status = DEPTH_RESULTS[slot.observation]
                    if slot.status == SlotStatus.EMPTY:
                        slot.status = SlotStatus.MISPLACED
                        self.last_error = f"{slot_id} remained empty after the robot reported placement."
                        self.running = False
                    self.job = None
                continue
            if slot.observation in DEPTH_RESULTS:
                slot.status = DEPTH_RESULTS[slot.observation]
        self._select_next()

    def claim(self, worker):
        if self.job is None:
            slot = self._first_pending()
            if (not self.running or self.checked_capture is None or slot is None
                    or slot.status != SlotStatus.NEXT_UP):
                return None
            self.job = RobotJob(uuid4().hex, worker, slot, uuid4().hex)
        job = self.job
        if worker != job.worker or job.phase == "verify" or job.stage == "started" or not self._clear_target(job.slot):
            return None
        job.stage = "claimed"
        return {"job_id": job.id, "command_id": job.command_id, **self._command(job.slot, job.phase)}

    def _command(self, slot, action):
        target = slot.summary()
        return {"action": action,
                "slot_id": target["id"], "brick_type": target["brick_type"],
                "layout_revision": self.plan["revision"], "frame_id": self.plan["frame_id"],
                "size_xy_m": target["size_xy_m"], "height_m": target["height_m"],
                "target": {name: target[name] for name in ("bottom_center_m", "yaw_deg", "pitch_deg", "roll_deg")}}

    def report(self, worker, command_id, event, capture_id, depth_frame_id):
        key = (worker, command_id, event)
        if key in self.acknowledged:
            return
        job = self.job
        if job is None or worker != job.worker or command_id != job.command_id or job.phase == "verify":
            raise ValueError("The robot event does not match an active command for this worker.")
        if event == "started" and job.stage == "claimed":
            if not self._clear_target(job.slot):
                raise ValueError("The destination slot needs a current clear depth check.")
            job.stage = "started"
            job.slot.status = SlotStatus.IN_TRANSIT
        elif event == "succeeded" and job.stage == "started":
            if job.phase == "pick":
                job.phase, job.stage, job.command_id = "place", "ready", uuid4().hex
            else:
                job.phase, job.stage = "verify", "complete"
                job.verify_after, job.verify_depth_id = capture_id, depth_frame_id
                self.invalidate_check()
        elif event in ("failed", "misplaced") and job.stage in ("claimed", "started"):
            if event == "misplaced" and job.phase != "place":
                raise ValueError("Only a place command can report a misplaced brick.")
            job.slot.status = SlotStatus.MISPLACED if job.phase == "place" else SlotStatus.EMPTY
            job.slot.observation = "unknown"
            self.last_error = f"Robot {job.phase} reported {event} for {job.slot.plan['id']}. Check the layout."
            self.running = False
            self.job = None
            self.invalidate_check()
        else:
            raise ValueError("The robot event is out of order for this command.")
        self.acknowledged.add(key)
        self._select_next()

    def simulate_step(self, capture_id, depth_frame_id):
        """Run a single local lifecycle event in demo mode."""
        worker = "demo"
        job = self.job
        if job is None:
            pending = self._first_pending()
            if pending is None or pending.status != SlotStatus.NEXT_UP:
                raise ValueError("Evaluate a capture with a clear next slot before simulating pickup.")
            self.set_running(True)
        elif job.phase == "verify":
            raise ValueError("Capture and evaluate the simulated result before starting another job.")
        if job is None or job.stage != "started":
            command = self.claim(worker)
            if command is None:
                raise ValueError("Check that the destination slot is clear before continuing.")
            self.report(worker, command["command_id"], "started", capture_id, depth_frame_id)
            return (command["action"], "started", command["slot_id"])

        phase, slot_id = job.phase, job.slot.plan["id"]
        self.report(worker, job.command_id, "succeeded", capture_id, depth_frame_id)
        return (phase, "succeeded", slot_id)

    def summary(self):
        pending = self._first_pending()
        command = None
        if self.job is None and pending is not None and pending.status == SlotStatus.NEXT_UP:
            command = self._command(pending, "pick")
        elif (self.job is not None and self.job.phase == "place" and self.job.stage == "ready"
              and self._clear_target(self.job.slot)):
            command = self._command(self.job.slot, "place")
        placement = None
        statuses = {slot_id: self._reported_status(slot_id, slot) for slot_id, slot in self.slots.items()}
        if self.checked_capture is not None and self.job is None:
            states = [{"id": slot_id, "state": statuses[slot_id] if statuses[slot_id] not in (SlotStatus.EMPTY, SlotStatus.NEXT_UP)
                       else slot.observation} for slot_id, slot in self.slots.items()]
            placement = next_placement(self.plan["slots"], states)
        return {"running": self.running, "checked_capture": self.checked_capture, "error": self.last_error,
                "pending_slot": pending.plan["id"] if pending else None,
                "next_command": command, "placement": placement,
                "job": ({"slot_id": self.job.slot.plan["id"], "phase": self.job.phase, "stage": self.job.stage}
                        if self.job else None),
                "slots": [{**slot.summary(), "status": statuses[slot_id]} for slot_id, slot in self.slots.items()]}

    def placement_status(self):
        """The next checked target for observers, without claiming a worker job."""
        status = {"frame_id": self.plan["frame_id"], "layout_revision": self.plan["revision"],
                  "state": "awaiting_evaluation", "target": None}
        if self.job is not None:
            return {**status, "state": "job_active", "slot_id": self.job.slot.plan["id"]}
        placement = self.summary()["placement"]
        if placement is None:
            return status
        status.update({key: placement[key] for key in ("state", "slot_id", "step", "total") if key in placement})
        if placement["state"] == "ready":
            slot = self.slots[placement["slot_id"]].plan
            status["target"] = {**placement_target(slot), "height_m": slot["height_m"], "brick_type": brick_type(slot)}
        return status
