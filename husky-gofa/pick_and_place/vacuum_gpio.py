"""Placeholder for the real gripper's shared binary vacuum output."""


class GpioVacuumBackend:
    def set_vacuum(self, enabled: bool) -> None:
        # TODO: Confirm GPIO device, pin, polarity, feedback, and safe failure behavior.
        # This placeholder must not write to hardware or claim that a grasp succeeded.
        raise NotImplementedError("vacuum GPIO hardware is not configured")
