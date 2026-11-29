# Delft Robotics — Paving the Way

**Built to pick. Made to pave.**

## The pitch in one line

We turn a digital herringbone plan into a sequence of placements a robot can work through and an operator can verify, one paver at a time.

## Rough five-minute outline

| Time | Beat | What to say or show |
| --- | --- | --- |
| 0:00–0:25 | Open on the problem | Show a paver and the finished pattern. “Picking up a paver is one move. Laying herringbone means repeating that move while keeping every brick aligned with the plan.” Tie it to repeated lifting and kneeling and the need for consistent joints. |
| 0:25–1:00 | Show the plan | Put the digital layout next to the physical bed. Highlight one target slot in the 50 × 50 cm trial plan. Introduce the two camera views. The wrist camera helps align the suction tool for pickup. The fixed camera checks the bed after placement. |
| 1:00–2:45 | Show one real paver from pickup to check | Lead with 75–90 seconds of real-hardware footage if available. Keep the same slot highlighted from the plan through pickup, placement, and the as-built check. End on a close-up of the joint and a wide shot of the area actually laid. Label any operator intervention and identify the robot shown. |
| 2:45–3:45 | Show how it handles a bad read | Show a blocked, misplaced, or uncertain slot. The scheduler waits for a fresh check before offering that target. Use a real example if available, or label the sequence as replay or simulation. This is the engineering idea to emphasize. Each placement has its own evidence before the workflow moves forward. |
| 3:45–4:30 | Give the jury the numbers | Lead with physical results the team can substantiate. Give robot-laid pavers out of attempts, verified placements out of checked slots, any interventions, and joint-width or alignment measurements with the method used. For software evidence, the wrist-vision report records 74 passing offline module and workflow tests. |
| 4:30–5:00 | Close with a pilot proposal | “We can show where the next paver goes and what the camera sees after it lands.” Ask Schlun Bau to define an acceptable joint-width and alignment tolerance for a larger test patch. Close on the team mark and slogan. |

## Evidence to bring for the three challenge deliverables

- **Robot-laid test area.** Bring the clearest real-hardware clip and report the area or brick count it actually shows. Separate robot-laid pavers from any hand-set references.
- **Laying from a digital plan.** Trace one slot from the exported plan and its target position and heading to the matching physical placement. The default plan contains 15 slots. Use the run log or footage to establish how many were actually laid.
- **Joint and alignment check.** The digital twin checks placement footprint, center, and heading against the plan. Use physical gauge readings for any joint-width claim and identify where they were taken. Confirm what the real setup achieved before calling the test area complete.

## What the repo supports

- Wrist vision detects a brick and proposes a suction-tool correction for review. The Doosan package contains separate robot motion and vacuum-handling code. Describe their real-hardware handoff as it was actually run. [Wrist vision](../ComputerVision7/README.md) · [Doosan setup](../doosan/README.md)
- The digital twin compares the bed capture with the herringbone plan and shows the next eligible slot. Its scheduler can simulate a pick-and-place sequence and verify the resulting scene. [Digital twin](../Camera2DigitalTwin/README.md)
- The recorded wrist-camera tests and simulator results support the technical story. Use the team's footage and measurements to establish physical performance. Credit the starter simulation kit separately from the team's hackathon work. [Test report](../ComputerVision7/docs/TEST-REPORT.md) · [Starter kit](../README.md)

## Brief at a glance

The kickoff brief gives real-hardware function **30%**, reliability **25%**, technical quality **20%**, creativity **15%**, and pitch **10%**. It requires runnable code with a short README and a real-hardware video of at most two minutes. A live demo and pitch slides are optional. Source — CTRL Hackathon kickoff, slides 9–10, 12, and 18.
