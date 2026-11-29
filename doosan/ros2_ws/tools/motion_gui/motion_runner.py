#!/usr/bin/env python3
# [Written by Claude, 2026-11-29]
"""Runs brick_pattern.main() with a job from the motion panel (motion_gui.py). Not meant to be run by hand,
but you can:   python3 motion_runner.py job.json

The job JSON overrides brick_pattern's SETTINGS for this one run (nothing is written to the file):
    {"pattern": [[[x, y, z], "-x", 350.0], ...],   flange position mm, tool direction, max descent mm
     "repeat": 1, "stop_if_no_contact": false, "keep_tool_level": false,
     "config": {"VELOCITY_SCALING": 0.05}}          optional: MoveIt speed for this run

Everything the motion code logs goes to stdout/stderr, which the panel shows live and saves.
Exit code: brick_pattern.main()'s (0 = ok, 1 = a step failed), 2 = bad job, 3 = crash (traceback printed).
"""
import json
import os
import sys
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'm1013_brick', 'scripts'))
DIRECTIONS = ('+x', '-x', '+y', '-y', 'down')


def say(msg):
    print(f'[runner] {msg}', flush=True)


def parse_job(job):
    """Checked (pattern, settings) from the job dict; raises ValueError with a readable message."""
    pattern = []
    for i, p in enumerate(job.get('pattern') or []):
        try:
            xyz, direction, descent = p
            xyz = [float(v) for v in xyz]
            descent = float(descent)
        except (TypeError, ValueError):
            raise ValueError(f'point {i + 1}: expected [[x, y, z], direction, max descent], got {p!r}')
        if len(xyz) != 3:
            raise ValueError(f'point {i + 1}: position needs x, y and z')
        if direction not in DIRECTIONS:
            raise ValueError(f'point {i + 1}: direction must be one of {DIRECTIONS}, not {direction!r}')
        if descent < 0:
            raise ValueError(f'point {i + 1}: max descent cannot be negative')
        pattern.append((xyz, direction, descent))
    if not pattern:
        raise ValueError('the pattern is empty')
    repeat = int(job.get('repeat', 1))
    if not 1 <= repeat <= 100:
        raise ValueError('repeat must be 1..100')
    return pattern, repeat


def apply_job(job, brick_pattern, modules):
    """Put the job's values into brick_pattern for this run, and the optional MoveIt speed into move_to.
    Only names that already exist are set, so this works with older and newer brick_pattern.py versions."""
    pattern, repeat = parse_job(job)
    settings = {'PATTERN': pattern, 'REPEAT': repeat,
                'STOP_IF_NO_CONTACT': bool(job.get('stop_if_no_contact', False)),
                'KEEP_TOOL_LEVEL': bool(job.get('keep_tool_level', False))}
    for name, value in settings.items():
        if hasattr(brick_pattern, name):
            setattr(brick_pattern, name, value)
        elif name != 'PATTERN':
            say(f'note: this brick_pattern.py has no {name}; ignored')
    vel = (job.get('config') or {}).get('VELOCITY_SCALING')
    if vel is not None:
        # move_to(velocity_scaling=VELOCITY_SCALING) binds the value when the module loads, so changing the
        # module constant is not enough: pass it on every move_to call that does not set its own.
        robot_motion = next(m for m in modules if hasattr(m, 'Robot'))
        original = robot_motion.Robot.move_to

        def move_to(self, *a, **kw):
            if len(a) < 4:   # (cup_mm, direction, roll_deg, velocity_scaling, ...)
                kw.setdefault('velocity_scaling', float(vel))
            return original(self, *a, **kw)
        robot_motion.Robot.move_to = move_to
        say(f'velocity scaling for MoveIt moves: {float(vel):g}')
    unknown = set(job.get('config') or {}) - {'VELOCITY_SCALING'}
    if unknown:
        raise ValueError(f'only VELOCITY_SCALING can be overridden, not {sorted(unknown)}')
    return pattern, repeat


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    with open(sys.argv[1]) as f:
        job = json.load(f)
    sys.path.insert(0, SCRIPTS)
    try:
        import robot_config
        import robot_motion
        import brick_pattern
    except Exception:
        say(f'could not import the motion code from {SCRIPTS}:')
        traceback.print_exc()
        return 3
    try:
        pattern, repeat = apply_job(job, brick_pattern, [robot_config, robot_motion, brick_pattern])
    except ValueError as e:
        say(f'bad job: {e}')
        return 2
    say(f'job "{job.get("name", "run")}": {len(pattern)} point(s) x {repeat}, '
        f'keep level {job.get("keep_tool_level", False)}, stop if no contact {job.get("stop_if_no_contact", False)}')
    roles = job.get('roles') or []
    for i, (xyz, d, desc) in enumerate(pattern, 1):
        role = roles[i - 1].upper() if i - 1 < len(roles) and roles[i - 1] else 'point'
        say(f'  {i}. {role}: flange {xyz} mm, tool {d}, max descent {desc:g} mm')
    say('Contact toggles the vacuum: off -> on picks the brick, on -> off places it (robot_motion.descend_until_contact).')
    try:
        code = brick_pattern.main()
    except KeyboardInterrupt:
        say('stopped (Ctrl+C / STOP from the panel)')
        return 130
    except Exception:
        say('the motion code crashed:')
        traceback.print_exc()
        return 3
    say(f'brick_pattern.main() returned {code}')
    return code or 0


if __name__ == '__main__':
    sys.exit(main())
