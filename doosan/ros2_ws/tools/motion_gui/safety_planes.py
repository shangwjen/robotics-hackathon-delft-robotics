#!/usr/bin/env python3
# [Written by Claude, 2026-11-29]
"""Two safety planes for MoveIt on the M1013: a floor and a ceiling.

    ros2 run m1013_brick safety_planes.py           # add (or update) both planes
    ros2 run m1013_brick safety_planes.py remove    # take them out again
    python3 safety_planes.py --floor 60 --ceiling 1000   # other heights (mm); the motion panel uses this

(or without installing:  python3 safety_planes.py   in a terminal where ROS is sourced)

  * floor:   top surface at FLOOR_Z_MM   (5 mm above the bottom of base_link)
  * ceiling: bottom surface at CEILING_Z_MM (1000 mm above the bottom of base_link)

Each plane is a thin, very wide box in base_link. MoveIt then refuses any path where an arm link or
the attached tool box goes below the floor or above the ceiling.

The robot's base stands on z = 0, so it sticks through a floor at +5 mm. Without help MoveIt would
see that as a collision and plan nothing (START_STATE_IN_COLLISION). So the script also tells MoveIt
that base_link (and link_1, which sits right on it) may touch the floor; every other link may not.

Needs moveit.launch.py running. The planes stay until move_group restarts: run this again after that.
Only MoveIt-planned moves respect them (not MoveLine, the control panel or the pendant).
"""
import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.utilities import remove_ros_args
from shape_msgs.msg import SolidPrimitive

# ---------------- settings (mm, base_link frame) ----------------
FLOOR_Z_MM = 5.0          # top of the floor plane
CEILING_Z_MM = 1000.0     # bottom of the ceiling plane
PLANE_SIZE_MM = 6000.0    # width and length of each plane (much larger than the robot's reach)
PLANE_THICKNESS_MM = 10.0
FLOOR_TOUCH_LINKS = ['base_link', 'link_1']   # links allowed to touch the floor
# -----------------------------------------------------------------

NS = '/dsr01'
BASE_FRAME = 'base_link'
FLOOR_ID, CEILING_ID = 'safety_floor', 'safety_ceiling'


def _plane(obj_id, centre_z_mm, remove):
    obj = CollisionObject(id=obj_id)
    obj.header.frame_id = BASE_FRAME
    if remove:
        obj.operation = CollisionObject.REMOVE
        return obj
    pose = Pose()
    pose.position.z = centre_z_mm / 1000.0
    pose.orientation.w = 1.0
    size = [PLANE_SIZE_MM / 1000.0, PLANE_SIZE_MM / 1000.0, PLANE_THICKNESS_MM / 1000.0]
    obj.operation = CollisionObject.ADD    # ADD on an existing id replaces it
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)]
    obj.primitive_poses = [pose]
    return obj


def _acm_allowing(acm, obj_id, links, allow):
    """The current allowed-collision matrix with obj_id vs each of links set to allow (True/False)."""
    names = list(acm.entry_names)
    if obj_id not in names:
        names.append(obj_id)
        for e in acm.entry_values:
            e.enabled.append(False)
        acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(names)))
    for link in links:
        if link not in names:
            continue
        i, j = names.index(obj_id), names.index(link)
        acm.entry_values[i].enabled[j] = allow
        acm.entry_values[j].enabled[i] = allow
    acm.entry_names = names
    return acm


def main():
    global FLOOR_Z_MM, CEILING_Z_MM
    args = remove_ros_args(sys.argv)[1:]
    for flag in ('--floor', '--ceiling'):
        if flag in args:
            i = args.index(flag)
            value = float(args[i + 1])
            del args[i:i + 2]
            if flag == '--floor':
                FLOOR_Z_MM = value
            else:
                CEILING_Z_MM = value
    if FLOOR_Z_MM >= CEILING_Z_MM:
        print(f'floor ({FLOOR_Z_MM:g} mm) must be below the ceiling ({CEILING_Z_MM:g} mm)', file=sys.stderr)
        return 2
    remove = bool(args) and args[0] == 'remove'
    rclpy.init()
    node = rclpy.create_node('safety_planes')
    log = node.get_logger()

    def call(srv, name, req):
        cli = node.create_client(srv, f'{NS}/{name}')
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'{NS}/{name} not available. Is moveit.launch.py running?')
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        if fut.result() is None:
            raise RuntimeError(f'No answer from {NS}/{name}')
        return fut.result()

    try:
        # 1. Add (or remove) the two planes.
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [
            _plane(FLOOR_ID, FLOOR_Z_MM - PLANE_THICKNESS_MM / 2, remove),
            _plane(CEILING_ID, CEILING_Z_MM + PLANE_THICKNESS_MM / 2, remove),
        ]
        if not call(ApplyPlanningScene, 'apply_planning_scene', ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError('MoveIt did not accept the planes')

        # 2. Let the base touch the floor. Read the whole matrix first and send it back changed:
        #    a matrix in a scene diff replaces MoveIt's one, so sending only our entries would lose
        #    the robot's own self-collision settings.
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        acm = call(GetPlanningScene, 'get_planning_scene', req).scene.allowed_collision_matrix
        scene = PlanningScene(is_diff=True)
        scene.allowed_collision_matrix = _acm_allowing(acm, FLOOR_ID, FLOOR_TOUCH_LINKS, not remove)
        if not call(ApplyPlanningScene, 'apply_planning_scene', ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError('MoveIt did not accept the allowed-collision change')

        if remove:
            log.info('Removed the floor and ceiling planes.')
        else:
            log.info(f'Floor plane: top at z = {FLOOR_Z_MM:g} mm ({", ".join(FLOOR_TOUCH_LINKS)} may touch it). '
                     f'Ceiling plane: bottom at z = {CEILING_Z_MM:g} mm.')
        return 0
    except RuntimeError as e:
        log.error(str(e))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
