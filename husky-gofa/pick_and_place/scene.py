#!/usr/bin/env python3
"""Geometry for the pick-and-place scene, in Gazebo world coordinates.

The table and brick poses are provisional; their reachability must be checked with
MoveIt before running a pick-and-place task.
"""

from dataclasses import dataclass
from math import prod
import xml.etree.ElementTree as ET


@dataclass(frozen=True)
class Box:
    name: str
    size: tuple[float, float, float]
    center: tuple[float, float, float]


TABLE_NAME = "pick_place_table"
BRICK_NAME = "pick_place_brick_1"
BRICK_NAMES = (
    BRICK_NAME,
    "pick_place_brick_2",
    "pick_place_brick_3",
)

# The 1.5 x 1 x 1 m table has an 8 cm top and four 10 cm square legs.
# The table is beside the robot, leaving the drive-and-reach example's path clear.
# Robot clearance and arm reachability still need to be verified in the full simulation.
TABLE_ORIGIN = (0.0, 1.30, 0.0)
TABLE_BOXES = (
    Box("top", (1.5, 1.0, 0.08), (0.0, 0.0, 0.96)),
    Box("leg_front_left", (0.1, 0.1, 0.92), (-0.70, 0.45, 0.46)),
    Box("leg_front_right", (0.1, 0.1, 0.92), (-0.70, -0.45, 0.46)),
    Box("leg_back_left", (0.1, 0.1, 0.92), (0.70, 0.45, 0.46)),
    Box("leg_back_right", (0.1, 0.1, 0.92), (0.70, -0.45, 0.46)),
)
BRICK_BOX = Box("brick", (0.20, 0.10, 0.08), (0.0, 0.0, 0.0))
# Start 1 mm above the table so the physics engine can settle each brick.
BRICK_ORIGINS = (
    (-0.35, 1.15, 1.041),
    (0.00, 1.15, 1.041),
    (0.35, 1.15, 1.041),
)
BRICK_YAWS = (-0.35, 0.25, 0.85)
BRICK_COLORS = (
    "0.55 0.55 0.53 1",
    "0.62 0.62 0.60 1",
    "0.68 0.68 0.66 1",
)
# Kept as the first brick's initial pose for callers that use the original single-brick API.
BRICK_ORIGIN = BRICK_ORIGINS[0]
PLACE_ORIGIN = (-0.20, 0.92, 1.04)
BRICK_MASS = 1.0
BRICK_HEIGHT = BRICK_BOX.size[2]
TABLETOP_Z = TABLE_BOXES[0].center[2] + TABLE_BOXES[0].size[2] / 2


def _vector(values):
    return " ".join(str(value) for value in values)


def _box_geometry(parent, box):
    geometry = ET.SubElement(parent, "geometry")
    ET.SubElement(ET.SubElement(geometry, "box"), "size").text = _vector(box.size)


def _box_link(model, boxes, color):
    link = ET.SubElement(model, "link", name="link")
    for box in boxes:
        for kind in ("collision", "visual"):
            part = ET.SubElement(link, kind, name=f"{box.name}_{kind}")
            ET.SubElement(part, "pose").text = f"{_vector(box.center)} 0 0 0"
            _box_geometry(part, box)
            if kind == "visual":
                material = ET.SubElement(part, "material")
                for tag in ("ambient", "diffuse"):
                    ET.SubElement(material, tag).text = color
            else:
                surface = ET.SubElement(part, "surface")
                friction = ET.SubElement(surface, "friction")
                ode = ET.SubElement(friction, "ode")
                ET.SubElement(ode, "mu").text = "1.0"
                ET.SubElement(ode, "mu2").text = "1.0"
    return link


def table_sdf():
    """Return a static table model; each collision box matches its visual."""
    return static_sdf(TABLE_NAME, TABLE_ORIGIN, TABLE_BOXES, "0.55 0.38 0.22 1")


def static_sdf(name, origin, boxes, color, yaw=0.0):
    sdf = ET.Element("sdf", version="1.7")
    model = ET.SubElement(sdf, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{_vector(origin)} 0 0 {yaw}"
    _box_link(model, boxes, color)
    return ET.tostring(sdf, encoding="unicode")


def brick_sdf(name=BRICK_NAME, origin=BRICK_ORIGIN, yaw=0.0, color=BRICK_COLORS[0],
              size=BRICK_BOX.size):
    """Return a dynamic brick with a box inertia and collision geometry."""
    sdf = ET.Element("sdf", version="1.7")
    model = ET.SubElement(sdf, "model", name=name)
    ET.SubElement(model, "pose").text = f"{_vector(origin)} 0 0 {yaw}"
    link = _box_link(model, (Box("brick", size, BRICK_BOX.center),), color)
    inertial = ET.SubElement(link, "inertial")
    mass = BRICK_MASS * prod(size) / prod(BRICK_BOX.size)
    ET.SubElement(inertial, "mass").text = str(mass)
    inertia = ET.SubElement(inertial, "inertia")
    x, y, z = size
    for tag, value in (
        ("ixx", mass * (y * y + z * z) / 12),
        ("iyy", mass * (x * x + z * z) / 12),
        ("izz", mass * (x * x + y * y) / 12),
        ("ixy", 0.0), ("ixz", 0.0), ("iyz", 0.0),
    ):
        ET.SubElement(inertia, tag).text = str(value)
    return ET.tostring(sdf, encoding="unicode")
