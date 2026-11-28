"""Gazebo entities for the fixed workcell and optional simulation inventory."""

from dataclasses import dataclass
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

from layout import BED_NAME, PALLET_NAME, Slot
from scene import Box, brick_sdf, static_sdf


PLAN_PREVIEW = "paving_plan_preview"
# The wrist camera excludes this rendering bit in gofa_on_husky.urdf.xacro.
PLAN_VISIBILITY = 1 << 8


def plan_preview_sdf(layout):
    """Create thin visual tiles above the paving with no physics geometry."""
    sdf = ET.Element("sdf", version="1.7")
    model = ET.SubElement(sdf, "model", name=PLAN_PREVIEW)
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="plan")
    for slot in layout.slots.values():
        x, y, _ = slot.center
        visual = ET.SubElement(link, "visual", name=slot.id)
        ET.SubElement(visual, "pose").text = f"{x} {y} {layout.height + .004} 0 0 {slot.yaw}"
        ET.SubElement(visual, "visibility_flags").text = str(PLAN_VISIBILITY)
        ET.SubElement(visual, "cast_shadows").text = "false"
        geometry = ET.SubElement(visual, "geometry")
        ET.SubElement(ET.SubElement(geometry, "box"), "size").text = (
            f"{slot.size[0] * .96} {slot.size[1] * .96} .002")
        material = ET.SubElement(visual, "material")
        for tag in ("ambient", "diffuse"):
            ET.SubElement(material, tag).text = "0.25 0.68 0.84 1"
    return ET.tostring(sdf, encoding="unicode")


@dataclass(frozen=True)
class Model:
    name: str
    origin: tuple
    boxes: tuple
    color: str
    yaw: float = 0.0
    dynamic: bool = False

    def sdf(self):
        if self.dynamic:
            return brick_sdf(self.name, self.origin, self.yaw, self.color, self.boxes[0].size)
        return static_sdf(self.name, self.origin, self.boxes, self.color, self.yaw)


def pallet_grid(layout, grid):
    """Center a stack of repeated rows on the usable pallet deck."""
    layers, rows, columns = grid["layers"], grid["rows"], grid["columns"]
    gap = grid["gap_m"]
    if (type(layers) is not int or not 1 <= layers <= layout.pallet_layers
            or type(rows) is not int or rows < 1 or not columns
            or any(kind not in layout.nominal for kind in columns)
            or not math.isfinite(gap) or gap < 0):
        raise ValueError("invalid pallet grid specification")
    sizes = [layout.nominal[kind] for kind in columns]
    row_depth = max(size[1] for size in sizes)
    width = sum(size[0] for size in sizes) + (len(columns) - 1) * gap
    depth = rows * row_depth + (rows - 1) * gap
    if width > layout.pallet_size[0] or depth > layout.pallet_size[1]:
        raise ValueError("the loaded pallet grid exceeds the deck")
    x, y = layout.pallet_center
    edge_x = x - width / 2
    first_y = y - (depth - row_depth) / 2
    centers = []
    for kind, size in zip(columns, sizes):
        centers.append((kind, edge_x + size[0] / 2))
        edge_x += size[0] + gap
    return [
        {"brick_type": kind, "xy_m": (cx, first_y + row * (row_depth + gap)), "layer": layer}
        for layer in range(layers) for row in range(rows) for kind, cx in centers
    ]


def models_for_layout(layout, scenario_path=None):
    width, depth = layout.width, layout.depth
    bed = layout.origin[2]
    rail, top = layout.rail_width, layout.rail_top
    px, py = layout.pallet_center
    pw, pd = layout.pallet_size
    deck = layout.pallet_top + bed
    models = [
        Model(BED_NAME, layout.origin,
              (Box("bedding", (width, depth, bed), (width/2, depth/2, -bed/2)),),
              "0.16 0.16 0.16 1"),
        Model("paving_frame", layout.origin, (
            Box("left", (rail, depth, top), (-rail/2, depth/2, top/2-bed)),
            Box("right", (rail, depth, top), (width+rail/2, depth/2, top/2-bed)),
            Box("near", (width+2*rail, rail, top), (width/2, -rail/2, top/2-bed)),
            Box("far", (width+2*rail, rail, top), (width/2, depth+rail/2, top/2-bed)),
        ), "0.43 0.24 0.59 1"),
        Model(PALLET_NAME, layout.to_world((px, py, -bed)), (
            Box("deck", (pw, pd, deck/4), (0.0, 0.0, 7*deck/8)),
            *(Box(f"runner_{i}", (pw/9, pd, 3*deck/4), (x, 0.0, 3*deck/8))
              for i, x in enumerate((-pw/3, 0.0, pw/3))),
        ), "0.48 0.30 0.17 1"),
    ]
    if scenario_path is None:
        return models
    data = yaml.safe_load(Path(scenario_path).read_text(encoding="utf-8")) or {}
    placed = data.get("placed_slots", [])
    if len(set(placed)) != len(placed) or set(placed) - layout.slots.keys():
        raise ValueError("placed_slots contains duplicate or unknown target IDs")
    for id in placed:
        slot = layout.slots[id]
        models.append(Model(f"placed_{id}", layout.to_world(slot.center),
                            (Box("paver", slot.size, (0.0, 0.0, 0.0)),),
                            "0.64 0.64 0.62 1", slot.yaw))

    initial_inventory = data.get("pallet_bricks", [])
    if "pallet_grid" in data:
        if initial_inventory:
            raise ValueError("choose either pallet_bricks or pallet_grid")
        initial_inventory = pallet_grid(layout, data["pallet_grid"])
    stock = []
    for index, brick in enumerate(initial_inventory):
        kind = brick["brick_type"]
        xy = tuple(brick["xy_m"])
        degrees = brick.get("yaw_deg", 0)
        level = brick.get("layer", 0)
        if (degrees % 90 or not isinstance(level, int)
                or not 0 <= level < layout.pallet_layers or kind not in layout.nominal):
            raise ValueError(f"invalid pallet brick {index}")
        z = layout.pallet_top + (level + 0.5) * layout.height
        slot = Slot(f"pallet_brick_{index}", kind, (*xy, z), layout.nominal[kind],
                    math.radians(degrees % 180))
        if not all(layout.pallet_contains(x, y) for x, y in slot.footprint()):
            raise ValueError(f"pallet brick {index} extends beyond the deck")
        stock.append((level, slot))

    for level, slot in sorted(stock, key=lambda item: item[0]):
        x0, y0 = slot.footprint()[0]
        x1, y1 = slot.footprint()[2]
        supported = level == 0
        for other_level, other in stock:
            if other == slot:
                continue
            ox0, oy0 = other.footprint()[0]
            ox1, oy1 = other.footprint()[2]
            if (level == other_level and min(x1, ox1) - max(x0, ox0) > 1e-9
                    and min(y1, oy1) - max(y0, oy0) > 1e-9):
                raise ValueError(f"overlapping pallet brick {slot.id}")
            if other_level == level - 1 and ox0 <= x0 <= x1 <= ox1 and oy0 <= y0 <= y1 <= oy1:
                supported = True
        if not supported:
            raise ValueError(f"unsupported pallet brick {slot.id}")
        models.append(Model(slot.id, layout.to_world(slot.center),
                            (Box("brick", slot.size, (0.0, 0.0, 0.0)),),
                            "0.61 0.61 0.59 1", slot.yaw, dynamic=True))
    return models
