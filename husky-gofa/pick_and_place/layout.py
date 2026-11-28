"""Load the paving plan and expand the Fischgrät repeat into target footprints."""

from dataclasses import dataclass
import math
from pathlib import Path

import yaml


DEFAULT_LAYOUT = Path(__file__).resolve().parents[1] / "config" / "brick_layout.yaml"
BED_NAME = "paving_bed"
PALLET_NAME = "brick_pallet"


@dataclass(frozen=True)
class Slot:
    id: str
    brick_type: str
    center: tuple
    size: tuple
    yaw: float

    def footprint(self, scale=1.0):
        x, y, _ = self.center
        dx, dy = self.size[0] * scale / 2, self.size[1] * scale / 2
        if self.yaw:
            dx, dy = dy, dx
        return [(x - dx, y - dy), (x + dx, y - dy),
                (x + dx, y + dy), (x - dx, y + dy)]


class Layout:
    def __init__(self, path=DEFAULT_LAYOUT):
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        self.revision = data["revision"]
        self.frame_id = data["frame_id"]
        self.origin = tuple(data["gazebo_origin_m"])
        self.columns, self.rows = data["columns"], data["rows"]
        self.herringbone_phase = data.get("herringbone_phase", 0)
        self.joint = data["joint_m"]
        self.rail_width = data["rail_width_m"]
        self.rail_top = data["rail_top_m"]
        self.nominal = {name: tuple(size) for name, size in data["brick_types"].items()}
        self.pallet_center = tuple(data["pallet"]["center_xy_m"])
        self.pallet_size = tuple(data["pallet"]["size_xy_m"])
        self.pallet_top = data["pallet"]["deck_height_m"] - self.origin[2]
        self.pallet_layers = data["pallet"]["survey_layers"]
        length, width, self.height = self.nominal["rectangle"]
        if (self.columns < 4 or self.rows < 4 or self.columns % 2 or self.rows % 2
                or type(self.herringbone_phase) is not int or not 0 <= self.herringbone_phase < 4
                or not 0.00030 <= self.joint <= 0.00040
                or self.nominal["square"] != (width, width, self.height)
                or not math.isclose(length, 2 * width) or width <= 0 or self.height <= 0
                or not 0 < self.origin[2] < self.rail_top or self.rail_width <= 0
                or min(self.pallet_size) <= 0 or self.pallet_top + self.origin[2] <= 0
                or self.pallet_layers < 1):
            raise ValueError("invalid paving dimensions, phase, joint, or pallet configuration")
        # A modular repeat needs long = 2*short + joint. Distribute the nominal
        # mismatch across both dimensions instead of silently varying the joints.
        self.pitch = (length + width + 2 * self.joint) / 3
        short, long = self.pitch - self.joint, 2 * self.pitch - self.joint
        self.fitted = {"rectangle": (long, short, self.height),
                       "square": (short, short, self.height)}
        self.width = self.columns * self.pitch - self.joint
        self.depth = self.rows * self.pitch - self.joint
        self.slots = self._slots()

    def _slots(self):
        slots = {}
        covered = set()

        def add(x, y, dx, dy):
            cells = {(i, j) for i in range(x, x + dx) for j in range(y, y + dy)}
            if covered & cells:
                raise ValueError("overlapping paving footprints")
            covered.update(cells)
            kind = "square" if dx == dy else "rectangle"
            slot_id = f"R{y:02}C{x:02}"
            center = ((x + dx / 2) * self.pitch - self.joint / 2,
                      (y + dy / 2) * self.pitch - self.joint / 2, self.height / 2)
            slots[slot_id] = Slot(slot_id, kind, center, self.fitted[kind],
                                  math.pi / 2 if dy > dx else 0.0)

        for y in range(0, self.rows, 2):
            add(0, y, 1, 2)
            add(self.columns - 1, y, 1, 2)
        for x in range(1, self.columns - 1, 2):
            add(x, 0, 2, 1)
            add(x, self.rows - 1, 2, 1)
        interior_width, interior_depth = self.columns - 2, self.rows - 2
        # The BS M013a sample has a horizontal anchor at (0, 0) and a vertical
        # anchor at (3, 0), in 10 cm modules. Both phases repeat along (+1, +1)
        # and (-2, +2). Clip only at the straight border to produce square infill.
        for y in range(-1, interior_depth):
            for x in range(-1, interior_width):
                phase = (x - y - self.herringbone_phase) % 4
                if phase not in (0, 3):
                    continue
                x0, y0 = max(0, x), max(0, y)
                x1 = min(interior_width, x + (2 if phase == 0 else 1))
                y1 = min(interior_depth, y + (2 if phase == 3 else 1))
                if x1 > x0 and y1 > y0:
                    add(x0 + 1, y0 + 1, x1 - x0, y1 - y0)
        if len(covered) != self.columns * self.rows:
            raise ValueError("paving pattern has uncovered cells")
        return slots

    def to_world(self, point):
        return tuple(value + origin for value, origin in zip(point, self.origin))

    def pallet_contains(self, x, y):
        return all(abs(value - center) <= size / 2 for value, center, size in
                   zip((x, y), self.pallet_center, self.pallet_size))
