import math
import unittest
from xml.etree import ElementTree as ET

from layout import DEFAULT_LAYOUT, Layout
from paving_scene import PLAN_PREVIEW, models_for_layout, plan_preview_sdf


class PavingLayoutTest(unittest.TestCase):
    def setUp(self):
        self.layout = Layout()

    def test_complete_repeat_and_uniform_joint(self):
        layout = self.layout
        rectangles = [slot for slot in layout.slots.values() if slot.brick_type == "rectangle"]
        squares = [slot for slot in layout.slots.values() if slot.brick_type == "square"]
        self.assertTrue(rectangles and squares)
        self.assertEqual(2 * len(rectangles) + len(squares), layout.rows * layout.columns)
        self.assertAlmostEqual(layout.fitted["rectangle"][0], 2*layout.fitted["square"][0] + layout.joint)
        first = layout.slots["R00C01"].footprint()
        next_slot = layout.slots["R00C03"].footprint()
        self.assertAlmostEqual(next_slot[0][0] - first[1][0], layout.joint)
        brick = layout.slots["R23C01"]
        self.assertEqual(brick.yaw, math.pi / 2)
        self.assertAlmostEqual(brick.center[2], .04)

    def test_inventory_is_optional_and_demo_contains_actual_entities_only(self):
        fixtures = models_for_layout(self.layout)
        self.assertEqual({model.name for model in fixtures}, {"paving_bed", "paving_frame", "brick_pallet"})
        models = models_for_layout(self.layout, DEFAULT_LAYOUT.with_name("brick_demo.yaml"))
        self.assertEqual(len({model.name for model in models}), len(models))
        self.assertEqual(sum(model.dynamic for model in models), 4)
        vertical = next(model for model in models if model.name == "placed_R23C01")
        sdf = ET.fromstring(vertical.sdf())
        self.assertEqual(sdf.findtext("model/static"), "true")
        self.assertAlmostEqual(float(sdf.findtext("model/pose").split()[-1]), math.pi / 2)
        stock = [model for model in models if model.dynamic]
        self.assertAlmostEqual(max(model.origin[2] for model in stock)
                               - min(model.origin[2] for model in stock), self.layout.height)

    def test_fischgraet_phase_and_diagonal_repeat(self):
        slots = self.layout.slots
        horizontal = slots["R02C01"]
        vertical = slots["R02C04"]
        self.assertEqual((horizontal.brick_type, horizontal.yaw), ("rectangle", 0.0))
        self.assertEqual((vertical.brick_type, vertical.yaw), ("rectangle", math.pi / 2))
        for anchor, repeated_id, dx, dy in (
            (horizontal, "R03C02", 1, 1),
            (vertical, "R03C05", 1, 1),
            (vertical, "R04C02", -2, 2),
        ):
            repeated = slots[repeated_id]
            self.assertEqual((repeated.brick_type, repeated.yaw), (anchor.brick_type, anchor.yaw))
            self.assertAlmostEqual(repeated.center[0] - anchor.center[0], dx * self.layout.pitch)
            self.assertAlmostEqual(repeated.center[1] - anchor.center[1], dy * self.layout.pitch)

    def test_photo_corner_and_pallet_registration(self):
        layout = self.layout
        vertical = layout.slots["R23C01"]
        square = layout.slots["R24C02"]
        horizontal = layout.slots["R24C03"]
        self.assertEqual((vertical.yaw, square.brick_type, horizontal.yaw),
                         (math.pi / 2, "square", 0.0))
        self.assertAlmostEqual(vertical.footprint()[2][1], square.footprint()[2][1])
        self.assertAlmostEqual(horizontal.footprint()[2][1], square.footprint()[2][1])
        pallet_x, pallet_y = layout.pallet_center
        self.assertLess(pallet_x, layout.width / 2)
        rail_clearance = -layout.rail_width - (pallet_y + layout.pallet_size[1] / 2)
        self.assertAlmostEqual(rail_clearance, .02)

    def test_plan_preview_is_visual_only_and_excluded_from_wrist_camera(self):
        sdf = ET.fromstring(plan_preview_sdf(self.layout))
        model = sdf.find("model")
        self.assertEqual(model.get("name"), PLAN_PREVIEW)
        self.assertEqual(model.findtext("static"), "true")
        self.assertEqual(model.findall(".//collision"), [])
        visuals = model.findall("link/visual")
        self.assertEqual({node.get("name") for node in visuals}, self.layout.slots.keys())
        camera_file = DEFAULT_LAYOUT.parents[1] / "urdf" / "gofa_on_husky.urdf.xacro"
        mask = int(ET.parse(camera_file).findtext(".//sensor/camera/visibility_mask"))
        for visual in visuals:
            self.assertEqual(int(visual.findtext("visibility_flags")) & mask, 0)
            self.assertEqual(visual.findtext("cast_shadows"), "false")

    def test_default_scenario_fills_the_pallet_in_three_layers(self):
        layout = self.layout
        models = models_for_layout(layout, DEFAULT_LAYOUT.with_name("brick_full_pallet.yaml"))
        stock = [model for model in models if model.dynamic]
        self.assertEqual(len(stock), 147)
        self.assertFalse(any(model.name.startswith("placed_") for model in models))
        layers = {}
        for model in stock:
            layers.setdefault(round(model.origin[2], 6), set()).add(model.origin[:2])
        self.assertEqual(len(layers), 3)
        self.assertEqual(len(next(iter(layers.values()))), 49)
        self.assertTrue(all(positions == next(iter(layers.values())) for positions in layers.values()))


if __name__ == "__main__":
    unittest.main()
