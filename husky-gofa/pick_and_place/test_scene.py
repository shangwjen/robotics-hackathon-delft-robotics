import unittest
import xml.etree.ElementTree as ET

import scene


class SceneGeometryTest(unittest.TestCase):
    def test_visual_and_collision_geometry_match(self):
        for sdf, boxes in (
            (scene.table_sdf(), scene.TABLE_BOXES),
            (scene.brick_sdf(), (scene.BRICK_BOX,)),
        ):
            link = ET.fromstring(sdf).find("./model/link")
            for box in boxes:
                visual = link.find(f"visual[@name='{box.name}_visual']")
                collision = link.find(f"collision[@name='{box.name}_collision']")
                self.assertEqual(visual.findtext("pose"), collision.findtext("pose"))
                self.assertEqual(
                    visual.findtext("geometry/box/size"),
                    collision.findtext("geometry/box/size"),
                )

    def test_brick_starts_above_table_and_fits_on_top(self):
        top = scene.TABLE_BOXES[0]
        top_height = scene.TABLE_ORIGIN[2] + top.center[2] + top.size[2] / 2
        brick_bottom = scene.BRICK_ORIGIN[2] - scene.BRICK_BOX.size[2] / 2
        self.assertAlmostEqual(brick_bottom - top_height, 0.001)
        for axis in (0, 1):
            offset = abs(scene.BRICK_ORIGIN[axis] - scene.TABLE_ORIGIN[axis])
            self.assertLessEqual(offset + scene.BRICK_BOX.size[axis] / 2, top.size[axis] / 2)

    def test_dynamic_brick_has_valid_box_inertia(self):
        model = ET.fromstring(scene.brick_sdf()).find("model")
        self.assertIsNone(model.find("static"))
        inertial = model.find("./link/inertial")
        self.assertGreater(float(inertial.findtext("mass")), 0)
        for axis in ("ixx", "iyy", "izz"):
            self.assertGreater(float(inertial.findtext(f"inertia/{axis}")), 0)


if __name__ == "__main__":
    unittest.main()
