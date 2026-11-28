import importlib.util
import math
import unittest
import xml.etree.ElementTree as ET

import xacro
from vacuum_gpio import GpioVacuumBackend


class GripperDescriptionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = ET.fromstring(
            xacro.process_file("/opt/kit/urdf/gofa_on_husky.urdf.xacro").toxml())
        platform = ET.SubElement(cls.robot, "link", name="platform_test_link")
        ET.SubElement(platform, "collision")
        cls.urdf = ET.tostring(cls.robot, encoding="unicode")
        spec = importlib.util.spec_from_file_location("moveit_launch", "/opt/kit/launch/moveit.launch.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        cls.srdf = ET.fromstring(module.semantic_description(cls.urdf, "test"))

    def test_cups_fit_on_brick_and_tcp_is_between_contact_surfaces(self):
        brick_length, brick_width = 0.20, 0.10
        positions = []
        for side in ("left", "right"):
            link = self.robot.find(f"./link[@name='arm_0_vacuum_{side}']")
            cylinder = link.find("./collision/geometry/cylinder")
            radius = float(cylinder.get("radius"))
            joint = self.robot.find(f"./joint[@name='arm_0_vacuum_{side}_mount']")
            x, y, z = (float(value) for value in joint.find("origin").get("xyz").split())
            contact = self.robot.find(f"./joint[@name='arm_0_vacuum_{side}_contact_joint']")
            contact_z = z + float(contact.find("origin").get("xyz").split()[2])
            self.assertLess(abs(x) + radius, brick_length / 2)
            self.assertLess(abs(y) + radius, brick_width / 2)
            self.assertAlmostEqual(contact_z, z + float(cylinder.get("length")) / 2)
            positions.append((x, y, contact_z))
        tcp = self.robot.find("./joint[@name='arm_0_vacuum_tcp_joint']/origin")
        self.assertEqual(tuple(float(v) for v in tcp.get("xyz").split()),
                         tuple((left + right) / 2 for left, right in zip(*positions)))
        self.assertAlmostEqual(math.dist(positions[0], positions[1]), 0.10)

    def test_tool_is_an_end_effector_without_disabled_platform_collisions(self):
        end_effector = self.srdf.find("./end_effector[@name='vacuum_gripper']")
        self.assertEqual(end_effector.get("parent_group"), "arm_0")
        group = self.srdf.find("./group[@name='vacuum_gripper']")
        self.assertEqual({element.get("name") for element in group.findall("link")},
                         {"arm_0_vacuum_body", "arm_0_vacuum_left", "arm_0_vacuum_right"})
        for pair in self.srdf.findall("disable_collisions"):
            links = {pair.get("link1"), pair.get("link2")}
            if any(link.startswith("arm_0_vacuum_") for link in links):
                self.assertTrue(all(link.startswith("arm_0_") for link in links), links)

    def test_gpio_placeholder_rejects_both_commands(self):
        backend = GpioVacuumBackend()
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                with self.assertRaisesRegex(NotImplementedError, "not configured"):
                    backend.set_vacuum(enabled)


if __name__ == "__main__":
    unittest.main()
