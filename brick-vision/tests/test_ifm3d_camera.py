import unittest

from brick_vision.ifm3d_camera import port_record, three_d_ports


class Port:
    def __init__(self, name, kind, pcic_port):
        self.port = name
        self.type = kind
        self.pcic_port = pcic_port


class O3R:
    def __init__(self, ports):
        self._ports = ports

    def ports(self):
        return self._ports


class IfmCameraTest(unittest.TestCase):
    def setUp(self):
        self.ports = [Port("port0", "3D", 50010), Port("port1", "2D", 50011),
                      Port("port2", "3D", 50012)]
        self.o3r = O3R(self.ports)

    def test_lists_all_3d_ports(self):
        self.assertEqual([port.port for port in three_d_ports(self.o3r)], ["port0", "port2"])

    def test_selects_one_physical_port(self):
        selected = three_d_ports(self.o3r, "port2")
        self.assertEqual(port_record(selected[0]),
                         {"port": "port2", "type": "3D", "pcic_port": 50012})

    def test_rejects_non_3d_port(self):
        with self.assertRaisesRegex(ValueError, "not a connected 3D port"):
            three_d_ports(self.o3r, "port1")


if __name__ == "__main__":
    unittest.main()
