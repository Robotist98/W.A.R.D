from pathlib import Path
import struct
import unittest
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


class DescriptionTest(unittest.TestCase):
    def test_installed_assembly(self):
        root = Path(get_package_share_directory('ward_description'))
        robot = ET.parse(root / 'urdf/ward.urdf')
        self.assertIsNotNone(robot.find("link[@name='base_link']"))
        meshes = robot.findall('.//visual/geometry/mesh')
        self.assertEqual(len(meshes), 9)
        for mesh in meshes:
            self.assertEqual(mesh.get('scale'), '0.001 0.001 0.001')
            uri = mesh.get('filename')
            prefix = 'package://ward_description/'
            self.assertTrue(uri.startswith(prefix))
            path = root / uri[len(prefix):]
            with path.open('rb') as stream:
                stream.seek(80)
                triangles, = struct.unpack('<I', stream.read(4))
            self.assertGreater(triangles, 0)
            self.assertEqual(path.stat().st_size, 84 + triangles * 50)
