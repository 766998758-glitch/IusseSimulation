"""Check generated worlds without Gazebo; simulator execution remains separate."""
import json
import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'diffphys_sim'))
from diffphys_sim.scene import scene_description, write_world


class SceneTests(unittest.TestCase):
    def test_agent_count_targets_and_local_sensors(self):
        for count in (1, 2, 6):
            scene = scene_description(count, 'hover', 2.0, 60., 2., 0)
            with tempfile.TemporaryDirectory() as folder:
                path = write_world(scene, folder)
                tree = ET.parse(path)
                world = tree.getroot().find('world')
                vehicles = [m for m in world.findall('model') if m.attrib['name'].startswith('uav_')]
                self.assertEqual(len(vehicles), count)
                for model, agent in zip(vehicles, scene['agents']):
                    self.assertGreater(agent['direction'] * (agent['goal'][0]-agent['position'][0]), 0)
                    self.assertGreater(math.dist(agent['position'], agent['goal']), 7.)
                    sensor = model.find("link/sensor[@name='depth']")
                    self.assertIsNotNone(sensor)
                    self.assertEqual(sensor.findtext('camera/image/width'), '64')
                    self.assertEqual(sensor.findtext('camera/image/height'), '48')
                    self.assertLess(float(sensor.findtext('pose').split()[4]), 0.)
                    self.assertIsNotNone(model.find("link/sensor[@type='contact']"))
                json.loads((Path(folder)/'scene.json').read_text())

    def test_seed_is_reproducible_and_within_paper_cube(self):
        nominal = scene_description(6, 'policy', 2., 20., 2., 0)
        a = scene_description(6, 'policy', 2., 20., 2., 19)
        b = scene_description(6, 'policy', 2., 20., 2., 19)
        self.assertEqual(a, b)
        for base, perturbed in zip(nominal['agents'], a['agents']):
            for x, y in zip(base['position'], perturbed['position']):
                self.assertLessEqual(abs(x-y), 0.05)
            self.assertEqual(base['goal'], perturbed['goal'])


if __name__ == '__main__':
    unittest.main()
