"""Settings of config/nav2/nav2.yaml that have to fit the robot and the other parts. No ROS."""
import math
import unittest

import yaml

from jetauto_panel.drive import approach as ap
from jetauto_panel.navigation import nav_relay
from jetauto_panel.paths import CONFIG_DIR

CONFIG = yaml.safe_load((CONFIG_DIR / 'nav2' / 'nav2.yaml').read_text())
MPPI = CONFIG['controller_server']['ros__parameters']['FollowPath']
COSTMAPS = {name: CONFIG[name][name]['ros__parameters'] for name in ('local_costmap', 'global_costmap')}


class Costmaps(unittest.TestCase):
    def test_the_lidar_is_not_dropped_for_its_height(self):
        # Nav2's default is 0: every point of the lidar is dropped, the robot drives blind
        for name, costmap in COSTMAPS.items():
            layer = costmap['obstacle_layer']
            for source in layer['observation_sources'].split():
                self.assertGreater(layer[source].get('max_obstacle_height', 0.0), 0.2, name)
                self.assertEqual(layer[source]['topic'], '/scan_nav', 'without the own arm')

    def test_planned_on_the_cleaned_map(self):
        self.assertEqual(COSTMAPS['global_costmap']['static_layer']['map_topic'], '/map_drive')

    def test_body_and_range_around_obstacles(self):
        f, h = ap.FOOTPRINT['front'], ap.FOOTPRINT['half_width']
        for name, costmap in COSTMAPS.items():
            corners = yaml.safe_load(costmap['footprint'])
            self.assertEqual(sorted(corners), sorted([[x, y] for x in (f, -f) for y in (h, -h)]), name)
            radius = costmap['inflation_layer']['inflation_radius']
            self.assertGreaterEqual(radius, math.hypot(f, h), 'at least the corner of the body')
            self.assertLess(radius, 0.3, 'more and it does not get through narrow places')


class Speeds(unittest.TestCase):
    def test_backwards_as_the_relay_allows(self):
        self.assertEqual(MPPI['vx_min'], -nav_relay.BACKWARDS)

    def test_local_costmap_reaches_as_far_as_it_looks_ahead(self):
        ahead = MPPI['time_steps'] * MPPI['model_dt'] * MPPI['vx_max']
        self.assertLess(ahead, COSTMAPS['local_costmap']['width'] / 2 - ap.FOOTPRINT['front'])


if __name__ == '__main__':
    unittest.main()
