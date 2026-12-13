"""Exercise evaluator decisions with message-shaped fixtures, without ROS runtime.

These checks do not validate DDS, Gazebo, collision sensors or timer scheduling.
"""
import ast
import math
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

source = Path(__file__).resolve().parents[1]/'src/diffphys_sim/scripts/evaluate.py'
tree = ast.parse(source.read_text(encoding='utf-8'))
cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Evaluator')
cls.bases = [ast.Name(id='object', ctx=ast.Load())]
module = ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[]))
scope = {'math': math, 'time': time, 'np': np}
exec(compile(module, str(source), 'exec'), scope)
Evaluator = scope['Evaluator']


def fixture(mode='policy'):
    e = Evaluator.__new__(Evaluator)
    e.scene = dict(mode=mode, start_time=5., duration=20., body_radius=.15,
                   gate_half_width=.45, gate_bottom=.6, gate_top=2.2, arrival_radius=1.2)
    e.agents = {'uav_0': dict(position=[-4., 0., 1.4], goal=[4., 0., 1.4], direction=1)}
    for name in ('positions', 'previous', 'crossed', 'arrivals', 'depth_stamp', 'odom_stamp',
                 'faults', 'contact_heartbeat', 'invalid_crossings', 'late_arrivals'):
        setattr(e, name, {})
    e.contacts = set()
    e.contact_sensor_events = set()
    e.hover_max_drift = {'uav_0': 0.}
    e.success_candidate = None
    e.done = False
    e.min_distance = math.inf
    e.now = 5.
    e.result = None
    e.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(e.now*1e9)))
    e.trace = NS(writerow=lambda row: None)
    e.trace_file = NS(flush=lambda: None)
    def finish(status, now):
        e.result = status
        e.done = True
    e.finish = finish
    return e


def odom(t, x, y=0., z=1.4):
    sec = int(t)
    return NS(header=NS(stamp=NS(sec=sec,nanosec=round((t-sec)*1e9))),
              pose=NS(pose=NS(position=NS(x=x,y=y,z=z),orientation=NS(x=0.,y=0.,z=0.,w=1.))),
              twist=NS(twist=NS(linear=NS(x=0.,y=0.,z=0.))))


def tick(e, t):
    e.now = t
    for channel in (e.odom_stamp, e.depth_stamp, e.contact_heartbeat):
        channel['uav_0'] = t
    e.tick()


class EvaluatorTests(unittest.TestCase):
    def test_valid_gate_then_arrival_and_contact_drain(self):
        e = fixture()
        for msg in (odom(6,-.2), odom(6.1,.2), odom(10,3.)):
            e.odom('uav_0', msg)
        tick(e, 10.)
        self.assertIsNone(e.result)
        tick(e, 10.21)
        self.assertEqual(e.result, 'success')

    def test_late_arrival_never_success(self):
        e = fixture()
        for msg in (odom(6,-.2), odom(6.1,.2), odom(25.1,3.)):
            e.odom('uav_0', msg)
        tick(e, 25.1)
        self.assertEqual(e.result, 'timeout')
        self.assertEqual(e.arrivals, {})
        self.assertIn('uav_0', e.late_arrivals)

    def test_around_wall_not_counted_as_gate(self):
        e = fixture()
        e.odom('uav_0', odom(6,-.2,y=7.))
        e.odom('uav_0', odom(6.1,.2,y=7.))
        tick(e, 6.1)
        self.assertEqual(e.result, 'invalid_gate_crossing')

    def test_contact_overrides_arrival(self):
        e = fixture()
        e.arrivals['uav_0'] = 10.
        e.contacts.add('uav_0')
        tick(e, 10.)
        self.assertEqual(e.result, 'collision')

    def test_nan_odometry_is_failure(self):
        e = fixture()
        e.odom('uav_0', odom(6, float('nan')))
        tick(e, 6.)
        self.assertEqual(e.result, 'infrastructure_failure')

    def test_contact_probe_does_not_pass_geometry_fallback(self):
        e = fixture('contact_probe')
        e.odom('uav_0', odom(6,-4.,z=.01))
        tick(e, 25.1)
        self.assertEqual(e.result, 'infrastructure_failure')
        self.assertFalse(e.contact_sensor_events)


if __name__ == '__main__':
    unittest.main()
