#!/usr/bin/env python3
"""Single-agent actuator probe; no model or navigation. Fresh launch per axis."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import AccelStamped


class Probe(Node):
    def __init__(self):
        super().__init__('axis_probe')
        self.declare_parameter('start_time',2.0); self.declare_parameter('axis','x')
        self.axis=self.get_parameter('axis').value
        if self.axis not in ('x','y','z'): raise ValueError('axis must be x,y,z')
        self.start=self.get_parameter('start_time').value
        self.pub=self.create_publisher(AccelStamped,'command',20)
        self.create_timer(1/15,self.tick)

    def tick(self):
        now=self.get_clock().now().nanoseconds*1e-9
        if now<self.start: return
        due=now+0.10; elapsed=due-self.start
        # 2s baseline, +0.5 for 1s, -0.5 for 1s, then zero. Inspect measured response.
        value=0.5 if 2<=elapsed<3 else (-0.5 if 3<=elapsed<4 else 0.0)
        msg=AccelStamped(); ns=round(due*1e9)
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(ns,10**9)
        msg.header.frame_id='world'; setattr(msg.accel.linear,self.axis,value)
        self.pub.publish(msg)


def main():
    rclpy.init(); node=Probe()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()


if __name__=='__main__': main()
