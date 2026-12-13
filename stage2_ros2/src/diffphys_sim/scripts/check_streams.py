#!/usr/bin/env python3
"""Check sensor data without loading torch or a checkpoint (wall-clock timeout)."""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry


def main():
    rclpy.init(); node=Node('check_streams')
    node.declare_parameter('agent','uav_0')
    name=node.get_parameter('agent').value
    result={'depth':False,'odom':False}; stamps=[]
    def depth(msg):
        if msg.encoding!='32FC1' or (msg.height,msg.width)!=(48,64):
            node.get_logger().error(f'Unexpected image {msg.encoding} {msg.width}x{msg.height}'); return
        try:
            pixels=np.ndarray((48,64),dtype='>f4' if msg.is_bigendian else '<f4',buffer=bytes(msg.data),strides=(msg.step,4))
        except (ValueError,TypeError):
            node.get_logger().error('Invalid depth buffer'); result['depth']=False; return
        finite=pixels[np.isfinite(pixels)]
        result['depth']=len(finite)>0 and not np.isnan(pixels).any() and np.all(pixels>0)
        stamps.append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
        if len(stamps)==1:
            node.get_logger().info(f'depth: {msg.encoding} {msg.width}x{msg.height}; finite min/max={finite.min() if len(finite) else None}/{finite.max() if len(finite) else None}')
    def odom(msg):
        p=msg.pose.pose.position; v=msg.twist.twist.linear; q=msg.pose.pose.orientation
        finite=np.isfinite([p.x,p.y,p.z,v.x,v.y,v.z,q.x,q.y,q.z,q.w]).all()
        qnorm=np.linalg.norm([q.x,q.y,q.z,q.w])
        result['odom']=bool(finite and abs(qnorm-1)<0.01 and msg.header.frame_id=='world' and msg.child_frame_id==f'{name}/base_link')
    node.create_subscription(Image,f'/{name}/depth/image',depth,qos_profile_sensor_data)
    node.create_subscription(Odometry,f'/{name}/odom',odom,10)
    deadline=time.monotonic()+45
    while time.monotonic()<deadline and (not all(result.values()) or len(stamps)<5):
        rclpy.spin_once(node,timeout_sec=0.2)
    passed=all(result.values()) and len(stamps)>=5 and all(b>a for a,b in zip(stamps,stamps[1:]))
    print('STREAM CHECK PASSED' if passed else f'STREAM CHECK FAILED {result}')
    if len(stamps)>1: print('mean depth interval (simulation seconds):',float(np.diff(stamps).mean()))
    node.destroy_node(); rclpy.shutdown()
    raise SystemExit(0 if passed else 1)


if __name__=='__main__': main()
