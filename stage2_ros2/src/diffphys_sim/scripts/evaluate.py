#!/usr/bin/env python3
"""Observer-only team evaluator. No state is sent back to policies."""
import csv
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from rclpy.qos import qos_profile_sensor_data


class Evaluator(Node):
    def __init__(self):
        super().__init__('team_evaluator')
        self.declare_parameter('scene_file','')
        self.declare_parameter('run_dir','/tmp/diffphys')
        self.root=Path(self.get_parameter('run_dir').value)
        self.scene=json.loads(Path(self.get_parameter('scene_file').value).read_text())
        self.agents={a['id']:a for a in self.scene['agents']}
        self.positions={}; self.previous={}; self.crossed={}; self.arrivals={}
        self.depth_stamp={}; self.odom_stamp={}; self.contacts=set(); self.faults={}
        self.contact_heartbeat={}; self.invalid_crossings={}; self.late_arrivals={}
        self.contact_sensor_events=set()
        self.actuator_health={}; self.success_candidate=None
        self.hover_max_drift={name:0.0 for name in self.agents}
        self.last_clock_value=-1.0; self.last_clock_wall=time.monotonic()
        self.min_distance=math.inf; self.done=False; self.wall_start=time.monotonic()
        self.trace_file=open(self.root/'trace.csv','w',newline=''); self.trace=csv.writer(self.trace_file)
        self.trace.writerow(['t','id','x','y','z','vx_body','vy_body','vz_body','qx','qy','qz','qw','crossed','arrived'])
        self.actuator_file=open(self.root/'actuator.jsonl','w')
        for name in self.agents:
            self.create_subscription(Odometry,f'/{name}/odom',lambda m,n=name:self.odom(n,m),100)
            self.create_subscription(Bool,f'/{name}/contact',lambda m,n=name:self.contact(n,m),10)
            self.create_subscription(String,f'/{name}/fault',lambda m,n=name:self.fault(n,m),10)
            self.create_subscription(String,f'/{name}/actuator_status',lambda m,n=name:self.actuator(n,m),100)
            self.create_subscription(Image,f'/{name}/depth/image',lambda m,n=name:self.depth(n,m),qos_profile_sensor_data)
        self.create_timer(0.05,self.tick)
        self.wall_clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0,self.wall_watchdog,clock=self.wall_clock)

    def depth(self,name,msg):
        self.depth_stamp[name]=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if self.scene['mode']=='contact_probe': return
        if msg.encoding != '32FC1' or msg.width != 64 or msg.height != 48:
            self.faults[name]='depth_format'
            return
        try:
            pixels=np.ndarray((48,64),dtype='>f4' if msg.is_bigendian else '<f4',
                              buffer=bytes(msg.data),strides=(msg.step,4))
        except (ValueError,TypeError):
            self.faults[name]='invalid_depth_buffer'; return
        if np.isnan(pixels).any() or np.any(pixels<=0) or np.isneginf(pixels).any():
            self.faults[name]='invalid_depth_pixels'

    def contact(self,name,msg):
        self.contact_heartbeat[name]=self.get_clock().now().nanoseconds*1e-9
        if msg.data:
            self.contacts.add(name); self.contact_sensor_events.add(name)

    def fault(self,name,msg):
        self.faults.setdefault(name,msg.data)

    def actuator(self,name,msg):
        try:
            event=json.loads(msg.data); event['id']=name
            self.actuator_file.write(json.dumps(event)+'\n'); self.actuator_file.flush()
            self.actuator_health.setdefault(name,{}).update(event)
        except (ValueError,TypeError):
            self.faults.setdefault(name,'invalid_actuator_status')

    def odom(self,name,msg):
        p=msg.pose.pose.position; current=(p.x,p.y,p.z)
        v=msg.twist.twist.linear; q=msg.pose.pose.orientation
        values=(*current,v.x,v.y,v.z,q.x,q.y,q.z,q.w)
        qnorm=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if not all(math.isfinite(x) for x in values) or abs(qnorm-1)>0.01:
            self.faults[name]='nonfinite_or_invalid_odom'; return
        t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.odom_stamp[name]=t; self.positions[name]=current
        if t >= self.scene['start_time']:
            self.hover_max_drift[name]=max(self.hover_max_drift[name],math.dist(current,self.agents[name]['position']))
        if t < self.scene['start_time']:
            self.previous[name]=current; return
        old=self.previous.get(name,current); self.previous[name]=current
        a=self.agents[name]; direction=a['direction']; r=self.scene['body_radius']
        # Crossing event at the center plane; opening eroded by the body radius.
        if direction*old[0] < 0 <= direction*current[0] and name not in self.crossed:
            ratio=-old[0]/(current[0]-old[0])
            y=old[1]+ratio*(current[1]-old[1]); z=old[2]+ratio*(current[2]-old[2])
            if abs(y) <= self.scene['gate_half_width']-r and self.scene['gate_bottom']+r <= z <= self.scene['gate_top']-r:
                self.crossed[name]=t
            else:
                self.invalid_crossings[name]=t
        dist=math.dist(current,a['goal'])
        if name in self.crossed and dist <= self.scene['arrival_radius']:
            if t<=self.scene['start_time']+self.scene['duration']:
                self.arrivals.setdefault(name,t)
            else:
                self.late_arrivals.setdefault(name,t)
        # contact_probe must pass via the actual contact sensor, not this geometry fallback.
        if p.z < r-0.01 and self.scene['mode']!='contact_probe': self.contacts.add(name)
        self.trace.writerow([t,name,*current,v.x,v.y,v.z,q.x,q.y,q.z,q.w,name in self.crossed,name in self.arrivals])
        self.trace_file.flush()

    def tick(self):
        if self.done: return
        now=self.get_clock().now().nanoseconds*1e-9
        if now > self.scene['start_time']+0.5:
            for name in self.agents:
                if now-self.odom_stamp.get(name,-10)>0.25: self.faults.setdefault(name,'missing_odom')
                if self.scene['mode']!='contact_probe' and now-self.depth_stamp.get(name,-10)>0.25:
                    self.faults.setdefault(name,'missing_depth')
                if now-self.contact_heartbeat.get(name,-10)>0.25: self.faults.setdefault(name,'missing_contact_channel')
        positions=list(self.positions.values())
        for i in range(len(positions)):
            for j in range(i):
                self.min_distance=min(self.min_distance,math.dist(positions[i],positions[j]))
        if self.faults:
            self.finish('infrastructure_failure',now)
        elif self.contacts:
            self.finish('collision',now)
        elif self.invalid_crossings:
            self.finish('invalid_gate_crossing',now)
        elif self.scene['mode']=='policy' and len(self.arrivals)==len(self.agents):
            # Conservative contact-message drain interval. It is reported explicitly.
            if self.success_candidate is None: self.success_candidate=now
            if now-self.success_candidate >= 0.2: self.finish('success',now)
        elif now >= self.scene['start_time']+self.scene['duration']:
            if self.scene['mode']=='hover':
                stable=all(v<=0.15 for v in self.hover_max_drift.values())
                self.finish('hover_complete' if stable else 'hover_unstable',now)
            elif self.scene['mode']=='probe':
                self.finish('probe_complete',now)
            elif self.scene['mode']=='contact_probe':
                self.faults['world']='contact_sensor_not_verified'
                self.finish('infrastructure_failure',now)
            else:
                self.finish('timeout',now)

    def wall_watchdog(self):
        if self.done: return
        now=self.get_clock().now().nanoseconds*1e-9
        if now > self.last_clock_value+1e-6:
            self.last_clock_value=now; self.last_clock_wall=time.monotonic()
        if time.monotonic()-self.last_clock_wall > 45:
            self.faults['world']='clock_missing_or_stalled_wall_45s'
            self.finish('infrastructure_failure',now)

    def finish(self,status,now):
        self.done=True
        result=dict(status=status,mode=self.scene['mode'],simulation_time=now,
                    start_time=self.scene['start_time'],crossed=self.crossed,arrivals=self.arrivals,
                    contacts=sorted(self.contacts),faults=self.faults,
                    contact_sensor_events=sorted(self.contact_sensor_events),
                    invalid_crossings=self.invalid_crossings,late_arrivals=self.late_arrivals,
                    actuator_health=self.actuator_health,contact_drain_seconds=0.2,
                    hover_max_drift=self.hover_max_drift,
                    min_center_distance=None if not math.isfinite(self.min_distance) else self.min_distance,
                    min_distance_sampling='asynchronous 60Hz odometry, not continuous-time minimum',
                    scene=self.scene,wall_elapsed=time.monotonic()-self.wall_start,
                    qualification='design-prototype; streamed-delayed timing; unvalidated rigid-body gains')
        (self.root/'result.json').write_text(json.dumps(result,indent=2))
        self.get_logger().info(f'RESULT {status}: {self.root / "result.json"}; stop launch with Ctrl+C')


def main():
    rclpy.init(); node=Evaluator()
    try: rclpy.spin(node)
    except KeyboardInterrupt:
        if not node.done: node.finish('interrupted',node.get_clock().now().nanoseconds*1e-9)
    finally: node.trace_file.close(); node.actuator_file.close(); node.destroy_node(); rclpy.shutdown()


if __name__=='__main__': main()
