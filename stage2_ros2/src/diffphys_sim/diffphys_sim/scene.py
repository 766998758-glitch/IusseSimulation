"""Generate a small fully local Fortress world; no Fuel downloads."""
import json
import math
from pathlib import Path


def scene_description(agents, mode, speed, duration, start_time, seed):
    import random
    rng = random.Random(seed)
    if agents not in (1, 2, 6):
        raise ValueError('agents must be 1, 2 or 6')
    entries = []
    for i in range(agents):
        side = -1 if i < (agents+1)//2 else 1
        y = [-1.5, 0, 1.5][i % 3] if agents == 6 else 0.0
        p = [side*4.0, y, 1.4]
        if mode == 'contact_probe': p[2]=0.5
        goal = [-side*4.0, y, 1.4]
        # Seed 0 is exact debug layout; seed >=1 perturbs within a 0.1 m cube.
        if seed:
            p = [v+rng.uniform(-0.05,0.05) for v in p]
        entries.append(dict(id=f'uav_{i}',position=p,goal=goal,yaw=0 if side<0 else math.pi,direction=-side))
    return dict(agents=entries,mode=mode,speed=speed,duration=duration,start_time=start_time,
                seed=seed,gate_half_width=0.45,gate_bottom=0.6,gate_top=2.2,
                body_radius=0.15,arrival_radius=1.2,time_mode='streamed-delayed',
                real_time_factor_target=0.2,physics_step=1/240,
                camera=dict(width=64,height=48,horizontal_fov=2*math.atan(.82),
                            body_offset=[.16,0,0],pitch=-math.radians(10),near=.05,far=24),
                actuator=dict(mass=.25,inertia_diagonal=[.0015,.0015,.0025],
                              attitude_kp=.12,rate_kd=.025,torque_limit=.12,
                              acceleration_limit=15,hover_kp=3.0,hover_kd=2.5),
                departures_from_training=['camera forward offset 0.16m','spherical visual/collision shape',
                  'independent rigid-body PD attitude dynamics','fixed 15Hz streamed-delayed timing',
                  'initial hold-position controller and fault hold-position intervention'])


def box(name, x,y,z, sx,sy,sz):
    return f'''<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose>
      <link name="link"><collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      <material><diffuse>0.6 0.65 0.7 1</diffuse></material></visual></link></model>'''


def write_world(scene, directory):
    directory = Path(directory); directory.mkdir(parents=True,exist_ok=True)
    parts = ['''<?xml version="1.0"?><sdf version="1.8"><world name="diffphys">
    <gravity>0 0 -9.80665</gravity>
    <physics name="physics" type="ignored"><max_step_size>0.004166666666666667</max_step_size><real_time_factor>0.2</real_time_factor></physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="ignition-gazebo-contact-system" name="ignition::gazebo::systems::Contact"/>
    <light name="sun" type="directional"><pose>0 0 8 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.2 0 -1</direction><cast_shadows>false</cast_shadows></light>''']
    parts += [box('floor',0,0,-0.05,20,12,0.1),
              box('wall_left',0,-3.225,2,0.12,5.55,4),box('wall_right',0,3.225,2,0.12,5.55,4),
              box('gate_lower',0,0,0.3,0.12,0.9,0.6),box('gate_upper',0,0,3.1,0.12,0.9,1.8)]
    for a in scene['agents']:
        name=a['id']; x,y,z=a['position']; gx,gy,gz=a['goal']; yaw=a['yaw']
        parts.append(f'''<model name="{name}"><pose>{x} {y} {z} 0 0 {yaw}</pose>
        <link name="base_link"><inertial><mass>0.25</mass><inertia><ixx>0.0015</ixx><iyy>0.0015</iyy><izz>0.0025</izz></inertia></inertial>
        <collision name="body_collision"><geometry><sphere><radius>0.15</radius></sphere></geometry></collision>
        <visual name="body_visual"><geometry><sphere><radius>0.15</radius></sphere></geometry><material><diffuse>0.15 0.3 0.8 1</diffuse></material></visual>
        <sensor name="contact" type="contact"><always_on>true</always_on><update_rate>240</update_rate><topic>/{name}/contacts_raw</topic><contact><collision>body_collision</collision></contact></sensor>
        <sensor name="depth" type="rgbd_camera"><pose>0.16 0 0 0 -0.1745329252 0</pose><always_on>true</always_on><update_rate>15</update_rate><topic>/{name}/depth</topic>
          <camera><horizontal_fov>1.3736352995</horizontal_fov><image><width>64</width><height>48</height><format>R8G8B8</format></image><clip><near>0.05</near><far>24</far></clip></camera>
        </sensor></link>
        <plugin filename="libdiffphys_actuator.so" name="diffphys::Actuator"><namespace>{name}</namespace><mode>{scene['mode']}</mode><mass>0.25</mass><start_time>{scene['start_time']}</start_time><goal_x>{gx}</goal_x><goal_y>{gy}</goal_y><goal_z>{gz}</goal_z></plugin></model>''')
    parts.append('</world></sdf>')
    world=directory/'world.sdf'; world.write_text('\n'.join(parts))
    (directory/'scene.json').write_text(json.dumps(scene,indent=2))
    return world
