import json
import hashlib
import os
from datetime import datetime
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix
from diffphys_sim.scene import scene_description, write_world


def setup(context):
    get=lambda name: LaunchConfiguration(name).perform(context)
    agents=int(get('agents')); mode=get('mode'); checkpoint=get('checkpoint')
    if mode not in ('hover','policy','probe','contact_probe'): raise ValueError('Unknown mode')
    if mode in ('probe','contact_probe') and agents!=1: raise ValueError('probe requires agents=1')
    if mode=='policy' and not Path(checkpoint).is_file():
        raise ValueError('Policy mode requires an existing checkpoint file')
    root=Path(os.path.expanduser(get('run_dir')))
    if root.exists() and any(root.iterdir()): raise ValueError(f'run_dir must be empty: {root}')
    scene=scene_description(agents,mode,float(get('speed')),float(get('duration')),float(get('start_time')),int(get('seed')))
    scene['checkpoint']=str(Path(checkpoint).resolve()) if checkpoint else None
    scene['checkpoint_sha256']=hashlib.sha256(Path(checkpoint).read_bytes()).hexdigest() if checkpoint else None
    world=write_world(scene,root)
    prefix=get_package_prefix('diffphys_sim')
    plugin_path=os.path.join(prefix,'lib')+os.pathsep+os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH','')
    actions=[SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH',plugin_path)]
    # Explicit one-way bridges; policies never subscribe to another agent's odometry.
    bridges=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock']
    remaps=[]
    for a in scene['agents']:
        name=a['id']
        bridges += [f'/{name}/depth/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
                    f'/{name}/depth/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo']
        remaps.append((f'/{name}/depth/depth_image',f'/{name}/depth/image'))
    actions += [Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=bridges,
                     remappings=remaps,output='screen')]
    for a in scene['agents']:
        if mode=='probe':
            actions.append(Node(package='diffphys_sim',executable='axis_probe.py',namespace=a['id'],output='screen',
                parameters=[{'use_sim_time':True,'start_time':scene['start_time'],'axis':get('probe_axis')}]))
        if mode=='policy':
            actions.append(Node(package='diffphys_sim',executable='policy_node.py',namespace=a['id'],output='screen',
                parameters=[{'use_sim_time':True,'checkpoint':str(Path(checkpoint).resolve()),'goal':a['goal'],
                             'speed':scene['speed'],'start_time':scene['start_time'],'agent_id':a['id'],'run_dir':str(root)}]))
    actions.append(Node(package='diffphys_sim',executable='evaluate.py',output='screen',
        parameters=[{'use_sim_time':True,'scene_file':str(root/'scene.json'),'run_dir':str(root)}]))
    cmd=['ign','gazebo','-r','-v','3']
    if get('gui').lower()!='true': cmd.append('-s')
    cmd.append(str(world))
    actions.append(ExecuteProcess(cmd=cmd,output='screen'))
    return actions


def generate_launch_description():
    defaults=dict(agents='1',mode='hover',checkpoint='',gui='true',duration='60',speed='2.0',seed='0',probe_axis='x',start_time='5.0',
                  run_dir=str(Path.home()/'diffphys_runs'/datetime.now().strftime('%Y%m%d_%H%M%S')))
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=setup)])
