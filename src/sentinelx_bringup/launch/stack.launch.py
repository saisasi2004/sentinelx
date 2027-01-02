# SPDX-License-Identifier: Apache-2.0
"""One simulator with one warehouse and the robot software. sentinelx.launch.py starts this and can start it again."""
import os,json,yaml
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess,LogInfo,OpaqueFunction,SetEnvironmentVariable,TimerAction
from launch_ros.actions import Node
from sentinelx.common import SHARE
from sentinelx.world import generate,overview
from sentinelx.control import Graph
from sentinelx.maps import valid_id
from sentinelx.session import arguments,catalogue,declare,survey

def launch(ctx):
    a=ctx.launch_configurations
    assets=SHARE/'resources'
    config=Path(a['config']).expanduser().resolve()
    place=a['environment'];own=config!=Path(arguments()['config']).resolve()
    if place!='west':
        if own:raise ValueError('Give environment or config, not both')
        config=catalogue()[place].resolve()
    f=yaml.safe_load(config.read_text()) if own else survey(place)
    spawn=[float(a[key]) for key in ('x','y','yaw')]
    if not Graph(f).clear(spawn,spawn) or abs(spawn[2])>3.15 or spawn[0]<-.8:raise ValueError('Invalid spawn pose')
    root=Path(a['data_dir']).expanduser().resolve()
    root.mkdir(parents=True,exist_ok=True)
    mode=a['navigation_mode']
    rev=a['revision']
    if a['map']:
        path=Path(a['map']).expanduser().resolve()
        if path.name!='map.yaml' or path.parent.parent not in [(root/'maps').resolve(),(assets/'maps').resolve()]:raise ValueError('Use a registered revision path')
        rev=path.parent.name
    # The packaged map shows West 01. Without a map of its own, another warehouse is explored first and then checked.
    if place!='west' and rev=='west':rev=''
    explore=a['explore']=='true' or (place!='west' and mode=='nav2' and not rev)
    if explore or mode=='nav2' and not rev:mode='mapping'
    if mode=='nav2':valid_id(rev)
    if mode=='mapping' and spawn!=[0,0,0]:raise ValueError('Map survey anchor is [0,0,0]')
    if a['world']!='west':
        world=Path(a['world']).expanduser().resolve(strict=True)
    else:
        world=root/'session.sdf'
        world.write_text(generate(f,assets,spawn))
    env=dict(SX_CONFIG=str(config),SX_SPAWN=json.dumps(spawn),SX_DATA=str(root),SX_MODE=mode,SX_REV=rev if mode=='nav2' else '',SX_SEED=a['seed'],SX_SCENARIO=a['scenario'],SX_FRONTIER=a['frontier'],SX_PORT=a['port'],SX_ENVIRONMENT='custom' if own else place,SX_EXPLORE=str(explore).lower(),SX_LOCATE=a['locate'],SX_GYRO=a['gyro'],GZ_SIM_RESOURCE_PATH=str(assets)+':'+os.getenv('GZ_SIM_RESOURCE_PATH',''))
    actions=[SetEnvironmentVariable(k,v) for k,v in env.items()]
    def node(exe,package='sentinelx_bringup',**params):
        return Node(package=package,executable=exe,parameters=[dict(use_sim_time=True,**params)],output='screen')
    actions.extend([ExecuteProcess(cmd=['gz','sim','-r','-s','--headless-rendering','--seed',a['seed'],str(world)],output='screen'),
        node('parameter_bridge','ros_gz_bridge',config_file=str(SHARE/'config/bridge.yaml')),
        node('robot_state_publisher','robot_state_publisher',robot_description=(assets/'waffle.urdf').read_text()),
        node('clock'),node('odometry'),node('drive_watchdog'),node('safety'),node('evaluation'),node('vision'),
        TimerAction(period=2.,actions=[node('mission')])])
    # The windows are separate programs: closing one does not stop the simulation or the robot.
    windows=[k for k in ('gazebo','rviz') if a[k]=='true']
    if windows and not os.getenv('DISPLAY'):
        actions.append(LogInfo(msg='No display found, so these windows stay closed: '+', '.join(windows)));windows=[]
    qt={'QT_QPA_PLATFORM':'xcb'}  # both renderers need X11, which Wayland desktops provide through XWayland
    if 'gazebo' in windows:
        layout=root/'gazebo.config';layout.write_text(overview(f,(SHARE/'config/gazebo.config').read_text()))
        actions.append(TimerAction(period=3.,actions=[ExecuteProcess(cmd=['gz','sim','-g','--gui-config',str(layout)],additional_env=qt,output='log')]))
    if 'rviz' in windows:actions.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(SHARE/'config/inspection.rviz')],parameters=[{'use_sim_time':True}],additional_env=qt,output='log'))
    if a['web']=='true':actions.append(node('web'))
    return actions

def generate_launch_description():
    return LaunchDescription([*declare(),OpaqueFunction(function=launch)])
