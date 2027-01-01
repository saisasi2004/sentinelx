# SPDX-License-Identifier: Apache-2.0
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,DeclareLaunchArgument,OpaqueFunction,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from sentinelx.common import SHARE,get_package_share_directory
from sentinelx.maps import revision

def start(ctx):
    mode=ctx.launch_configurations['mode']
    config=str(SHARE/'config/nav.yaml')
    actions=[]
    def server(package,exe,name=None,extra=None):
        actions.append(Node(package=package,executable=exe,name=name or exe,parameters=[config,{'use_sim_time':True,**(extra or {})}],remappings=[('cmd_vel','/sentinel/cmd_vel/nav2'),('goal_pose','/sentinel/unchecked_goal')],output='screen'))
    def lifecycle(group,nodes):
        server('nav2_lifecycle_manager','lifecycle_manager','manage_'+group,dict(autostart=True,node_names=nodes,bond_timeout=8.0))
        # Servers that have not discovered the manager yet drop its first response. Mission restarts the group if it still happens.
        actions.append(TimerAction(period=1.5,actions=[actions.pop()]))
    navigation=ctx.launch_configurations['part']=='navigation'
    if navigation:pass
    elif mode=='mapping':
        actions.append(Node(package='sentinelx_bringup',executable='mapping_scan',parameters=[{'use_sim_time':True}],output='screen'))
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(get_package_share_directory('slam_toolbox')+'/launch/online_async_launch.py'),launch_arguments={'slam_params_file':str(SHARE/'config/slam.yaml'),'use_sim_time':'true'}.items()))
    elif mode=='nav2':
        server('nav2_map_server','map_server',extra={'yaml_filename':str(revision(ctx.launch_configurations['revision']))})
        server('nav2_amcl','amcl')
        lifecycle('localization',['map_server','amcl'])
    else:raise ValueError('Invalid pipeline')
    if not navigation:return actions
    servers={'controller_server':'controller','planner_server':'planner','behavior_server':'behaviors','bt_navigator':'bt_navigator'}
    # Replan only when the path is blocked or the goal changes. A new path every second would
    # reset the controller's latch and make it dither at the edge of the goal tolerance.
    tree=get_package_share_directory('nav2_bt_navigator')+'/behavior_trees/navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml'
    for name,package in servers.items():server('nav2_'+package,name,extra=dict(default_nav_to_pose_bt_xml=tree) if name=='bt_navigator' else None)
    lifecycle('navigation',list(servers))
    return actions
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode',default_value='mapping'),DeclareLaunchArgument('revision',default_value=''),DeclareLaunchArgument('part',default_value='navigation',choices=['map','navigation']),OpaqueFunction(function=start)])
