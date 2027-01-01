# SPDX-License-Identifier: Apache-2.0
"""Start SentinelX.

The stack itself is in stack.launch.py. A small keeper process runs it, so that the Command Center can load another
environment: it ends the stack and starts it again with the new warehouse. Ctrl+C ends everything.
"""
import json,sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess,OpaqueFunction
if not (Path(get_package_share_directory('sentinelx_bringup'))/'launch/stack.launch.py').exists():
    raise RuntimeError('SentinelX has new files that are not installed yet. Run scripts/build once, then launch again')
from sentinelx.session import arguments,declare

def start(ctx):
    values={k:ctx.launch_configurations[k] for k in arguments()}
    # The keeper needs up to 33 s to end a stack that does not react. By default launch would kill it after 10 s.
    return [ExecuteProcess(cmd=[sys.executable,'-u','-P','-m','sentinelx.session',json.dumps(values)],name='session',output='screen',sigterm_timeout='40',sigkill_timeout='10')]

def generate_launch_description():
    return LaunchDescription([*declare(),OpaqueFunction(function=start)])
