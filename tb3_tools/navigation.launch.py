"""Nav2 with explicit localization-before-activation startup; never sends a goal."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,ExecuteProcess,Shutdown,DeclareLaunchArgument,RegisterEventHandler,LogInfo
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
def nav2_process_exited(event, context):
    executable=Path(event.cmd[0]).name if event.cmd else ''
    if executable.startswith('component_container'):
        reason=f'Nav2 container exited ({event.returncode}); navigation unavailable; inspect nav2.log'
        return [LogInfo(msg=reason),Shutdown(reason=reason)]
    return None

def generate_launch_description():
    home=Path.home();bringup=Path(get_package_share_directory('nav2_bringup'))/'launch/bringup_launch.py'
    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=nav2_process_exited)),
        DeclareLaunchArgument('params_file',default_value=str(home/'tb3_tools/nav2_open_house.yaml')),
        DeclareLaunchArgument('use_composition',default_value='False'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup)),launch_arguments={
            'map':str(home/'maps/open_house_manual.yaml'),
            'params_file':LaunchConfiguration('params_file'),
            'use_sim_time':'False','slam':'False','use_localization':'True',
            'use_composition':LaunchConfiguration('use_composition'),'autostart':'False','use_respawn':'False',
        }.items()),
        ExecuteProcess(cmd=[sys.executable,str(home/'tb3_tools/nav2_startup.py')],
                       output='screen',on_exit=Shutdown(reason='Navigation startup coordinator exited')),
    ])
