"""Headless benchmark spawn, independent fixed-map localization and navigation."""
import json
import runpy
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, TimerAction, Shutdown
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    base = Path(__file__).resolve().parents[1]
    episode = Path('/episode')
    req = json.loads((episode/'request.json').read_bytes())
    root = Path(share('bme_ros2_navigation'))/'launch'
    nav2 = Path(share('nav2_bringup'))/'launch'
    world = "/opt/benchmark_ws/simulation/worlds/{0}/{0}.world".format(req['scene'])
    runpy.run_path(str(root/'world.launch.py'))['generate_launch_description']()
    spawn = runpy.run_path(str(root/'spawn_robot.launch.py'))['generate_launch_description']()
    original, = [a for a in spawn.entities if isinstance(a, IncludeLaunchDescription)]

    def include(src, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(src)),
                                        launch_arguments=args.items())

    def started(event, context):
        if event.process_name.split('-')[0]=='gazebo':
            with (episode/'seed.json').open('x') as out:
                json.dump(dict(argv=event.cmd, episode=req['episode_id']),out)

    def stopped(event, context):
        if event.process_name.split('-')[0]=='gazebo' and not (episode/'closing.json').exists():
            (episode/'early_gazebo_exit').write_text(str(event.returncode))
            return [Shutdown(reason='unexpected simulator exit')]

    gz = include(Path(share('ros_gz_sim'))/'launch/gz_sim.launch.py',
                 gz_args=f"{world} -s -r -v -v1 --seed {req['seed']}",on_exit_shutdown='false')
    common = dict(use_sim_time='true',autostart='true',use_composition='False')
    localization = include(nav2/'localization_launch.py',**common,
                           params_file=str(episode/'amcl.yaml'),map=str(base/'maps'/req['map_file']))
    navigation = include(nav2/'navigation_launch.py',**common,
                         params_file=str(base/'config/navigation.yaml'))
    return LaunchDescription([
        RegisterEventHandler(OnProcessStart(on_start=started)),
        RegisterEventHandler(OnProcessExit(on_exit=stopped)),
        *(gz if a is original else a for a in spawn.entities),
        TimerAction(period=5.,actions=[localization,navigation])])
