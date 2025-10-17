import os
import threading
import asyncio

from launch import LaunchDescription, events
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def _setup_shutdown_service(context, *args, **kwargs):

    launch_loop = asyncio.get_event_loop()

    import rclpy
    from rclpy.node import Node as RclpyNode
    from rclpy.executors import SingleThreadedExecutor
    from std_srvs.srv import Trigger

    rclpy.init()
    srv_node = RclpyNode('shutdown_service_node')

    def on_shutdown(request, response):

        launch_loop.call_soon_threadsafe(
            lambda: launch_loop.create_task(context.emit_event(events.Shutdown()))
        )
        response.success = True
        response.message = 'Launch shutdown triggered'
        return response

    srv_node.create_service(Trigger, '/shutdown_launch', on_shutdown)

    executor = SingleThreadedExecutor()
    executor.add_node(srv_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()


def generate_launch_description():
    pkg_share = get_package_share_directory('egm_control_node')

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='1',
        description='1=SIM only, 2=REAL only'
    )
    ports_arg = DeclareLaunchArgument(
        'ports_config_file',
        default_value=os.path.join(pkg_share,'config','ports_config.xml'),
        description='XML with port numbers'
    )
    net_arg = DeclareLaunchArgument(
        'network_config_file',
        default_value=os.path.join(pkg_share,'config','config.xml'),
        description='XML with host IP'
    )

    egm_node = Node(
        package='egm_control_node',
        executable='egm_control',
        name='dual_egm_control',
        output='screen',
        parameters=[
            {'mode': LaunchConfiguration('mode')},
            {'ports_config_file': LaunchConfiguration('ports_config_file')},
            {'network_config_file': LaunchConfiguration('network_config_file')},
        ]
    )
    sine_node = Node(
        package='egm_control_node',
        executable='seno',
        name='sine_trajectory_node',
        output='screen'
    )

    shutdown_service = OpaqueFunction(function=_setup_shutdown_service)

    return LaunchDescription([
        mode_arg,
        ports_arg,
        net_arg,
        egm_node,
        sine_node,
        shutdown_service,
    ])
