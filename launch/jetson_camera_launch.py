import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    """Generate launch description with multiple components."""
    container = ComposableNodeContainer(
            package='rclcpp_components',
            name='jetson_camera_container',
            namespace='/jetson_camera',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='jetson_camera',
                    plugin='jetson_camera::JetsonCameraNode',
                    name="jetson_camera"
                 )
            ],
            #prefix='xterm -e gdb -ex run --args',
            output='screen',
    )

    return launch.LaunchDescription([container])
