import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    cap_width = LaunchConfiguration('cap_width', default=1280)
    cap_height = LaunchConfiguration('cap_height', default=720)
    framerate = LaunchConfiguration('framerate', default=30)
    width = LaunchConfiguration('width', default=1280)
    height = LaunchConfiguration('height', default=720)
    flip_method = LaunchConfiguration('flip_method', default=2)
    frame_id = LaunchConfiguration('frame_id', default='camera')

    declare_cap_width = launch.actions.DeclareLaunchArgument(
        'cap_width',
        default_value=cap_width,
        description='Width of the captured image'
    )

    declare_cap_height = launch.actions.DeclareLaunchArgument(
        'cap_height',
        default_value=cap_height,
        description='Height of the captured image'
    )
    
    declare_cap_fps = launch.actions.DeclareLaunchArgument(
        'framerate',
        default_value=framerate,
        description='Framerate of the captured image'
    )

    declare_width = launch.actions.DeclareLaunchArgument(
        'width',
        default_value=width,
        description='Width of the output image'
    )

    declare_height = launch.actions.DeclareLaunchArgument(
        'height',
        default_value=height,
        description='Height of the output image'
    )

    declare_flip_method = launch.actions.DeclareLaunchArgument(
        'flip_method',
        default_value=flip_method,
        description='Flip method of the output image'
    )

    declare_frame_id = launch.actions.DeclareLaunchArgument(
        'frame_id',
        default_value=frame_id,
        description='Frame id of the output image'
    )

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
                    name="jetson_camera",
                    parameters=[{'cap_width': cap_width,
                                 'cap_height': cap_height,
                                 'framerate': framerate,
                                 'width': width,
                                 'height': height,
                                 'flip_method': flip_method,
                                 'frame_id': frame_id}],                    
                 )
            ],
            #prefix='xterm -e gdb -ex run --args',
            output='screen',
    )

    ld = launch.LaunchDescription()
    ld.add_action(declare_cap_width)
    ld.add_action(declare_cap_height)
    ld.add_action(declare_cap_fps)
    ld.add_action(declare_width)
    ld.add_action(declare_height)
    ld.add_action(declare_flip_method)
    ld.add_action(declare_frame_id)
    ld.add_action(container)


    return ld
