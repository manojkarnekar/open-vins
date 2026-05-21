from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    container = ComposableNodeContainer(
        name='stereo_rectify_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='rectify_left',
                remappings=[
                    ('image', '/oakd/left_stereo/image_raw'),
                    ('camera_info', '/oakd/left_stereo/camera_info'),
                    ('image_rect', '/left_stereo/image_rect'),
                ],
            ),
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='rectify_right',
                remappings=[
                    ('image', '/oakd/right_stereo/image_raw'),
                    ('camera_info', '/oakd/right_stereo/camera_info'),
                    ('image_rect', '/right_stereo/image_rect'),
                ],
            ),
        ],
        output='screen',
    )

    return LaunchDescription([container])