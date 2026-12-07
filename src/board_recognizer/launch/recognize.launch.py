from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    source = LaunchConfiguration('source')
    video_path = LaunchConfiguration('video_path')
    camera_info_url = LaunchConfiguration('camera_info_url')
    loop = LaunchConfiguration('loop')

    is_video = PythonExpression(["'", source, "' == 'video'"])
    is_live = PythonExpression(["'", source, "' == 'live'"])

    replay = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([FindPackageShare('camera_frame'), 'launch', 'source.launch.py'])
                                       ]),
        launch_arguments={
            'source': 'video',
            'video_path': video_path,
            'camera_info_url': camera_info_url,
            'loop': loop,
        }.items(),
        condition=IfCondition(is_video)
    )

    recognizer = Node(
        package='board_recognizer',
        executable='board_recognizer_node',
        name='recognizer_node',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='video', choices=['video', 'live']),
        DeclareLaunchArgument('video_path', default_value=''),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        DeclareLaunchArgument('loop', default_value='true', choices=['true', 'false']),

        LogInfo(condition=IfCondition(is_video), msg='live mode: waiting for /camera/front/capture'),
        replay,
        recognizer,
])