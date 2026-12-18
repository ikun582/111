from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 参数文件的安装后路径，避免依赖当前终端所在目录
    params_file = os.path.join(
        get_package_share_directory('armor_perception'),
        'config',
        'params.yaml'
    )

    return LaunchDescription([
        Node(
            package='armor_perception',
            executable='armor_node',
            name='armor_node',
            output='screen',
            parameters=[params_file],
        ),
    ])
