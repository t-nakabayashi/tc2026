# -*- coding: utf-8 -*-
"""すれ違い検知ノードの単体起動.

走行系とは独立に起動・停止できる。機上 PC と開発 PC で同じ設定を使う（使える CLI を
起動時に選ぶ）。記録の再生で確認する場合は `require_section:=false` で区間判定を無効に
する。判定はセンサの時刻で行うため `use_sim_time` は不要である。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    params_file = PathJoinSubstitution(
        [FindPackageShare('passing_robot_detector'), 'params', 'default.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params_file),
        DeclareLaunchArgument('require_section', default_value='true'),
        DeclareLaunchArgument('show_window', default_value='true'),
        DeclareLaunchArgument('audio_enabled', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='passing_robot_detector',
            executable='passing_robot_detector',
            name='passing_robot_detector',
            parameters=[LaunchConfiguration('params_file'), {
                'require_section': ParameterValue(LaunchConfiguration('require_section'),
                                                  value_type=bool),
                'show_window': ParameterValue(LaunchConfiguration('show_window'),
                                              value_type=bool),
                'audio_enabled': ParameterValue(LaunchConfiguration('audio_enabled'),
                                                value_type=bool),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool),
            }],
            output='screen',
        ),
    ])
