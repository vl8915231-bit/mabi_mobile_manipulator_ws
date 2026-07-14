import os

import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    default_waypoint_config = os.path.join(
        get_package_share_directory("ocs2_mobile_manipulator_ros"),
        "config/mabi_ee_waypoints.yaml",
    )

    mabi_launch = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ocs2_mobile_manipulator_ros"),
                "launch/manipulator_mabi_mobile.launch.py",
            )
        ),
        launch_arguments={
            "rviz": launch.substitutions.LaunchConfiguration("rviz"),
            "debug": launch.substitutions.LaunchConfiguration("debug"),
        }.items(),
    )

    waypoint_publisher = launch_ros.actions.Node(
        package="ocs2_mobile_manipulator_ros",
        executable="mabi_ee_waypoint_publisher.py",
        name="mabi_ee_waypoint_publisher",
        output="screen",
        parameters=[
            launch.substitutions.LaunchConfiguration("waypoint_config"),
            {
                "publish_once": launch.substitutions.LaunchConfiguration("publish_once"),
                "loop": launch.substitutions.LaunchConfiguration("loop"),
                "sequential": launch.substitutions.LaunchConfiguration("sequential"),
                "reach_tolerance": launch.substitutions.LaunchConfiguration("reach_tolerance"),
                "waypoint_timeout": launch.substitutions.LaunchConfiguration("waypoint_timeout"),
                "refresh_active_target": launch.substitutions.LaunchConfiguration("refresh_active_target"),
                "active_target_refresh_period": launch.substitutions.LaunchConfiguration("active_target_refresh_period"),
                "stalled_input_norm": launch.substitutions.LaunchConfiguration("stalled_input_norm"),
                "stalled_duration": launch.substitutions.LaunchConfiguration("stalled_duration"),
                "stalled_reach_tolerance": launch.substitutions.LaunchConfiguration("stalled_reach_tolerance"),
                "status_log_period": launch.substitutions.LaunchConfiguration("status_log_period"),
                "max_segment_length": launch.substitutions.LaunchConfiguration("max_segment_length"),
                "split_first_from_current": launch.substitutions.LaunchConfiguration("split_first_from_current"),
                "show_expanded_waypoints": launch.substitutions.LaunchConfiguration("show_expanded_waypoints"),
                "seconds_per_segment": launch.substitutions.LaunchConfiguration("seconds_per_segment"),
            }
        ],
    )

    return launch.LaunchDescription(
        [
            launch.actions.DeclareLaunchArgument("rviz", default_value="true"),
            launch.actions.DeclareLaunchArgument("debug", default_value="false"),
            launch.actions.DeclareLaunchArgument("publish_once", default_value="true"),
            launch.actions.DeclareLaunchArgument("loop", default_value="false"),
            launch.actions.DeclareLaunchArgument("sequential", default_value="true"),
            launch.actions.DeclareLaunchArgument("reach_tolerance", default_value="0.18"),
            launch.actions.DeclareLaunchArgument("waypoint_timeout", default_value="20.0"),
            launch.actions.DeclareLaunchArgument("refresh_active_target", default_value="true"),
            launch.actions.DeclareLaunchArgument("active_target_refresh_period", default_value="1.0"),
            launch.actions.DeclareLaunchArgument("stalled_input_norm", default_value="0.03"),
            launch.actions.DeclareLaunchArgument("stalled_duration", default_value="4.0"),
            launch.actions.DeclareLaunchArgument("stalled_reach_tolerance", default_value="0.8"),
            launch.actions.DeclareLaunchArgument("status_log_period", default_value="2.0"),
            launch.actions.DeclareLaunchArgument("max_segment_length", default_value="1.5"),
            launch.actions.DeclareLaunchArgument("split_first_from_current", default_value="true"),
            launch.actions.DeclareLaunchArgument("show_expanded_waypoints", default_value="false"),
            launch.actions.DeclareLaunchArgument("seconds_per_segment", default_value="2.0"),
            launch.actions.DeclareLaunchArgument("waypoint_config", default_value=default_waypoint_config),
            mabi_launch,
            waypoint_publisher,
        ]
    )


if __name__ == "__main__":
    generate_launch_description()
