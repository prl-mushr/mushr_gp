from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from nav2_common.launch import RewrittenYaml
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    car_name = LaunchConfiguration("car_name")
    path_topic = LaunchConfiguration("path_topic")
    start_topic = LaunchConfiguration("start_topic")
    goal_topic = LaunchConfiguration("goal_topic")
    map_topic = LaunchConfiguration("map_topic")
    config_path = LaunchConfiguration("config_path")
    lattice_filepath = LaunchConfiguration("lattice_filepath")
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_base_frame = LaunchConfiguration("robot_base_frame")
    planner_start_delay = LaunchConfiguration("planner_start_delay")
    configured_params = RewrittenYaml(
        source_file=config_path,
        root_key=car_name,
        param_rewrites={
            "use_sim_time": use_sim_time,
            "robot_base_frame": robot_base_frame,
            "map_topic": map_topic,
            "lattice_filepath": lattice_filepath,
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument("car_name", default_value="car"),
        DeclareLaunchArgument("path_topic", default_value="/global_planner/path"),
        DeclareLaunchArgument("start_topic", default_value="/car/particle_filter/inferred_pose"),
        DeclareLaunchArgument("goal_topic", default_value="/move_base_simple/goal"),
        DeclareLaunchArgument("map_topic", default_value="/map"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("robot_base_frame", default_value=[car_name, "/base_footprint"]),
        DeclareLaunchArgument("planner_start_delay", default_value="2.0"),
        DeclareLaunchArgument(
            "config_path",
            default_value=PathJoinSubstitution(
                [FindPackageShare("mushr_gp"), "config", "config.yaml"]
            ),
        ),
        DeclareLaunchArgument(
            "lattice_filepath",
            default_value=PathJoinSubstitution(
                [FindPackageShare("mushr_gp"), "mprim", "mushr.json"]
            ),
        ),
        PushRosNamespace(car_name),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[configured_params],
        ),
        TimerAction(
            period=planner_start_delay,
            actions=[
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_planner",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time,
                            "autostart": True,
                            "node_names": ["planner_server"],
                        }
                    ],
                )
            ],
        ),
        Node(
            package="mushr_gp",
            executable="planner_node",
            name="global_planner",
            output="screen",
            parameters=[
                configured_params,
                {
                    "use_sim_time": use_sim_time,
                    "path_topic": path_topic,
                    "start_topic": start_topic,
                    "goal_topic": goal_topic,
                },
            ],
        ),
    ])
