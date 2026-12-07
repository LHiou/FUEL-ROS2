from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def configure(context):
    config_file = LaunchConfiguration("config")
    config = yaml.safe_load(Path(config_file.perform(context)).read_text(encoding="utf-8"))
    node_parameters = []
    if "/**/exploration_node" in config:
        config = config["/**/exploration_node"]["ros__parameters"]
        node_parameters.append(config_file)
        odom_twist_in_body = config.get("fsm", {}).get("odom_twist_in_body")
    else:
        odom_twist_in_body = config["odom_twist_in_body"]

    vehicle = LaunchConfiguration("vehicle").perform(context).strip("/")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    topics = config["topics"]
    bounds = config["map"]
    limits = config["limits"]

    def topic(name):
        value = topics[name]
        return value if value.startswith("/") else f"/{vehicle}/{value}"

    map_args = {
        f"map_size_{axis}_": str(float(value)) for axis, value in zip("xyz", bounds["size"])
    }
    for corner in ("min", "max"):
        map_args.update(
            {
                f"box_{corner}_{axis}": str(float(value))
                for axis, value in zip("xyz", bounds[corner])
            }
        )

    planner_launch = PathJoinSubstitution(
        [FindPackageShare("exploration_manager"), "launch", "algorithm.launch.py"]
    )
    algorithm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(planner_launch),
        launch_arguments={
            **map_args,
            "odometry_topic": topic("odometry"),
            "sensor_pose_topic": topic("pose"),
            "depth_topic": "/pcl_render_node/depth",
            "cloud_topic": topic("cloud"),
            "cx": "321.04638671875",
            "cy": "243.44969177246094",
            "fx": "387.229248046875",
            "fy": "387.229248046875",
            "max_vel": str(float(limits["velocity"])),
            "max_acc": str(float(limits["acceleration"])),
        }.items(),
    )

    planner_parameters = [SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time"))]
    if odom_twist_in_body is not None:
        planner_parameters.append(SetParameter(name="fsm.odom_twist_in_body", value=odom_twist_in_body))

    init_x = LaunchConfiguration("init_x")
    init_y = LaunchConfiguration("init_y")
    init_z = LaunchConfiguration("init_z")
    odom_topic = topic("odometry")

    planning = ("bspline", "replan", "new")
    traj_server = Node(
        package="plan_manage",
        executable="traj_server",
        name="traj_server",
        output="screen",
        remappings=[
            ("/position_cmd", f"/{vehicle}/fuel/position_cmd"),
            ("/odom_world", odom_topic),
            *((f"planning/{name}", f"/{vehicle}/fuel/{name}") for name in planning),
        ],
        parameters=[
            {
                "traj_server.time_forward": 1.5,
                "traj_server.pub_traj_id": 4,
                "perception_utils.top_angle": 0.56125,
                "perception_utils.left_angle": 0.69222,
                "perception_utils.right_angle": 0.68901,
                "perception_utils.max_dist": 4.5,
                "perception_utils.vis_dist": 1.0,
            },
            *node_parameters,
            {
                "traj_server.init_x": init_x,
                "traj_server.init_y": init_y,
                "traj_server.init_z": init_z,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    waypoint_generator = Node(
        package="waypoint_generator",
        executable="waypoint_generator",
        name="waypoint_generator",
        namespace="/",
        output="screen",
        remappings=[
            ("~/odom", odom_topic),
            ("~/goal", "/move_base_simple/goal"),
            ("~/traj_start_trigger", "/traj_start_trigger"),
        ],
        parameters=[{"waypoint_type": "point"}, *node_parameters, {"use_sim_time": use_sim_time}],
    )

    nodes = [
        PushRosNamespace(vehicle),
        SetRemap(src="/planning_vis/frontier", dst=f"/{vehicle}/fuel/frontier"),
        *(SetRemap(src=f"/planning/{name}", dst=f"/{vehicle}/fuel/{name}") for name in planning),
        GroupAction([*planner_parameters, algorithm]),
        traj_server,
        waypoint_generator,
    ]

    # FUEL uses a world frame. This alias assumes the input and MAVROS local ENU origins coincide.
    if config["map_frame"] != "world":
        nodes.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                parameters=[{"use_sim_time": use_sim_time}],
                arguments=["--frame-id", config["map_frame"], "--child-frame-id", "world"],
            )
        )

    return [GroupAction(nodes)]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=EnvironmentVariable(
                    "FUEL_CONFIG",
                    default_value=PathJoinSubstitution(
                        [FindPackageShare("exploration_manager"), "config", "fuel.yaml"]
                    ),
                ),
            ),
            DeclareLaunchArgument("vehicle", default_value="uav1"),
            DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("init_x", default_value="0.0"),
            DeclareLaunchArgument("init_y", default_value="0.0"),
            DeclareLaunchArgument("init_z", default_value="1.0"),
            OpaqueFunction(function=configure),
        ]
    )
