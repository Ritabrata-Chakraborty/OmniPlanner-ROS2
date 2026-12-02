"""UAV run: Gazebo world + rmf_owl, gbplanner stack, path follower, measurement nodes and RViz.

Composes the port's launches; every value arrives as a launch argument from scripts/run_demo.py,
which reads config.py. The topic wiring matches gbplanner/launch/uav_gz_*.launch.py.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ROBOT = "rmf_owl"
REQUIRED_ARGS = (
    ("config_folder", "Per-run copy of the upstream config set (gbplanner/config/uav/gz/<set>)."),
    ("world", "Absolute path of the world SDF."),
    ("resource_path", "GZ_SIM_RESOURCE_PATH entries for model:// lookups."),
    ("x", "Spawn x [m]."),
    ("y", "Spawn y [m]."),
    ("z", "Spawn z [m]."),
    ("yaw", "Spawn yaw [rad]."),
    ("controller_config", "Path follower parameter YAML."),
    ("follower", "Path tracker parameters 'name=value,...'; empty = the port's follower."),
    ("cam_pitch", "true to simulate the actuated camera joint (active_cam_inspection)."),
    ("camera", "true to simulate and bridge rmf_owl's front RGB and depth cameras."),
    ("rviz", "true to start RViz with this package's rviz/uav.rviz."),
    ("lidar_fov", "LiDAR sector for the map 'horizontal,vertical' [rad]; empty = the full cloud."),
    ("bev_extent", "BEV extent 'xmin,ymin,xmax,ymax' [m]; empty = no BEV node."),
    ("bev_resolution", "BEV cell size [m]."),
    ("bev_z_band", "BEV height band 'zmin,zmax' [m]."),
    ("color_z_max", "Coloured BEV: highest point height [m] that adds colour to a cell."),
    ("color_sync", "Max LiDAR/image time difference [s] for colourisation and detection."),
    ("floor_z", "World floor height [m] used by the box detector."),
    ("box_min_support", "LiDAR points needed to accept a box detection."),
    ("box_match_dist", "Same-colour detections closer than this [m] are one box."),
    ("box_size", "Box edge length prior [m] used to correct one-sided views."),
    ("detector_debug_dir", "Directory for detector mask overlays; empty = none."),
)


def bev_node(context) -> list:
    """Return the BEV node when the map has an extent; its numbers come from config.py."""
    extent = LaunchConfiguration("bev_extent").perform(context)

    if not extent:
        return []

    band = LaunchConfiguration("bev_z_band").perform(context)
    config_folder = LaunchConfiguration("config_folder").perform(context)
    return [Node(
        package="omniplanner_cmu",
        executable="bev_map_node.py",
        name="bev_map",
        output="screen",
        parameters=[
            f"{config_folder}/voxblox_sim_config.yaml",
            {
                "extent_m": [float(v) for v in extent.split(",")],
                "resolution_m": float(LaunchConfiguration("bev_resolution").perform(context)),
                "z_band_m": [float(v) for v in band.split(",")],
                "color_z_max_m": float(LaunchConfiguration("color_z_max").perform(context)),
                "odometry_topic": f"/{ROBOT}/odometry",
                "use_sim_time": True,
            },
        ],
    )]


def lidar_nodes(context) -> list:
    """Crop node (if a sector is set), planner stack and RViz on the cloud they should use."""
    fov = LaunchConfiguration("lidar_fov").perform(context)
    topic = "/omniplanner_cmu/lidar_cropped" if fov else f"/{ROBOT}/lidar/points"
    arg = LaunchConfiguration
    core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("gbplanner"), "launch", "gbplanner.launch.py"])
        ),
        launch_arguments={
            "config_folder": arg("config_folder"),
            "odometry_topic": f"/{ROBOT}/odometry",
            "pointcloud_topic": topic,
            "command_trajectory_topic": f"{ROBOT}/command/trajectory",
            "local_navigation_goal_topic": "/move_base_simple/goal",
            "cam_pitch_topic": f"/{ROBOT}/camera_pitch_state",
            "act_cam_cmd_topic": f"/{ROBOT}/camera_pitch",
            "rviz": "false",
            "use_sim_time": "true",
        }.items(),
    )
    # Our own RViz (upstream ui.rviz plus BEV map and image docks), a normal foreground window.
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", PathJoinSubstitution([FindPackageShare("omniplanner_cmu"), "rviz",
                                               "uav.rviz"])],
        remappings=[(f"/{ROBOT}/lidar/points", topic)],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(arg("rviz")),
    )
    crop = [Node(
        package="omniplanner_cmu",
        executable="crop_cloud_node.py",
        name="crop_cloud",
        output="screen",
        parameters=[{"fov_rad": [float(v) for v in fov.split(",")], "use_sim_time": True}],
    )] if fov else []
    # Scoped: an include's launch_arguments would otherwise leak into the shared scope.
    return [*crop, GroupAction([core], scoped=True), rviz]


def tracker_node(context) -> list:
    """Path tracker in place of the port's follower (which the simulation then does not start)."""
    text = LaunchConfiguration("follower").perform(context)

    if not text:
        return []

    values = {k: float(v) for k, v in (item.split("=") for item in text.split(","))}
    return [Node(
        package="omniplanner_cmu",
        executable="path_tracker_node.py",
        name="path_tracker",
        output="screen",
        parameters=[{**values, "use_sim_time": True}],
        remappings=[("odometry", f"/{ROBOT}/odometry"), ("path", "/pci_command_path"),
                    ("points", f"/{ROBOT}/lidar/points"),
                    ("velocity", f"/{ROBOT}/command/velocity"),
                    ("enable", f"/{ROBOT}/enable")],
    )]


def perception_nodes(context) -> list:
    """Colouriser and box detector; only when the front camera is on."""
    if LaunchConfiguration("camera").perform(context) != "true":
        return []

    sync = float(LaunchConfiguration("color_sync").perform(context))
    return [
        Node(
            package="omniplanner_cmu",
            executable="colorize_cloud_node.py",
            name="colorize_cloud",
            output="screen",
            parameters=[{"sync_s": sync, "base_frame": f"{ROBOT}/base_link",
                         "use_sim_time": True}],
        ),
        Node(
            package="omniplanner_cmu",
            executable="box_detector_node.py",
            name="box_detector",
            output="screen",
            parameters=[{
                "sync_s": sync,
                "floor_z_m": float(LaunchConfiguration("floor_z").perform(context)),
                "min_support_points": int(LaunchConfiguration("box_min_support").perform(context)),
                "match_dist_m": float(LaunchConfiguration("box_match_dist").perform(context)),
                "box_size_prior_m": float(LaunchConfiguration("box_size").perform(context)),
                "debug_dir": LaunchConfiguration("detector_debug_dir").perform(context),
                "odometry_topic": f"/{ROBOT}/odometry",
                "use_sim_time": True,
            }],
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    arg = LaunchConfiguration

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("gbplanner_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "world": arg("world"),
            "robot_name": ROBOT,
            "x": arg("x"),
            "y": arg("y"),
            "z": arg("z"),
            "yaw": arg("yaw"),
            "headless": "true",
            "headless_rendering": "true",
            "resource_path": arg("resource_path"),
            "path_topic": "/pci_command_path",
            "controller_config": arg("controller_config"),
            "controller": PythonExpression(["'false' if '", arg("follower"), "' else 'true'"]),
            "cam_pitch": arg("cam_pitch"),
            "camera": arg("camera"),
            "use_sim_time": "true",
            "rviz": "false",
        }.items(),
    )

    metrics = Node(
        package="omniplanner_cmu",
        executable="metrics_image_node.py",
        name="metrics_image",
        output="screen",
        parameters=[{"odometry_topic": f"/{ROBOT}/odometry", "use_sim_time": True}],
    )

    # Reads occupancy_distance_voxelsize_factor from the same voxblox YAML the planner uses.
    volume = Node(
        package="omniplanner_cmu",
        executable="explored_volume_node.py",
        name="explored_volume",
        output="screen",
        parameters=[
            PathJoinSubstitution([arg("config_folder"), "voxblox_sim_config.yaml"]),
            {"use_sim_time": True},
        ],
    )

    # The front camera as /image: a second bridge straight from the gz topic (the port's
    # bridge keeps publishing /rmf_owl/camera_front unchanged).
    camera_image = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="front_camera_image_bridge",
        output="screen",
        arguments=[f"/{ROBOT}/camera_front@sensor_msgs/msg/Image[gz.msgs.Image"],
        remappings=[(f"/{ROBOT}/camera_front", "/image")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(arg("camera")),
    )

    declarations = [DeclareLaunchArgument(name, description=text) for name, text in REQUIRED_ARGS]
    # Scoped: an include's launch_arguments would otherwise leak into the shared scope
    # (rviz:=false for the simulation would switch off the planner stack's RViz).
    return LaunchDescription(
        declarations
        + [GroupAction([simulation], scoped=True), OpaqueFunction(function=lidar_nodes),
           OpaqueFunction(function=tracker_node), volume,
           OpaqueFunction(function=bev_node), OpaqueFunction(function=perception_nodes), metrics,
           camera_image]
    )
