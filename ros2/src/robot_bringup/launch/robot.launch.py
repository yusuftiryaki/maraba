"""Top-level robot bringup — this is what robot.service starts on the Pi
(docs/deployment.md step 8).

    ros2 launch robot_bringup robot.launch.py

Defaults are deliberately the LEAST hardware: the drivetrain and the URDF, and
nothing else. Every sensor and the localization stack are opt-in, because a
launch file that dies looking for /dev/gps when the GPS is still in its bag is a
launch file people stop trusting.

As hardware lands, turn things on:

    # bench, ESP32 only (roadmap step 4)
    ros2 launch robot_bringup robot.launch.py

    # + IMU-based localization, still indoors (robot still at startup!)
    ros2 launch robot_bringup robot.launch.py use_localization:=true use_imu:=true

    # full outdoor stack with GPS waypoint following (roadmap A2 / B7)
    ros2 launch robot_bringup robot.launch.py \\
        use_localization:=true use_imu:=true use_gps:=true use_nav2:=true

    # dev machine, no hardware at all — both the ESP32 and the IMU simulated
    ros2 run hoverboard_bridge fake_esp32
    ros2 launch robot_bringup robot.launch.py esp32_port:=/tmp/fake_esp32 \\
        use_localization:=true use_imu:=true fake_imu:=true

    # the simulated world, with Nav2 on top (robot_sim publishes /imu/data and,
    # unless told otherwise, /obstacle_map itself — hence use_site_map:=false)
    ros2 run robot_sim sim_node
    ros2 launch robot_bringup robot.launch.py esp32_port:=/tmp/fake_esp32 \\
        use_localization:=true use_gps:=true use_imu:=false use_nav2:=true \\
        use_site_map:=false

⚠️ THE SURVEY MAP: site_map_server publishes /obstacle_map from `site_file`
(docs/missions.md), and Nav2's costmaps never ready without it (A3c trap 1). It
runs by default, with no site file too — then the map is all free. Exactly one
publisher of /obstacle_map: in simulation that is sim_node, so pass
use_site_map:=false there (or sim_node's publish_obstacle_map:=false and a
site_file here).

⚠️ DRIVING BY HAND ALONGSIDE THIS: publish /cmd_vel_teleop, not /cmd_vel.

    ros2 run teleop_twist_keyboard teleop_twist_keyboard \\
        --ros-args -r cmd_vel:=cmd_vel_teleop

twist_mux (config/twist_mux.yaml) is the one publisher of /cmd_vel here, and
teleop outranks Nav2 in it. A keyboard publishing /cmd_vel directly is not an
error — it just interleaves with the mux, which is the race the mux removed.
(teleop.launch.py is different: bridge only, no Nav2, so it has nothing to mux.)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("robot_bringup")
    launch_dir = os.path.join(pkg, "launch")
    bridge_params = os.path.join(pkg, "config", "hoverboard_bridge.yaml")
    joystick_params = os.path.join(pkg, "config", "joystick.yaml")

    use_localization = LaunchConfiguration("use_localization")
    use_gps = LaunchConfiguration("use_gps")
    use_imu = LaunchConfiguration("use_imu")
    use_mag = LaunchConfiguration("use_mag")
    use_imu_filter = LaunchConfiguration("use_imu_filter")
    use_nav2 = LaunchConfiguration("use_nav2")
    use_camera = LaunchConfiguration("use_camera")
    camera_driver = LaunchConfiguration("camera_driver")
    marker_size = LaunchConfiguration("marker_size")
    esp32_port = LaunchConfiguration("esp32_port")
    fake_imu = LaunchConfiguration("fake_imu")
    fake_mag = LaunchConfiguration("fake_mag")
    fake_battery = LaunchConfiguration("fake_battery")
    use_sim_time = LaunchConfiguration("use_sim_time")
    battery_config = LaunchConfiguration("battery_config")
    use_site_map = LaunchConfiguration("use_site_map")
    site_file = LaunchConfiguration("site_file")
    dock_database = LaunchConfiguration("dock_database")
    use_missions = LaunchConfiguration("use_missions")
    use_fleet_agent = LaunchConfiguration("use_fleet_agent")
    detected_file = LaunchConfiguration("detected_file")
    use_learning = LaunchConfiguration("use_learning")
    episodes_dir = LaunchConfiguration("episodes_dir")
    learning_sim = LaunchConfiguration("learning_sim")
    episode_split_s = LaunchConfiguration("episode_split_s")
    use_web = LaunchConfiguration("use_web")
    use_joystick = LaunchConfiguration("use_joystick")
    joystick_fake = LaunchConfiguration("joystick_fake")
    joystick_mac = LaunchConfiguration("joystick_mac")
    use_kit = LaunchConfiguration("use_kit")
    use_orchados_topics = LaunchConfiguration("use_orchados_topics")
    kit_fake_dir = LaunchConfiguration("kit_fake_dir")
    kit_gnss_port = LaunchConfiguration("kit_gnss_port")
    ntrip_file = LaunchConfiguration("ntrip_file")
    kit_camera_shim = LaunchConfiguration("kit_camera_shim")
    kit_camera_time_log = LaunchConfiguration("kit_camera_time_log")
    web_port = LaunchConfiguration("web_port")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_localization", default_value="false",
            description="Run the dual EKF. Needs a working /imu/data to be worth much.",
        ),
        DeclareLaunchArgument(
            "use_gps", default_value="false",
            description="Run the GPS driver, ekf_global and navsat_transform.",
        ),
        DeclareLaunchArgument(
            "use_imu", default_value="false",
            description="Run the MPU6050. The robot must be still while it calibrates.",
        ),
        DeclareLaunchArgument(
            "use_mag", default_value="false",
            description="Run the QMC5883L. Calibrate it first — docs/mag-calibration.md.",
        ),
        DeclareLaunchArgument(
            "use_imu_filter", default_value="false",
            description="Fuse IMU + mag into /imu/data. REQUIRED with use_gps.",
        ),
        DeclareLaunchArgument("use_camera", default_value="false"),
        DeclareLaunchArgument("marker_size", default_value="0.20",
                              description="The station marker's black square, metres."),
        DeclareLaunchArgument(
            "camera_driver", default_value="true",
            description="false: camera/image_raw comes from Gazebo, not camera_ros.",
        ),
        DeclareLaunchArgument(
            "fake_imu", default_value="false",
            description="Simulate the IMU — dev machine only.",
        ),
        DeclareLaunchArgument(
            "fake_mag", default_value="false",
            description="Simulate the magnetometer — dev machine only.",
        ),
        DeclareLaunchArgument(
            "fake_battery", default_value="false",
            description="Simulate the INA228 — dev machine only.",
        ),
        DeclareLaunchArgument(
            "use_nav2", default_value="false",
            description="Run Nav2. Requires use_localization:=true AND use_gps:=true — "
                        "Nav2 plans in `map`, which only exists once navsat_transform runs.",
        ),
        DeclareLaunchArgument(
            "battery_config",
            default_value=os.path.join(pkg, "config", "battery_manager.yaml"),
            description="battery_monitor's (and, via nav2.launch.py, the "
                        "supervisor's) parameter file. Tests point it at a "
                        "small-capacity copy so a pack drains in seconds.",
        ),
        DeclareLaunchArgument(
            "use_site_map", default_value="true",
            description="Run site_map_server, the one publisher of /obstacle_map. "
                        "false in simulation, where sim_node publishes it.",
        ),
        DeclareLaunchArgument(
            "site_file", default_value="",
            description="The site (docs/missions.md), e.g. ~/site.geojson. Empty: "
                        "an all-free survey map.",
        ),
        DeclareLaunchArgument(
            "detected_file",
            default_value=os.path.expanduser("~/.robot/detected_obstacles.json"),
            description="Obstacles found by the bumper (lat/lon), kept across "
                        "restarts until a person confirms or drops them.",
        ),
        DeclareLaunchArgument(
            "use_web", default_value="true",
            description="Serve the web page (robot_missions web_ui). ⚠️ No login: "
                        "anyone on the robot's network can start a mission.",
        ),
        DeclareLaunchArgument("web_port", default_value="8080"),
        DeclareLaunchArgument(
            "use_joystick", default_value="false",
            description="Drive with the Bluetooth remote (joystick_teleop, "
                        "docs/superpowers/specs/2026-11-20-bluetooth-kumanda-design.md). "
                        "Publishes cmd_vel_joy into twist_mux at priority 110.",
        ),
        DeclareLaunchArgument(
            "joystick_fake", default_value="false",
            description="Simulator/tests: take events from joystick/fake_events "
                        "instead of evdev.",
        ),
        DeclareLaunchArgument(
            "joystick_mac",
            default_value=EnvironmentVariable("MARABA_JOYSTICK_MAC", default_value=""),
            description="The paired remote's MAC (spec rule 7: name + MAC). A "
                        "per-robot value, so it is NOT kept in the repo: on the Pi it "
                        "comes from MARABA_JOYSTICK_MAC in ~/robot.env "
                        "(deploy/robot.service EnvironmentFile, docs/deployment.md "
                        "Adım 10). Empty = match by device_name alone.",
        ),
        DeclareLaunchArgument(
            "use_learning", default_value="true",
            description="Learning mode (docs/learning.md): episode_recorder + "
                        "image_compressor. Idle until an episode starts.",
        ),
        DeclareLaunchArgument(
            "episodes_dir", default_value=os.path.expanduser("~/.robot/episodes"),
            description="Where episodes go. On the Pi: the USB SSD, not the SD card "
                        "(learning.md, 'Depolama').",
        ),
        DeclareLaunchArgument(
            "episode_split_s", default_value="60",
            description="An episode's bag is split this often: a crash or power cut "
                        "loses at most the last split.",
        ),
        DeclareLaunchArgument(
            "learning_sim", default_value="false",
            description="Episodes are from the simulator: record its ground truth "
                        "too, and say so in episode.yaml.",
        ),
        DeclareLaunchArgument(
            "use_kit", default_value="false",
            description="The kit socket (docs/kit-soketi.md): detect the orchadOS "
                        "kit, read its chip and F9P, choose the GPS. On the robot "
                        "once the socket is fitted (docs/deployment.md, kit step).",
        ),
        DeclareLaunchArgument(
            "use_orchados_topics", default_value="true",
            description="Republish the robot's state under the names the orchadOS "
                        "kit records (/maraba/wheel_state, /battery_state, "
                        "/maraba/events; robot_kit orchados_topics, "
                        "docs/kit-soketi.md \"Robot kaydı\"). Read-only.",
        ),
        DeclareLaunchArgument(
            "kit_fake_dir", default_value="",
            description="fake_kit's files instead of the Pi's presence pin and 1-Wire chip.",
        ),
        DeclareLaunchArgument("kit_gnss_port", default_value="/dev/kit_gnss"),
        DeclareLaunchArgument(
            "kit_camera_shim", default_value="",
            description="The 360° camera's SDK shim command (robot_kit/camera.py). "
                        "Empty: ~/.robot/sdk/kit_camera_shim if present.",
        ),
        DeclareLaunchArgument(
            "kit_camera_time_log",
            default_value=os.path.expanduser("~/.robot/kit_camera_time.csv"),
            description="Where kit_camera appends (robot clock, camera media time) pairs.",
        ),
        DeclareLaunchArgument(
            "ntrip_file", default_value=os.path.expanduser("~/.robot/ntrip.yaml"),
            description="The NTRIP caster (YAML). Missing: the kit runs without RTK.",
        ),
        DeclareLaunchArgument(
            "use_missions", default_value="true",
            description="Run mission_runner (with use_nav2). docs/missions.md.",
        ),
        DeclareLaunchArgument(
            "use_fleet_agent", default_value="false",
            description="Run the fleet agent (robot_fleet_agent): orders from "
                        "orchadOS on mission_runner. Settings from ~/robot.env "
                        "(ORCHADOS_*, docs/deployment.md); without them it idles. "
                        "docs/missions.md, \"Filo ajanı\".",
        ),
        DeclareLaunchArgument(
            "dock_database",
            default_value=os.path.join(pkg, "config", "docks.yaml"),
            description="The charging station for Nav2's docking server, the "
                        "supervisor and site_map_server's cross-check.",
        ),
        DeclareLaunchArgument(
            "esp32_port", default_value="/dev/esp32",
            description="Point at /tmp/fake_esp32 to drive the simulator instead.",
        ),
        # ⚠️ THE WHOLE STACK OR NONE OF IT. description/localization/nav2 each
        # declared their own use_sim_time and nothing ever set it, so with
        # Gazebo running the ROS half timestamped everything off the wall clock
        # while the physics ran on sim time. Nothing errors: the EKF just
        # integrates against dt values that belong to a different clock, and
        # every velocity and acceleration it derives is wrong by the real-time
        # factor. Declared here and threaded into every node below.
        #
        # ⚠️⚠️ NEVER TRUE ON THE ROBOT. Default false; it belongs to the Gazebo
        # world only. MEASURED with use_sim_time on and nobody publishing
        # /clock: an rclpy timer fires ZERO times in four seconds. So _tx_tick
        # never runs — the bridge sends no commands, no odometry and no
        # diagnostics. The wheels do stop (the ESP32's 200 ms watchdog sees the
        # silence), so this fails safe; what it does NOT do is say why. The
        # drivetrain node is simply dead, quietly, and the robot stops with
        # nothing in any log to explain it.
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="Take time from /clock. Required with the Gazebo backend "
                        "(gazebo.launch.py). NEVER on the real robot: with no "
                        "/clock nothing clock-driven runs at all, so the bridge "
                        "goes silent and the ESP32 watchdog stops the wheels.",
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "description.launch.py")),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
        ),

        Node(
            package="hoverboard_bridge",
            executable="hoverboard_bridge",
            name="hoverboard_bridge",
            output="screen",
            parameters=[bridge_params, {"port": esp32_port,
                                        "use_sim_time": use_sim_time}],
            remappings=[("battery", "battery_raw")],
            # If the serial port vanishes (ESP32 unplugged, USB brownout) the
            # node dies on purpose. Respawning is right: the ESP32's own watchdog
            # has already stopped the motors, and coming back up is what we want.
            respawn=True,
            respawn_delay=2.0,
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "twist_mux.launch.py")),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
        ),

        Node(
            package="battery_manager",
            executable="battery_monitor",
            name="battery_monitor",
            output="screen",
            parameters=[battery_config, {"use_fake_bus": fake_battery,
                                         "use_sim_time": use_sim_time}],
            respawn=True,
            respawn_delay=2.0,
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "sensors.launch.py")),
            launch_arguments={
                "use_gps": use_gps,
                "use_kit": use_kit,
                "use_imu": use_imu,
                "use_mag": use_mag,
                "use_imu_filter": use_imu_filter,
                "use_camera": use_camera,
                "camera_driver": camera_driver,
                "marker_size": marker_size,
                "fake_imu": fake_imu,
                "fake_mag": fake_mag,
                "use_sim_time": use_sim_time,
            }.items(),
        ),

        # The kit socket: off the motor command path entirely.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "kit.launch.py")),
            condition=IfCondition(use_kit),
            launch_arguments={"use_sim_time": use_sim_time, "kit_fake_dir": kit_fake_dir,
                              "kit_gnss_port": kit_gnss_port,
                              "kit_camera_shim": kit_camera_shim,
                              "kit_camera_time_log": kit_camera_time_log,
                              "site_file": site_file,
                              "ntrip_file": ntrip_file}.items(),
        ),

        # The orchadOS recording contract (docs/kit-soketi.md, "Robot kaydı"):
        # a pure listener that republishes state under the kit recorder's
        # names. Not under use_kit: it costs nothing, and the kit may record
        # over Ethernet before the socket's presence line is wired.
        Node(
            package="robot_kit",
            executable="orchados_topics",
            name="orchados_topics",
            output="screen",
            condition=IfCondition(use_orchados_topics),
            parameters=[{"use_sim_time": use_sim_time}],
            respawn=True,
            respawn_delay=2.0,
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "localization.launch.py")),
            condition=IfCondition(use_localization),
            launch_arguments={"use_gps": use_gps,
                              "use_sim_time": use_sim_time}.items(),
        ),

        # The survey map, from lat/lon through navsat_transform's /fromLLArray.
        # Without GPS a site WITH geometry waits forever (logged): there is no
        # `map` to draw it in anyway.
        Node(
            package="robot_missions",
            executable="site_map_server",
            name="site_map_server",
            output="screen",
            condition=IfCondition(use_site_map),
            parameters=[{"site_file": site_file,
                         "detected_file": detected_file,
                         "dock_database": dock_database,
                         "use_sim_time": use_sim_time}],
        ),

        # The web page: draw the site, start missions, confirm detections.
        Node(
            package="robot_missions",
            executable="web_ui",
            name="web_ui",
            output="screen",
            condition=IfCondition(use_web),
            parameters=[{"site_file": site_file, "detected_file": detected_file,
                         "port": web_port, "episodes_dir": episodes_dir,
                         "use_sim_time": use_sim_time}],
        ),

        # The Bluetooth remote. Only ever publishes cmd_vel_joy (twist_mux input
        # "joystick", priority 110) — never /cmd_vel. Its deadman runs on
        # wall-clock time, so use_sim_time is deliberately not passed.
        Node(
            package="robot_missions",
            executable="joystick_teleop",
            name="joystick_teleop",
            output="screen",
            condition=IfCondition(use_joystick),
            parameters=[joystick_params,
                        {"fake": ParameterValue(joystick_fake, value_type=bool),
                         "device_mac": ParameterValue(joystick_mac, value_type=str)}],
        ),

        # Learning mode: episodes for imitation learning (docs/learning.md).
        # Pure subscribers — nothing here is on the command path.
        Node(
            package="robot_learning",
            executable="episode_recorder",
            name="episode_recorder",
            output="screen",
            condition=IfCondition(use_learning),
            parameters=[{"episodes_dir": episodes_dir, "site_file": site_file,
                         "sim": ParameterValue(learning_sim, value_type=bool),
                         "split_s": ParameterValue(episode_split_s, value_type=int),
                         "use_sim_time": use_sim_time}],
        ),
        # The learned policy's gate (docs/learning.md 6d): disarmed by default,
        # publishing nothing; twist_mux input "policy" (priority 20).
        Node(
            package="robot_learning",
            executable="policy_gate",
            name="policy_gate",
            output="screen",
            condition=IfCondition(use_learning),
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="robot_learning",
            executable="image_compressor",
            name="image_compressor",
            output="screen",
            condition=IfCondition(use_learning),
            parameters=[{"use_sim_time": use_sim_time}],
        ),

        # Are the wheels lying? (jam.py) — mission_runner stops a leg on a jam.
        # Pure listener: wheel odometry vs gyro vs raw GPS.
        Node(
            package="robot_missions",
            executable="jam_monitor",
            name="jam_monitor",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),

        # Missions on the site: ~/start, ~/pause, ~/resume, ~/abort, ~/status.
        # Only with Nav2 — it is what drives the waypoints.
        Node(
            package="robot_missions",
            executable="mission_runner",
            name="mission_runner",
            output="screen",
            condition=IfCondition(PythonExpression(
                ["'", use_nav2, "' == 'true' and '", use_missions, "' == 'true'"])),
            parameters=[{"site_file": site_file, "use_sim_time": use_sim_time}],
        ),

        # Orders from orchadOS (docs/missions.md, "Filo ajanı"): owns site_file
        # while an order runs and puts the previous one back afterwards. The
        # Pi's own page and the remote keep working alongside it. Respawned:
        # it restores its order from state_dir and never resumes on its own.
        Node(
            package="robot_fleet_agent",
            executable="fleet_agent",
            name="fleet_agent",
            output="screen",
            respawn=True,
            respawn_delay=5.0,
            condition=IfCondition(use_fleet_agent),
            parameters=[{"site_file": site_file, "use_sim_time": use_sim_time}],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "nav2.launch.py")),
            condition=IfCondition(use_nav2),
            launch_arguments={"use_sim_time": use_sim_time,
                              "battery_config": battery_config,
                              "dock_database": dock_database,
                              "site_file": site_file}.items(),
        ),
    ])
