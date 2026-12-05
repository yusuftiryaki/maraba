"""The simulated world as a ROS node: ESP32 + wheels + IMU + GPS, no hardware.

    /cmd_vel ─► hoverboard_bridge ─pty─► Esp32Sim ─►  backend  ─► ground truth
                      ▲                                    │
                      └────────── EspFeedback ◄────────────┘
                                                           ├─► /ground_truth  (the answer key)
                                                           ├─► /imu/data      (truth + bias + noise)
                                                           └─► /gps/fix       (truth + drift + noise)

Run it, point the bridge at /tmp/fake_esp32, and the whole localization stack has
a world to move in — with an answer key. That is the thing the real robot can
never give us: /ground_truth is what the EKF is TRYING to estimate, so the error
between them is measurable instead of a matter of opinion.

    ros2 run robot_sim sim_node
    ros2 launch robot_bringup robot.launch.py esp32_port:=/tmp/fake_esp32 \
        use_localization:=true

⚠️ The IMU driver is bypassed here: this node publishes /imu/data itself rather
than driving mpu6050_driver. That driver's value is its register-level maths,
which fake_bus already unit-tests; re-testing it through a simulated I2C bus
would add nothing. hoverboard_bridge is NOT bypassed — the real bridge and the
real 0xABCD protocol stay in the loop, which is the whole reason Esp32Sim exists.

⚠️ TWO backends, chosen with `backend:=`:

    kinematic (default)  KinematicWorld — fast, deterministic, exact ground
                         truth, and NO physics: no slip, no mass, no tipping.
                         The wheels turn exactly as commanded and the robot
                         goes exactly where the maths says. See world.py.
    gazebo               GazeboBackend — real physics under the same simulated
                         ESP32: mass, friction, wheel slip, obstacles it
                         actually collides with. Needs `gz sim` running; see
                         robot_bringup/launch/gazebo.launch.py.

Everything below the backend line — the fake IMU, magnetometer and GPS, the
ground truth publisher, the obstacle map — is shared, and reads the backend's
`pose`, `v` and `omega`. In the Gazebo world those come from the model's TRUE
pose, never from its wheel odometry; conflating the two would make
/ground_truth agree with /odom by construction (see gazebo_backend.py).
"""

from __future__ import annotations

import math
import os
import random

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image, Imu, MagneticField, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from hoverboard_bridge.esp32_sim import TX_PERIOD_S, Esp32Sim, PtyLink, step_once
from mpu6050_driver.mpu6050 import GYRO_LSB_PER_DPS, gyro_full_scale_rad_s
from qmc5883l_driver import earth_field
from robot_sim.battery_model import PackModel
from robot_sim.dock_model import (CameraMount, DockStation, mat_mul, matrix_from_quaternion,
                                  quaternion_from_matrix)
from robot_sim.gazebo_backend import GazeboBackend
from robot_sim.obstacle_map import DEFAULT_GRID, build_obstacle_grid, parse_obstacle_params
from robot_sim.world import bumper_pressed
from robot_sim.world import KinematicWorld

from robot_sim.site_world import EARTH_RADIUS_M  # noqa: E402  (one definition)
STANDARD_GRAVITY = 9.80665


def yaw_to_quaternion(yaw: float) -> Quaternion:
    return Quaternion(z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


class SimNode(Node):
    # **kwargs so tests can construct the node in-process with
    # parameter_overrides instead of shelling out to `ros2 run`; the obstacle
    # wiring is checked that way in test_obstacle_node.py.
    def __init__(self, **kwargs) -> None:
        super().__init__("sim_node", **kwargs)

        self.declare_parameter("link", "/tmp/fake_esp32")
        self.declare_parameter("estop", False)
        self.declare_parameter("bump", False)
        self.declare_parameter("bump_file", "/tmp/fake_esp32.bump")
        # Determinism: a test that fails one run in ten is a test nobody trusts.
        self.declare_parameter("seed", 0)

        # ---- The world's TRUE geometry ---------------------------------------
        # These are what the robot IS. hoverboard_bridge's identically-named
        # params are what the Pi BELIEVES. Making them differ simulates a
        # miscalibrated robot — the honest state of things until step B4.
        self.declare_parameter("wheel_radius", 0.0825)
        self.declare_parameter("wheel_separation", 0.5)
        self.declare_parameter("board_units_per_rpm", 1.0)
        self.declare_parameter("slip_factor", 0.0)
        self.declare_parameter("backend", "kinematic")
        # Which Gazebo world to spawn obstacles into; must match the world name
        # in empty.sdf and the -world argument `ros_gz_sim create` is given.
        self.declare_parameter("gazebo_world", "empty")
        # Obstacles as flat [x0, y0, x1, y1, ...] + [r0, r1, ...]: ROS
        # parameters cannot hold a list of tuples.
        # ⚠️ Declared BY TYPE with no default, not as `[]`. An empty list has no
        # inferable type: rclpy reads it as a BYTE_ARRAY and then REJECTS the
        # double array you actually pass — the same untyped-empty-list trap as
        # nav2.yaml's `plugins: []`. Unset means an obstacle-free world, which
        # is what every pre-A3c test expects.
        self.declare_parameter("obstacle_centers", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("obstacle_radii", Parameter.Type.DOUBLE_ARRAY)
        # UNSURVEYED obstacles: physically there, absent from the published map.
        # This is not the phantom-obstacle bug — that was the opposite, a map
        # the physics did not share. This is the real world: the tree nobody
        # entered into the survey. The costmaps cannot see it (nothing observes
        # obstacles at runtime, nav2.yaml explains why), so Nav2 drives into it.
        self.declare_parameter("unsurveyed_obstacle_centers", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("unsurveyed_obstacle_radii", Parameter.Type.DOUBLE_ARRAY)
        # Keep in step with nav2.yaml's costmap robot_radius — see world.py.
        self.declare_parameter("robot_radius", 0.4)
        # false = the robot's own site_map_server publishes /obstacle_map from
        # a site file instead (robot.launch.py use_site_map). There must be
        # exactly one publisher: two latched maps on one topic do not error,
        # the costmap just keeps whichever arrived last.
        self.declare_parameter("publish_obstacle_map", True)
        # true = the front bumper presses when the robot touches an obstacle
        # ahead (world.bumper_pressed), so the ESP32's veto and everything
        # downstream of /bumper see real contacts. false (default) keeps the
        # old behaviour — bump / bump_file only — that the jam test documents.
        # ⚠️ The station body never presses it here: whether the real bumper
        # meets the station when docking is an SP6 design question.
        self.declare_parameter("bumper_from_obstacles", False)
        # A cheap rendered camera on camera/image_raw (sim_camera.py) for the
        # image pipeline — the bumper's snapshot, the web page's live view.
        # 0 = off (the default: the tests that do not look at images should
        # not pay for rendering). NOT for anything vision is judged on.
        self.declare_parameter("simulate_marker", True)
        # The rendered marker's black square (gazebo backend). Must equal the
        # detector's marker_size (robot.launch.py) or every range is scaled.
        self.declare_parameter("dock_marker_size", DockStation.tag_size)
        # Where the marker stands, relative to the DOCKED base_link
        # (dock_model.DockStation): the docking chain's
        # external_detection_translation_x must be minus the distance.
        self.declare_parameter("dock_tag_distance", DockStation.tag_distance)
        self.declare_parameter("dock_tag_height", DockStation.tag_height)
        self.declare_parameter("camera_rate_hz", 0.0)
        self.declare_parameter("camera_width", 320)
        self.declare_parameter("camera_height", 240)
        # Which camera camera/image_raw shows (docs/learning.md 6e): the Pi
        # Camera on the deck, or the CANDIDATE wide-angle edge camera
        # (edge_camera_optical_link, hfov ~110 deg). Docking always uses the
        # Pi Camera. 0 hfov = the Pi Camera V2's.
        self.declare_parameter("camera_frame", "camera_optical_link")
        self.declare_parameter("camera_hfov", 0.0)
        # equirect: camera/image_raw is the kit's 360° camera instead (docs/
        # learning.md 6g) — a stitched panorama from camera_frame (e.g.
        # kit_mount, which is always in the URDF) raised by camera_z_offset.
        self.declare_parameter("camera_model", "pinhole")
        self.declare_parameter("camera_z_offset", 0.0)
        # > 0: obstacles under 0.4 m radius are drawn this tall (trunks), not
        # knee-high (rocks). 0 keeps 6b-6f's world.
        self.declare_parameter("trunk_height_m", 0.0)
        # Learning mode (docs/learning.md 6b): the lawns' edge on the camera —
        # a site file's areas are grass, the rest soil — and the palette seed
        # (domain randomization; 0 = default colours).
        self.declare_parameter("lawn_file", "")
        self.declare_parameter("ground_seed", 0)

        # ---- Battery (SP5) -----------------------------------------------------
        # The pack the robot really has. battery_monitor's capacity_ah is what
        # the Pi BELIEVES; a test that wants a fast-draining pack sets both.
        self.declare_parameter("battery_capacity_ah", 4.4)
        self.declare_parameter("battery_initial_soc", 0.8)
        # The mainboard's standby draw (battery_model.py). 0.0 in tests that
        # need the SoC at mission start not to depend on how long Nav2 took.
        self.declare_parameter("battery_idle_current_a", 0.2)

        # ---- Charging station (SP3/SP4) ------------------------------------------
        # [x, y, yaw] in sim_world: where base_link sits when docked. Unset = no
        # station. Declared by type for the same reason as the obstacles.
        self.declare_parameter("dock_pose", Parameter.Type.DOUBLE_ARRAY)
        # false = the marker is there but the camera never decodes it (dirt,
        # glare, night): the failure path the design names.
        self.declare_parameter("dock_tag_visible", True)
        # The station is a fixed structure, so it belongs on the survey map
        # like any surveyed obstacle — drawn where the SURVEY says it is
        # (docks.yaml's pose; unset = surveyed exactly), while the physics puts
        # it at dock_pose. false = nobody mapped it: measured, a robot coming
        # from behind then drives into it (test_docking_sweep.py).
        self.declare_parameter("dock_in_survey", True)
        self.declare_parameter("dock_surveyed_pose", Parameter.Type.DOUBLE_ARRAY)
        # More stations (the station network, docs/missions.md "İstasyon ağı"):
        # [x, y, yaw, x, y, yaw, ...] in sim_world, each like dock_pose — its
        # own body, contacts and AprilTag (the same tag id 0, as on the real
        # stations), surveyed exactly when dock_in_survey. Needs dock_pose.
        self.declare_parameter("extra_dock_poses", Parameter.Type.DOUBLE_ARRAY)
        # What image_proc's track_marker_node manages on a Pi 4 at 640x480.
        self.declare_parameter("dock_detection_rate_hz", 15.0)
        # Position noise grows with range (pixels per metre shrink); the angle
        # noise is the marker's yaw, the term that steers the final approach.
        self.declare_parameter("dock_detection_noise_per_m", 0.01)
        self.declare_parameter("dock_detection_angle_noise", 0.02)

        # ---- Fake IMU --------------------------------------------------------
        # This publishes what mpu6050_driver WOULD PUBLISH, not what the chip
        # emits: the driver is bypassed here, so its output contract is what has
        # to be modelled. The chip's raw few-deg/s bias is the driver's problem
        # and fake_bus already tests that it gets removed.
        #
        # What survives calibration is a small RESIDUAL — averaging error plus
        # temperature drift over a session — and it matters enormously: with no
        # magnetometer, nothing observes absolute heading, so any residual
        # integrates forever. 0.1 deg/s is ~3.5 deg of drift per minute of
        # driving. That is not a sim artefact; that is exactly why handoff
        # decision 4 calls the magnetometer the highest-value purchase.
        self.declare_parameter("imu_gyro_residual_bias_dps", 0.1)
        self.declare_parameter("imu_gyro_noise_dps", 0.05)
        self.declare_parameter("imu_accel_noise", 0.05)
        self.declare_parameter("imu_rate_hz", 100.0)
        # The real chip's range (robot_bringup/config/mpu6050.yaml). The fake
        # gyro saturates there exactly as the int16 registers do.
        self.declare_parameter("imu_gyro_range_dps", 250)

        # ---- Fake magnetometer -----------------------------------------------
        # Publishes what qmc5883l_driver WOULD PUBLISH: the field AFTER hard/soft
        # iron correction. Same reasoning as the gyro bias above — the driver is
        # bypassed here, so its output contract is what gets modelled. Emitting
        # the chip's raw hard-iron offset with nothing to remove it is exactly
        # the mistake that drifted the estimate 100 degrees in A1.
        self.declare_parameter("mag_rate_hz", 50.0)
        # What survives calibration: an imperfect fit, plus the robot's own field
        # changing with motor current. It biases the heading, and unlike the gyro
        # it does NOT accumulate — a compass error stays an error.
        self.declare_parameter("mag_residual_hard_iron_ut", [0.5, -0.3, 0.2])
        self.declare_parameter("mag_noise_ut", 0.2)

        # ---- Fake GPS --------------------------------------------------------
        self.declare_parameter("gps_rate_hz", 5.0)      # NEO-6M default
        self.declare_parameter("datum_lat", 41.0)       # TODO: your actual site
        self.declare_parameter("datum_lon", 29.0)
        # Real GPS error is NOT white noise — it wanders, correlated over minutes
        # (ionosphere, multipath, satellite geometry). White noise would average
        # out beautifully in the EKF and make our localization look far better
        # than it will be. So: a slow Ornstein-Uhlenbeck wander plus a little
        # white noise on top. handoff decision 5: NEO-6M is 2.5-5 m.
        self.declare_parameter("gps_wander_sigma", 2.0)   # steady-state std, m
        self.declare_parameter("gps_wander_tau", 60.0)    # correlation time, s
        self.declare_parameter("gps_noise_sigma", 1.0)    # white, m
        # gps/vel — the receiver's Doppler velocity (NEO-6M VTG; nmea_serial_driver's
        # `vel`). Measured from the carrier frequency, not from positions, so it
        # does NOT carry the wander above: white, 0.1 m/s per axis (the
        # datasheet's velocity accuracy). jam_monitor's stall check rests on it.
        self.declare_parameter("gps_vel_noise_sigma", 0.1)  # m/s
        # The kit's ZED-F9P (docs/kit-soketi.md), when fake_kit has "plugged" a
        # kit into kit_fake_dir: UBX-NAV-PVT on this pty for robot_kit's
        # kit_gnss, RTCM read back from it. "" = no kit receiver in this world.
        self.declare_parameter("kit_gnss_link", "")
        self.declare_parameter("kit_fake_dir", "/tmp/fake_kit")
        self.declare_parameter("kit_gnss_rate_hz", 5.0)
        self.declare_parameter("kit_time_to_fix_s", 8.0)
        # The kit's 360° camera as a TRUNK DETECTOR (robot_kit/trunk_sim.py):
        # every obstacle — surveyed or not — is a trunk it may see. Publishes
        # kit/trunks while the kit is plugged in and kit_cam360 is in TF.
        # 0 = off. (Pi 4 detection rates, not the camera's 30 fps.)
        self.declare_parameter("kit_trunks_rate_hz", 0.0)

        p = self.get_parameter
        self._rng = random.Random(int(p("seed").value))
        # Parsed ONCE and shared: the world collides against these objects and
        # the published map draws these same objects. Parsing twice would be
        # two models of one world, which is precisely how A6 happened.
        self._obstacles = parse_obstacle_params(
            self._unset_as_empty("obstacle_centers"),
            self._unset_as_empty("obstacle_radii"),
        )
        self._unsurveyed = parse_obstacle_params(
            self._unset_as_empty("unsurveyed_obstacle_centers"),
            self._unset_as_empty("unsurveyed_obstacle_radii"),
        )
        # What the bumper can meet: every obstacle, surveyed or not, but not
        # the station body (appended to _unsurveyed below).
        self._bumpable = self._obstacles + self._unsurveyed
        dock = self._unset_as_empty("dock_pose")
        self._station = None
        self._station_body = None
        # Drawn on the published map, never collided with: the survey's idea
        # of an obstacle whose physical twin lives in _unsurveyed.
        self._map_only = ()
        if dock:
            if len(dock) != 3:
                raise ValueError(f"dock_pose must be [x, y, yaw], got {dock}")
            self._station = DockStation(*dock, tag_distance=p("dock_tag_distance").value,
                                        tag_height=p("dock_tag_height").value,
                                        tag_size=p("dock_marker_size").value)
            robot_radius = p("robot_radius").value
            # The body physically stops a robot that drives in too far.
            self._station_body = self._station.stop_obstacle(robot_radius)
            self._unsurveyed = self._unsurveyed + (self._station_body,)
            if p("dock_in_survey").value:
                surveyed = self._unset_as_empty("dock_surveyed_pose") or dock
                if len(surveyed) != 3:
                    raise ValueError(f"dock_surveyed_pose must be [x, y, yaw], got {surveyed}")
                self._map_only = (DockStation(*surveyed).stop_obstacle(robot_radius),)
        self._stations = (self._station,) if self._station is not None else ()
        self._station_bodies = ((self._station_body,) if self._station_body is not None
                                else ())
        extra = self._unset_as_empty("extra_dock_poses")
        if extra:
            if self._station is None or len(extra) % 3:
                raise ValueError("extra_dock_poses must be [x, y, yaw, ...] triples, and "
                                 f"needs dock_pose too; got {extra}")
            robot_radius = p("robot_radius").value
            for i in range(0, len(extra), 3):
                station = DockStation(*extra[i:i + 3],
                                      tag_distance=p("dock_tag_distance").value,
                                      tag_height=p("dock_tag_height").value,
                                      tag_size=p("dock_marker_size").value)
                body = station.stop_obstacle(robot_radius)
                self._stations += (station,)
                self._station_bodies += (body,)
                self._unsurveyed = self._unsurveyed + (body,)
                if p("dock_in_survey").value:
                    self._map_only = self._map_only + (body,)
        if p("backend").value == "gazebo":
            if p("slip_factor").value:
                # Slip is what this backend is FOR — it comes out of friction,
                # mass and load transfer, and hoverbot.sdf's wheel mu is the
                # knob. Silently ignoring a slip_factor here would let a test
                # think it had configured slip when the number went nowhere.
                raise ValueError(
                    "slip_factor is a KinematicWorld knob and does nothing "
                    "under the gazebo backend, where slip comes from the wheel "
                    "friction in hoverbot.sdf"
                )
            # ⚠️ The obstacles go to GAZEBO, from the same tuple the map is
            # drawn from. This used to raise instead: the backend could not
            # honour the parameter, and warning-and-carrying-on would have
            # published a map of obstacles the physics drove straight through —
            # the phantom-obstacle bug with a warning in front of it that
            # nobody reads. Rendering both from one list (gazebo_obstacles.py)
            # is what finally makes the map and the physics unable to disagree,
            # which is what the refusal was standing in for.
            self._world = GazeboBackend(
                self,
                wheel_radius=p("wheel_radius").value,
                wheel_separation=p("wheel_separation").value,
                board_units_per_rpm=p("board_units_per_rpm").value,
                # Both kinds are physically there; only the map tells them
                # apart. Same split as the kinematic world below. The station
                # body goes with its marker board instead (station_model_sdf:
                # a 1 m obstacle cylinder there would hide the marker).
                obstacles=tuple(o for o in self._obstacles + self._unsurveyed
                                if all(o is not b for b in self._station_bodies)),
                station=((self._station, self._station_body,
                          float(p("dock_marker_size").value))
                         if self._station is not None else None),
                extra_stations=tuple((st, body, float(p("dock_marker_size").value))
                                     for st, body in zip(self._stations[1:],
                                                         self._station_bodies[1:])),
                world=p("gazebo_world").value,
            )
            self.get_logger().info("Gazebo fizik backend'i seçildi")
        else:
            self._world = KinematicWorld(
                wheel_radius=p("wheel_radius").value,
                wheel_separation=p("wheel_separation").value,
                board_units_per_rpm=p("board_units_per_rpm").value,
                slip_factor=p("slip_factor").value,
                # Both kinds collide identically; only the map tells them apart.
                obstacles=self._obstacles + self._unsurveyed,
                robot_radius=p("robot_radius").value,
            )
        # Validated BEFORE the pty exists: raising after it would leave the
        # link symlink dangling (main() never gets a node to destroy).
        gyro_range = int(p("imu_gyro_range_dps").value)
        if gyro_range not in GYRO_LSB_PER_DPS:
            raise ValueError(f"imu_gyro_range_dps must be one of "
                             f"{sorted(GYRO_LSB_PER_DPS)}, got {gyro_range}")
        self._gyro_full_scale = gyro_full_scale_rad_s(gyro_range)
        self._link = PtyLink(p("link").value)
        self._esp = Esp32Sim(
            estop=p("estop").value,
            bump=p("bump").value,
            bump_file=p("bump_file").value,
        )
        if p("bumper_from_obstacles").value:
            radius = p("robot_radius").value
            self._esp.bump_source = lambda: bumper_pressed(
                self._world.pose, radius, self._bumpable)
        self.get_logger().info(
            f"simulated ESP32 on {self._link.link_path} — point the bridge at it: "
            f"-p port:={self._link.link_path}"
        )

        self._gyro_bias = math.radians(p("imu_gyro_residual_bias_dps").value)
        self._gyro_noise = math.radians(p("imu_gyro_noise_dps").value)
        self._accel_noise = p("imu_accel_noise").value
        self._gps_wander_sigma = p("gps_wander_sigma").value
        self._gps_wander_tau = p("gps_wander_tau").value
        self._gps_noise_sigma = p("gps_noise_sigma").value
        self._gps_vel_noise_sigma = p("gps_vel_noise_sigma").value
        self._gps_last_antenna: tuple[float, float, float] | None = None   # t, x, y
        self._datum_lat = p("datum_lat").value
        self._datum_lon = p("datum_lon").value
        self._gps_bias_x = 0.0
        self._gps_bias_y = 0.0

        self._mag_residual = [v * 1e-6 for v in p("mag_residual_hard_iron_ut").value]
        self._mag_noise = p("mag_noise_ut").value * 1e-6

        self._pack = PackModel(capacity_ah=p("battery_capacity_ah").value,
                               soc=p("battery_initial_soc").value,
                               idle_current_a=p("battery_idle_current_a").value)
        self._esp.bat_voltage = round(self._pack.open_circuit_voltage * 100.0)
        self._tag_visible = bool(p("dock_tag_visible").value)
        # false = the REAL detector reads the marker off the rendered camera
        # (gazebo backend, gazebo.launch.py camera:=true, track_marker_node);
        # this node then must not publish its geometric /detected_dock_pose
        # too — two publishers on one topic do not error, they interleave.
        self._simulate_marker = bool(p("simulate_marker").value)
        self._tag_noise = p("dock_detection_noise_per_m").value
        self._tag_angle_noise = p("dock_detection_angle_noise").value
        self._camera: CameraMount | None = None
        self._render_camera: CameraMount | None = None
        self._gps_offset: tuple[float, float] | None = None

        self._truth_pub = self.create_publisher(Odometry, "ground_truth", 10)
        # ⚠️ An ORACLE, like /ground_truth: the real robot has nothing that can
        # publish this. Nothing in the robot stack may subscribe to it — it
        # exists so tests can ask "did it actually hit something?" instead of
        # inferring it from a frozen pose. Named _truth for that reason.
        self._collision_pub = self.create_publisher(Bool, "collision_truth", 10)
        # imu/data_raw, matching mpu6050_driver: no orientation here.
        # imu_filter_madgwick fuses this with imu/mag into imu/data.
        self._imu_pub = self.create_publisher(Imu, "imu/data_raw", 10)
        self._mag_pub = self.create_publisher(MagneticField, "imu/mag", 10)
        self._gps_pub = self.create_publisher(NavSatFix, "gps/fix", 10)
        self._gps_vel_pub = self.create_publisher(TwistStamped, "gps/vel", 10)
        # TRANSIENT_LOCAL: the map is published once and latched, so a costmap
        # that subscribes later still receives it.
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._obstacle_map_pub = self.create_publisher(OccupancyGrid, "obstacle_map", map_qos)
        self._tf = TransformBroadcaster(self)
        # Pack current, for battery_monitor's fake INA228 (fake_battery:=true).
        self._current_pub = self.create_publisher(Float64, "sim/battery_current", 10)
        # What image_proc's track_marker_node would publish (nav2.launch.py
        # wires that node's tracked_pose to the same name on the robot).
        self._dock_pose_pub = self.create_publisher(PoseStamped, "detected_dock_pose", 10)
        # ⚠️ An ORACLE like /collision_truth: are the contacts touching.
        self._contact_pub = self.create_publisher(Bool, "dock_contact_truth", 10)
        # The camera mount is read off tf rather than copied: robot.urdf.xacro
        # is the one description of where the camera is.
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ⚠️ ALWAYS, even with no obstacles. Nav2's StaticLayer waits for a map
        # before it will let its costmap become usable, so a simulator that
        # stays quiet does not mean "no obstacles" — it means the planner never
        # starts and every goal aborts. Measured: status 6 on every goal until
        # this became unconditional. An empty grid is the honest a priori map
        # of a field with nothing surveyed in it, which is what the costmaps
        # already assumed before A3c.
        if self.get_parameter("publish_obstacle_map").value:
            self._publish_obstacle_map()

        self._last_tick = None
        self.create_timer(TX_PERIOD_S, self._tick)
        rate = self.get_parameter("camera_rate_hz").value
        if rate > 0.0:
            self._image_pub = self.create_publisher(Image, "camera/image_raw", 2)
            self.create_timer(1.0 / rate, self._publish_camera)
        self.create_timer(1.0 / p("imu_rate_hz").value, self._publish_imu)
        self.create_timer(1.0 / p("mag_rate_hz").value, self._publish_mag)
        self.create_timer(1.0 / p("gps_rate_hz").value, self._publish_gps)
        self._kit_port = None
        if p("kit_gnss_link").value:
            from robot_kit.f9p_sim import F9pSim
            from robot_kit.fake_kit import Pty
            from robot_kit.hw import FilePresence

            self._kit_port = Pty(p("kit_gnss_link").value)
            self._kit_f9p = F9pSim(seed=p("seed").value + 7,
                                   time_to_fix_s=p("kit_time_to_fix_s").value)
            self._kit_presence = FilePresence(os.path.join(p("kit_fake_dir").value, "present"))
            self._kit_mount = None
            self._kit_last_antenna = None
            # ⚠️ An ORACLE like /ground_truth: what the fake receiver saw.
            # cfg_writes must stay 0 — the robot never configures the kit's F9P.
            self._kit_oracle_pub = self.create_publisher(String, "sim/kit_f9p", 10)
            self.create_timer(1.0 / p("kit_gnss_rate_hz").value, self._publish_kit_gnss)
        if p("kit_trunks_rate_hz").value > 0.0:
            from robot_kit.hw import FilePresence
            from robot_missions_interfaces.msg import TrunkDetections

            self._trunk_presence = FilePresence(os.path.join(p("kit_fake_dir").value, "present"))
            self._trunk_rng = random.Random(p("seed").value + 11)
            self._trunks_pub = self.create_publisher(TrunkDetections, "kit/trunks", 5)
            self.create_timer(1.0 / p("kit_trunks_rate_hz").value, self._publish_trunks)
        if self._station is not None:
            self.create_timer(1.0 / p("dock_detection_rate_hz").value, self._publish_dock)

    # ---- The world -----------------------------------------------------------
    def _unset_as_empty(self, name: str) -> list:
        """Read a type-declared array parameter that may never have been set.

        Reading an uninitialized one raises rather than returning [], so "no
        obstacles given" gets said once, here, instead of at each call site.
        """
        try:
            return list(self.get_parameter(name).value)
        except ParameterUninitializedException:
            return []

    def _publish_obstacle_map(self) -> None:
        """Latch the world's obstacles as an OccupancyGrid for Nav2's costmaps.

        ⚠️ frame_id is `map`, and that is a DECISION rather than a relabel. The
        coordinates here are ground truth, which lives in `sim_world`; `map` is
        anchored to the navsat datum and carries its GPS error. Publishing them
        as `map` asserts that these obstacles were SURVEYED IN THE SAME DATUM
        the robot navigates in — a field's known rocks, entered in the same
        coordinates the GPS reports. That is how a prior map is actually made,
        and it makes the datum error common-mode: it shifts the map and the
        robot's estimate of itself together, so it cancels rather than showing
        up as survey error.

        What this does NOT model is a map the robot builds from its own
        sensors, where the error is the live localization error and does NOT
        cancel. That needs a simulated range sensor, and the inventory has none
        (wiring-map section 6). So Nav2 gets an a priori map — which is what
        the A3c slice asks for, and no more.
        """
        spec = DEFAULT_GRID
        message = OccupancyGrid()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.resolution = spec.resolution
        message.info.width = spec.width
        message.info.height = spec.height
        message.info.origin.position.x = spec.origin_x
        message.info.origin.position.y = spec.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = build_obstacle_grid(self._obstacles + self._map_only, spec)
        self._obstacle_map_pub.publish(message)

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = TX_PERIOD_S if self._last_tick is None else now - self._last_tick
        self._last_tick = now
        step_once(self._esp, self._world, self._link, now, dt)
        self._step_battery(dt)
        self._publish_truth()
        # Both backends carry a real `collision`: KinematicWorld sets it when
        # the circle test refuses a step, GazeboBackend from hoverbot.sdf's
        # chassis contact sensor. The getattr default is only for a backend
        # that has yet to grow one — it is a fallback, not the gazebo case.
        self._collision_pub.publish(Bool(data=getattr(self._world, "collision", False)))

    def _publish_truth(self) -> None:
        # ⚠️ Say nothing rather than say (0, 0, 0). The gazebo backend's pose is
        # whatever Gazebo last sent, and before the first message that is the
        # origin — indistinguishable from a robot that is up and not moving.
        # An answer key that reads "at the origin, stationary" while the stack
        # is still connecting is worse than no answer key: every localization
        # measurement taken against it is measured against a constant. The
        # kinematic world has no such gap and reports True.
        if not getattr(self._world, "ground_truth_seen", True):
            return

        stamp = self.get_clock().now().to_msg()
        pose = self._world.pose

        msg = Odometry()
        msg.header.stamp = stamp
        # ⚠️ `sim_world`, NOT `map`. They are different frames and conflating them
        # silently poisons every measurement taken with GPS on: navsat_transform's
        # `map` is anchored at the FIRST GPS FIX, so it sits a couple of metres
        # from the sim's true origin — that offset IS the GPS's absolute error.
        # This published "map" until it was caught comparing ground truth against
        # ekf_global and finding metres of disagreement that were really just two
        # different origins wearing the same name.
        msg.header.frame_id = "sim_world"
        msg.child_frame_id = "base_link_truth"
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.orientation = yaw_to_quaternion(pose.yaw)
        msg.twist.twist.linear.x = self._world.v
        msg.twist.twist.angular.z = self._world.omega
        self._truth_pub.publish(msg)

        # A separate frame, never base_link: publishing the true pose as
        # map->base_link would fight the EKF for the same transform and quietly
        # make a broken filter look perfect in RViz. sim_world is likewise
        # disconnected from the robot's tf tree on purpose — the answer key must
        # not be reachable from the frames the robot reasons in.
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "sim_world"
        tf.child_frame_id = "base_link_truth"
        tf.transform.translation.x = pose.x
        tf.transform.translation.y = pose.y
        tf.transform.rotation = yaw_to_quaternion(pose.yaw)
        self._tf.sendTransform(tf)

    def _step_battery(self, dt: float) -> None:
        contact = (bool(self._stations)
                   and getattr(self._world, "ground_truth_seen", True)
                   and any(st.in_contact(self._world.pose) for st in self._stations))
        voltage, current = self._pack.step(dt, self._world.v, self._world.omega, contact)
        # Reported on the next feedback frame — the board samples, the ESP32
        # forwards, a 20 ms lag nobody downstream can see.
        self._esp.bat_voltage = round(voltage * 100.0)
        self._current_pub.publish(Float64(data=current))
        if self._station is not None:
            self._contact_pub.publish(Bool(data=contact))

    def _gps_mount(self) -> tuple[float, float] | None:
        """Where the antenna sits in base_link (x, y), off tf like the camera.

        ⚠️ The fix must be the ANTENNA's position, not base_link's. The real
        NEO-6M measures where it is — on the mast, 0.15 m behind base_link
        (robot.urdf.xacro) — and navsat_transform subtracts that offset to
        recover base_link. Reporting base_link here (as this sim did until the
        site-map stack test caught it) made navsat_transform subtract an offset
        that was never there: `map` came out shifted 0.15 m along the robot's
        heading at the first fix, and every later fix was off by 0.15 m in a
        direction that turned with the robot.
        """
        if self._gps_offset is None:
            try:
                tf = self._tf_buffer.lookup_transform("base_link", "gps_link", Time())
            except TransformException:
                return None            # robot_state_publisher not up yet
            self._gps_offset = (tf.transform.translation.x, tf.transform.translation.y)
        return self._gps_offset

    def _publish_camera(self) -> None:
        from robot_sim.sim_camera import render, render_equirect   # numpy only when on
        p = self.get_parameter
        width, height = int(p("camera_width").value), int(p("camera_height").value)
        # Heights are guesses: small things knee-high, wide ones tree-trunk tall
        # — unless trunk_height_m says the small ones are trunks (6g: 6f's tree
        # was drawn knee-high, a rock a 360° camera on a 2 m mast looks down on).
        trunk = p("trunk_height_m").value
        solids = [(o.x, o.y, o.radius, (trunk or 0.4) if o.radius < 0.4 else 1.5)
                  for o in self._obstacles + self._unsurveyed]
        pose = self._world.pose
        if p("camera_model").value == "equirect":
            mount = self._equirect_mount()
            if mount is None:
                return
            pixels = render_equirect(width, height, mount, (pose.x, pose.y, pose.yaw), solids,
                                     self._lawns(), self._colours())
        else:
            mount = self._rendered_mount()
            if mount is None:
                return
            pixels = render(width, height, mount.hfov, mount.translation, mount.rotation,
                            (pose.x, pose.y, pose.yaw), solids, self._lawns(), self._colours())
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = p("camera_frame").value
        msg.height, msg.width = height, width
        msg.encoding = "rgb8"
        msg.step = width * 3
        msg.data = pixels.tobytes()
        self._image_pub.publish(msg)

    def _lawns(self):
        if not hasattr(self, "_lawn_polygons"):
            from robot_sim.site_world import areas_in_world
            path = self.get_parameter("lawn_file").value
            self._lawn_polygons = areas_in_world(path, self._datum_lat, self._datum_lon) \
                if path else []
        return self._lawn_polygons

    def _colours(self):
        if not hasattr(self, "_palette"):
            from robot_sim.sim_camera import palette
            self._palette = palette(int(self.get_parameter("ground_seed").value))
        return self._palette

    def _equirect_mount(self):
        """(x, y, z, yaw) of the 360° camera in base_link, off tf + the offset."""
        if getattr(self, "_pano_mount", None) is None:
            try:
                tf = self._tf_buffer.lookup_transform(
                    "base_link", self.get_parameter("camera_frame").value, Time())
            except TransformException:
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self._pano_mount = (t.x, t.y, t.z + self.get_parameter("camera_z_offset").value, yaw)
        return self._pano_mount

    def _rendered_mount(self) -> CameraMount | None:
        frame = self.get_parameter("camera_frame").value
        if frame == "camera_optical_link":
            return self._camera_mount()
        if self._render_camera is None:
            try:
                tf = self._tf_buffer.lookup_transform("base_link", frame, Time())
            except TransformException:
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            hfov = self.get_parameter("camera_hfov").value
            self._render_camera = CameraMount(
                translation=(t.x, t.y, t.z), rotation=matrix_from_quaternion(q.x, q.y, q.z, q.w),
                **({"hfov": hfov} if hfov > 0.0 else {}))
        return self._render_camera

    def _camera_mount(self) -> CameraMount | None:
        if self._camera is None:
            try:
                tf = self._tf_buffer.lookup_transform("base_link", "camera_optical_link",
                                                      Time())
            except TransformException:
                return None            # robot_state_publisher not up yet
            t, q = tf.transform.translation, tf.transform.rotation
            self._camera = CameraMount(translation=(t.x, t.y, t.z),
                                       rotation=matrix_from_quaternion(q.x, q.y, q.z, q.w))
        return self._camera

    def _publish_dock(self) -> None:
        """The marker's pose in the camera's optical frame, when it is in view.

        ⚠️ Computed from the TRUE pose. That is the point: it is a relative
        measurement, so docking_server turns it into odom through the EKF's
        transform and the dock lands where the robot's own estimate says —
        which is how the survey error of the dock database gets corrected."""
        if (not self._simulate_marker or not self._tag_visible
                or not getattr(self._world, "ground_truth_seen", True)):
            return
        mount = self._camera_mount()
        if mount is None:
            return
        # Every station carries tag 0 (as the real ones do): the detector
        # reports the one it sees — the nearest when two are in view.
        sightings = [seen for seen in (st.tag_in_camera(self._world.pose, mount)
                                       for st in self._stations) if seen is not None]
        if not sightings:
            return
        seen = min(sightings, key=lambda m: m[0][0] ** 2 + m[0][1] ** 2 + m[0][2] ** 2)
        (x, y, z), (qx, qy, qz, qw) = seen
        distance = math.sqrt(x * x + y * y + z * z)
        sigma = self._tag_noise * distance
        rotation = matrix_from_quaternion(qx, qy, qz, qw)
        # Yaw error of the marker about the camera's vertical (optical y).
        a = self._rng.gauss(0.0, self._tag_angle_noise)
        about_y = ((math.cos(a), 0.0, math.sin(a)), (0.0, 1.0, 0.0),
                   (-math.sin(a), 0.0, math.cos(a)))
        qx, qy, qz, qw = quaternion_from_matrix(mat_mul(about_y, rotation))

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical_link"
        msg.pose.position.x = x + self._rng.gauss(0.0, sigma)
        msg.pose.position.y = y + self._rng.gauss(0.0, sigma)
        msg.pose.position.z = z + self._rng.gauss(0.0, sigma)
        msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
        msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
        self._dock_pose_pub.publish(msg)

    # ---- Fake sensors --------------------------------------------------------
    def _publish_imu(self) -> None:
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"
        # Same contract as the real driver: 6-axis, so no orientation at all.
        msg.orientation_covariance[0] = -1.0
        rate = self._world.omega + self._gyro_bias + self._rng.gauss(0.0, self._gyro_noise)
        # Saturate like the chip. Not cosmetic: gz-sim 8.11.0 could feed ~628
        # rad/s through here for one sample, and ekf_local, trusting the gyro
        # ~500x over the wheels, keeps the heading step that integrates to — a
        # stand-in spike left up to 161 deg (A3e).
        msg.angular_velocity.z = max(-self._gyro_full_scale,
                                     min(self._gyro_full_scale, rate))
        msg.linear_acceleration.x = self._world.accel_x + self._rng.gauss(0.0, self._accel_noise)
        msg.linear_acceleration.z = STANDARD_GRAVITY + self._rng.gauss(0.0, self._accel_noise)
        for axis in range(3):
            msg.angular_velocity_covariance[axis * 4] = max(self._gyro_noise ** 2, 1e-4)
            msg.linear_acceleration_covariance[axis * 4] = max(self._accel_noise ** 2, 1e-2)
        self._imu_pub.publish(msg)

    def _publish_mag(self) -> None:
        """The earth's field in the robot's frame, post-calibration.

        REP-103: yaw 0 = facing east, so the earth's horizontal field (pointing
        north) lies along +y. Turning the robot by yaw rotates the field by -yaw
        in the body frame — which is precisely the signal that makes the heading
        observable, and the thing the 6-axis IMU could never provide.
        """
        yaw = self._world.pose.yaw
        msg = MagneticField()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "mag_link"
        # ⚠️ The field is NOT recomputed here. This node used to carry its own
        # copy of the rotation, qmc5883l_driver's fake_bus carried another, and
        # both had the same sign flipped — the mirrored earth of A6, which cost
        # weeks of blaming Nav2. One definition, in earth_field; this node only
        # adds the residual hard iron and the noise on top.
        truth = earth_field.field_in_body_frame(yaw)
        msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z = (
            component + residual + self._rng.gauss(0.0, self._mag_noise)
            for component, residual in zip(truth, self._mag_residual)
        )
        msg.magnetic_field_covariance[0] = -1.0
        self._mag_pub.publish(msg)

    def _publish_gps(self) -> None:
        mount = self._gps_mount()
        if mount is None:
            return                     # no fix yet rather than a wrong one
        dt = 1.0 / self.get_parameter("gps_rate_hz").value
        # Ornstein-Uhlenbeck: pulls back toward zero over gps_wander_tau, with
        # the driving noise scaled so the steady-state std lands on wander_sigma.
        drive = self._gps_wander_sigma * math.sqrt(2.0 / self._gps_wander_tau)
        for attr in ("_gps_bias_x", "_gps_bias_y"):
            bias = getattr(self, attr)
            bias += -bias / self._gps_wander_tau * dt + drive * math.sqrt(dt) * self._rng.gauss(0, 1)
            setattr(self, attr, bias)

        pose = self._world.pose
        antenna_x = pose.x + mount[0] * math.cos(pose.yaw) - mount[1] * math.sin(pose.yaw)
        antenna_y = pose.y + mount[0] * math.sin(pose.yaw) + mount[1] * math.cos(pose.yaw)
        east = antenna_x + self._gps_bias_x + self._rng.gauss(0, self._gps_noise_sigma)
        north = antenna_y + self._gps_bias_y + self._rng.gauss(0, self._gps_noise_sigma)

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "gps_link"
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        # Flat-earth around the datum. Fine over the tens of metres this robot
        # will ever cover; navsat_transform does the real projection anyway.
        msg.latitude = self._datum_lat + math.degrees(north / EARTH_RADIUS_M)
        msg.longitude = self._datum_lon + math.degrees(
            east / (EARTH_RADIUS_M * math.cos(math.radians(self._datum_lat)))
        )
        msg.altitude = 0.0
        # Report the white noise only. A receiver cannot see its own wander —
        # claiming the true total error here would hand the EKF information the
        # real NEO-6M never provides.
        var = self._gps_noise_sigma ** 2
        msg.position_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var * 4]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._gps_pub.publish(msg)

        # The antenna's TRUE motion since the last fix — not world.v, which a
        # rock that refuses the step does not zero (that is the stall). Over
        # the elapsed time, not 1/rate: a timer late under CI load is not speed.
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._gps_last_antenna is not None and now > self._gps_last_antenna[0]:
            last_t, last_x, last_y = self._gps_last_antenna
            vel = TwistStamped()
            vel.header.stamp = msg.header.stamp
            vel.header.frame_id = "gps_link"
            sigma = self._gps_vel_noise_sigma
            vel.twist.linear.x = (antenna_x - last_x) / (now - last_t) + self._rng.gauss(0, sigma)
            vel.twist.linear.y = (antenna_y - last_y) / (now - last_t) + self._rng.gauss(0, sigma)
            self._gps_vel_pub.publish(vel)
        self._gps_last_antenna = (now, antenna_x, antenna_y)

    def _publish_kit_gnss(self) -> None:
        """The kit antenna's fix, from the chip's calibration via TF.

        The antenna's position is looked up as base_link -> kit_gnss, which
        only exists once kit_manager has read the (fake) chip and published
        kit_mount -> kit_gnss. So a broken calibration chain — wrong frame
        names, a mount in the wrong place, a chip never read — shows up here
        as no fix or a wrong one, exactly as it would on the robot."""
        import json

        now = self.get_clock().now().nanoseconds * 1e-9
        self._kit_f9p.feed(self._kit_port.read(), now)
        if not self._kit_presence.read():
            self._kit_mount = None          # unplugged: the USB device is gone
            self._kit_last_antenna = None
            return
        if self._kit_mount is None:
            try:
                tf = self._tf_buffer.lookup_transform("base_link", "kit_gnss", Time())
            except TransformException:
                return
            t = tf.transform.translation
            self._kit_mount = (t.x, t.y, t.z)
        mx, my, mz = self._kit_mount
        pose = self._world.pose
        x = pose.x + mx * math.cos(pose.yaw) - my * math.sin(pose.yaw)
        y = pose.y + mx * math.sin(pose.yaw) + my * math.cos(pose.yaw)
        vel_e = vel_n = 0.0
        if self._kit_last_antenna is not None and now > self._kit_last_antenna[0]:
            last_t, last_x, last_y = self._kit_last_antenna
            vel_e, vel_n = (x - last_x) / (now - last_t), (y - last_y) / (now - last_t)
        self._kit_last_antenna = (now, x, y)
        lat = self._datum_lat + math.degrees(y / EARTH_RADIUS_M)
        lon = self._datum_lon + math.degrees(
            x / (EARTH_RADIUS_M * math.cos(math.radians(self._datum_lat))))
        fix = self._kit_f9p.nav_pvt(now, lat, lon, mz, vel_e=vel_e, vel_n=vel_n)
        from robot_kit.ubx import encode_nav_pvt, solution_name

        self._kit_port.write(encode_nav_pvt(fix))
        self._kit_oracle_pub.publish(String(data=json.dumps({
            "solution": solution_name(fix), "cfg_writes": self._kit_f9p.cfg_writes,
            "rtcm_frames": self._kit_f9p.rtcm_frames})))

    def _publish_trunks(self) -> None:
        from robot_kit.trunk_sim import detect
        from robot_missions_interfaces.msg import TrunkDetections

        if not self._trunk_presence.read():
            return
        try:
            tf = self._tf_buffer.lookup_transform("base_link", "kit_cam360", Time())
        except TransformException:
            return                      # chip not read yet: no camera to see with
        t, q = tf.transform.translation, tf.transform.rotation
        cam_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        pose = self._world.pose
        cx = pose.x + t.x * math.cos(pose.yaw) - t.y * math.sin(pose.yaw)
        cy = pose.y + t.x * math.sin(pose.yaw) + t.y * math.cos(pose.yaw)
        trunks = [(o.x, o.y, o.radius) for o in self._bumpable]
        found = detect((cx, cy, t.z, pose.yaw + cam_yaw), trunks, self._trunk_rng)
        msg = TrunkDetections()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "kit_cam360"
        msg.bearing = [float(d.bearing) for d in found]
        msg.depression = [float(d.depression) for d in found]
        msg.confidence = [float(d.confidence) for d in found]
        self._trunks_pub.publish(msg)

    def destroy_node(self) -> bool:
        if self._kit_port is not None:
            self._kit_port.close()
        self._link.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = SimNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
