#!/usr/bin/env python3

"""
Monocular SLAM to ArduSub bridge
"""

import math
from typing import List

import builtin_interfaces.msg
import geometry_msgs.msg
import orb_slam3_msgs.msg
import pymavlink.dialects.v20.ardupilotmega as apm
import pymavlink.mavutil
import rcl_interfaces.srv
import rclpy
import rclpy.node
import rclpy.time
import tf2_ros
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter

import orca_msgs.msg
from orca_bridge import geometry, slam, sub


def stamp_to_s(stamp: builtin_interfaces.msg.Time) -> float:
    """Convert builtin_interfaces.msg.Time to seconds since the epoch"""
    return stamp.sec + stamp.nanosec / 1e9


def time_to_s(time: rclpy.time.Time) -> float:
    """Convert rclpy.time.Time to seconds since the epoch"""
    return time.nanoseconds / 1e9


def stamp_to_time(stamp: builtin_interfaces.msg.Time) -> rclpy.time.Time:
    """Convert builtin_interfaces.msg.Time to rclpy.time.Time"""
    return rclpy.time.Time(seconds=stamp.sec, nanoseconds=stamp.nanosec)


class MonoSlamBridge(rclpy.node.Node):
    """Monocular SLAM bridge"""

    # MAVLink connection parameters
    SOURCE_SYSTEM = 200
    SOURCE_COMPONENT = apm.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY  # 197

    # Aux function IDs
    AUX_FUNC_ENABLE_SLAM = 1

    def __init__(self):
        super().__init__('slam_bridge')

        # Expected frame rate
        self.frame_rate = self.declare_parameter('frame_rate', 10).get_parameter_value().integer_value

        # Duration before freezing the scale factor (s)
        self.scale_freeze_duration = (
            self.declare_parameter('scale_freeze_duration', 5.0).get_parameter_value().double_value
        )

        # Max delta for position and rotation to be considered an outlier
        self.max_delta_pos = self.declare_parameter('max_delta_pos', 0.5).get_parameter_value().double_value
        self.max_delta_rot = self.declare_parameter('max_delta_rot', math.pi / 6).get_parameter_value().double_value

        # Monocular-Inertial (mono_imu) mode parameters
        self.mono_imu = self.declare_parameter('mono_imu', False).get_parameter_value().bool_value
        self.mono_imu_max_delta_pos = (
            self.declare_parameter('mono_imu_max_delta_pos', 0.20).get_parameter_value().double_value
        )
        self.viba_reanchor_duration = (
            self.declare_parameter('viba_reanchor_duration', 50.0).get_parameter_value().double_value
        )

        # Use VISION_POSITION_ESTIMATE (VPE) instead of VISION_POSITION_DELTA (VPD)
        self.use_vpe = self.declare_parameter('use_vpe', False).get_parameter_value().bool_value
        self.vpe_reset_counter: int = 0
        self.last_map_id: int | None = None
        self.add_on_set_parameters_callback(self.parameters_callback)

        # Static transform slam -> world (identity in mono_imu since ORB_SLAM3 world already has +Z up)
        self.t_slam_world = geometry.Pose()
        if not self.mono_imu:
            self.t_slam_world.set_euler(math.pi, 0, 0)

        # Static transform base_link (base) -> camera_link (link) should be available, listen for it
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.t_link_base = None

        # ArduSub state
        self.sub = sub.Sub()

        # SLAM state
        self.maps = slam.SlamMaps()
        self.tracking = False

        # Open a mavlink connection
        mav_device = self.declare_parameter('mav_device', 'udpin:0.0.0.0:14551').get_parameter_value().string_value
        self.conn = pymavlink.mavutil.mavlink_connection(
            mav_device, source_system=MonoSlamBridge.SOURCE_SYSTEM, source_component=MonoSlamBridge.SOURCE_COMPONENT
        )

        # Wait for a heartbeat
        self.get_logger().info(f'Waiting for heartbeat on {mav_device}...')
        self.conn.wait_heartbeat()
        self.get_logger().info(
            f'Heartbeat received from system (system {self.conn.target_system} component {self.conn.target_component})'
        )

        # Subscriptions
        # Set queue length to 1 so we don't process stale data
        self.slam_sub = self.create_subscription(orb_slam3_msgs.msg.SlamStatus, 'slam_status', self.slam_callback, 1)

        # Publishers
        self.bridge_status_pub = self.create_publisher(orca_msgs.msg.BridgeStatus, 'bridge_status', 10)
        self.ekf_pose_pub = self.create_publisher(geometry_msgs.msg.PoseStamped, 'ekf_pose', 10)
        self.ekf_status_pub = self.create_publisher(orca_msgs.msg.EkfStatusReport, 'ekf_status_report', 10)
        self.heartbeat_pub = self.create_publisher(orca_msgs.msg.Heartbeat, 'heartbeat', 10)
        self.slam_delta_pub = self.create_publisher(geometry_msgs.msg.PoseStamped, 'slam_delta', 10)
        self.slam_pose_pub = self.create_publisher(geometry_msgs.msg.PoseStamped, 'slam_pose', 10)
        self.system_time_pub = self.create_publisher(orca_msgs.msg.SystemTime, 'system_time', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Service clients
        slam_node_name = 'orb_slam3_mono_imu_node' if self.mono_imu else 'orb_slam3_mono_node'
        self.mono_param_client = self.create_client(
            rcl_interfaces.srv.SetParameters, f'/{slam_node_name}/set_parameters'
        )

        # Manage state on a 10 Hz timer
        self.timer = self.create_timer(0.1, self.timer_callback)

        # Publish static transforms
        self.publish_static_transforms()

        self.get_logger().info('SLAM bridge ready')

    def publish_static_transforms(self):
        """Publish static transforms. Call this once."""

        self.tf_static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)

        tf_msg = geometry_msgs.msg.TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()

        tf_msg.header.frame_id = 'slam'
        tf_msg.child_frame_id = 'world'
        tf_msg.transform = self.t_slam_world.to_transform_msg()
        self.tf_static_broadcaster.sendTransform(tf_msg)

        tf_msg.header.frame_id = 'camera_link'
        tf_msg.child_frame_id = 'camera_sensor'
        tf_msg.transform = geometry.Pose.T_FLU_OPENCV.to_transform_msg()
        self.tf_static_broadcaster.sendTransform(tf_msg)

    def parameters_callback(self, params: List[Parameter]) -> SetParametersResult:
        for param in params:
            if param.name == 'use_vpe':
                new_use_vpe = bool(param.value)
                if new_use_vpe != self.use_vpe:
                    self.get_logger().info(f'Switching use_vpe from {self.use_vpe} to {new_use_vpe}')
                    self.use_vpe = new_use_vpe
                    if self.use_vpe:
                        self.vpe_reset_counter = (self.vpe_reset_counter + 1) % 256
        return SetParametersResult(successful=True)

    def set_enable_slam(self, enable: bool) -> bool:
        """Enable or disable SLAM on orb_slam3_mono_node."""
        if not self.mono_param_client.service_is_ready():
            self.get_logger().warn('SLAM parameter service is not ready')
            return False
        self.get_logger().info(f'{"Enabling" if enable else "Disabling"} SLAM')
        req = rcl_interfaces.srv.SetParameters.Request()
        req.parameters = [Parameter('enable_slam', Parameter.Type.BOOL, enable).to_parameter_msg()]
        self.mono_param_client.call_async(req)
        return True

    def send_command_ack(self, msg, result: int):
        """Send a COMMAND_ACK back to the sender of a COMMAND_LONG."""
        self.conn.mav.command_ack_send(
            msg.command,
            result,
            0,  # progress
            0,  # result_param2
            msg.get_srcSystem(),
            msg.get_srcComponent(),
        )

    def handle_command_long(self, msg):
        """Handle incoming MAVLink COMMAND_LONG messages targeted at this component."""
        if msg.target_system != self.SOURCE_SYSTEM or msg.target_component not in (
            apm.MAV_COMP_ID_ALL,
            self.SOURCE_COMPONENT,
        ):
            return

        if msg.command != apm.MAV_CMD_DO_AUX_FUNCTION:
            if msg.target_component == self.SOURCE_COMPONENT:
                self.get_logger().warn(f'Unsupported COMMAND_LONG command={msg.command}')
                self.send_command_ack(msg, apm.MAV_RESULT_UNSUPPORTED)
            return

        if not (math.isfinite(msg.param1) and math.isfinite(msg.param2)):
            self.get_logger().warn(f'Invalid MAV_CMD_DO_AUX_FUNCTION params: param1={msg.param1}, param2={msg.param2}')
            self.send_command_ack(msg, apm.MAV_RESULT_DENIED)
            return

        aux_func = int(round(msg.param1))
        switch_pos = int(round(msg.param2))
        if aux_func != self.AUX_FUNC_ENABLE_SLAM:
            self.get_logger().warn(f'Unsupported AUX_FUNC {aux_func}')
            self.send_command_ack(msg, apm.MAV_RESULT_UNSUPPORTED)
            return

        if switch_pos == 2:
            accepted = self.set_enable_slam(True)
            self.send_command_ack(msg, apm.MAV_RESULT_ACCEPTED if accepted else apm.MAV_RESULT_TEMPORARILY_REJECTED)
        elif switch_pos == 0:
            accepted = self.set_enable_slam(False)
            self.send_command_ack(msg, apm.MAV_RESULT_ACCEPTED if accepted else apm.MAV_RESULT_TEMPORARILY_REJECTED)
        else:
            self.get_logger().warn(f'Unsupported AUX_FUNC {aux_func} switch position {switch_pos}')
            self.send_command_ack(msg, apm.MAV_RESULT_DENIED)

    def set_ekf_sources(self, slam_tracking: bool):
        """
        Change the EKF source set to use SLAM (set 1) or no XY source (set 2).
        See the EK3_SRCn_xxxXY parameters in orca_bringup/config/sub.parm
        """
        self.conn.mav.send(
            apm.MAVLink_command_int_message(
                1, 1, 0, apm.MAV_CMD_SET_EKF_SOURCE_SET, 0, 0, 1 if slam_tracking else 2, 0, 0, 0, 0, 0, 0
            )
        )

    def is_outlier(self, delta_p, delta_e) -> bool:
        """Return true if the delta is too great."""

        # Calculate magnitude of position delta
        delta_pos = math.sqrt(delta_p[0] ** 2 + delta_p[1] ** 2 + delta_p[2] ** 2)

        # Ensure angles are within (-pi, pi] for comparison
        delta_roll = math.fmod(delta_e[0] + math.pi, 2 * math.pi) - math.pi
        delta_pitch = math.fmod(delta_e[1] + math.pi, 2 * math.pi) - math.pi
        delta_yaw = math.fmod(delta_e[2] + math.pi, 2 * math.pi) - math.pi

        if delta_pos > self.max_delta_pos:
            self.get_logger().warn(f'Outlier: pos_delta={delta_pos:.3f}m (max {self.max_delta_pos:.3f}m)')
            return True

        if abs(delta_roll) > self.max_delta_rot:
            self.get_logger().warn(
                f'Outlier: roll_delta={math.degrees(delta_roll):.3f}deg (max {math.degrees(self.max_delta_rot):.3f}deg)'
            )
            return True

        if abs(delta_pitch) > self.max_delta_rot:
            self.get_logger().warn(
                f'Outlier: pitch_delta={math.degrees(delta_pitch):.3f}deg (max {math.degrees(self.max_delta_rot):.3f}deg)'
            )
            return True

        if abs(delta_yaw) > self.max_delta_rot:
            self.get_logger().warn(
                f'Outlier: yaw_delta={math.degrees(delta_yaw):.3f}deg (max {math.degrees(self.max_delta_rot):.3f}deg)'
            )
            return True

        return False

    def is_mono_imu_step(self, delta_p, delta_e) -> bool:
        """Return true if a 1-frame step in mono_imu mode exceeds the inertial BA jump threshold."""
        delta_pos = math.sqrt(delta_p[0] ** 2 + delta_p[1] ** 2 + delta_p[2] ** 2)
        delta_roll = (delta_e[0] + math.pi) % (2 * math.pi) - math.pi
        delta_pitch = (delta_e[1] + math.pi) % (2 * math.pi) - math.pi
        delta_yaw = (delta_e[2] + math.pi) % (2 * math.pi) - math.pi

        return (
            delta_pos > self.mono_imu_max_delta_pos
            or abs(delta_roll) > self.max_delta_rot
            or abs(delta_pitch) > self.max_delta_rot
            or abs(delta_yaw) > self.max_delta_rot
        )

    def publish_bridge_status(self, stamp, flags):
        bridge_status_msg = orca_msgs.msg.BridgeStatus()
        bridge_status_msg.header.stamp = stamp
        bridge_status_msg.header.frame_id = 'map'
        bridge_status_msg.flags = flags
        if self.maps.current_map is not None:
            bridge_status_msg.sonar_rf = self.maps.current_map.sonar_rf
            bridge_status_msg.slam_rf = self.maps.current_map.slam_rf
            bridge_status_msg.scale = self.maps.current_map.scale
        self.bridge_status_pub.publish(bridge_status_msg)

    def slam_callback(self, msg: orb_slam3_msgs.msg.SlamStatus):
        # ----------
        # Wait for everything to warm up
        # ----------

        flags = 0

        # Wait for static transform to be published
        if self.t_link_base is None:
            # now = self.get_clock().now()
            msg_time = stamp_to_time(msg.header.stamp)
            if self.tf_buffer.can_transform('camera_link', 'base_link', msg_time):
                t_link_base = self.tf_buffer.lookup_transform('camera_link', 'base_link', msg_time)
                self.t_link_base = geometry.Pose.from_transform_msg(t_link_base.transform)
            else:
                self.get_logger().warn(
                    'Cannot get tf from base_link to camera_link, dropping slam message', throttle_duration_sec=1.0
                )
                flags |= orca_msgs.msg.BridgeStatus.WAIT_TRANSFORMS

        # Wait for sonar rangefinder readings (only needed for scale in mono mode)
        if not self.mono_imu and self.sub.sonar_rf_distance is None:
            self.get_logger().warn('Sonar rangefinder not available, dropping slam message', throttle_duration_sec=1.0)
            flags |= orca_msgs.msg.BridgeStatus.WAIT_SONAR_RF

        # Wait for the EKF to generate a good pose
        if self.sub.ekf_other():
            self.get_logger().warn('EKF not healthy, dropping slam message', throttle_duration_sec=1.0)
            flags |= orca_msgs.msg.BridgeStatus.WAIT_EKF

        # ----------
        # Update SLAM state
        # ----------

        # Clear cached maps if ORB_SLAM3 reset back to pre-map states (so map_id=0 can be cleanly recreated)
        if msg.tracking_state in (
            orb_slam3_msgs.msg.SlamStatus.TRACKING_NO_IMAGES_YET,
            orb_slam3_msgs.msg.SlamStatus.TRACKING_NOT_INITIALIZED,
        ):
            if self.maps.current_map is not None:
                self.maps.reset()
                if self.last_map_id is not None:
                    self.last_map_id = -1

        # Wait for ORB_SLAM3 to create a map and start tracking (plus IMU init in mono_imu mode)
        slam_tracking_ok = msg.tracking_state == orb_slam3_msgs.msg.SlamStatus.TRACKING_OK
        if not slam_tracking_ok:
            flags |= orca_msgs.msg.BridgeStatus.WAIT_SLAM
        elif self.mono_imu and not msg.imu_initialized:
            self.get_logger().info('Waiting for ORB_SLAM3 IMU initialization', throttle_duration_sec=1.0)
            flags |= orca_msgs.msg.BridgeStatus.WAIT_IMU

        if not slam_tracking_ok or (self.mono_imu and not msg.imu_initialized):
            if self.tracking:
                self.tracking = False
                self.get_logger().info('Tracking stopped')

                # The EKF will stop getting VPD messages. For a while it will rely on the IMU to generate the XY
                # position, but after ~6s it will time out and switch to const_pos mode. It appears that we can speed
                # this process up a bit by changing the EKF source set to remove the POSXY and VELXY inputs.
                self.set_ekf_sources(slam_tracking=False)

        if flags:
            # Nothing to do
            self.publish_bridge_status(msg.header.stamp, flags)
            return

        if not self.tracking:
            self.tracking = True
            self.get_logger().info('Tracking started')

            # Start sending VPD messages. Tell the EKF to use them
            self.set_ekf_sources(slam_tracking=True)

        self.maps.update(
            msg,
            self.sub,
            self.t_link_base,  # type: ignore
            self.t_slam_world,
            self.get_logger(),
            scale_freeze_duration=self.scale_freeze_duration,
            mono_imu=self.mono_imu,
        )

        current_map = self.maps.current_map
        if current_map is None:
            return

        if self.last_map_id is None or self.last_map_id != current_map.map_id:
            if self.last_map_id is not None:
                self.vpe_reset_counter = (self.vpe_reset_counter + 1) % 256
            self.last_map_id = current_map.map_id

        # ----------
        # We have t_world_camera, use this to find map -> base.
        # This will give us 2 map -> base transforms: one from the EKF, one from the SLAM map
        # ----------

        # We are given the pose of the camera sensor in the world frame (unscaled in mono, metric in mono_imu)
        t_world_camera = geometry.Pose.from_pose_msg(msg.pose)

        # Find the pose of the camera sensor in the SLAM map frame
        t_slam_camera = self.t_slam_world.mult(t_world_camera)

        # Find the pose of camera_link (ENU) in the SLAM map frame
        t_slam_link = t_slam_camera.mult(geometry.Pose.T_OPENCV_FLU)

        # Find the pose of the base link (the ROV) in the SLAM map frame
        t_slam_base = t_slam_link.mult(self.t_link_base)

        # Calculate the unscaled delta from the previous pose
        had_prev_pose = current_map.t_slam_base is not None
        if not had_prev_pose:
            delta_unscaled = geometry.Pose()
        else:
            delta_unscaled = geometry.Pose.delta_pose(current_map.t_slam_base, t_slam_base)  # type: ignore

        # Scale deltas, not poses: scale translation by current_map.scale
        scale = current_map.scale
        delta_p = (
            delta_unscaled.p[0] * scale,
            delta_unscaled.p[1] * scale,
            delta_unscaled.p[2] * scale,
        )
        delta_e = delta_unscaled.get_euler()
        delta = geometry.Pose(p=delta_p, q=delta_unscaled.q)

        t_slam_base_scaled = geometry.Pose(
            p=(t_slam_base.p[0] * scale, t_slam_base.p[1] * scale, t_slam_base.p[2] * scale),
            q=t_slam_base.q,
        )

        # Handle map changes (loop closure) and mono_imu inertial BA jumps
        is_map_jump = had_prev_pose and (msg.map_changed or (self.mono_imu and self.is_mono_imu_step(delta_p, delta_e)))
        if is_map_jump:
            flags |= orca_msgs.msg.BridgeStatus.SKIP_MAP_CHANGE
            delta = geometry.Pose()
            elapsed_s = stamp_to_s(msg.header.stamp) - current_map.init_stamp_s
            if self.mono_imu and not msg.map_changed and elapsed_s < self.viba_reanchor_duration:
                t_map_base_ekf = self.sub.t_map_base_ned.ned_to_enu_standard()
                current_map.reanchor_map_slam(t_map_base_ekf, t_slam_base_scaled)
                self.get_logger().info(
                    f'Map/VIBA step at +{elapsed_s:.1f}s: skipped VPD and re-anchored t_map_slam to EKF'
                )
            else:
                self.vpe_reset_counter = (self.vpe_reset_counter + 1) % 256
                self.get_logger().info(
                    f'Map change at +{elapsed_s:.1f}s: skipped VPD, vpe_reset_counter={self.vpe_reset_counter}'
                )
        elif self.is_outlier(delta_p, delta_e):
            # Detect outliers, but allow them
            flags |= orca_msgs.msg.BridgeStatus.OK_OUTLIER

        # Save the current unscaled slam->base transform
        current_map.update_pose(t_slam_base)

        # Find the pose of the base link (the ROV) in the map frame using scaled absolute pose
        t_map_base = current_map.t_map_slam.mult(t_slam_base_scaled)

        # ----------
        # Send a VISION_POSITION_DELTA (VPD) or VISION_POSITION_ESTIMATE (VPE) message to ArduSub
        # ----------

        if self.use_vpe:
            t_map_base_ned = t_map_base.enu_to_ned_standard()
            p_ned = t_map_base_ned.p
            roll, pitch, yaw = t_map_base_ned.get_euler()
            usec = int(stamp_to_s(msg.header.stamp) * 1e6)

            self.conn.mav.vision_position_estimate_send(
                usec,
                float(p_ned[0]),
                float(p_ned[1]),
                float(p_ned[2]),
                float(roll),
                float(pitch),
                float(yaw),
                (0.0,) * 21,
                self.vpe_reset_counter,
            )
        elif not is_map_jump:
            # Convert FLU (forward, left, up) to FRD (forward, right, down)
            delta_p_frd = (delta_p[0], -delta_p[1], -delta_p[2])
            delta_e_frd = (delta_e[0], -delta_e[1], -delta_e[2])

            self.conn.mav.vision_position_delta_send(
                0,  # time_usec (not used)
                1000000 // self.frame_rate,  # delta usec
                delta_e_frd,
                delta_p_frd,
                100,  # confidence, assume 100%
            )

        # Publish the map -> slam transform
        tf_msg = geometry_msgs.msg.TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = 'map'
        tf_msg.child_frame_id = 'slam'
        tf_msg.transform = current_map.t_map_slam.to_transform_msg()
        self.tf_broadcaster.sendTransform(tf_msg)

        # Publish the ROV pose as determined by ORB_SLAM3
        slam_pose_stamped_msg = geometry_msgs.msg.PoseStamped()
        slam_pose_stamped_msg.header.stamp = msg.header.stamp
        slam_pose_stamped_msg.header.frame_id = 'map'
        slam_pose_stamped_msg.pose = t_map_base.to_pose_msg()
        self.slam_pose_pub.publish(slam_pose_stamped_msg)

        # Publish the SLAM delta
        slam_delta_stamped_msg = geometry_msgs.msg.PoseStamped()
        slam_delta_stamped_msg.header.stamp = msg.header.stamp
        slam_delta_stamped_msg.header.frame_id = 'base_link'
        slam_delta_stamped_msg.pose = delta.to_pose_msg()
        self.slam_delta_pub.publish(slam_delta_stamped_msg)

        # Publish a status message
        self.publish_bridge_status(msg.header.stamp, flags)

    def timer_callback(self):
        """Update ArduSub state and publish the results."""

        now = self.get_clock().now()
        now_stamp = now.to_msg()
        now_s = time_to_s(now)

        # Update ArduSub state and process incoming commands
        self.sub.update(self.conn, now_s, self.get_logger(), on_command_long=self.handle_command_long)

        # Republish EKF_STATUS_REPORT
        ekf_status_msg = orca_msgs.msg.EkfStatusReport()
        ekf_status_msg.header.stamp = now_stamp
        ekf_status_msg.header.frame_id = 'map'
        ekf_status_msg.flags = self.sub.ekf_status_report.flags
        ekf_status_msg.velocity_variance = self.sub.ekf_status_report.velocity_variance
        ekf_status_msg.pos_horiz_variance = self.sub.ekf_status_report.pos_horiz_variance
        ekf_status_msg.pos_vert_variance = self.sub.ekf_status_report.pos_vert_variance
        ekf_status_msg.compass_variance = self.sub.ekf_status_report.compass_variance
        ekf_status_msg.terrain_alt_variance = self.sub.ekf_status_report.terrain_alt_variance
        ekf_status_msg.airspeed_variance = self.sub.ekf_status_report.airspeed_variance
        self.ekf_status_pub.publish(ekf_status_msg)

        # Republish HEARTBEAT
        heartbeat_msg = orca_msgs.msg.Heartbeat()
        heartbeat_msg.header.stamp = now_stamp
        heartbeat_msg.header.frame_id = 'map'
        heartbeat_msg.type = self.sub.heartbeat.type
        heartbeat_msg.autopilot = self.sub.heartbeat.autopilot
        heartbeat_msg.base_mode = self.sub.heartbeat.base_mode
        heartbeat_msg.custom_mode = self.sub.heartbeat.custom_mode
        heartbeat_msg.system_status = self.sub.heartbeat.system_status
        heartbeat_msg.mavlink_version = self.sub.heartbeat.mavlink_version
        self.heartbeat_pub.publish(heartbeat_msg)

        # Republish SYSTEM_TIME
        system_time_msg = orca_msgs.msg.SystemTime()
        system_time_msg.header.stamp = now_stamp
        system_time_msg.header.frame_id = 'map'
        system_time_msg.time_unix_usec = self.sub.system_time.time_unix_usec
        system_time_msg.time_boot_ms = self.sub.system_time.time_boot_ms
        self.system_time_pub.publish(system_time_msg)

        # Publish the ROV pose as determined by the ArduSub EKF
        t_map_base_from_ekf = self.sub.t_map_base_ned.ned_to_enu_standard()  # Swaps axes and applies 90d yaw rotation
        ekf_pose_stamped_msg = geometry_msgs.msg.PoseStamped()
        ekf_pose_stamped_msg.header.stamp = now_stamp
        ekf_pose_stamped_msg.header.frame_id = 'map'
        ekf_pose_stamped_msg.pose = t_map_base_from_ekf.to_pose_msg()
        self.ekf_pose_pub.publish(ekf_pose_stamped_msg)

        # Publish map -> base_link, note that this is from the EKF, not the SLAM pose
        tf_msg = geometry_msgs.msg.TransformStamped()
        tf_msg.header.stamp = now_stamp
        tf_msg.header.frame_id = 'map'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform = t_map_base_from_ekf.to_transform_msg()
        self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MonoSlamBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
