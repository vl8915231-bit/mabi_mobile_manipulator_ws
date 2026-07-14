#!/usr/bin/env python3

import math
from typing import List, Optional, Sequence, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from ocs2_msgs.msg import MpcInput, MpcObservation, MpcState, MpcTargetTrajectories
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    half_yaw = 0.5 * yaw
    return 0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)


def make_point(values: Sequence[float]) -> Point:
    point = Point()
    point.x = float(values[0])
    point.y = float(values[1])
    point.z = float(values[2])
    return point


class MabiEndEffectorWaypointPublisher(Node):
    def __init__(self) -> None:
        super().__init__("mabi_ee_waypoint_publisher")

        self.declare_parameter("target_topic", "mobile_manipulator_mpc_target")
        self.declare_parameter("observation_topic", "mobile_manipulator_mpc_observation")
        self.declare_parameter("marker_topic", "mobile_manipulator/ee_waypoint_markers")
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("ee_frame", "WRIST_2")
        self.declare_parameter("seconds_per_segment", 4.0)
        self.declare_parameter("publish_period", 0.5)
        self.declare_parameter("publish_once", True)
        self.declare_parameter("loop", False)
        self.declare_parameter("sequential", True)
        self.declare_parameter("reach_tolerance", 0.18)
        self.declare_parameter("waypoint_timeout", 0.0)
        self.declare_parameter("refresh_active_target", True)
        self.declare_parameter("active_target_refresh_period", 1.0)
        self.declare_parameter("stalled_input_norm", 0.03)
        self.declare_parameter("stalled_duration", 4.0)
        self.declare_parameter("stalled_reach_tolerance", 0.8)
        self.declare_parameter("status_log_period", 2.0)
        self.declare_parameter("max_segment_length", 1.5)
        self.declare_parameter("split_first_from_current", True)
        self.declare_parameter("show_expanded_waypoints", False)
        self.declare_parameter("input_dim", 8)
        self.declare_parameter(
            "waypoints_xyz_yaw",
            [
                0.55,
                0.00,
                0.75,
                0.0,
                0.75,
                0.25,
                0.72,
                0.0,
                0.55,
                -0.25,
                0.82,
                0.0,
                0.35,
                0.00,
                0.70,
                0.0,
            ],
        )
        self.declare_parameter("waypoints_pose", [])
        self.declare_parameter("trace_max_points", 800)
        self.declare_parameter("trace_min_distance", 0.01)

        self.frame_id = self.get_parameter("frame_id").value
        self.ee_frame = self.get_parameter("ee_frame").value
        self.seconds_per_segment = float(self.get_parameter("seconds_per_segment").value)
        self.publish_once = bool(self.get_parameter("publish_once").value)
        self.loop = bool(self.get_parameter("loop").value)
        self.sequential = bool(self.get_parameter("sequential").value)
        self.reach_tolerance = float(self.get_parameter("reach_tolerance").value)
        self.waypoint_timeout = float(self.get_parameter("waypoint_timeout").value)
        self.refresh_active_target = bool(self.get_parameter("refresh_active_target").value)
        self.active_target_refresh_period = float(self.get_parameter("active_target_refresh_period").value)
        self.stalled_input_norm = float(self.get_parameter("stalled_input_norm").value)
        self.stalled_duration = float(self.get_parameter("stalled_duration").value)
        self.stalled_reach_tolerance = float(self.get_parameter("stalled_reach_tolerance").value)
        self.status_log_period = float(self.get_parameter("status_log_period").value)
        self.max_segment_length = float(self.get_parameter("max_segment_length").value)
        self.split_first_from_current = bool(self.get_parameter("split_first_from_current").value)
        self.show_expanded_waypoints = bool(self.get_parameter("show_expanded_waypoints").value)
        self.input_dim = int(self.get_parameter("input_dim").value)
        self.trace_max_points = int(self.get_parameter("trace_max_points").value)
        self.trace_min_distance = float(self.get_parameter("trace_min_distance").value)

        self.original_waypoints = self._load_waypoints()
        self.waypoints, self.waypoint_labels = self._expand_waypoints(self.original_waypoints)
        self.display_waypoints = self.waypoints if self.show_expanded_waypoints else self.original_waypoints
        self.latest_observation: Optional[MpcObservation] = None
        self.command_published = False
        self.active_waypoint_index = 0
        self.active_waypoint_start_time: Optional[float] = None
        self.last_active_target_publish_time: Optional[float] = None
        self.stalled_start_time: Optional[float] = None
        self.last_status_log_time = 0.0
        self.latest_input_norm = 0.0
        self.initial_segments_prepared = False
        self.ee_trace: List[Point] = []

        target_topic = self.get_parameter("target_topic").value
        observation_topic = self.get_parameter("observation_topic").value
        marker_topic = self.get_parameter("marker_topic").value

        self.target_pub = self.create_publisher(MpcTargetTrajectories, target_topic, 1)
        self.marker_pub = self.create_publisher(MarkerArray, marker_topic, 1)
        self.create_subscription(MpcObservation, observation_topic, self._observation_callback, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        publish_period = float(self.get_parameter("publish_period").value)
        self.create_timer(publish_period, self._publish_command_timer)
        self.create_timer(0.1, self._publish_markers_timer)

        self.get_logger().info(
            f"Loaded {len(self.original_waypoints)} end-effector waypoints and "
            f"{len(self.waypoints)} controller target segments. "
            f"Publishing targets on '{target_topic}' and RViz markers on '{marker_topic}'."
        )

    def _load_waypoints(self) -> List[Tuple[float, float, float, float, float, float, float]]:
        pose_values = list(self.get_parameter("waypoints_pose").value)
        if pose_values:
            if len(pose_values) % 7 != 0:
                raise RuntimeError("waypoints_pose must contain 7 values per waypoint: x y z qx qy qz qw")
            return [
                tuple(float(v) for v in pose_values[i : i + 7])  # type: ignore[return-value]
                for i in range(0, len(pose_values), 7)
            ]

        xyz_yaw_values = list(self.get_parameter("waypoints_xyz_yaw").value)
        if len(xyz_yaw_values) % 4 != 0:
            raise RuntimeError("waypoints_xyz_yaw must contain 4 values per waypoint: x y z yaw")

        waypoints = []
        for i in range(0, len(xyz_yaw_values), 4):
            x, y, z, yaw = (float(v) for v in xyz_yaw_values[i : i + 4])
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            waypoints.append((x, y, z, qx, qy, qz, qw))
        return waypoints

    def _expand_waypoints(
        self, waypoints: List[Tuple[float, float, float, float, float, float, float]]
    ) -> Tuple[List[Tuple[float, float, float, float, float, float, float]], List[str]]:
        if len(waypoints) <= 1 or self.max_segment_length <= 0.0:
            return waypoints, [f"P{i + 1}/{len(waypoints)}" for i in range(len(waypoints))]

        expanded = [waypoints[0]]
        labels = [f"P1/{len(waypoints)}"]
        for index in range(1, len(waypoints)):
            previous = waypoints[index - 1]
            current = waypoints[index]
            distance = math.sqrt(
                (current[0] - previous[0]) ** 2 +
                (current[1] - previous[1]) ** 2 +
                (current[2] - previous[2]) ** 2
            )
            segments = max(1, int(math.ceil(distance / self.max_segment_length)))
            for step in range(1, segments + 1):
                ratio = step / segments
                waypoint = tuple(
                    previous[j] + (current[j] - previous[j]) * ratio
                    for j in range(7)
                )
                norm = math.sqrt(sum(value * value for value in waypoint[3:7]))
                if norm > 1e-9:
                    waypoint = waypoint[:3] + tuple(value / norm for value in waypoint[3:7])
                expanded.append(waypoint)  # type: ignore[arg-type]
                if step == segments:
                    labels.append(f"P{index + 1}/{len(waypoints)}")
                else:
                    labels.append(f"P{index}->P{index + 1} {step}/{segments}")
        return expanded, labels

    def _observation_callback(self, msg: MpcObservation) -> None:
        self.latest_observation = msg
        self.latest_input_norm = math.sqrt(sum(float(value) * float(value) for value in msg.input.value))
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.latest_input_norm <= self.stalled_input_norm:
            if self.stalled_start_time is None:
                self.stalled_start_time = now
        else:
            self.stalled_start_time = None

    def _publish_command_timer(self) -> None:
        if not self.latest_observation:
            self.get_logger().info("Waiting for the first MPC observation before publishing target trajectory.", throttle_duration_sec=3.0)
            return
        if self.sequential:
            self._publish_sequential_command()
            return
        if self.publish_once and self.command_published:
            return

        msg = MpcTargetTrajectories()
        start_time = float(self.latest_observation.time) + 0.5
        for index, waypoint in enumerate(self.waypoints):
            msg.time_trajectory.append(start_time + index * self.seconds_per_segment)
            state = MpcState()
            state.value = [float(v) for v in waypoint]
            msg.state_trajectory.append(state)
            control = MpcInput()
            control.value = [0.0] * self.input_dim
            msg.input_trajectory.append(control)

        self.target_pub.publish(msg)
        self.command_published = True
        self.get_logger().info(f"Published {len(self.waypoints)} end-effector target waypoints.")

        if self.loop:
            self.command_published = False

    def _publish_sequential_command(self) -> None:
        if not self.initial_segments_prepared:
            if self.split_first_from_current:
                if not self.ee_trace:
                    self.get_logger().info(
                        "Waiting for end-effector TF before preparing initial target segments.",
                        throttle_duration_sec=3.0,
                    )
                    return
                self._insert_initial_segments_from_current()
            self.initial_segments_prepared = True

        if self.active_waypoint_index >= len(self.waypoints):
            if not self.loop:
                return
            self.active_waypoint_index = 0
            self.active_waypoint_start_time = None

        if self.command_published:
            if not self._active_waypoint_is_done():
                self._refresh_active_waypoint_if_needed()
                return
            self.active_waypoint_index += 1
            self.command_published = False
            self.active_waypoint_start_time = None
            self.last_active_target_publish_time = None
            self.stalled_start_time = None
            if self.active_waypoint_index >= len(self.waypoints):
                if self.loop:
                    self.active_waypoint_index = 0
                else:
                    self.get_logger().info("All end-effector waypoints have been reached.")
                    return

        self._publish_active_waypoint(log_publish=True)

    def _publish_active_waypoint(self, log_publish: bool) -> None:
        waypoint = self.waypoints[self.active_waypoint_index]
        msg = MpcTargetTrajectories()
        msg.time_trajectory.append(float(self.latest_observation.time) + 0.3)
        state = MpcState()
        state.value = [float(v) for v in waypoint]
        msg.state_trajectory.append(state)
        control = MpcInput()
        control.value = [0.0] * self.input_dim
        msg.input_trajectory.append(control)

        self.target_pub.publish(msg)
        self.command_published = True
        now = self.get_clock().now().nanoseconds * 1e-9
        self.last_active_target_publish_time = now
        if self.active_waypoint_start_time is None:
            self.active_waypoint_start_time = now
        if log_publish:
            self.get_logger().info(
                f"Published waypoint {self._active_waypoint_label()}: "
                f"({waypoint[0]:.2f}, {waypoint[1]:.2f}, {waypoint[2]:.2f})."
            )

    def _insert_initial_segments_from_current(self) -> None:
        if not self.waypoints or not self.ee_trace or self.max_segment_length <= 0.0:
            return

        start = self.ee_trace[-1]
        first = self.waypoints[0]
        distance = math.sqrt(
            (first[0] - start.x) ** 2 +
            (first[1] - start.y) ** 2 +
            (first[2] - start.z) ** 2
        )
        segments = max(1, int(math.ceil(distance / self.max_segment_length)))
        if segments <= 1:
            return

        initial_waypoints = []
        initial_labels = []
        for step in range(1, segments + 1):
            ratio = step / segments
            waypoint = (
                start.x + (first[0] - start.x) * ratio,
                start.y + (first[1] - start.y) * ratio,
                start.z + (first[2] - start.z) * ratio,
                first[3],
                first[4],
                first[5],
                first[6],
            )
            initial_waypoints.append(waypoint)
            if step == segments:
                initial_labels.append(self.waypoint_labels[0])
            else:
                initial_labels.append(f"Start->P1 {step}/{segments}")

        self.waypoints = initial_waypoints + self.waypoints[1:]
        self.waypoint_labels = initial_labels + self.waypoint_labels[1:]
        self.get_logger().info(
            f"Inserted {segments} initial controller target segments from current end-effector pose to P1."
        )

    def _active_waypoint_label(self) -> str:
        return f"{self.waypoint_labels[self.active_waypoint_index]} (S{self.active_waypoint_index + 1}/{len(self.waypoints)})"

    def _refresh_active_waypoint_if_needed(self) -> None:
        if not self.refresh_active_target:
            return
        if self.last_active_target_publish_time is None:
            self._publish_active_waypoint(log_publish=False)
            return
        elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.last_active_target_publish_time
        if elapsed >= self.active_target_refresh_period:
            self._publish_active_waypoint(log_publish=False)

    def _active_waypoint_is_done(self) -> bool:
        if not self.ee_trace:
            return False

        waypoint = self.waypoints[self.active_waypoint_index]
        current = self.ee_trace[-1]
        distance = math.sqrt(
            (current.x - waypoint[0]) ** 2 +
            (current.y - waypoint[1]) ** 2 +
            (current.z - waypoint[2]) ** 2
        )
        self._log_active_waypoint_status(distance)
        if distance <= self.reach_tolerance:
            self.get_logger().info(
                f"Reached waypoint {self._active_waypoint_label()}; distance={distance:.3f} m."
            )
            return True

        if self.stalled_start_time is not None:
            stalled_elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.stalled_start_time
            if stalled_elapsed >= self.stalled_duration and distance <= self.stalled_reach_tolerance:
                self.get_logger().warn(
                    f"Waypoint {self._active_waypoint_label()} is stalled near target; "
                    f"distance={distance:.3f} m, input_norm={self.latest_input_norm:.4f}. Sending next waypoint."
                )
                return True

        if self.waypoint_timeout > 0.0 and self.active_waypoint_start_time is not None:
            elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.active_waypoint_start_time
            if elapsed >= self.waypoint_timeout:
                self.get_logger().warn(
                    f"Waypoint {self._active_waypoint_label()} timed out after {elapsed:.1f} s; "
                    f"distance={distance:.3f} m. Sending next waypoint."
                )
                return True

        return False

    def _log_active_waypoint_status(self, distance: float) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_status_log_time < self.status_log_period:
            return
        self.last_status_log_time = now
        self.get_logger().info(
            f"Tracking waypoint {self._active_waypoint_label()}: "
            f"distance={distance:.3f} m, input_norm={self.latest_input_norm:.4f}."
        )

    def _publish_markers_timer(self) -> None:
        self._append_current_ee_position()

        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        marker_array.markers.extend(self._waypoint_markers(stamp))
        marker_array.markers.extend(self._trace_markers(stamp))
        self.marker_pub.publish(marker_array)

    def _append_current_ee_position(self) -> None:
        try:
            transform = self.tf_buffer.lookup_transform(self.frame_id, self.ee_frame, rclpy.time.Time())
        except TransformException:
            return

        point = Point()
        point.x = transform.transform.translation.x
        point.y = transform.transform.translation.y
        point.z = transform.transform.translation.z

        if self.ee_trace:
            last = self.ee_trace[-1]
            distance = math.sqrt((point.x - last.x) ** 2 + (point.y - last.y) ** 2 + (point.z - last.z) ** 2)
            if distance < self.trace_min_distance:
                return

        self.ee_trace.append(point)
        if len(self.ee_trace) > self.trace_max_points:
            self.ee_trace = self.ee_trace[-self.trace_max_points :]

    def _waypoint_markers(self, stamp) -> List[Marker]:
        markers: List[Marker] = []
        waypoint_points = [make_point(waypoint) for waypoint in self.display_waypoints]

        sphere = Marker()
        sphere.header.frame_id = self.frame_id
        sphere.header.stamp = stamp
        sphere.ns = "ee_waypoints"
        sphere.id = 0
        sphere.type = Marker.SPHERE_LIST
        sphere.action = Marker.ADD
        sphere.scale.x = 0.07
        sphere.scale.y = 0.07
        sphere.scale.z = 0.07
        sphere.color = ColorRGBA(r=0.0, g=0.65, b=1.0, a=1.0)
        sphere.points = waypoint_points
        markers.append(sphere)

        line = Marker()
        line.header.frame_id = self.frame_id
        line.header.stamp = stamp
        line.ns = "ee_waypoint_path"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.018
        line.color = ColorRGBA(r=0.0, g=0.65, b=1.0, a=0.9)
        line.points = waypoint_points
        markers.append(line)

        for index, waypoint in enumerate(self.display_waypoints):
            text = Marker()
            text.header.frame_id = self.frame_id
            text.header.stamp = stamp
            text.ns = "ee_waypoint_text"
            text.id = index
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position = make_point((waypoint[0], waypoint[1], waypoint[2] + 0.10))
            text.scale.z = 0.055
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text.text = f"P{index + 1}: ({waypoint[0]:.2f}, {waypoint[1]:.2f}, {waypoint[2]:.2f})"
            markers.append(text)

        return markers

    def _trace_markers(self, stamp) -> List[Marker]:
        trace = Marker()
        trace.header.frame_id = self.frame_id
        trace.header.stamp = stamp
        trace.ns = "ee_actual_trace"
        trace.id = 0
        trace.type = Marker.LINE_STRIP
        trace.action = Marker.ADD
        trace.scale.x = 0.02
        trace.color = ColorRGBA(r=1.0, g=0.35, b=0.05, a=1.0)
        trace.points = list(self.ee_trace)

        current = Marker()
        current.header.frame_id = self.frame_id
        current.header.stamp = stamp
        current.ns = "ee_current_position"
        current.id = 0
        current.type = Marker.SPHERE
        current.action = Marker.ADD
        current.scale.x = 0.06
        current.scale.y = 0.06
        current.scale.z = 0.06
        current.color = ColorRGBA(r=1.0, g=0.35, b=0.05, a=1.0)
        if self.ee_trace:
            current.pose.position = self.ee_trace[-1]
        else:
            current.action = Marker.DELETE

        label = Marker()
        label.header.frame_id = self.frame_id
        label.header.stamp = stamp
        label.ns = "ee_current_text"
        label.id = 0
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.scale.z = 0.055
        label.color = ColorRGBA(r=1.0, g=0.85, b=0.10, a=1.0)
        if self.ee_trace:
            point = self.ee_trace[-1]
            label.pose.position.x = point.x
            label.pose.position.y = point.y
            label.pose.position.z = point.z + 0.12
            label.text = f"EE: ({point.x:.2f}, {point.y:.2f}, {point.z:.2f})"
        else:
            label.action = Marker.DELETE

        return [trace, current, label]


def main() -> None:
    rclpy.init()
    node = MabiEndEffectorWaypointPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
