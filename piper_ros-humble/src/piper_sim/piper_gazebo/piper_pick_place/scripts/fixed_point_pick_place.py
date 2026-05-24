#!/usr/bin/env python3
import math
import time
from copy import deepcopy

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


def deg_to_rad(values):
    return [math.radians(value) for value in values]


def make_duration(seconds):
    whole_seconds = int(seconds)
    nanoseconds = int((seconds - whole_seconds) * 1_000_000_000)
    return Duration(sec=whole_seconds, nanosec=nanoseconds)


def rotate_vector(q, vector):
    x, y, z = vector
    qx, qy, qz, qw = q.x, q.y, q.z, q.w

    # Quaternion-vector multiplication written out to avoid an extra dependency.
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)

    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


class FixedPointPickPlace(Node):
    def __init__(self):
        super().__init__("fixed_point_pick_place")

        self.declare_parameter("arm_action", "/arm_controller/follow_joint_trajectory")
        self.declare_parameter("gripper_action", "/gripper_controller/follow_joint_trajectory")
        self.declare_parameter("object_name", "target_cube")
        self.declare_parameter("carrier_entity", "piper::gripper_base")
        self.declare_parameter("attach_offset_xyz", [0.0, 0.0, -0.075])
        self.declare_parameter("place_xyz", [0.20, 0.20, 0.02])
        self.declare_parameter("start_delay", 2.0)
        self.declare_parameter("open_position", 0.035)
        self.declare_parameter("closed_position", 0.0)
        self.declare_parameter("use_gazebo_attach_helper", True)

        self.arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.get_parameter("arm_action").value,
        )
        self.gripper_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.get_parameter("gripper_action").value,
        )
        self.get_entity_client = self.create_client(GetEntityState, "/gazebo/get_entity_state")
        self.set_entity_client = self.create_client(SetEntityState, "/gazebo/set_entity_state")

        self.object_name = self.get_parameter("object_name").value
        self.carrier_entity = self.get_parameter("carrier_entity").value
        self.attach_offset_xyz = list(self.get_parameter("attach_offset_xyz").value)
        self.place_xyz = list(self.get_parameter("place_xyz").value)
        self.use_attach_helper = bool(self.get_parameter("use_gazebo_attach_helper").value)
        self.attached = False

    def run(self):
        self.get_logger().info("Waiting for trajectory controllers...")
        self.arm_client.wait_for_server()
        self.gripper_client.wait_for_server()

        if self.use_attach_helper:
            self.get_logger().info("Waiting for Gazebo entity services...")
            self.get_entity_client.wait_for_service()
            self.set_entity_client.wait_for_service()

        start_delay = float(self.get_parameter("start_delay").value)
        if start_delay > 0:
            time.sleep(start_delay)

        self.get_logger().info("Starting fixed-point pick and place sequence.")

        open_position = float(self.get_parameter("open_position").value)
        closed_position = float(self.get_parameter("closed_position").value)

        self.send_gripper(open_position, 1.0)
        self.send_arm("home", [0, 0, 0, 0, 0, 0], 2.5)
        self.send_arm("pre_pick", [0, 36, -39, -2, 8, 2], 3.5)
        self.send_arm("pick", [0, 56, -35, -2, 70, 2], 2.5)
        self.send_gripper(closed_position, 1.2)
        self.attached = self.use_attach_helper
        self.send_arm("lift", [0, 42, -35, -2, 65, 2], 2.0)
        self.send_arm("pre_place", [45, 42, -35, -2, 65, 2], 3.0)
        self.send_arm("place", [45, 56, -35, -2, 70, 2], 2.5)
        self.attached = False
        self._place_object_on_table()
        self.send_gripper(open_position, 1.0)
        self.send_arm("retreat", [45, 38, -35, -2, 55, 2], 2.0)
        self.send_arm("home", [0, 0, 0, 0, 0, 0], 3.0)

        self.get_logger().info("Fixed-point pick and place sequence finished.")

    def send_arm(self, name, joint_degrees, duration_seconds):
        self.get_logger().info(f"Moving arm to {name}: {joint_degrees} deg")
        return self._send_trajectory(
            self.arm_client,
            ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
            deg_to_rad(joint_degrees),
            duration_seconds,
        )

    def send_gripper(self, position, duration_seconds):
        self.get_logger().info(f"Moving gripper joint7 to {position:.3f}")
        return self._send_trajectory(
            self.gripper_client,
            ["joint7"],
            [position],
            duration_seconds,
        )

    def _send_trajectory(self, client, joint_names, positions, duration_seconds):
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = make_duration(duration_seconds)
        goal_msg.trajectory.points = [point]

        send_future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"Trajectory goal for {joint_names} was rejected")

        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            self._hold_attached_object()

        result = result_future.result()
        if result is None or result.status != 4:
            raise RuntimeError(f"Trajectory goal for {joint_names} failed with status {getattr(result, 'status', None)}")
        return result

    def _hold_attached_object(self):
        if not self.attached or not self.use_attach_helper:
            return

        carrier_state = self._get_entity_state(self.carrier_entity)
        if carrier_state is None:
            return

        object_state = EntityState()
        object_state.name = self.object_name
        object_state.pose = deepcopy(carrier_state.pose)

        dx, dy, dz = rotate_vector(carrier_state.pose.orientation, self.attach_offset_xyz)
        object_state.pose.position.x += dx
        object_state.pose.position.y += dy
        object_state.pose.position.z += dz
        object_state.twist.linear.x = 0.0
        object_state.twist.linear.y = 0.0
        object_state.twist.linear.z = 0.0
        object_state.twist.angular.x = 0.0
        object_state.twist.angular.y = 0.0
        object_state.twist.angular.z = 0.0
        object_state.reference_frame = "world"
        self._set_entity_state(object_state)

    def _place_object_on_table(self):
        if not self.use_attach_helper:
            return

        state = EntityState()
        state.name = self.object_name
        state.pose.position.x = float(self.place_xyz[0])
        state.pose.position.y = float(self.place_xyz[1])
        state.pose.position.z = float(self.place_xyz[2])
        state.pose.orientation.w = 1.0
        state.reference_frame = "world"
        self._set_entity_state(state)

    def _get_entity_state(self, name):
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        future = self.get_entity_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=0.2)
        response = future.result()
        if response is None or not response.success:
            self.get_logger().warn(f"Could not read Gazebo entity state for {name}", throttle_duration_sec=2.0)
            return None
        return response.state

    def _set_entity_state(self, state):
        request = SetEntityState.Request()
        request.state = state
        future = self.set_entity_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=0.2)
        response = future.result()
        return response is not None and response.success


def main(args=None):
    rclpy.init(args=args)
    node = FixedPointPickPlace()
    try:
        node.run()
    except Exception as exc:
        node.get_logger().error(str(exc))
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
