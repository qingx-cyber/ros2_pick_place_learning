#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math

class MultiPointClient1(Node):
    def __init__(self):
        super().__init__('multi_point_client1')
        self._action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory')
    def send_goal(self):
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = [
            'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'
        ]

        def deg_to_rad(deg_list):
            return [math.radians(d) for d in deg_list]
        
        p1 = JointTrajectoryPoint()
        p1.positions = deg_to_rad([0,0,0,2,6,-2])
        p1.time_from_start = Duration(sec=2, nanosec=0)

        p2 = JointTrajectoryPoint()
        p2.positions = deg_to_rad([0,36,-39,-2,8,2])
        p2.time_from_start = Duration(sec=4, nanosec=0)

        p3 = JointTrajectoryPoint()
        p3.positions = deg_to_rad([0,56,-35,-2,70,2])
        p3.time_from_start = Duration(sec=6, nanosec=0)

        goal_msg.trajectory.points = [p1,p2,p3]

        self._action_client.wait_for_server()
        self.get_logger().info('正在发送轨迹并监听反馈。。。')
        return self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info('---实时位置反馈 ---')
        self.get_logger().info(f'实际位置Actual:{feedback.actual.positions}')
        self.get_logger().info(f'期望位置Desired:{feedback.desired.positions}')
        self.get_logger().info(f'位置误差Error:{feedback.error.postions}')

def main(args = None):
    rclpy.init(args=args)
    action_client = MultiPointClient1()
    future = action_client.send_goal()
    rclpy.spin_until_future_complete(action_client, future)
    action_client.get_logger().info('任务已下发')
    try:
        rclpy.spin(action_client)
    except KeyboardInterrupt:
        pass
    action_client.destory_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()



