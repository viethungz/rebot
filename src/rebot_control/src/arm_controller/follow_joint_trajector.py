#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration



class RebotCommander(Node):
    def __init__(self):
        super().__init__('rebot_commander')
        # 1. Subscriber đọc góc khớp hiện tại từ joint_state_broadcaster
        self.joint_positions = {}
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 10)
        # 2. Action Clients kết nối tới arm_controller và gripper_controller
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory'
        )

        self.arm_joints = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
   
    def joint_state_cb(self, msg: JointState):
        # Map theo tên khớp để an toàn tuyệt đối
        for name, pos in zip(msg.name, msg.position):
            self.joint_positions[name] = pos

    def send_arm_goal(self, target_positions: list[float], duration_sec: float):
        # Gửi lệnh xoay 6 khớp tới target_positions trong duration_sec giây.
        self.get_logger().info('Đang chờ /arm_controller Action Server...')
        self.arm_client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.arm_joints
        point = JointTrajectoryPoint()
        point.positions = target_positions
        sec = int(duration_sec)
        nanosec = int((duration_sec - sec) * 1e9)
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)
        goal.trajectory.points = [point]
        self.get_logger().info(f'Gửi mục tiêu cánh tay: {target_positions} trong {duration_sec}s')
        send_future = self.arm_client.send_goal_async(
            goal, feedback_callback=self.arm_feedback_cb
        )
        send_future.add_done_callback(self.arm_goal_response_cb)

    def arm_goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal bị từ chối! Kiểm tra tên khớp & giới hạn góc.')
            return
        self.get_logger().info('Goal đã được chấp nhận, đang di chuyển...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.arm_result_cb)

    def arm_feedback_cb(self, feedback_msg):
        err = feedback_msg.feedback.error.positions
        if err:
            max_err = max(abs(e) for e in err)
            self.get_logger().debug(f'Sai số lớn nhất hiện tại: {max_err:.4f} rad')

    def arm_result_cb(self, future):
        res = future.result().result
        if res.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info('Cánh tay đã tới đích thành công! Tiếp tục mở kẹp...')
            self.send_gripper_goal(0.04, 1.5)
        else:
            self.get_logger().error(
               f'Lỗi thực thi quỹ đạo: code={res.error_code} ({res.error_string})')

    def send_gripper_goal(self, width_m: float, duration_sec: float):
        # Điều khiển finger_left trong khoảng [0.0, 0.05] mét.

        self.gripper_client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['finger_left']
        point = JointTrajectoryPoint()
        point.positions = [0.04]
        point.time_from_start = Duration(sec=int(duration_sec), nanosec=int((duration_sec % 1) * 1e9))
        goal.trajectory.points = [point]
        future = self.gripper_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self.get_logger().info('Đã gửi lệnh gripper!'))


def main(args=None):
    rclpy.init(args=args)
    node = RebotCommander()
    node.send_arm_goal([0.5, -0.8, -0.6, 0.2, 0.3, 0.0], duration_sec=3.0)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()