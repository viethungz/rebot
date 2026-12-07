#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    PositionConstraint,
    MoveItErrorCodes,
)


class MoveItCommander(Node):
    def __init__(self):
        super().__init__('rebot_moveit_commander')
        self.client = ActionClient(self, MoveGroup, '/move_action')
        self.arm_joints = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

        self.get_logger().info('Đang chờ MoveIt 2 (/move_action)...')
        self.client.wait_for_server()
        self.get_logger().info('Đã kết nối MoveIt 2!')

    def _send_and_wait(self, goal: MoveGroup.Goal) -> bool:
        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('MoveIt từ chối goal!')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        err_code = result_future.result().result.error_code.val

        if err_code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info('Thành công!')
            return True
        else:
            self.get_logger().error(f'Thất bại (có thể do va chạm / ngoài tầm với), error_code={err_code}')
            return False

    def _base_goal(self, group_name: str, constraints: Constraints) -> MoveGroup.Goal:
        goal = MoveGroup.Goal()
        goal.request.group_name = group_name
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.5
        goal.request.max_acceleration_scaling_factor = 0.5
        goal.request.goal_constraints = [constraints]
        goal.planning_options.plan_only = False  # False = vừa plan vừa chạy thật
        return goal

    def move_arm_joints(self, positions: list[float]) -> bool:
        """Di chuyển 6 khớp cánh tay (có kiểm tra & tránh va chạm)."""
        c = Constraints()
        for name, pos in zip(self.arm_joints, positions):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        return self._send_and_wait(self._base_goal('arm', c))

    def move_arm_pose(self, x: float, y: float, z: float) -> bool:
        """Di chuyển đầu kẹp (end_link) tới tọa độ (x, y, z) theo hệ base_link."""
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.w = 1.0

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.01]  # sai số cho phép 1 cm

        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = 'end_link'
        pc.constraint_region.primitives = [sphere]
        pc.constraint_region.primitive_poses = [pose]
        pc.weight = 1.0

        c = Constraints()
        c.position_constraints = [pc]
        return self._send_and_wait(self._base_goal('arm', c))

    def move_gripper(self, width_m: float) -> bool:
        """Đóng/mở tay kẹp trong khoảng [0.0, 0.05] m."""
        jc = JointConstraint()
        jc.joint_name = 'finger_left'
        jc.position = float(width_m)
        jc.tolerance_above = 0.002
        jc.tolerance_below = 0.002
        jc.weight = 1.0

        c = Constraints()
        c.joint_constraints = [jc]
        return self._send_and_wait(self._base_goal('gripper', c))


def main(args=None):
    rclpy.init(args=args)
    robot = MoveItCommander()

    # Từ đây về sau mỗi lệnh chỉ còn 1 dòng!
    robot.move_arm_joints([0.5, -0.8, -0.6, 0.2, 0.3, 0.0])
    robot.move_gripper(0.04)
    robot.move_arm_pose(x=0.25, y=0.0, z=0.30)
    robot.move_gripper(0.0)

    robot.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()