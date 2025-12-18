#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint
from shape_msgs.msg import SolidPrimitive
from builtin_interfaces.msg import Duration


class MinimalMoveGroupClient(Node):
    def __init__(self):
        super().__init__('minimal_move_group_client')

        self.client = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info("Waiting for /move_action...")
        self.client.wait_for_server()

        self.send_pose_goal()

    def send_pose_goal(self):
        goal = MoveGroup.Goal()

        # ---- REQUIRED ----
        goal.request.group_name = 'iiwa_arm'
        goal.request.num_planning_attempts = 1
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.2
        goal.request.max_acceleration_scaling_factor = 0.2

        # ---- Pose target ----
        pose = PoseStamped()
        pose.header.frame_id = 'world'
        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.0
        pose.pose.position.z = 0.6
        pose.pose.orientation.w = 1.0

        # Position constraint
        pc = PositionConstraint()
        pc.header = pose.header
        pc.link_name = 'link_7'

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [0.001, 0.001, 0.001]

        pc.constraint_region.primitives.append(primitive)
        pc.constraint_region.primitive_poses.append(pose.pose)
        pc.weight = 1.0

        # Orientation constraint
        oc = OrientationConstraint()
        oc.header = pose.header
        oc.link_name = 'link_7'
        oc.orientation = pose.pose.orientation
        oc.absolute_x_axis_tolerance = 0.01
        oc.absolute_y_axis_tolerance = 0.01
        oc.absolute_z_axis_tolerance = 0.01
        oc.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(pc)
        constraints.orientation_constraints.append(oc)

        goal.request.goal_constraints.append(constraints)

        self.get_logger().info("Sending pose goal to MoveIt...")
        self.client.send_goal_async(goal)


def main():
    rclpy.init()
    node = MinimalMoveGroupClient()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
