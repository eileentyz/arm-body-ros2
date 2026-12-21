import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmMotionNode(Node):
    def __init__(self):
        super().__init__('arm_motion_node')

        self.left_pub = self.create_publisher(
            JointTrajectory,
            '/left_arm_controller/joint_trajectory',
            10
        )

        self.right_pub = self.create_publisher(
            JointTrajectory,
            '/right_arm_controller/joint_trajectory',
            10
        )

        self.joint_positions = {}
        self.create_subscription(
            JointState, '/joint_states', self.on_joint_state, 10)

    def on_joint_state(self, msg):
        self.joint_positions.update(zip(msg.name, msg.position))

    def joint_names(self, prefix):
        return [f'{prefix}_joint{i}' for i in range(1, 7)]

    def move_arm(self, publisher, prefix, positions, duration=3):
        msg = JointTrajectory()

        msg.joint_names = self.joint_names(prefix)

        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
        point.time_from_start.sec = duration

        msg.points.append(point)
        publisher.publish(msg)

    def wait_for_controllers(self, timeout=10.0):
        """Wait until both controllers subscribe and /joint_states arrives."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if (self.left_pub.get_subscription_count() > 0
                    and self.right_pub.get_subscription_count() > 0
                    and self.joint_positions):
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def wait_until_reached(self, positions, tolerance=0.02, timeout=20.0):
        """
        Wait until /joint_states shows both arms at `positions`.

        Waiting on the robot instead of a fixed sleep keeps the steps in
        order when Gazebo runs slower than real time, and catches a joint
        that does not arrive (the Gazebo controllers do not check goals).
        """
        targets = {}
        for prefix in ('l', 'r'):
            targets.update(zip(self.joint_names(prefix), positions))
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(abs(self.joint_positions.get(j, float('inf')) - v)
                   < tolerance for j, v in targets.items()):
                return True
        worst = max(targets, key=lambda j: abs(
            self.joint_positions.get(j, float('inf')) - targets[j]))
        self.get_logger().error(
            f'Arms did not reach the target within {timeout:.0f} s '
            f'(worst {worst}: at {self.joint_positions.get(worst)}, '
            f'target {targets[worst]})')
        return False

    def move_both(self, positions):
        self.move_arm(self.left_pub, 'l', positions)
        self.move_arm(self.right_pub, 'r', positions)
        return self.wait_until_reached(positions)

    def run_demo(self):
        home = [0.0] * 6  # the SRDF home: arms hanging
        raised = [-1.2, -0.3, 0.0, 0.0, 0.0, 0.0]  # forward and slightly out

        self.get_logger().info('Moving both arms home')
        if not self.move_both(home):
            return False

        self.get_logger().info('Raising both arms')
        if not self.move_both(raised):
            return False

        self.get_logger().info('Returning home')
        return self.move_both(home)


def main():
    rclpy.init()
    node = ArmMotionNode()

    try:
        if not node.wait_for_controllers():
            node.get_logger().error(
                'arm controllers or /joint_states not available')
        elif node.run_demo():
            node.get_logger().info('Demo finished')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
