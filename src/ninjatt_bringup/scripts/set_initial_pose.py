#!/usr/bin/env python3
"""초기 위치 자동 설정 (필수 요건 5 / 시험 T-012).

전원 인가 후 사람이 RViz 에서 "2D Pose Estimate" 를 찍어주지 않아도
AMCL 이 수렴하도록 대기 위치 좌표를 /initialpose 로 발행하고 종료한다.

한 번만 발행하면 AMCL 이 아직 구독을 시작하지 않아 유실될 수 있어
settle_wait_s 만큼 기다린 뒤 publish_count 회 반복 발행한다.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

# AMCL 이 나중에 떠도 받을 수 있도록 TRANSIENT_LOCAL 로 발행한다.
LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class SetInitialPose(Node):

    def __init__(self):
        super().__init__('set_initial_pose')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('covariance_xy', 0.25)
        self.declare_parameter('covariance_yaw', 0.068)
        self.declare_parameter('publish_count', 3)
        self.declare_parameter('publish_interval_s', 1.0)
        self.declare_parameter('settle_wait_s', 2.0)

        g = self.get_parameter
        self._x = float(g('x').value)
        self._y = float(g('y').value)
        self._yaw = float(g('yaw').value)
        self._cov_xy = float(g('covariance_xy').value)
        self._cov_yaw = float(g('covariance_yaw').value)
        self._count = int(g('publish_count').value)
        self._interval = float(g('publish_interval_s').value)
        self._settle = float(g('settle_wait_s').value)

        self._pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', LATCHED)

    def _make_msg(self) -> PoseWithCovarianceStamped:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self._x
        msg.pose.pose.position.y = self._y
        msg.pose.pose.orientation.z = math.sin(self._yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self._yaw / 2.0)
        msg.pose.covariance[0] = self._cov_xy      # x
        msg.pose.covariance[7] = self._cov_xy      # y
        msg.pose.covariance[35] = self._cov_yaw    # yaw
        return msg

    def run(self) -> None:
        self.get_logger().info('AMCL 기동 대기 %.1f 초' % self._settle)
        time.sleep(self._settle)

        for i in range(self._count):
            self._pub.publish(self._make_msg())
            self.get_logger().info('initialpose 발행 %d/%d (x=%.2f y=%.2f yaw=%.2f)'
                                   % (i + 1, self._count, self._x, self._y, self._yaw))
            rclpy.spin_once(self, timeout_sec=0.1)
            if i < self._count - 1:
                time.sleep(self._interval)

        self.get_logger().info('초기 위치 설정 완료')


def main():
    rclpy.init()
    node = SetInitialPose()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
