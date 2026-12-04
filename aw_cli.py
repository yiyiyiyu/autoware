"""Autoware 命令行驾驶工具：替代 RViz 里的三步点击。

用法（每次都要先 source 并设 RMW，见笔记第七节）：
    python3 aw_cli.py init <x> <y> <yaw>     # 发初始位姿
    python3 aw_cli.py goal <x> <y> <yaw>     # 发目标点
    python3 aw_cli.py auto                   # 切自动驾驶
    python3 aw_cli.py watch [秒数]            # 打印四个状态

坐标用 aw_map_pose.py 算出来的 START / GOAL 行。
"""

import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
TL = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class Driver(Node):
    def __init__(self):
        super().__init__("cli_driver")
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", QOS)
        self.pub_goal = self.create_publisher(PoseStamped, "/planning/mission_planning/goal", QOS)

    def set_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        qz, qw = yaw_to_quat(yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        for i in (0, 7, 14, 21, 28):
            cov[i] = 0.25
        cov[35] = 0.0685
        msg.pose.covariance = cov
        for _ in range(10):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_init.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.2)
        print("published /initialpose %.2f %.2f yaw=%.3f" % (x, y, yaw))

    def set_goal(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = 0.0
        qz, qw = yaw_to_quat(yaw)
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        for _ in range(10):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_goal.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.2)
        print("published goal %.2f %.2f yaw=%.3f" % (x, y, yaw))


def watch(node, seconds):
    from autoware_adapi_v1_msgs.msg import MotionState, OperationModeState, RouteState
    from autoware_vehicle_msgs.msg import VelocityReport

    seen = {}

    def cb(name):
        def inner(msg):
            seen[name] = msg

        return inner

    node.create_subscription(RouteState, "/api/routing/state", cb("routing"), TL)
    node.create_subscription(OperationModeState, "/api/operation_mode/state", cb("mode"), TL)
    node.create_subscription(MotionState, "/api/motion/state", cb("motion"), TL)
    node.create_subscription(VelocityReport, "/vehicle/status/velocity_status", cb("velocity"), QOS)

    deadline = node.get_clock().now().nanoseconds + int(seconds * 1e9)
    while node.get_clock().now().nanoseconds < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)

    print("=== 状态 ===")
    print("routing.state  =", seen["routing"].state if "routing" in seen else "(none)",
          "  0=UNKNOWN 1=UNSET 2=SET 3=ARRIVED")
    if "mode" in seen:
        m = seen["mode"]
        print("operation_mode = %d | control=%s | auto_ready=%s" %
              (m.mode, m.is_autoware_control_enabled, m.is_autonomous_mode_available))
    else:
        print("operation_mode = (none)")
    print("motion.state   =", seen["motion"].state if "motion" in seen else "(none)",
          "  1=STOPPED 2=STARTING 3=MOVING")
    if "velocity" in seen:
        print("velocity       = %.3f m/s" % seen["velocity"].longitudinal_velocity)
    else:
        print("velocity       = (none)")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    mode = sys.argv[1]
    rclpy.init()
    node = Driver()
    try:
        if mode == "init":
            node.set_initial_pose(float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]))
        elif mode == "goal":
            node.set_goal(float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]))
        elif mode == "auto":
            from autoware_adapi_v1_msgs.srv import ChangeOperationMode

            cli = node.create_client(ChangeOperationMode, "/api/operation_mode/change_to_autonomous")
            if not cli.wait_for_service(timeout_sec=5.0):
                print("service not available")
                return
            fut = cli.call_async(ChangeOperationMode.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
            print("change_to_autonomous ->", fut.result().status.success if fut.result() else "no response")
        elif mode == "watch":
            watch(node, float(sys.argv[2]) if len(sys.argv) > 2 else 10.0)
        else:
            print(__doc__)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
