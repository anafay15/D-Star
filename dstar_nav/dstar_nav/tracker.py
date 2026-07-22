
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
import tf2_ros
from tf2_ros import TransformException

class DiffDriveTracker(Node):
    def __init__(self):
        super().__init__('diff_drive_tracker')

        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('lookahead_distance', 0.25)
        self.declare_parameter('search_window', 20)
        self.declare_parameter('goal_tolerance', 0.1)
        self.declare_parameter('goal_slowdown_radius', 0.5)

        self.map_frame = self.get_parameter('map_frame').value
        self.robot_base_frame = self.get_parameter('robot_base_frame').value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.current_path = []
        self._path_epoch = 0
        self._cursor_epoch = -1
        self.cursor = 0

        self.lookahead_distance = self.get_parameter('lookahead_distance').value
        self.search_window = self.get_parameter('search_window').value
        self.kp_linear = 1.0
        self.kp_angular = 2.0
        self.max_linear_speed = 0.4
        self.max_angular_speed = 1.0

        self.pivot_enter = 0.6
        self.pivot_exit = 0.3
        self.angular_deadband = 0.02
        self.pivoting = False

        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.goal_slowdown_radius = self.get_parameter('goal_slowdown_radius').value
        self.min_linear_speed_near_goal = 0.08

        self.path_sub = self.create_subscription(Path, '/global_plan', self.path_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Tracker Initialized.")

    def path_callback(self, msg):
        self.current_path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self._path_epoch += 1

    def get_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_base_frame, Time())
        except TransformException as ex:
            self.get_logger().warn(
                f"TF lookup {self.map_frame}->{self.robot_base_frame} failed: {ex}",
                throttle_duration_sec=2.0)
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return t.x, t.y, yaw

    def get_target_point(self, robot_x, robot_y):
        path = self.current_path
        if not path:
            return None
         
        if self._cursor_epoch != self._path_epoch:
            # Find the closest point on the NEW path to the robot's CURRENT position
            best_dist = float('inf')
            best_idx = 0
            for i, (px, py) in enumerate(path):
                d = math.hypot(px - robot_x, py - robot_y)
                if d < best_dist:
                    best_dist = d
                    best_idx = i
            
            self.cursor = best_idx
            self._cursor_epoch = self._path_epoch

        end = min(len(path), self.cursor + self.search_window)
        best_idx, best_dist = self.cursor, float('inf')
        for i in range(self.cursor, end):
            px, py = path[i]
            d = math.hypot(px - robot_x, py - robot_y)
            if d < best_dist:
                best_dist, best_idx = d, i
        self.cursor = best_idx

        target_idx = best_idx
        for i in range(best_idx, len(path)):
            px, py = path[i]
            if math.hypot(px - robot_x, py - robot_y) >= self.lookahead_distance:
                target_idx = i
                break
        else:
            target_idx = len(path) - 1
        return path[target_idx]

    def control_loop(self):
        if not self.current_path:
            return

        pose = self.get_robot_pose()
        if pose is None:
            return
        robot_x, robot_y, robot_yaw = pose

        cmd = Twist()
        goal_x, goal_y = self.current_path[-1]
        distance_to_goal = math.hypot(goal_x - robot_x, goal_y - robot_y)

        if distance_to_goal < self.goal_tolerance:
            self.get_logger().info("Goal Reached.")
            self.current_path = []
            self.cmd_pub.publish(cmd)
            return

        target = self.get_target_point(robot_x, robot_y)
        if target is None:
            self.cmd_pub.publish(cmd)
            return

        target_x, target_y = target
        ex = target_x - robot_x
        ey = target_y - robot_y
        distance_to_target = math.hypot(ex, ey)

        target_yaw = math.atan2(ey, ex)
        error_yaw = target_yaw - robot_yaw
        error_yaw = math.atan2(math.sin(error_yaw), math.cos(error_yaw))

        if abs(error_yaw) > self.pivot_enter:
            self.pivoting = True
        elif abs(error_yaw) < self.pivot_exit:
            self.pivoting = False

        wz = self.kp_angular * error_yaw
        if abs(wz) < self.angular_deadband:
            wz = 0.0

        if self.pivoting:
            vx = 0.0
        else:
            vx = self.kp_linear * distance_to_target
            if distance_to_goal < self.goal_slowdown_radius:
                scale = max(distance_to_goal / self.goal_slowdown_radius, 0.0)
                vx = min(vx, self.max_linear_speed * scale)
                if vx > 0.0:
                    vx = max(vx, self.min_linear_speed_near_goal)

        cmd.linear.x = max(min(vx, self.max_linear_speed), -self.max_linear_speed)
        cmd.linear.y = 0.0
        cmd.angular.z = max(min(wz, self.max_angular_speed), -self.max_angular_speed)

        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
