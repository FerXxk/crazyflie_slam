

#!/usr/bin/env python3
"""
navigation.py: Navega al punto (2,0) y si detecta obstáculo, activa wall following igual que wall_following_multiranger.py usando wall_following.py
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
try:
    import tf_transformations
except ImportError:
    from tf2_ros import transformations as tf_transformations
import math
from .wall_following.wall_following import WallFollowing

class NavigationNode(Node):
    def __init__(self):
        super().__init__('autonomous_navigation')
        self.declare_parameter('robot_prefix', 'crazyflie_real')
        robot_prefix = self.get_parameter('robot_prefix').value
        self.declare_parameter('delay', 1.0)
        self.delay = self.get_parameter('delay').value
        self.declare_parameter('max_turn_rate', 0.5)
        self.max_turn_rate = self.get_parameter('max_turn_rate').value
        self.declare_parameter('max_forward_speed', 0.2)
        self.max_forward_speed = self.get_parameter('max_forward_speed').value
        self.declare_parameter('wall_following_direction', 'right')
        self.wall_following_direction = self.get_parameter('wall_following_direction').value

        self.odom_subscriber = self.create_subscription(
            Odometry, robot_prefix + '/odom', self.odom_callback, 10)
        self.scan_subscriber = self.create_subscription(
            LaserScan, robot_prefix + '/scan', self.scan_callback, 10)
        self.srv = self.create_service(Trigger, robot_prefix + '/stop_navigation', self.stop_navigation_cb)

        self.position = [0.0, 0.0, 0.0]
        self.angles = [0.0, 0.0, 0.0]
        self.ranges = [float('inf')] * 4
        self.position_update = False

        self.twist_publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        self.goal_x = 2.0
        self.goal_y = 0.0
        self.goal_tolerance = 0.1
        self.obstacle_distance = 0.5

        self.state = 'TAKEOFF'
        self.wait_for_start = True
        self.start_clock = self.get_clock().now().nanoseconds * 1e-9

        # Wall following state machine
        self.wall_following_active = False
        self.wall_following = WallFollowing(
            max_turn_rate=self.max_turn_rate,
            max_forward_speed=self.max_forward_speed,
            wall_following_direction=WallFollowing.WallFollowingDirection.RIGHT if self.wall_following_direction == 'right' else WallFollowing.WallFollowingDirection.LEFT,
            init_state=WallFollowing.StateWallFollowing.FORWARD
        )

        # Takeoff
        msg = Twist()
        msg.linear.z = 0.5
        self.twist_publisher.publish(msg)

        self.timer = self.create_timer(0.05, self.timer_callback)

    def stop_navigation_cb(self, request, response):
        self.get_logger().info('Stopping navigation')
        self.timer.cancel()
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = -0.2
        msg.angular.z = 0.0
        self.twist_publisher.publish(msg)
        response.success = True
        return response

    def timer_callback(self):
        # Espera el delay antes de iniciar
        if self.wait_for_start:
            if self.get_clock().now().nanoseconds * 1e-9 - self.start_clock > self.delay:
                self.get_logger().info('Starting navigation')
                self.wait_for_start = False
            else:
                return

        pos_x, pos_y = self.position[0], self.position[1]
        yaw = self.angles[2]
        dist_to_goal = math.hypot(self.goal_x - pos_x, self.goal_y - pos_y)

        # Sensores
        if len(self.ranges) >= 4:
            front_range = self.ranges[2]
            right_range = self.ranges[1]
            left_range = self.ranges[3]
        else:
            front_range = right_range = left_range = float('inf')

        self.get_logger().info(f"Sensor distances - Front: {front_range:.2f} m, Right: {right_range:.2f} m, Left: {left_range:.2f} m")

        msg = Twist()

        if not self.wall_following_active:
            # Si hay obstáculo delante, activar wall following
            if front_range < self.obstacle_distance:
                self.get_logger().info('Obstacle detected! Switching to wall following.')
                self.wall_following_active = True
                self.wall_following.first_run = True
            else:
                # Navegación directa al objetivo
                if dist_to_goal < self.goal_tolerance:
                    self.get_logger().info('Goal reached! Landing...')
                    msg.linear.z = -0.2
                    self.twist_publisher.publish(msg)
                    self.timer.cancel()
                    return
                angle_to_goal = math.atan2(self.goal_y - pos_y, self.goal_x - pos_x)
                angle_diff = self.normalize_angle(angle_to_goal - yaw)
                if abs(angle_diff) > 0.2:
                    msg.angular.z = float(max(-self.max_turn_rate, min(self.max_turn_rate, angle_diff)))
                else:
                    msg.linear.x = float(min(self.max_forward_speed, dist_to_goal))
                    msg.angular.z = float(max(-self.max_turn_rate, min(self.max_turn_rate, angle_diff)))
        else:
            # Wall following igual que wall_following_multiranger.py
            wf_dir = WallFollowing.WallFollowingDirection.RIGHT if self.wall_following_direction == 'right' else WallFollowing.WallFollowingDirection.LEFT
            side_range = left_range if self.wall_following_direction == 'right' else right_range
            time_now = self.get_clock().now().nanoseconds * 1e-9
            velocity_x, velocity_y, yaw_rate, _ = self.wall_following.wall_follower(
                front_range, side_range, yaw, wf_dir, time_now)
            msg.linear.x = velocity_x
            msg.linear.y = velocity_y
            msg.angular.z = yaw_rate
            # Si el camino al objetivo está libre y orientado, volver a navegación directa
            angle_to_goal = math.atan2(self.goal_y - pos_y, self.goal_x - pos_x)
            angle_diff = self.normalize_angle(angle_to_goal - yaw)
            if front_range > self.obstacle_distance and abs(angle_diff) < 0.3:
                self.get_logger().info('Path to goal clear. Resuming navigation.')
                self.wall_following_active = False

        self.twist_publisher.publish(msg)

    def odom_callback(self, msg):
        self.position[0] = msg.pose.pose.position.x
        self.position[1] = msg.pose.pose.position.y
        self.position[2] = msg.pose.pose.position.z
        q = msg.pose.pose.orientation
        euler = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.angles[0] = euler[0]
        self.angles[1] = euler[1]
        self.angles[2] = euler[2]
        self.position_update = True

    def scan_callback(self, msg):
        self.ranges = [r if not math.isnan(r) and not math.isinf(r) else float('inf') for r in msg.ranges]

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    try:
        node = NavigationNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
