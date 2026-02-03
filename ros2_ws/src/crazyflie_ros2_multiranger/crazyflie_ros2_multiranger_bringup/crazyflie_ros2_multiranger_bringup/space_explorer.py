#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import random

class SpaceExplorer(Node):
    def __init__(self):
        super().__init__('space_explorer')
        # Suscripción y Publicación
        self.subscription = self.create_subscription(
            LaserScan, '/crazyflie_real/scan', self.scan_callback, 10)
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        # Configuración
        self.safe_distance = 0.6    # Distancia para empezar a girar
        self.critical_distance = 0.3 # Distancia para pánico (retroceder)
        self.speed = 0.1            # m/s
        self.turn_speed = 0.8       # rad/s
        # Estado simple: 'FORWARD', 'TURNING'
        self.state = 'FORWARD'
        self.turn_direction = 1 # 1 izq, -1 der

    def scan_callback(self, msg):
        ranges = msg.ranges
        n = len(ranges)
        mid = int(n/2)
        quart = int(n/4)
        front_dist = min(ranges[mid-10 : mid+10]) if n > 20 else ranges[0]
        left_dist = min(ranges[mid+quart-10 : mid+quart+10]) if n > 20 else ranges[-1]
        right_dist = min(ranges[quart-10 : quart+10]) if n > 20 else ranges[10]
        front_dist = 10.0 if front_dist == float('inf') else front_dist
        left_dist = 10.0 if left_dist == float('inf') else left_dist
        right_dist = 10.0 if right_dist == float('inf') else right_dist
        twist = Twist()
        if front_dist < self.critical_distance:
            twist.linear.x = -0.1
            self.get_logger().info(f'PÁNICO: {front_dist:.2f}m - Retrocediendo')
        elif front_dist < self.safe_distance:
            if self.state != 'TURNING':
                self.state = 'TURNING'
                if left_dist > right_dist:
                    self.turn_direction = 1.0
                    self.get_logger().info(f'OBSTÁCULO. Izq ({left_dist:.1f}) > Der ({right_dist:.1f}) -> GIRO IZQ')
                else:
                    self.turn_direction = -1.0
                    self.get_logger().info(f'OBSTÁCULO. Der ({right_dist:.1f}) > Izq ({left_dist:.1f}) -> GIRO DER')
            twist.linear.x = 0.0
            twist.angular.z = self.turn_speed * self.turn_direction
        else:
            self.state = 'FORWARD'
            twist.linear.x = self.speed
            twist.angular.z = 0.0
            if left_dist < 0.4:
                twist.angular.z = -0.2
            elif right_dist < 0.4:
                twist.angular.z = 0.2
        self.publisher_.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = SpaceExplorer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
