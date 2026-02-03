#!/usr/bin/env python3
"""
particle_slam_fixed.py
FastSLAM simplificado específico para Crazyflie Multiranger (4 sensores).
Combina la lógica de partículas con la proyección 3D correcta del simple_mapper.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import StaticTransformBroadcaster
import tf_transformations
import math
import random
import numpy as np

# --- CONFIGURACIÓN DEL MAPA ---
GLOBAL_SIZE_X = 20.0
GLOBAL_SIZE_Y = 20.0
MAP_RES = 0.1

MAP_W = int(GLOBAL_SIZE_X / MAP_RES)
MAP_H = int(GLOBAL_SIZE_Y / MAP_RES)
MAP_SIZE = MAP_W * MAP_H
MAP_ORIGIN_X = -GLOBAL_SIZE_X / 2.0
MAP_ORIGIN_Y = -GLOBAL_SIZE_Y / 2.0

# ================= PARTÍCULA =================
class Particle:
    def __init__(self, x, y, theta, weight=1.0):
        self.x = x
        self.y = y
        self.theta = theta
        self.weight = weight

# ================= SLAM =================
class ParticleSLAM(Node):
    def __init__(self):
        super().__init__('particle_slam_fixed')

        self.declare_parameter('robot_prefix', '/crazyflie')
        prefix = self.get_parameter('robot_prefix').value

        # Suscripciones
        self.create_subscription(Odometry, prefix + '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, prefix + '/scan', self.scan_cb, 10)

        # Publicadores
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, prefix + '/amcl_pose', 1)
        self.map_pub = self.create_publisher(
            OccupancyGrid, prefix + '/map',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST))

        # TF estático (Nota: Para un SLAM real, esto debería ser dinámico map->odom, 
        # pero para simplificar visualización mantenemos estático y confiamos en amcl_pose)
        self.tfbr = StaticTransformBroadcaster(self)
        self.publish_static_tf(prefix)

        # Estado
        self.last_odom = None
        self.current_roll = 0.0
        self.current_pitch = 0.0
        
        # Partículas
        self.num_particles = 50 # Reducido un poco para rendimiento en python puro
        self.particles = [Particle(0.0, 0.0, 0.0) for _ in range(self.num_particles)]

        # Mapa (Lista plana)
        self.global_map = [-1] * MAP_SIZE  # -1: Desconocido, 0: Libre, 100: Ocupado
        self.get_logger().info("Crazyflie SLAM (4 sensores) iniciado.")

    # ---------------- TF ----------------
    def publish_static_tf(self, prefix):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = prefix + '/odom'
        self.tfbr.sendTransform(t)

    # ---------------- ODOM (Motion Model) ----------------
    def odom_cb(self, msg):
        # Guardar orientación actual para usarla en la proyección del láser (Roll/Pitch del odom son fiables)
        q = msg.pose.pose.orientation
        euler = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.current_roll = euler[0]
        self.current_pitch = euler[1]
        
        # Movimiento de partículas (X, Y, Yaw)
        if self.last_odom:
            dx = msg.pose.pose.position.x - self.last_odom.pose.pose.position.x
            dy = msg.pose.pose.position.y - self.last_odom.pose.pose.position.y
            
            q_last = self.last_odom.pose.pose.orientation
            yaw_curr = euler[2]
            yaw_last = tf_transformations.euler_from_quaternion([q_last.x, q_last.y, q_last.z, q_last.w])[2]
            dtheta = yaw_curr - yaw_last

            # Ajuste de ángulo para saltos de -pi a pi
            if dtheta > math.pi: dtheta -= 2*math.pi
            if dtheta < -math.pi: dtheta += 2*math.pi

            for p in self.particles:
                # Añadir ruido al movimiento
                noise_pos = 0.02 # metros
                noise_ang = 0.05 # radianes
                
                # Modelo de movimiento simple
                p.x += dx + random.gauss(0, abs(dx)*0.1 + 0.002)
                p.y += dy + random.gauss(0, abs(dy)*0.1 + 0.002)
                p.theta += dtheta + random.gauss(0, abs(dtheta)*0.1 + 0.005)

        self.last_odom = msg

    # ---------------- SCAN (Sensor Model & Map Update) ----------------
    def scan_cb(self, scan):
        if not self.last_odom:
            return

        # 1. Calcular Pesos (Likelihood)
        # Usamos los 4 sensores específicos del Multiranger
        for p in self.particles:
            p.weight = self.calculate_likelihood(p, scan)
        
        self.normalize_weights()

        # 2. Elegir mejor partícula
        best_particle = max(self.particles, key=lambda p: p.weight)

        # 3. Mapear usando la mejor partícula
        self.update_map(best_particle, scan)

        # 4. Resample si es necesario (Effective Sample Size)
        sum_sq_weights = sum(p.weight**2 for p in self.particles)
        ess = 1.0 / (sum_sq_weights + 1e-9)
        
        if ess < self.num_particles / 2:
            self.particles = self.resample(self.particles)

        # Publicar resultados
        self.publish_pose(best_particle)
        self.publish_map()

    # ---------------- PROCESAMIENTO DE SENSORES ----------------
    def get_sensor_points(self, p, scan):
        """
        Calcula los puntos finales (x,y) de los 4 sensores en el frame MAP
        basado en la posición de la partícula (x,y,yaw) y la inclinación real (roll,pitch).
        """
        points = []
        origin = [p.x, p.y, 0.0] # Z asumido 0 para el mapa 2D
        
        # Mapeo de indices Multiranger: 0:Back, 1:Right, 2:Front, 3:Left
        # Definimos vectores dirección en el frame del cuerpo (x delante, y izquierda)
        # Front (x+), Back (x-), Left (y+), Right (y-)
        sensor_configs = [
            (scan.ranges[0], [-1, 0]), # Back
            (scan.ranges[1], [0, -1]), # Right
            (scan.ranges[2], [1, 0]),  # Front
            (scan.ranges[3], [0, 1])   # Left
        ]

        # Usamos Roll/Pitch reales (Odom) y Yaw estimado (Partícula)
        roll = self.current_roll
        pitch = self.current_pitch
        yaw = p.theta

        for r, direction in sensor_configs:
            if 0.01 < r < scan.range_max and not math.isinf(r):
                # Punto relativo al dron (sin rotar)
                local_pt = [direction[0] * r, direction[1] * r, 0.0]
                
                # Rotar al frame global
                global_pt = self.rot(roll, pitch, yaw, origin, np.add(origin, local_pt))
                points.append(global_pt)
            else:
                points.append(None) # Rango inválido
        return points

    def calculate_likelihood(self, p, scan):
        score = 1.0
        sensor_points = self.get_sensor_points(p, scan)

        for pt in sensor_points:
            if pt is None: continue

            # Convertir a indices de mapa
            mx = int((pt[0] - MAP_ORIGIN_X) / MAP_RES)
            my = int((pt[1] - MAP_ORIGIN_Y) / MAP_RES)

            if 0 <= mx < MAP_W and 0 <= my < MAP_H:
                idx = my * MAP_W + mx
                val = self.global_map[idx]
                
                if val == 100:   # Coincide con obstáculo conocido
                    score += 5.0
                elif val == 0:   # Conflicto: sensor dice obstáculo, mapa dice libre
                    score += 0.1
                else:            # Terreno desconocido
                    score += 1.0
        return score

    def update_map(self, p, scan):
        sensor_points = self.get_sensor_points(p, scan)
        
        px_map = int((p.x - MAP_ORIGIN_X) / MAP_RES)
        py_map = int((p.y - MAP_ORIGIN_Y) / MAP_RES)

        for pt in sensor_points:
            if pt is None: continue

            mx = int((pt[0] - MAP_ORIGIN_X) / MAP_RES)
            my = int((pt[1] - MAP_ORIGIN_Y) / MAP_RES)

            if not (0 <= mx < MAP_W and 0 <= my < MAP_H):
                continue

            # Bresenham para limpiar espacio libre
            for lx, ly in self.bresenham(px_map, py_map, mx, my):
                if 0 <= lx < MAP_W and 0 <= ly < MAP_H:
                    idx = ly * MAP_W + lx
                    # Si era desconocido (-1) o estaba libre, confirmar libre.
                    # No borramos obstáculos (100) tan fácilmente para estabilidad
                    if self.global_map[idx] != 100: 
                         self.global_map[idx] = 0
            
            # Marcar obstáculo al final del rayo
            if 0 <= mx < MAP_W and 0 <= my < MAP_H:
                self.global_map[my * MAP_W + mx] = 100

    # ---------------- UTILS ----------------
    def normalize_weights(self):
        total = sum(p.weight for p in self.particles)
        if total > 0:
            for p in self.particles:
                p.weight /= total
        else:
            for p in self.particles: p.weight = 1.0/self.num_particles

    def resample(self, particles):
        new_particles = []
        weights = [p.weight for p in particles]
        N = len(particles)
        index = int(random.random() * N)
        beta = 0.0
        mw = max(weights)
        for _ in range(N):
            beta += random.random() * 2.0 * mw
            while beta > weights[index]:
                beta -= weights[index]
                index = (index + 1) % N
            p = particles[index]
            new_particles.append(Particle(p.x, p.y, p.theta))
        return new_particles

    def bresenham(self, x0, y0, x1, y1):
        points = []
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0
        while True:
            points.append((x, y))
            if x == x1 and y == y1: break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
        return points

    # Lógica de rotación extraída de simple_mapper
    def rot(self, roll, pitch, yaw, origin, point):
        cosr = math.cos(roll)
        sinr = math.sin(roll)
        cosp = math.cos(pitch)
        sinp = math.sin(pitch)
        cosy = math.cos(yaw)
        siny = math.sin(yaw)

        roty = np.array([[cosy, -siny, 0], [siny, cosy, 0], [0, 0, 1]])
        rotp = np.array([[cosp, 0, sinp], [0, 1, 0], [-sinp, 0, cosp]])
        rotr = np.array([[1, 0, 0], [0, cosr, -sinr], [0, sinr, cosr]])

        # Orden de rotación: Roll -> Pitch -> Yaw
        rot_mat = np.dot(rotr, rotp)
        rot_mat = np.dot(rot_mat, roty)

        tmp = np.subtract(point, origin)
        tmp2 = np.dot(rot_mat, tmp)
        return np.add(tmp2, origin)

    # ---------------- PUB ----------------
    def publish_pose(self, p):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = p.x
        msg.pose.pose.position.y = p.y
        q = tf_transformations.quaternion_from_euler(0, 0, p.theta)
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        self.pose_pub.publish(msg)

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = MAP_RES
        msg.info.width = MAP_W
        msg.info.height = MAP_H
        msg.info.origin.position.x = MAP_ORIGIN_X
        msg.info.origin.position.y = MAP_ORIGIN_Y
        msg.data = self.global_map
        self.map_pub.publish(msg)

def main():
    rclpy.init()
    node = ParticleSLAM()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()