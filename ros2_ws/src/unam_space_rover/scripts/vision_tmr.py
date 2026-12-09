#!/usr/bin/env python3
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros


def quat_to_rot_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ])


class VisionTMR(Node):
    def __init__(self):
        super().__init__('vision_tmr_node')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.sub = self.create_subscription(Image, '/camera/image_raw', self.cb_image, 10)
        self.pub_img = self.create_publisher(Image, '/vision/debug_image', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/tmr/markers', 10)
        self.pub_fin = self.create_publisher(Bool, '/tmr/fin_detected', 10)

        # Registro de detecciones: lista de [color, x, y]
        self.rocks = []
        self.fin_hits = 0
        self.fin_found = False
        self.fin_pos = None

        self.get_logger().info('Nodo de visión TMR iniciado. Escuchando /camera/image_raw...')

    def get_camera_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'camera_link', rclpy.time.Time())
            t = tf.transform.translation
            R = quat_to_rot_matrix(tf.transform.rotation)
            return np.array([t.x, t.y, t.z]), R
        except Exception:
            return None, None

    def register_rock(self, color, wx, wy):
        if not (-1.5 <= wx <= 8.5 and -1.5 <= wy <= 8.5):
            return
        for r in self.rocks:
            if r[0] == color and math.hypot(r[1] - wx, r[2] - wy) < 0.85:
                r[1] = 0.8 * r[1] + 0.2 * wx
                r[2] = 0.8 * r[2] + 0.2 * wy
                return
        self.rocks.append([color, wx, wy])
        self.get_logger().info(
            f'[MUESTRA DETECTADA] Roca {color.upper()} registrada en map ({wx:.2f}, {wy:.2f}) '
            f'| Total catalogadas: {len(self.rocks)}'
        )

    def publish_markers(self):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        palette = {
            'rojo':  (0.95, 0.15, 0.12),
            'azul':  (0.12, 0.40, 0.95),
            'verde': (0.15, 0.85, 0.25),
        }

        for idx, (color, x, y) in enumerate(self.rocks):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'tmr_rocks'
            m.id = idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(x)
            m.pose.position.y = float(y)
            m.pose.position.z = 0.12
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.22
            r, g, b = palette[color]
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.95
            arr.markers.append(m)

        if self.fin_pos is not None:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'tmr_fin'
            m.id = 999
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = float(self.fin_pos[0])
            m.pose.position.y = float(self.fin_pos[1])
            m.pose.position.z = 0.45
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = 0.25, 0.55, 0.45
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.82, 0.10, 0.95
            arr.markers.append(m)

        self.pub_markers.publish(arr)

    def cb_image(self, msg):
        h, w = msg.height, msg.width
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
        rgb = raw.copy() if msg.encoding == 'rgb8' else cv2.cvtColor(raw, cv2.COLOR_BGR2RGB)
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)

        cam_pos, cam_R = self.get_camera_pose()
        fx = (w / 2.0) / math.tan(1.25 / 2.0)

        # 1. Detección de muestras de rocas (rojo, azul, verde)
        masks = {
            'rojo':  cv2.bitwise_or(
                cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255])),
                cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
            ),
            'azul':  cv2.inRange(hsv, np.array([100, 110, 70]), np.array([130, 255, 255])),
            'verde': cv2.inRange(hsv, np.array([45, 100, 60]), np.array([85, 255, 255])),
        }
        draw_colors = {
            'rojo': (255, 50, 50),
            'azul': (60, 140, 255),
            'verde': (50, 230, 80),
        }

        for cname, mask in masks.items():
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                area = cv2.contourArea(c)
                if area < 70 or area > 4000:
                    continue
                x, y, bw, bh = cv2.boundingRect(c)
                aspect = bw / float(max(bh, 1))
                cy = y + bh / 2.0
                cx = x + bw / 2.0
                if not (0.5 <= aspect <= 2.0) or cy < h * 0.35:
                    continue

                cv2.rectangle(rgb, (x, y), (x + bw, y + bh), draw_colors[cname], 2)
                cv2.putText(rgb, cname.upper(), (x, max(15, y - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, draw_colors[cname], 2)

                if cam_pos is not None:
                    ray_cam = np.array([1.0, -(cx - w / 2.0) / fx, -(cy - h / 2.0) / fx])
                    ray_world = cam_R @ ray_cam
                    if ray_world[2] < -0.05:
                        t = (0.04 - cam_pos[2]) / ray_world[2]
                        if 0.4 < t < 3.8:
                            wx = cam_pos[0] + t * ray_world[0]
                            wy = cam_pos[1] + t * ray_world[1]
                            self.register_rock(cname, wx, wy)

        # 2. Detección del letrero FIN (franja amarilla horizontal)
        yellow_mask = cv2.inRange(hsv, np.array([15, 80, 45]), np.array([40, 255, 255]))
        contours, _ = cv2.findContours(yellow_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        saw_fin_this_frame = False
        for c in contours:
            area = cv2.contourArea(c)
            if area < 300:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            aspect = bw / float(max(bh, 1))
            if aspect > 1.6 and (y + bh / 2.0) < h * 0.78:
                dist = (0.55 * fx) / float(max(bw, 1))
                if dist < 4.8:
                    saw_fin_this_frame = True
                    cv2.rectangle(rgb, (x, y), (x + bw, y + bh), (255, 220, 0), 3)
                    cv2.putText(rgb, f'LETRERO FIN ({dist:.1f}m)', (x, max(20, y - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 220, 0), 2)
                    if cam_pos is not None:
                        cx = x + bw / 2.0
                        cy = y + bh / 2.0
                        ray_cam = np.array([1.0, -(cx - w / 2.0) / fx, -(cy - h / 2.0) / fx])
                        ray_cam /= np.linalg.norm(ray_cam)
                        ray_world = cam_R @ ray_cam
                        self.fin_pos = (
                            cam_pos[0] + dist * ray_world[0],
                            cam_pos[1] + dist * ray_world[1],
                        )
                    break

        if saw_fin_this_frame:
            self.fin_hits += 1
            if self.fin_hits >= 3 and not self.fin_found:
                self.fin_found = True
                self.get_logger().info('>>> [VISIÓN] ¡LETRERO FIN CONFIRMADO VISUALMENTE! <<<')
        else:
            self.fin_hits = max(0, self.fin_hits - 1)

        # Publicar estado de FIN, marcadores e imagen anotada
        fin_msg = Bool()
        fin_msg.data = self.fin_found
        self.pub_fin.publish(fin_msg)
        self.publish_markers()

        out = Image()
        out.header = msg.header
        out.height = h
        out.width = w
        out.encoding = 'rgb8'
        out.step = w * 3
        out.data = rgb.tobytes()
        self.pub_img.publish(out)


def main():
    rclpy.init()
    node = VisionTMR()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

