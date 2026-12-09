#!/usr/bin/env python3
import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator, x, y, yaw_deg):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    yaw = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def navigate_to(navigator, label, x, y, yaw_deg):
    print(f'\n>>> Enviando meta autónoma: {label} ({x:.2f}, {y:.2f})')
    goal = make_pose(navigator, x, y, yaw_deg)
    navigator.goToPose(goal)

    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback is not None:
            print(f'[{label}] Distancia restante: {feedback.distance_remaining:.2f} m', end='\r')
        time.sleep(0.5)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print(f'\n[OK] Llegada confirmada a {label}.')
        return True
    print(f'\n[ERROR] No se completó {label} (estado: {result}).')
    return False


def main():
    rclpy.init()
    navigator = BasicNavigator()

    print('Esperando a que Nav2 esté activo...')
    navigator.waitUntilNav2Active(localizer='bt_navigator')

    # 1. Ida desde INICIO hacia el letrero FIN (con margen seguro frente a paredes/rocas)
    if navigate_to(navigator, 'ZONA FIN', 6.5, 6.5, 45.0):
        print('>>> Letrero FIN alcanzado. Esperando 3 segundos antes del retorno...')
        time.sleep(3.0)
        # 2. Regreso autónomo al punto de INICIO
        navigate_to(navigator, 'ZONA INICIO', 0.0, 0.0, 180.0)

    rclpy.shutdown()


if __name__ == '__main__':
    main()
