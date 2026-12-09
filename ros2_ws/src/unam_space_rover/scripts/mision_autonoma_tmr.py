#!/usr/bin/env python3
import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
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


def main():
    rclpy.init()
    navigator = BasicNavigator()

    estado = {'fin_visto': False}

    def cb_fin(msg):
        if msg.data and not estado['fin_visto']:
            estado['fin_visto'] = True

    navigator.create_subscription(Bool, '/tmr/fin_detected', cb_fin, 10)

    print('Esperando a que Nav2 esté activo...')
    navigator.waitUntilNav2Active(localizer='bt_navigator')

    # Ruta de exploración por sectores de la arena lunar 10x10 m
    sectores = [
        ('Sector Sur-Centro', 1.8, 1.3, 20.0),
        ('Sector Este',       4.8, 0.4, 70.0),
        ('Sector Centro',     4.6, 3.6, 120.0),
        ('Sector Oeste',      2.4, 4.2, 45.0),
        ('Sector Noreste',    6.5, 6.7, 45.0),
    ]

    print('\n=== INICIANDO EXPLORACIÓN AUTÓNOMA TMR (SIN GPS) ===')
    for nombre, x, y, yaw in sectores:
        if estado['fin_visto']:
            break

        print(f'\n>>> Explorando {nombre} ({x:.2f}, {y:.2f})...')
        navigator.goToPose(make_pose(navigator, x, y, yaw))

        while not navigator.isTaskComplete():
            rclpy.spin_once(navigator, timeout_sec=0.1)
            if estado['fin_visto']:
                print('\n>>> [AUTONOMÍA] ¡Letrero FIN detectado por cámara! Cancelando búsqueda...')
                navigator.cancelTask()
                break
            fb = navigator.getFeedback()
            if fb is not None:
                print(f'[{nombre}] Restante: {fb.distance_remaining:.2f} m   ', end='\r')
            time.sleep(0.25)

        if estado['fin_visto']:
            break

        res = navigator.getResult()
        if res == TaskResult.SUCCEEDED:
            print(f'\n[OK] {nombre} explorado.')
        else:
            print(f'\n[AVISO] {nombre} omitido (estado: {res}), continuando exploración...')

    # Pausa de señalización del hallazgo de FIN
    if estado['fin_visto']:
        print('\n>>> Objetivo FIN localizado y señalado en el mapa. Esperando 3 s antes del retorno...')
    else:
        print('\n>>> Exploración de sectores completada. Iniciando retorno a INICIO...')
    time.sleep(3.0)

    # Retorno autónomo al punto de partida (0.0, 0.0)
    print('\n>>> Enviando retorno autónomo a ZONA INICIO (0.00, 0.00)...')
    navigator.goToPose(make_pose(navigator, 0.0, 0.0, 180.0))
    while not navigator.isTaskComplete():
        fb = navigator.getFeedback()
        if fb is not None:
            print(f'[RETORNO INICIO] Restante: {fb.distance_remaining:.2f} m   ', end='\r')
        time.sleep(0.4)

    if navigator.getResult() == TaskResult.SUCCEEDED:
        print('\n=== [MISIÓN COMPLETADA] Rover de regreso en ZONA INICIO ===')
    else:
        print('\n[AVISO] El retorno no alcanzó la tolerancia exacta.')

    rclpy.shutdown()


if __name__ == '__main__':
    main()

