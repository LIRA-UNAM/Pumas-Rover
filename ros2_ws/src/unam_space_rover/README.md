# `unam_space_rover` — Simulación y Navegación Autónoma (ROS 2 Jazzy + Gazebo Harmonic)

Paquete de ROS 2 para la simulación física, percepción, mapeo (SLAM) y navegación autónoma del rover 6WD rocker-bogie en un escenario lunar basado en el reglamento del Torneo Mexicano de Robótica (TMR).

## Arquitectura del sistema

- **Modelo del rover (`urdf/unam_space_rover.urdf.xacro`):** Chasis 6WD ($76 \times 46 \times 18\text{ cm}$, altura de suspensión $48\text{ cm}$, huella de colisión $1.00 \times 0.76\text{ m}$) con plugin `DiffDrive`, LiDAR 2D GPU (`/scan`), IMU (`/imu`) y cámara RGB frontal (`/camera/image_raw`, `640×480 @ 15 Hz`).
- **Escenario lunar TMR (`worlds/`):** Arena de $10 \times 10 \times 0.10\text{ m}$ con textura procedural de regolito, paredes delimitadoras, rocas irregulares, montañas de arena, cráteres, muestras de colores (rojo, azul y verde), contenedor de acopio, tablero de control y letrero `FIN`.
- **Odometría y fusión de sensores (`config/ekf.yaml`):** Filtro EKF (`robot_localization`) que fusiona las velocidades lineales de `/odom` con la orientación y velocidad angular de `/imu` para corregir el deslizamiento lateral (*skid-steer*), publicando `/odometry/filtered` y la transformación `odom -> base_footprint`.
- **Mapeo sin GPS (`config/slam_params.yaml`):** `slam_toolbox` en modo asíncrono publicando `/map` y `map -> odom` a resolución de `0.05 m/píxel`.
- **Navegación autónoma (`config/nav2_params.yaml`):** Stack `Nav2` con planificador global `NavfnPlanner` (A*), controlador local `RegulatedPurePursuitController`, `collision_monitor` y mapas de costos local/global con limpieza de rayos al infinito (`inf_is_valid: true`).
- **Visión y misión autónoma (`scripts/`):**
  - `vision_tmr.py`: detecta muestras (rojo, azul, verde) y el letrero `FIN` con OpenCV, proyecta sus coordenadas al marco `map` vía TF2, publica `/vision/debug_image`, `/tmr/markers` y `/tmr/fin_detected`.
  - `mision_autonoma_tmr.py`: coordina la exploración por sectores; al confirmar visualmente el letrero `FIN`, cancela la búsqueda, señaliza el objetivo y ejecuta el retorno autónomo a `INICIO (0.0, 0.0)`.

## Requisitos (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-localization \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander \
  python3-opencv
