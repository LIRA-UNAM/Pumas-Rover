#!/usr/bin/env python3
import os
import math
import zlib
import struct
import random
import numpy as np

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
ASSETS_DIR = os.path.join(BASE_DIR, 'assets')
os.makedirs(ASSETS_DIR, exist_ok=True)


def save_png(filepath, rgb):
    h, w, _ = rgb.shape
    raw = b''.join(b'\x00' + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        return (struct.pack('!I', len(data)) + tag + data +
                struct.pack('!I', zlib.crc32(tag + data) & 0xffffffff))

    ihdr = struct.pack('!IIBBBBB', w, h, 8, 2, 0, 0, 0)
    with open(filepath, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n')
        f.write(chunk(b'IHDR', ihdr))
        f.write(chunk(b'IDAT', zlib.compress(raw, 6)))
        f.write(chunk(b'IEND', b''))


def generate_textures():
    n = 512
    rng = np.random.default_rng(42)
    y, x = np.mgrid[0:n, 0:n]
    u = 2.0 * np.pi * x / n
    v = 2.0 * np.pi * y / n

    h = (0.35 * np.sin(3 * u + 0.6 * np.sin(2 * v)) +
         0.20 * np.cos(5 * v + 0.5 * np.sin(3 * u)) +
         0.15 * np.sin(9 * u - 7 * v) +
         0.14 * rng.normal(0.0, 1.0, (n, n)))

    for _ in range(35):
        cx, cy = rng.integers(0, n, 2)
        rad = rng.uniform(10, 32)
        dx = np.minimum(np.abs(x - cx), n - np.abs(x - cx))
        dy = np.minimum(np.abs(y - cy), n - np.abs(y - cy))
        r = np.sqrt(dx * dx + dy * dy) / rad
        crater = np.where(r < 1.0, -0.45 * (1.0 - r * r),
                 np.where(r < 1.35, 0.22 * np.sin((r - 1.0) / 0.35 * np.pi), 0.0))
        h += crater

    # Relieve sombreado directamente en la textura (sin depender de normal_map)
    gx = np.roll(h, -1, axis=1) - np.roll(h, 1, axis=1)
    gy = np.roll(h, -1, axis=0) - np.roll(h, 1, axis=0)
    shade = np.clip(0.88 + 0.45 * (-gx + gy), 0.55, 1.25)

    h_norm = (h - h.min()) / (h.max() - h.min() + 1e-8)
    albedo = np.stack([
        np.clip((118 + 68 * h_norm) * shade, 0, 255).astype(np.uint8),
        np.clip((112 + 64 * h_norm) * shade, 0, 255).astype(np.uint8),
        np.clip((102 + 56 * h_norm) * shade, 0, 255).astype(np.uint8),
    ], axis=-1)
    save_png(os.path.join(ASSETS_DIR, 'lunar_sand.png'), albedo)

    h_rock = (0.4 * np.sin(6 * u + 4 * v) +
              0.3 * np.cos(11 * u - 9 * v) +
              0.35 * rng.normal(0.0, 1.0, (n, n)))
    hr = (h_rock - h_rock.min()) / (h_rock.max() - h_rock.min() + 1e-8)
    rock_rgb = np.stack([
        np.clip(62 + 58 * hr, 0, 255).astype(np.uint8),
        np.clip(58 + 54 * hr, 0, 255).astype(np.uint8),
        np.clip(54 + 50 * hr, 0, 255).astype(np.uint8),
    ], axis=-1)
    save_png(os.path.join(ASSETS_DIR, 'lunar_rock.png'), rock_rgb)


def write_obj(filepath, verts, uvs, normals, faces):
    with open(filepath, 'w') as f:
        for v in verts:
            f.write(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n")
        for uv in uvs:
            f.write(f"vt {uv[0]:.4f} {uv[1]:.4f}\n")
        for vn in normals:
            f.write(f"vn {vn[0]:.4f} {vn[1]:.4f} {vn[2]:.4f}\n")
        for a, b, c in faces:
            f.write(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n")


def generate_rock_obj(filepath, rx, ry, rz, seed):
    rng = random.Random(seed)
    freqs = [(rng.uniform(1.5, 4.5), rng.uniform(1.5, 4.5),
              rng.uniform(1.5, 4.5), rng.uniform(0, 6.28), rng.uniform(0.08, 0.16))
             for _ in range(5)]

    n_lat, n_lon = 10, 16
    verts, uvs, normals, faces = [], [], [], []

    for i in range(n_lat + 1):
        theta = 0.04 + (math.pi - 0.08) * i / n_lat
        for j in range(n_lon + 1):
            phi = 2.0 * math.pi * j / n_lon
            ux = math.sin(theta) * math.cos(phi)
            uy = math.sin(theta) * math.sin(phi)
            uz = math.cos(theta)

            scale = 1.0
            for fx, fy, fz, ph, amp in freqs:
                scale += amp * math.sin(fx * ux + fy * uy + fz * uz + ph)

            x = ux * rx * scale
            y = uy * ry * scale
            z = max(0.0, (uz * 0.5 + 0.45) * rz * scale)
            verts.append((x, y, z))
            uvs.append((j / n_lon * 2.0, i / n_lat * 2.0))
            normals.append((ux, uy, uz))

    cols = n_lon + 1
    for i in range(n_lat):
        for j in range(n_lon):
            p00 = i * cols + j + 1
            p10 = (i + 1) * cols + j + 1
            p11 = (i + 1) * cols + (j + 1) + 1
            p01 = i * cols + (j + 1) + 1
            faces.append((p00, p10, p11))
            faces.append((p00, p11, p01))

    write_obj(filepath, verts, uvs, normals, faces)


def generate_sand_mound_obj(filepath, radius_x, radius_y, height, seed):
    rng = random.Random(seed)
    phase1 = rng.uniform(0, 6.28)
    phase2 = rng.uniform(0, 6.28)
    n_rings, n_ang = 10, 24

    verts, uvs, normals, faces = [(0.0, 0.0, height)], [(0.5, 0.5)], [(0.0, 0.0, 1.0)], []

    for i in range(1, n_rings + 1):
        t = i / n_rings
        for j in range(n_ang + 1):
            phi = 2.0 * math.pi * j / n_ang
            wobble = 1.0 + 0.14 * math.sin(2 * phi + phase1) + 0.08 * math.cos(3 * phi + phase2)
            x = t * radius_x * wobble * math.cos(phi)
            y = t * radius_y * wobble * math.sin(phi)
            z = 0.0 if i == n_rings else max(0.0, height * math.pow(math.cos(t * math.pi * 0.5), 1.45))
            nx = math.cos(phi) * 0.65 * t
            ny = math.sin(phi) * 0.65 * t
            nz = 1.0
            l = math.sqrt(nx * nx + ny * ny + nz * nz)
            verts.append((x, y, z))
            uvs.append((0.5 + 0.5 * t * math.cos(phi), 0.5 + 0.5 * t * math.sin(phi)))
            normals.append((nx / l, ny / l, nz / l))

    cols = n_ang + 1
    for j in range(n_ang):
        faces.append((1, 2 + j, 2 + j + 1))

    for i in range(n_rings - 1):
        base = 2 + i * cols
        nxt = 2 + (i + 1) * cols
        for j in range(n_ang):
            faces.append((base + j, nxt + j, nxt + j + 1))
            faces.append((base + j, nxt + j + 1, base + j + 1))

    write_obj(filepath, verts, uvs, normals, faces)


def generate_crater_obj(filepath, radius, rim_h):
    n_rings, n_ang = 8, 24
    verts, uvs, normals, faces = [(0.0, 0.0, 0.005)], [(0.5, 0.5)], [(0.0, 0.0, 1.0)], []

    for i in range(1, n_rings + 1):
        t = i / n_rings
        for j in range(n_ang + 1):
            phi = 2.0 * math.pi * j / n_ang
            x = t * radius * math.cos(phi)
            y = t * radius * math.sin(phi)
            z = (0.005 + rim_h * (t / 0.65) ** 2.0) if t < 0.65 else max(0.0, rim_h * (1.0 - (t - 0.65) / 0.35))
            verts.append((x, y, z))
            uvs.append((0.5 + 0.5 * t * math.cos(phi), 0.5 + 0.5 * t * math.sin(phi)))
            normals.append((0.0, 0.0, 1.0))

    cols = n_ang + 1
    for j in range(n_ang):
        faces.append((1, 2 + j, 2 + j + 1))
    for i in range(n_rings - 1):
        base = 2 + i * cols
        nxt = 2 + (i + 1) * cols
        for j in range(n_ang):
            faces.append((base + j, nxt + j, nxt + j + 1))
            faces.append((base + j, nxt + j + 1, base + j + 1))

    write_obj(filepath, verts, uvs, normals, faces)


def mesh_model_sdf(name, obj_file, tex_file, pose, scale="1 1 1", col_r=0.0, col_h=0.0):
    col_xml = ""
    if col_r > 0.0 and col_h > 0.0:
        col_xml = f"""
        <collision name="col">
          <pose>0 0 {col_h/2.0:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{col_r:.3f}</radius><length>{col_h:.3f}</length></cylinder></geometry>
        </collision>"""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">{col_xml}
        <visual name="vis">
          <geometry><mesh><uri>file://{obj_file}</uri><scale>{scale}</scale></mesh></geometry>
          <material>
            <ambient>0.75 0.72 0.68 1</ambient>
            <diffuse>0.85 0.82 0.78 1</diffuse>
            <specular>0.04 0.04 0.04 1</specular>
            <pbr>
              <metal>
                <albedo_map>file://{tex_file}</albedo_map>
                <roughness>0.96</roughness>
                <metalness>0.0</metalness>
              </metal>
            </pbr>
          </material>
        </visual>
      </link>
    </model>"""


def write_world():
    sand_tex = os.path.join(ASSETS_DIR, 'lunar_sand.png')
    rock_tex = os.path.join(ASSETS_DIR, 'lunar_rock.png')

    rock1 = os.path.join(ASSETS_DIR, 'lunar_rock_1.obj')
    rock2 = os.path.join(ASSETS_DIR, 'lunar_rock_2.obj')
    rock3 = os.path.join(ASSETS_DIR, 'lunar_rock_3.obj')
    mound1 = os.path.join(ASSETS_DIR, 'sand_mound_1.obj')
    mound2 = os.path.join(ASSETS_DIR, 'sand_mound_2.obj')
    crater1 = os.path.join(ASSETS_DIR, 'crater.obj')

    generate_textures()
    generate_rock_obj(rock1, 0.45, 0.38, 0.85, seed=11)
    generate_rock_obj(rock2, 0.52, 0.44, 0.92, seed=27)
    generate_rock_obj(rock3, 0.40, 0.48, 0.78, seed=43)
    generate_sand_mound_obj(mound1, 1.05, 0.90, 0.95, seed=7)
    generate_sand_mound_obj(mound2, 1.15, 0.95, 1.05, seed=19)
    generate_crater_obj(crater1, 0.85, 0.08)

    models = [
        # Montañas de arena (colisión cilíndrica limpia + visual orgánica 3D)
        mesh_model_sdf("sand_mountain_1", mound1, sand_tex, "3.8 2.0 0 0 0 0.4", col_r=0.72, col_h=0.90),
        mesh_model_sdf("sand_mountain_2", mound2, sand_tex, "1.3 5.9 0 0 0 1.2", col_r=0.78, col_h=0.98),
        mesh_model_sdf("sand_mountain_3", mound1, sand_tex, "5.9 5.3 0 0 0 2.5", scale="0.9 0.95 0.9", col_r=0.65, col_h=0.85),

        # Grandes rocas lunares
        mesh_model_sdf("lunar_boulder_1", rock1, rock_tex, "2.5 -0.2 0 0 0 0.3", col_r=0.38, col_h=0.82),
        mesh_model_sdf("lunar_boulder_2", rock2, rock_tex, "6.6 0.6 0 0 0 1.7", col_r=0.45, col_h=0.88),
        mesh_model_sdf("lunar_boulder_3", rock3, rock_tex, "0.6 3.1 0 0 0 2.1", col_r=0.40, col_h=0.75),
        mesh_model_sdf("lunar_boulder_4", rock1, rock_tex, "4.2 7.0 0 0 0 0.9", col_r=0.38, col_h=0.82),
        mesh_model_sdf("lunar_boulder_5", rock2, rock_tex, "7.2 3.3 0 0 0 2.8", scale="0.85 0.9 0.9", col_r=0.38, col_h=0.80),

        # Cráteres visuales
        mesh_model_sdf("lunar_crater_1", crater1, sand_tex, "1.7 1.6 0 0 0 0"),
        mesh_model_sdf("lunar_crater_2", crater1, sand_tex, "4.8 3.6 0 0 0 1.1", scale="1.2 1.1 1.0"),
        mesh_model_sdf("lunar_crater_3", crater1, sand_tex, "3.1 4.9 0 0 0 2.2", scale="0.9 0.9 1.0"),
    ]

    samples = [
        ("sample_red_1",   "1.5 -0.5 0.035 0 0 0", "0.85 0.15 0.12 1"),
        ("sample_blue_1",  "2.4 1.2 0.035 0 0 0",  "0.12 0.35 0.85 1"),
        ("sample_green_1", "4.3 0.2 0.035 0 0 0",  "0.15 0.72 0.25 1"),
        ("sample_red_2",   "5.2 2.4 0.035 0 0 0",  "0.85 0.15 0.12 1"),
        ("sample_blue_2",  "2.2 3.8 0.035 0 0 0",  "0.12 0.35 0.85 1"),
        ("sample_green_2", "5.5 6.9 0.035 0 0 0",  "0.15 0.72 0.25 1"),
    ]
    for sname, spose, scolor in samples:
        models.append(f"""
    <model name="{sname}">
      <static>true</static>
      <pose>{spose}</pose>
      <link name="link">
        <visual name="vis">
          <geometry><sphere><radius>0.04</radius></sphere></geometry>
          <material><ambient>{scolor}</ambient><diffuse>{scolor}</diffuse></material>
        </visual>
      </link>
    </model>""")

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="rover_arena">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <scene>
      <ambient>0.38 0.37 0.35 1</ambient>
      <background>0.08 0.09 0.12 1</background>
      <shadows>true</shadows>
    </scene>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="lunar_sun">
      <cast_shadows>true</cast_shadows>
      <pose>4 4 12 0 0 0</pose>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <specular>0.12 0.12 0.12 1</specular>
      <direction>-0.45 0.25 -0.85</direction>
    </light>

    <!-- Cama de arena lunar TMR: 10m x 10m x 0.10m -->
    <model name="lunar_sand_arena">
      <static>true</static>
      <pose>3.5 3.5 -0.05 0 0 0</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>10.0 10.0 0.10</size></box></geometry>
          <surface>
            <friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction>
          </surface>
        </collision>
        <visual name="vis">
          <geometry><box><size>10.0 10.0 0.10</size></box></geometry>
          <material>
            <ambient>0.75 0.72 0.68 1</ambient>
            <diffuse>0.85 0.82 0.78 1</diffuse>
            <specular>0.03 0.03 0.03 1</specular>
            <pbr>
              <metal>
                <albedo_map>file://{sand_tex}</albedo_map>
                <roughness>0.98</roughness>
                <metalness>0.0</metalness>
              </metal>
            </pbr>
          </material>
        </visual>
      </link>
    </model>

    <!-- Piso exterior oscuro -->
    <model name="venue_floor">
      <static>true</static>
      <pose>3.5 3.5 -0.105 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
        <visual name="vis">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.15 0.15 0.17 1</ambient><diffuse>0.18 0.18 0.20 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Bordes delimitadores 10m x 10m -->
    <model name="arena_walls">
      <static>true</static>
      <link name="walls">
        <collision name="c_n"><pose>3.5 8.55 0.325 0 0 0</pose><geometry><box><size>10.2 0.1 0.65</size></box></geometry></collision>
        <visual name="v_n"><pose>3.5 8.55 0.325 0 0 0</pose><geometry><box><size>10.2 0.1 0.65</size></box></geometry><material><ambient>0.28 0.26 0.24 1</ambient><diffuse>0.32 0.30 0.28 1</diffuse></material></visual>
        <collision name="c_s"><pose>3.5 -1.55 0.325 0 0 0</pose><geometry><box><size>10.2 0.1 0.65</size></box></geometry></collision>
        <visual name="v_s"><pose>3.5 -1.55 0.325 0 0 0</pose><geometry><box><size>10.2 0.1 0.65</size></box></geometry><material><ambient>0.28 0.26 0.24 1</ambient><diffuse>0.32 0.30 0.28 1</diffuse></material></visual>
        <collision name="c_e"><pose>8.55 3.5 0.325 0 0 0</pose><geometry><box><size>0.1 10.2 0.65</size></box></geometry></collision>
        <visual name="v_e"><pose>8.55 3.5 0.325 0 0 0</pose><geometry><box><size>0.1 10.2 0.65</size></box></geometry><material><ambient>0.28 0.26 0.24 1</ambient><diffuse>0.32 0.30 0.28 1</diffuse></material></visual>
        <collision name="c_w"><pose>-1.55 3.5 0.325 0 0 0</pose><geometry><box><size>0.1 10.2 0.65</size></box></geometry></collision>
        <visual name="v_w"><pose>-1.55 3.5 0.325 0 0 0</pose><geometry><box><size>0.1 10.2 0.65</size></box></geometry><material><ambient>0.28 0.26 0.24 1</ambient><diffuse>0.32 0.30 0.28 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Contenedor de muestras TMR (40x60x20 cm) -->
    <model name="tmr_sample_container">
      <static>true</static>
      <pose>-0.95 1.15 0.10 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>0.40 0.60 0.20</size></box></geometry></collision>
        <visual name="vis"><geometry><box><size>0.40 0.60 0.20</size></box></geometry>
          <material><ambient>0.85 0.85 0.88 1</ambient><diffuse>0.90 0.90 0.92 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Tablero de mantenimiento TMR (40x40 cm sobre pedestal) -->
    <model name="tmr_control_panel">
      <static>true</static>
      <pose>-0.95 -1.05 0 0 0 0.78</pose>
      <link name="link">
        <collision name="col_post"><pose>0 0 0.35 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.70</length></cylinder></geometry></collision>
        <visual name="vis_post"><pose>0 0 0.35 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.70</length></cylinder></geometry>
          <material><ambient>0.3 0.3 0.35 1</ambient><diffuse>0.35 0.35 0.4 1</diffuse></material>
        </visual>
        <collision name="col_board"><pose>0 0 0.65 0 0.25 0</pose><geometry><box><size>0.10 0.40 0.40</size></box></geometry></collision>
        <visual name="vis_board"><pose>0 0 0.65 0 0.25 0</pose><geometry><box><size>0.10 0.40 0.40</size></box></geometry>
          <material><ambient>0.65 0.68 0.72 1</ambient><diffuse>0.72 0.75 0.78 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Letrero FIN -->
    <model name="tmr_fin_sign">
      <static>true</static>
      <pose>7.7 7.7 0 0 0 -2.356</pose>
      <link name="link">
        <collision name="col"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>0.08 0.65 0.90</size></box></geometry></collision>
        <visual name="vis_board"><pose>0 0 0.55 0 0 0</pose><geometry><box><size>0.06 0.65 0.45</size></box></geometry>
          <material><ambient>0.08 0.08 0.10 1</ambient><diffuse>0.10 0.10 0.12 1</diffuse></material>
        </visual>
        <visual name="vis_stripe"><pose>0.032 0 0.55 0 0 0</pose><geometry><box><size>0.01 0.55 0.12</size></box></geometry>
          <material><ambient>0.95 0.75 0.10 1</ambient><diffuse>0.95 0.78 0.15 1</diffuse></material>
        </visual>
        <visual name="vis_post"><pose>0 0 0.20 0 0 0</pose><geometry><cylinder><radius>0.035</radius><length>0.40</length></cylinder></geometry>
          <material><ambient>0.4 0.4 0.4 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material>
        </visual>
      </link>
    </model>
{''.join(models)}
  </world>
</sdf>
"""
    out_sdf = os.path.join(BASE_DIR, 'rover_arena.sdf')
    with open(out_sdf, 'w') as f:
        f.write(sdf)
    print("Escenario TMR estable generado con éxito.")


if __name__ == '__main__':
    write_world()
