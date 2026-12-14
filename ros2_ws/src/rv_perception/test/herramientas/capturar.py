#!/usr/bin/env python3
"""Captura cuadros reales de /camera/image_raw en las poses de poses.py y escribe sus metadatos.

SOLO para recoger datos de prueba: coloca el vehículo con el servicio set_pose del simulador y lee
/verdad/odometria para registrar la pose real. El sistema autónomo no usa nada de esto.
Requiere la simulación en marcha (lo hace captura_mundo.sh) y el entorno de ROS 2 cargado.

Uso: python3 capturar.py <mundo.sdf> <carpeta_salida> [--sdf model.sdf | --camara h,pitch_deg,hfov_deg]
La cámara (para las columnas «previstas por el modelo») se lee por omisión del model.sdf del repositorio.
Salida: <carpeta_salida>/<mundo>/<nombre>.png y filas añadidas a <carpeta_salida>/metadatos.csv.
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camara as G  # noqa: E402
from poses import POSES  # noqa: E402

CAMPOS = ["archivo", "mundo", "nombre", "condicion", "x_pedido", "y_pedido", "yaw_pedido_deg",
          "x_real", "y_real", "yaw_real_deg", "desplazamiento_izq_m", "error_rumbo_deg",
          "obst_frente_a_cara_m", "obst_lateral_m", "obst_puntos_visibles_modelo", "obst_base_visible_modelo",
          "rojo_px_hsv", "linea_int_visible_m", "linea_ext_visible_m", "lineas_visibles_modelo",
          "v_fondo_mediana", "v_lineas_p99", "stamp_s", "libgl_always_software", "observaciones"]
ESPERA_TRAS_COLOCAR = 0.4   # s simulados entre la colocación y el cuadro que se guarda


class Capturador:
    def __init__(self):
        self.nodo = rclpy.create_node("captura_datos_prueba")
        self.puente = CvBridge()
        self.img = self.odo = self.reloj = None
        self.nodo.create_subscription(Image, "/camera/image_raw", lambda m: setattr(self, "img", m), 10)
        self.nodo.create_subscription(Odometry, "/verdad/odometria", lambda m: setattr(self, "odo", m), 10)
        self.nodo.create_subscription(Clock, "/clock", self._reloj, 10)

    def _reloj(self, m):
        self.reloj = m.clock.sec + m.clock.nanosec * 1e-9

    def girar(self, cond, tmax=10.0):
        t0 = time.time()
        while not cond() and time.time() - t0 < tmax:
            rclpy.spin_once(self.nodo, timeout_sec=0.05)
        return cond()

    @staticmethod
    def poner(x, y, yaw):
        req = (f'name: "rv", position: {{x: {x:.5f}, y: {y:.5f}, z: 0.0}}, '
               f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}')
        r = subprocess.run(["ign", "service", "-s", "/world/pista_ovalada/set_pose", "--reqtype", "ignition.msgs.Pose",
                            "--reptype", "ignition.msgs.Boolean", "--timeout", "3000", "--req", req],
                           capture_output=True, text=True)
        return "data: true" in r.stdout

    def capturar(self, pose):
        if not self.poner(*pose):
            return None, None, "set_pose falló"
        self.girar(lambda: self.reloj is not None, 5)
        t_obj = self.reloj + ESPERA_TRAS_COLOCAR

        def t(m):
            return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

        if not self.girar(lambda: self.img is not None and t(self.img) >= t_obj
                          and self.odo is not None and t(self.odo) >= t_obj, 10):
            return None, None, "no llegó un cuadro posterior a la colocación"
        return self.img, self.odo, ""


def fila_metadatos(cam, nombre_mundo, nombre, cond, pose, img, odo, bgr, archivo):
    p, q = odo.pose.pose.position, odo.pose.pose.orientation
    yaw_r = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    pose_r = (p.x, p.y, yaw_r)
    obs = []
    if math.hypot(p.x - pose[0], p.y - pose[1]) > 0.005 or abs(G.envolver(yaw_r - pose[2])) > math.radians(0.5):
        obs.append("pose real difiere de la pedida")
    lv = G.lineas_visibles(cam, pose_r)
    n_caja, base, _, cara_x, cara_y = G.caja_en_imagen(cam, pose_r)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    Hh, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    rojo = int(((((Hh < 10) | (Hh > 170)) & (S > 100) & (V > 25))).sum())
    vis = [k for k in ("interior", "exterior") if lv[k]["longitud"] > 0.05]
    return dict(
        archivo=archivo, mundo=nombre_mundo, nombre=nombre, condicion=cond,
        x_pedido=f"{pose[0]:.4f}", y_pedido=f"{pose[1]:.4f}", yaw_pedido_deg=f"{math.degrees(pose[2]):.2f}",
        x_real=f"{p.x:.4f}", y_real=f"{p.y:.4f}", yaw_real_deg=f"{math.degrees(yaw_r):.2f}",
        desplazamiento_izq_m=f"{-G.distancia_eje(p.x, p.y):.4f}",
        error_rumbo_deg=f"{math.degrees(G.envolver(yaw_r - G.rumbo_tangente(p.x, p.y))):.2f}",
        obst_frente_a_cara_m=f"{cara_x - G.FRENTE:.3f}" if cara_x > -0.2 else "detrás",
        obst_lateral_m=f"{cara_y:.3f}", obst_puntos_visibles_modelo=n_caja, obst_base_visible_modelo=int(base),
        rojo_px_hsv=rojo,
        linea_int_visible_m=f"{lv['interior']['longitud']:.3f}", linea_ext_visible_m=f"{lv['exterior']['longitud']:.3f}",
        lineas_visibles_modelo="+".join(vis) if vis else "ninguna",
        v_fondo_mediana=int(np.median(V)), v_lineas_p99=int(np.percentile(V, 99)),
        stamp_s=f"{img.header.stamp.sec + img.header.stamp.nanosec * 1e-9:.3f}",
        libgl_always_software=os.environ.get("LIBGL_ALWAYS_SOFTWARE", "0"),
        observaciones="; ".join(obs))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mundo", help="archivo del mundo, p. ej. pista_ovalada.sdf (solo se usa como etiqueta)")
    ap.add_argument("salida", type=Path, help="carpeta de datos")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sdf", type=Path, default=G.SDF_VEHICULO, help="model.sdf del que leer la cámara")
    g.add_argument("--camara", help="h,pitch_grados,hfov_grados (en lugar de leer el SDF)")
    a = ap.parse_args()
    cam = G.Camara.desde_texto(a.camara) if a.camara else G.Camara.desde_sdf(a.sdf)
    print(f"Cámara para las columnas del modelo: {cam}")

    nombre_mundo = a.mundo.replace(".sdf", "")
    (a.salida / nombre_mundo).mkdir(parents=True, exist_ok=True)
    csv_ruta = a.salida / "metadatos.csv"
    nuevo = not csv_ruta.exists()
    rclpy.init()
    cap = Capturador()
    if not cap.girar(lambda: cap.img is not None, 20):
        print("ERROR: no llegan imágenes de /camera/image_raw")
        return 1
    filas = []
    for nombre, pose, cond in POSES:
        img, odo, err = cap.capturar(pose)
        if img is None:
            print(f"  {nombre}: FALLO ({err})")
            filas.append(dict(archivo="", mundo=nombre_mundo, nombre=nombre, condicion=cond, observaciones=err))
            continue
        bgr = cap.puente.imgmsg_to_cv2(img, desired_encoding="bgr8")
        archivo = f"{nombre_mundo}/{nombre}.png"
        cv2.imwrite(str(a.salida / archivo), bgr)
        f = fila_metadatos(cam, nombre_mundo, nombre, cond, pose, img, odo, bgr, archivo)
        filas.append(f)
        print(f"  {nombre:26s} líneas={f['lineas_visibles_modelo']:18s} rojo={f['rojo_px_hsv']:6d} "
              f"V_fondo={f['v_fondo_mediana']:3d} V_p99={f['v_lineas_p99']:3d} {f['observaciones']}")
    with open(csv_ruta, "a", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=CAMPOS)
        if nuevo:
            w.writeheader()
        w.writerows(filas)
    cap.nodo.destroy_node()
    rclpy.shutdown()
    ok = sum(1 for f in filas if f.get("archivo"))
    print(f"{ok}/{len(POSES)} capturas guardadas en {a.salida / nombre_mundo}")
    return 0 if ok == len(POSES) else 1


if __name__ == "__main__":
    sys.exit(main())
