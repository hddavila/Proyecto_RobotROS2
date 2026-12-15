"""Nodo de percepción de Robot-Vision (Fase 4). Diseño: doc/fase3_diseno.md.

Entrada:  /camera/image_raw (única fuente de percepción).
Salidas:  /percepcion/carril      nav_msgs/Path            centro del carril; solo se publica si es válido
          /percepcion/obstaculo   geometry_msgs/PolygonStamped  extremos izquierdo y derecho del borde frontal
                                                                de la base de la caja; solo si se detecta
          /percepcion/depuracion  sensor_msgs/Image        opcional (publicar_depuracion)
Marco de todos los puntos: x adelante, y a la izquierda, origen en el suelo bajo el eje de las ruedas (m).
No usa odometría, TF ni información del simulador. No publica órdenes de movimiento.

Uso:  ros2 run rv_perception percepcion --ros-args --params-file \
          $(ros2 pkg prefix rv_perception)/share/rv_perception/config/percepcion.yaml
"""
import time
from collections import Counter
from dataclasses import fields

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

from rv_perception import vision


class Percepcion(Node):
    def __init__(self):
        super().__init__("percepcion")
        generales = {"topico_camara": "/camera/image_raw", "topico_carril": "/percepcion/carril",
                     "topico_obstaculo": "/percepcion/obstaculo", "topico_depuracion": "/percepcion/depuracion",
                     "publicar_depuracion": False, "marco": "rv_vehiculo", "periodo_informe": 1.0}
        g = {k: self.declare_parameter(k, v).value for k, v in generales.items()}
        self.p = vision.Parametros(**{f.name: self.declare_parameter(f.name, f.default).value
                                      for f in fields(vision.Parametros)})
        self.geo = vision.Geometria(self.p)
        self.marco = g["marco"]
        self.depurar = g["publicar_depuracion"]
        self.puente = CvBridge()
        self.memoria = None              # (y_c(x_memoria), instante de la imagen en s)
        self.pub_carril = self.create_publisher(Path, g["topico_carril"], 10)
        self.pub_obst = self.create_publisher(PolygonStamped, g["topico_obstaculo"], 10)
        self.pub_dep = self.create_publisher(Image, g["topico_depuracion"], 1) if self.depurar else None
        self.create_subscription(Image, g["topico_camara"], self.al_recibir, qos_profile_sensor_data)
        self.periodo = g["periodo_informe"]
        self.create_timer(self.periodo, self.informar)
        self._reiniciar_estadisticas()
        self.ultimo = None
        f0, f1 = self.geo.filas_roi()
        self.get_logger().info(f"Escuchando {g['topico_camara']} · región de interés: filas {f0}–{f1} · "
                               f"depuración {'activada' if self.depurar else 'desactivada'}")

    def _reiniciar_estadisticas(self):
        self.n = 0
        self.t_proc = []
        self.modos = Counter()
        self.n_caja = 0

    def al_recibir(self, msg):
        t0 = time.perf_counter()
        bgr = self.puente.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        if bgr.shape[:2] != (self.p.imagen_alto, self.p.imagen_ancho):
            self.get_logger().warn(f"Imagen de tamaño inesperado {bgr.shape[1]}×{bgr.shape[0]}: se descarta",
                                   throttle_duration_sec=5.0)
            return
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        memoria = None
        if self.memoria is not None and 0.0 <= t - self.memoria[1] <= self.p.memoria_max:
            memoria = self.memoria[0]
        res = vision.percibir_carril(hsv, self.geo, memoria)
        if res.valido:
            self.memoria = (res.y_memoria, t)
            self.pub_carril.publish(self._path(msg.header.stamp, res.centro))
        caja = vision.detectar_caja(hsv, self.geo)
        if caja is not None:
            self.pub_obst.publish(self._poligono(msg.header.stamp, caja))
        if self.depurar:
            salida = self.puente.cv2_to_imgmsg(vision.dibujar(bgr, self.geo, res, caja), encoding="bgr8")
            salida.header = msg.header
            self.pub_dep.publish(salida)
        self.n += 1
        self.t_proc.append(time.perf_counter() - t0)
        self.modos[res.modo] += 1
        self.n_caja += caja is not None
        self.ultimo = (res, caja)

    def _path(self, stamp, centro):
        m = Path()
        m.header.stamp, m.header.frame_id = stamp, self.marco
        for x, y in centro:
            ps = PoseStamped()
            ps.header = m.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            m.poses.append(ps)
        return m

    def _poligono(self, stamp, caja):
        m = PolygonStamped()
        m.header.stamp, m.header.frame_id = stamp, self.marco
        m.polygon.points = [Point32(x=caja.x_frente, y=caja.y_izq, z=0.0),
                            Point32(x=caja.x_frente, y=caja.y_der, z=0.0)]
        return m

    def informar(self):
        if self.n == 0:
            self.get_logger().warn("Aún no llegan imágenes: ¿está corriendo la simulación?")
            return
        tp = sorted(self.t_proc)
        texto = (f"{self.n / self.periodo:.1f} cuadros/s · proceso medio {1e3 * sum(tp) / len(tp):.1f} ms, "
                 f"máx {1e3 * tp[-1]:.1f} ms · modos {dict(self.modos)}")
        res, caja = self.ultimo
        if res.valido:
            texto += f" · yc({self.p.x_memoria:.1f})={100 * res.y_memoria:+.1f} cm, yc({self.p.x_referencia:.1f})={100 * res.y_ref:+.1f} cm"
        if caja is not None:
            texto += f" · caja a {caja.distancia:.3f} m (y {caja.y_der:+.3f}…{caja.y_izq:+.3f})"
        self.get_logger().info(texto)
        self._reiniciar_estadisticas()


def main():
    rclpy.init()
    nodo = Percepcion()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
