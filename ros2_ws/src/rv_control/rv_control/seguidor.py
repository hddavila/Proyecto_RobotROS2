"""Nodo «seguidor»: sigue el carril con Pure Pursuit a partir de /percepcion/carril y publica /cmd_vel.

Diseño: doc/fase3_diseno.md (§4 controlador, §5 estados, §6 seguridad) y estrategia revisada de evasión de la
Fase 6 (inicio anticipado a distancia_inicio, confirmación del hueco sin extrapolar, reincorporación con factor 1).
Entradas: /percepcion/carril (nav_msgs/Path, marco del vehículo: x delante, y izquierda, origen en el eje de
las ruedas) y /percepcion/obstaculo (geometry_msgs/PolygonStamped). No usa odometría, TF ni otros sensores.

Estados:
  ESPERA       velocidad cero hasta recibir `cuadros_arranque` carriles válidos seguidos.
  SEGUIR       Pure Pursuit: punto del centro a distancia L; ω = v·2·y/L²; |ω| ≤ w_max (reduciendo v).
  APROXIMAR    caja en el carril a ≤ distancia_aproximar: velocidad_aproximacion.
  DESPLAZAR    (solo con evasion_habilitada) Pure Pursuit sobre el carril trasladado `objetivo` m (+ izquierda).
               Se entra con la caja a ≤ distancia_inicio, carril visible recto y hueco estimado ≥ hueco_min
               durante cuadros_decision cuadros (el carril se prolonga en recta SOLO para esta estimación).
               Con la caja a ≤ distancia_confirmacion y dentro del tramo del carril: hueco medido sin extrapolar
               ≥ hueco_min durante cuadros_decision cuadros seguidos (si un cuadro no lo cumple → PARADA).
               Con la caja a ≤ distancia_parada: confirmado y |desplazamiento − objetivo| ≤ tolerancia → PASAR.
  PASAR        mantiene el objetivo; avance ordenado desde la última vez que midió la caja ≥
               factor_reincorporacion · (D_última + s_req_extra) → REINCORPORAR. Los cuadros con
               x_frente < x_caja_min (cara frontal fuera del borde inferior de la imagen: distancia saturada) no
               actualizan D_última ni reinician el avance; sí pasan las comprobaciones de seguridad.
  REINCORPORAR objetivo 0, con anticipación distancia_anticipacion_reincorporacion;
               |y_c(x_margen)| < umbral_reincorporado → SEGUIR.
  PARADA       velocidad cero; se mantiene hasta reiniciar el nodo. Causas (§6):
               - sin carril válido durante tiempo_perdida (mientras tanto se mantiene la última orden);
               - |y_c(x_margen)| > y_margen_max;
               - caja en el carril a ≤ distancia_parada sin evasión en curso;
               - en DESPLAZAR/PASAR, con la caja vista a ≤ distancia_parada: margen lateral medido < margen_caja;
               - hueco no confirmado o desalineado al llegar a distancia_parada;
               - caja perdida durante DESPLAZAR.
Al cerrarse (Ctrl+C / SIGTERM) publica velocidad cero antes de terminar.
"""
import math
import signal
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

ESPERA, SEGUIR, APROXIMAR, PARADA = "ESPERA", "SEGUIR", "APROXIMAR", "PARADA"
DESPLAZAR, PASAR, REINCORPORAR = "DESPLAZAR", "PASAR", "REINCORPORAR"
EVASION = (DESPLAZAR, PASAR, REINCORPORAR)


def sello(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def punto_objetivo(P, L):
    """Primer punto del centro (polilínea P, Nx2) a distancia L del origen, interpolado. None si no llega."""
    d = np.hypot(P[:, 0], P[:, 1])
    i = int(np.argmax(d >= L))
    if d[i] < L:
        return None
    if i == 0:
        return P[0]
    a = (L - d[i - 1]) / (d[i] - d[i - 1])
    return P[i - 1] + a * (P[i] - P[i - 1])


def trasladar(P, desplazamiento):
    """Polilínea trasladada `desplazamiento` m por su normal izquierda (+ izquierda)."""
    if desplazamiento == 0.0:
        return P
    t = np.gradient(P, axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    return P + desplazamiento * np.c_[-t[:, 1], t[:, 0]]


class Seguidor(Node):
    def __init__(self):
        super().__init__("seguidor")
        par = {
            "topico_carril": "/percepcion/carril",
            "topico_obstaculo": "/percepcion/obstaculo",
            "topico_cmd_vel": "/cmd_vel",
            "frecuencia": 20.0,                 # Hz de publicación en /cmd_vel
            "velocidad": 0.10,                  # m/s en SEGUIR
            "velocidad_max": 0.20,              # m/s, tope absoluto
            "velocidad_aproximacion": 0.08,     # m/s en APROXIMAR
            "distancia_anticipacion": 0.40,     # L (m)
            "w_max": 1.5,                       # rad/s
            "cuadros_arranque": 5,
            "tiempo_perdida": 0.30,             # s sin carril válido → PARADA
            "x_margen": 0.15,                   # m, donde se mide el margen con la línea
            "y_margen_max": 0.185,              # m, |y_c(x_margen)| máximo
            "semiancho_carril": 0.30,           # m, para decidir si la caja está en el carril
            "frente_vehiculo": 0.10,            # m, x del frontal
            "distancia_aproximar": 1.0,         # m desde el frontal
            "distancia_parada": 0.30,           # m desde el frontal
            "obstaculo_max": 0.30,              # s de validez de la última detección de la caja
            "periodo_informe": 1.0,             # s
            # --- evasión (Fase 6, estrategia revisada) ---
            "evasion_habilitada": False,
            "velocidad_evasion": 0.10,          # m/s en DESPLAZAR, PASAR y REINCORPORAR
            "distancia_inicio": 1.2,            # m desde el frontal: inicio anticipado del desplazamiento
            "cuadros_decision": 5,
            "hueco_min": 0.205,                 # m
            "borde_linea": 0.2875,              # m, cara interior de la línea respecto al centro del carril
            "recta_max": 0.01,                  # m, desviación máxima del carril visible respecto a una recta
            "sesgo_objetivo": 0.01,             # m hacia la caja respecto al centro del hueco
            "distancia_confirmacion": 0.75,     # m desde el frontal
            "tolerancia_alineacion": 0.015,     # m
            "margen_caja": 0.02,                # m, margen lateral medido mínimo con la caja
            "semiancho_vehiculo": 0.0825,       # m
            "s_req_extra": 0.30,                # m: fondo de la caja 0,10 + largo del vehículo 0,20
            "factor_reincorporacion": 1.0,
            "umbral_reincorporado": 0.03,       # m
            "x_caja_min": 0.14,                 # m: x_frente menor = distancia saturada por el borde de la imagen
            "distancia_anticipacion_reincorporacion": 0.30,  # L (m) solo en REINCORPORAR
        }
        for k, v in par.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.c = {k: g(k) for k in par}
        vmax = float(self.c["velocidad_max"])
        self.c["velocidad"] = min(float(self.c["velocidad"]), vmax)
        self.c["velocidad_aproximacion"] = min(float(self.c["velocidad_aproximacion"]), self.c["velocidad"])
        self.c["velocidad_evasion"] = min(float(self.c["velocidad_evasion"]), vmax)

        self.pub = self.create_publisher(Twist, self.c["topico_cmd_vel"], 10)
        self.create_subscription(Path, self.c["topico_carril"], self.al_carril, qos_profile_sensor_data)
        self.create_subscription(PolygonStamped, self.c["topico_obstaculo"], self.al_obstaculo,
                                 qos_profile_sensor_data)
        self.estado = ESPERA
        self.motivo = ""
        self.carril = None          # (instante de la imagen, puntos Nx2)
        self.racha = 0              # carriles válidos seguidos (sin huecos > tiempo_perdida)
        self.caja = None            # (instante de la imagen, x_frente, y_izq, y_der)
        self.orden = (0.0, 0.0)
        self.n_carril = 0
        self.ultimo_informe = None
        self.ultimo_paso = None
        self.reiniciar_evasion()
        self.create_timer(1.0 / float(self.c["frecuencia"]), self.paso)
        self.get_logger().info(f"seguidor listo · {self.c}")

    def reiniciar_evasion(self):
        self.decision = []          # estimaciones (h_izq, h_der, y_izq_rel, y_der_rel) de cuadros seguidos
        self.caja_decision = None   # sello de la última imagen de caja contada
        self.lado = 0               # +1 izquierda, -1 derecha
        self.objetivo = 0.0         # m, desplazamiento lateral objetivo respecto al centro (+ izquierda)
        self.confirmados = 0
        self.confirmado = False
        self.d_ultima = None        # m, última distancia medida a la caja
        self.sello_ultima = None
        self.avance = 0.0           # m, avance ordenado desde la última vez que vio la caja
        self.registrado = False

    # ---------- entradas ----------
    def al_carril(self, msg):
        t = sello(msg)
        P = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        if len(P) < 2:
            return
        if self.carril is not None and 0.0 <= t - self.carril[0] <= self.c["tiempo_perdida"]:
            self.racha += 1
        else:
            self.racha = 1
        self.carril = (t, P)
        self.n_carril += 1

    def al_obstaculo(self, msg):
        a, b = msg.polygon.points[0], msg.polygon.points[1]
        self.caja = (sello(msg), a.x, a.y, b.y)

    # ---------- decisión ----------
    def parar(self, motivo):
        if self.estado != PARADA:
            self.estado, self.motivo = PARADA, motivo
            self.get_logger().warn(f"PARADA: {motivo}")
        self.orden = (0.0, 0.0)

    def cambiar(self, nuevo, detalle=""):
        if nuevo != self.estado:
            self.get_logger().info(f"{nuevo}" + (f": {detalle}" if detalle else ""))
            self.estado = nuevo

    def caja_reciente(self, ahora):
        return self.caja is not None and ahora - self.caja[0] <= self.c["obstaculo_max"]

    def caja_en_carril(self, ahora, P):
        """Distancia (m, desde el frontal) a la caja si está en el carril y es reciente; si no, None."""
        if not self.caja_reciente(ahora):
            return None
        _, x, y_izq, y_der = self.caja
        yc = float(np.interp(x, P[:, 0], P[:, 1]))      # fuera del tramo: valor del extremo
        s = self.c["semiancho_carril"]
        if y_der > yc + s or y_izq < yc - s:
            return None
        return x - self.c["frente_vehiculo"]

    def pure_pursuit(self, P, v, L=None):
        obj = punto_objetivo(P, self.c["distancia_anticipacion"] if L is None else L)
        if obj is None:
            return None
        L2 = float(obj[0] ** 2 + obj[1] ** 2)
        k = 2.0 * float(obj[1]) / L2
        w = v * k
        if abs(w) > self.c["w_max"]:
            v = self.c["w_max"] / abs(k)
            w = math.copysign(self.c["w_max"], k)
        return v, w

    def estimar_decision(self, P):
        """Un cuadro de la decisión anticipada: (h_izq, h_der, y_izq_rel, y_der_rel) o None si no es válido.

        El centro del carril visible se ajusta a una recta; si se aparta más de recta_max, no hay estimación.
        La recta se prolonga hasta la caja SOLO para estimar el lado y el objetivo (no para controlar)."""
        _, xf, y_izq, y_der = self.caja
        coef = np.polyfit(P[:, 0], P[:, 1], 1)
        if np.abs(np.polyval(coef, P[:, 0]) - P[:, 1]).max() > self.c["recta_max"]:
            return None
        yc = float(np.polyval(coef, xf))
        b = self.c["borde_linea"]
        return (yc + b) - y_izq, y_der - (yc - b), y_izq - yc, y_der - yc

    def decidir(self, ahora, P, d_caja):
        """Acumula cuadros de decisión (caja nueva en cada uno). Devuelve True al iniciar DESPLAZAR."""
        if self.caja[0] == self.caja_decision:
            return False
        self.caja_decision = self.caja[0]
        e = self.estimar_decision(P)
        if e is None or max(e[0], e[1]) < self.c["hueco_min"]:
            self.decision = []
            return False
        self.decision.append(e)
        if len(self.decision) < self.c["cuadros_decision"]:
            return False
        h_izq, h_der, yi, yd = np.mean(self.decision, axis=0)
        self.lado = 1 if h_izq >= h_der - 0.01 else -1
        b, s = self.c["borde_linea"], self.c["sesgo_objetivo"]
        if self.lado > 0:
            objetivo = (b + yi) / 2.0 - s            # centro del hueco izquierdo, 1 cm hacia la caja
        else:
            objetivo = (yd - b) / 2.0 + s            # centro del hueco derecho, 1 cm hacia la caja
        texto = (f"caja a {d_caja:.3f} m · huecos estimados izq {h_izq:.4f} der {h_der:.4f} m · lado "
                 f"{'izquierdo' if self.lado > 0 else 'derecho'} · objetivo {objetivo:+.4f} m")
        if not self.c["evasion_habilitada"]:
            if not self.registrado:
                self.get_logger().info(f"evasión deshabilitada (solo registro): se habría iniciado · {texto}")
                self.registrado = True
            self.decision = []
            return False
        self.objetivo = objetivo
        self.d_ultima, self.sello_ultima = d_caja, self.caja[0]
        self.cambiar(DESPLAZAR, texto)
        return True

    def vigilar_caja(self, ahora, P, desplazamiento):
        """En DESPLAZAR/PASAR, con la caja vista: confirmación, margen lateral medido y alineación."""
        if not self.caja_reciente(ahora) or self.caja[0] == self.sello_ultima:
            return
        self.sello_ultima = self.caja[0]
        _, xf, y_izq, y_der = self.caja
        d = xf - self.c["frente_vehiculo"]
        if xf >= self.c["x_caja_min"]:        # distancia no saturada: referencia para la reincorporación
            self.d_ultima, self.avance = d, 0.0
        sv = self.c["semiancho_vehiculo"]
        b = self.c["borde_linea"]
        dentro = P[0, 0] <= xf <= P[-1, 0]
        if dentro:
            # Medidas laterales RESPECTO AL CARRIL (perpendiculares a él), sin extrapolar: así el rumbo del
            # vehículo no las altera. cos_t corrige la inclinación del carril en el marco del vehículo.
            yc = float(np.interp(xf, P[:, 0], P[:, 1]))
            pend = float(np.interp(xf, P[:, 0], np.gradient(P[:, 1], P[:, 0])))
            cos_t = 1.0 / math.sqrt(1.0 + pend * pend)
            e_izq, e_der = (y_izq - yc) * cos_t, (y_der - yc) * cos_t   # bordes de la caja respecto al centro
        # confirmación del hueco sin extrapolar
        if not self.confirmado and d <= self.c["distancia_confirmacion"] and dentro:
            hueco = b - e_izq if self.lado > 0 else e_der + b
            if hueco < self.c["hueco_min"]:
                self.parar(f"hueco medido {hueco:.4f} m < {self.c['hueco_min']} m al confirmar (caja a {d:.3f} m)")
                return
            self.confirmados += 1
            if self.confirmados >= self.c["cuadros_decision"]:
                self.confirmado = True
                self.get_logger().info(f"hueco confirmado: {hueco:.4f} m (caja a {d:.3f} m)")
        if d <= self.c["distancia_parada"]:
            if dentro:
                # margen lateral con la caja respecto al carril: desplazamiento del vehículo (en x_margen) frente
                # al borde cercano de la caja
                margen = (desplazamiento - sv - e_izq) if self.lado > 0 else (e_der - desplazamiento - sv)
            else:
                # caja más cerca que el inicio del tramo del carril: margen en el marco del vehículo (costado del
                # vehículo frente al borde cercano de la caja), sin extrapolar el carril
                margen = (-sv - y_izq) if self.lado > 0 else (y_der - sv)
            if margen < self.c["margen_caja"]:
                self.parar(f"margen lateral medido con la caja {margen:.4f} m < {self.c['margen_caja']} m "
                           f"(caja a {d:.3f} m)")
                return
            if self.estado == DESPLAZAR:
                error = desplazamiento - self.objetivo
                if not self.confirmado:
                    self.parar(f"caja a {d:.3f} m sin hueco confirmado")
                elif abs(error) > self.c["tolerancia_alineacion"]:
                    self.parar(f"desalineado {error:+.4f} m (tolerancia {self.c['tolerancia_alineacion']} m)"
                               f" con la caja a {d:.3f} m")
                else:
                    self.cambiar(PASAR, f"alineado {error:+.4f} m con la caja a {d:.3f} m · margen medido "
                                        f"con la caja {margen:.4f} m")

    def paso(self):
        ahora = self.get_clock().now().nanoseconds * 1e-9
        if ahora <= 0.0:                      # aún sin /clock
            self.publicar(0.0, 0.0)
            return
        dt = 0.0 if self.ultimo_paso is None else max(0.0, ahora - self.ultimo_paso)
        self.ultimo_paso = ahora
        reciente = self.carril is not None and 0.0 <= ahora - self.carril[0] <= self.c["tiempo_perdida"]

        if self.estado == ESPERA:
            self.orden = (0.0, 0.0)
            if reciente and self.racha >= self.c["cuadros_arranque"]:
                self.estado = SEGUIR
                self.get_logger().info(f"SEGUIR: {self.racha} carriles válidos seguidos")

        if self.estado in (SEGUIR, APROXIMAR) + EVASION:
            if self.estado == PASAR:          # avance ordenado (velocidad ordenada × tiempo) del último ciclo
                self.avance += self.orden[0] * dt
            if not reciente:
                edad = ahora - self.carril[0] if self.carril else float("inf")
                self.parar(f"sin carril válido durante {edad:.3f} s (> {self.c['tiempo_perdida']} s)")
            else:
                self.decidir_y_mover(ahora)

        if self.estado == PARADA:
            self.orden = (0.0, 0.0)
        self.publicar(*self.orden)
        self.informe(ahora)

    def decidir_y_mover(self, ahora):
        P = self.carril[1]
        y_m = float(np.interp(self.c["x_margen"], P[:, 0], P[:, 1]))
        if abs(y_m) > self.c["y_margen_max"]:
            self.parar(f"margen con la línea: |y_c({self.c['x_margen']})| = {abs(y_m):.3f} m "
                       f"> {self.c['y_margen_max']} m")
            return
        v_ev = self.c["velocidad_evasion"]
        if self.estado in (SEGUIR, APROXIMAR):
            d_caja = self.caja_en_carril(ahora, P)
            if d_caja is not None and d_caja <= self.c["distancia_inicio"]:
                self.decidir(ahora, P, d_caja)
            else:
                self.decision = []
            if self.estado == DESPLAZAR:
                pass
            elif d_caja is not None and d_caja <= self.c["distancia_parada"]:
                self.parar(f"caja en el carril a {d_caja:.3f} m (≤ {self.c['distancia_parada']} m); "
                           f"sin evasión en curso")
                return
            else:
                nuevo = APROXIMAR if (d_caja is not None and d_caja <= self.c["distancia_aproximar"]) else SEGUIR
                self.cambiar(nuevo, f"caja a {d_caja:.3f} m" if d_caja is not None else "")
                v =self.c["velocidad_aproximacion"] if nuevo == APROXIMAR else self.c["velocidad"]
                self.mover(P, 0.0, v)
                return
        if self.estado == DESPLAZAR and not self.caja_reciente(ahora):
            self.parar("caja perdida durante el desplazamiento (sin comprobación de alineación)")
            return
        if self.estado in (DESPLAZAR, PASAR):
            self.vigilar_caja(ahora, P, -y_m)
            if self.estado == PARADA:
                return
            if self.estado == PASAR:
                s_req = self.c["factor_reincorporacion"] * (self.d_ultima + self.c["s_req_extra"])
                if self.avance >= s_req:
                    self.cambiar(REINCORPORAR, f"avance ordenado {self.avance:.3f} m ≥ {s_req:.3f} m "
                                               f"(D_última {self.d_ultima:.3f} m)")
            if self.estado in (DESPLAZAR, PASAR):
                self.mover(P, self.objetivo, v_ev)
                return
        if self.estado == REINCORPORAR:
            if abs(y_m) < self.c["umbral_reincorporado"]:
                self.cambiar(SEGUIR, f"reincorporado: |y_c({self.c['x_margen']})| = {abs(y_m):.3f} m")
                self.reiniciar_evasion()
                self.mover(P, 0.0, self.c["velocidad"])
            else:
                self.mover(P, 0.0, v_ev, self.c["distancia_anticipacion_reincorporacion"])

    def mover(self, P, desplazamiento, v, L=None):
        r = self.pure_pursuit(trasladar(P, desplazamiento), v, L)
        if r is None:
            self.parar("el carril no alcanza la distancia de anticipación")
        else:
            self.orden = r

    def publicar(self, v, w):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.pub.publish(m)

    def informe(self, ahora):
        if self.ultimo_informe is None:
            self.ultimo_informe = ahora
        if ahora - self.ultimo_informe < self.c["periodo_informe"]:
            return
        self.ultimo_informe = ahora
        txt = f"{self.estado} · v={self.orden[0]:.3f} m/s, ω={self.orden[1]:+.3f} rad/s · {self.n_carril} carriles"
        if self.carril is not None:
            txt += f" · edad {ahora - self.carril[0]:.3f} s"
        if self.estado in EVASION:
            txt += f" · objetivo {self.objetivo:+.4f} m · avance {self.avance:.3f} m"
        if self.estado == PARADA:
            txt += f" · {self.motivo}"
        self.get_logger().info(txt)
        self.n_carril = 0


def main():
    # Señales propias: así el contexto sigue válido para publicar la orden de parada al cerrar.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = Seguidor()
    fin = [False]
    signal.signal(signal.SIGINT, lambda *a: fin.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *a: fin.__setitem__(0, True))
    try:
        while rclpy.ok() and not fin[0]:
            rclpy.spin_once(nodo, timeout_sec=0.05)
    finally:
        for _ in range(3):                    # orden de parada al cerrar
            nodo.publicar(0.0, 0.0)
            time.sleep(0.05)
        nodo.get_logger().info("cierre: orden de parada publicada")
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
