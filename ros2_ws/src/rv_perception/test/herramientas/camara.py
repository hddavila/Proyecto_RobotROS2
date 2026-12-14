"""Modelo geométrico de la cámara del vehículo y de la pista ovalada (herramienta de análisis, sin ROS).

Sirve para predecir qué ve la cámara en una pose dada (líneas, caja, alcance en el suelo), calcular la
homografía imagen → suelo y comparar geometrías de cámara. NO lo usa el sistema autónomo.

Convenios (iguales a model.sdf y rv_gazebo/config/pista.yaml):
  - Mundo: origen en el centro del óvalo, x a lo largo de las rectas; sentido de circulación antihorario.
  - Vehículo: x adelante, y a la izquierda, z arriba; origen en el suelo bajo el centro del chasis.
  - Cámara: en (cam_x, 0, h) del vehículo, inclinada `pitch` rad hacia abajo; modelo pinhole con píxeles
    cuadrados, cx = W/2, cy = H/2 (validado con cuadros reales de Gazebo: error <= 1 px).
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# Raíz de los paquetes (…/ros2_ws/src): herramientas → test → rv_perception → src
SRC = Path(__file__).resolve().parents[3]
SDF_VEHICULO = SRC / "rv_description" / "models" / "rv_vehiculo" / "model.sdf"

# --- Pista (rv_gazebo/config/pista.yaml) ---
RECTA = 3.0
RADIO = 1.0
ANCHO = 0.60
LINEA = 0.025
PLANO = (4.4, 2.9)        # semiextensión del plano texturizado (extension: 8,8 × 5,8 m)
# --- Obstáculo (worlds/pista_ovalada.sdf + models/obstaculo) ---
CAJA_CENTRO = (0.8, -1.0)
CAJA_LADO = 0.10
# --- Vehículo (model.sdf) ---
FRENTE = 0.10             # mitad del largo del chasis
SEMIANCHO_TOTAL = 0.0825  # ruedas: centro a ±0,07 m, ancho 0,025 m
# Cajas del vehículo para la autooclusión (x0, x1, y0, y1, z0, z1) en el marco del vehículo
CAJAS_VEHICULO = [
    (-0.10, 0.10, -0.055, 0.055, 0.025, 0.065),     # chasis
    (-0.033, 0.033, 0.0575, 0.0825, 0.0, 0.066),    # rueda izquierda
    (-0.033, 0.033, -0.0825, -0.0575, 0.0, 0.066),  # rueda derecha
]


@dataclass
class Camara:
    h: float = 0.15                    # altura sobre el suelo (m)
    pitch: float = math.radians(30)    # inclinación hacia abajo (rad)
    hfov: float = math.radians(60)     # campo horizontal (rad)
    cam_x: float = 0.09                # adelanto respecto al centro del vehículo (m)
    W: int = 320
    H: int = 240
    cajas: list = field(default_factory=lambda: list(CAJAS_VEHICULO))

    @classmethod
    def desde_sdf(cls, ruta=SDF_VEHICULO):
        """Lee pose, HFOV y resolución de la cámara (y el mástil, para la autooclusión) de un model.sdf."""
        raiz = ET.parse(ruta).getroot()
        enlaces = {e.get("name"): e for e in raiz.iter("link")}
        x, _, z, _, pitch, _ = (float(v) for v in enlaces["camara"].find("pose").text.split())
        cam = enlaces["camara"].find("sensor/camera")
        img = cam.find("image")
        c = cls(h=z, pitch=pitch, hfov=float(cam.find("horizontal_fov").text), cam_x=x,
                W=int(img.find("width").text), H=int(img.find("height").text))
        if "mastil" in enlaces:
            mx, my, mz = (float(v) for v in enlaces["mastil"].find("pose").text.split()[:3])
            cil = enlaces["mastil"].find("visual/geometry/cylinder")
            r, L = float(cil.find("radius").text), float(cil.find("length").text)
            c.cajas.append((mx - r, mx + r, my - r, my + r, mz - L / 2, mz + L / 2))
        return c

    @classmethod
    def desde_texto(cls, texto):
        """'h,pitch_grados,hfov_grados' → Camara (resto de valores por omisión)."""
        h, p, f = (float(v) for v in texto.split(","))
        return cls(h=h, pitch=math.radians(p), hfov=math.radians(f))

    def __str__(self):
        return (f"h={self.h:.3f} m, inclinación={math.degrees(self.pitch):.1f}°, HFOV={math.degrees(self.hfov):.1f}°, "
                f"VFOV={math.degrees(self.vfov):.1f}°, x={self.cam_x:.3f} m, {self.W}×{self.H}")

    @property
    def f(self):
        return (self.W / 2) / math.tan(self.hfov / 2)

    @property
    def vfov(self):
        return 2 * math.atan((self.H / 2) / self.f)

    def ejes(self):
        """Ejes de la cámara en el marco del vehículo: óptico, derecha de la imagen, abajo de la imagen."""
        s, c = math.sin(self.pitch), math.cos(self.pitch)
        return np.array([c, 0, -s]), np.array([0, -1.0, 0]), np.array([-s, 0, -c])

    # ---------- vehículo <-> imagen ----------
    def proyectar_vehiculo(self, P):
        """P: (N,3) en el marco del vehículo → (u, v, profundidad)."""
        d, r, dn = self.ejes()
        rel = np.asarray(P, float) - np.array([self.cam_x, 0, self.h])
        prof = rel @ d
        with np.errstate(divide="ignore", invalid="ignore"):
            u = self.W / 2 + self.f * (rel @ r) / prof
            v = self.H / 2 + self.f * (rel @ dn) / prof
        return u, v, prof

    def dentro(self, u, v, prof):
        return (prof > 0.01) & (u >= 0) & (u < self.W) & (v >= 0) & (v < self.H)

    def rayo(self, u, v):
        d, r, dn = self.ejes()
        return d + ((u - self.W / 2) / self.f) * r + ((v - self.H / 2) / self.f) * dn

    def pixel_a_suelo(self, u, v):
        """Intersección del rayo del píxel (u, v) con el suelo, en el marco del vehículo; None si no lo corta."""
        ray = self.rayo(u, v)
        if ray[2] >= -1e-9:
            return None
        t = self.h / -ray[2]
        return np.array([self.cam_x, 0, self.h]) + t * ray

    def homografia_suelo(self):
        """H (3×3) que lleva píxeles (u, v, 1) a puntos del suelo (x, y, 1) del vehículo.

        Se calcula SOLO con los parámetros de la cámara: se proyectan al suelo cuatro píxeles de la mitad
        inferior de la imagen y se resuelve la transformación de perspectiva con OpenCV."""
        import cv2
        pts_img, pts_suelo = [], []
        for u, v in ((20, self.H - 10), (self.W - 20, self.H - 10), (20, self.H * 0.55), (self.W - 20, self.H * 0.55)):
            p = self.pixel_a_suelo(u, v)
            pts_img.append((u, v))
            pts_suelo.append((p[0], p[1]))
        return cv2.getPerspectiveTransform(np.float32(pts_img), np.float32(pts_suelo))

    def fila_horizonte(self):
        return self.H / 2 - self.f * math.tan(self.pitch)

    def alcance_suelo(self):
        """(mínima, máxima) distancia del suelo visible en la columna central, desde el centro del vehículo."""
        a = self.pixel_a_suelo(self.W / 2, self.H - 0.5)
        b = self.pixel_a_suelo(self.W / 2, 0.5)
        return (a[0] if a is not None else float("nan")), (b[0] if b is not None else float("inf"))

    def fraccion_autoocluida(self, paso=4):
        """Fracción de píxeles (muestreados cada `paso`) cuyo rayo corta el vehículo antes que el suelo."""
        total = ocl = 0
        o = np.array([self.cam_x, 0, self.h])
        for v in range(0, self.H, paso):
            for u in range(0, self.W, paso):
                ray = self.rayo(u + 0.5, v + 0.5)
                total += 1
                t_suelo = self.h / -ray[2] if ray[2] < 0 else np.inf
                for caja in self.cajas:
                    if _rayo_corta_caja(o, ray, caja, t_suelo):
                        ocl += 1
                        break
        return ocl / total


def _rayo_corta_caja(o, ray, caja, tmax):
    """Prueba rayo–caja alineada con los ejes (método de las franjas), para 0 < t < tmax."""
    tmin = 0.0
    for k, (a, b) in enumerate(((caja[0], caja[1]), (caja[2], caja[3]), (caja[4], caja[5]))):
        if abs(ray[k]) < 1e-12:
            if not (a <= o[k] <= b):
                return False
        else:
            t1, t2 = (a - o[k]) / ray[k], (b - o[k]) / ray[k]
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
            if tmin > tmax:
                return False
    return True


# ---------- pista ----------
def distancia_eje(x, y):
    """Distancia con signo al eje del carril (positiva hacia fuera del óvalo), fórmula de pista.yaml."""
    cx = np.clip(x, -RECTA / 2, RECTA / 2)
    return np.hypot(x - cx, y) - RADIO


def rumbo_tangente(x, y):
    """Rumbo de la tangente al eje en sentido antihorario, en el punto más cercano del eje."""
    cx = float(np.clip(x, -RECTA / 2, RECTA / 2))
    return math.atan2(y, x - cx) + math.pi / 2


def envolver(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def puntos_linea(desplazamiento, paso=0.005):
    """Puntos (x, y) del centro de la línea a `desplazamiento` m del eje (+0,30 exterior, −0,30 interior)."""
    R = RADIO + desplazamiento
    L = RECTA / 2
    xs = np.arange(-L, L, paso)
    a1 = np.arange(-math.pi / 2, math.pi / 2, paso / R)
    a2 = np.arange(math.pi / 2, 3 * math.pi / 2, paso / R)
    return np.vstack([
        np.c_[xs, np.full_like(xs, -R)],                 # recta inferior (hacia +x)
        np.c_[L + R * np.cos(a1), R * np.sin(a1)],       # curva derecha
        np.c_[xs[::-1], np.full_like(xs, R)],            # recta superior (hacia −x)
        np.c_[-L + R * np.cos(a2), R * np.sin(a2)],      # curva izquierda
    ])


PASO_LINEA = 0.005
LINEA_INT = puntos_linea(-ANCHO / 2, PASO_LINEA)
LINEA_EXT = puntos_linea(+ANCHO / 2, PASO_LINEA)


def mundo_a_vehiculo(P, pose):
    """Puntos del mundo (N,2) o (N,3) → marco del vehículo en `pose` = (x, y, yaw)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = P[:, 0] - x, P[:, 1] - y
    z = P[:, 2] if P.shape[1] > 2 else np.zeros(len(P))
    return np.c_[c * dx + s * dy, -s * dx + c * dy, z]


def lineas_visibles(cam, pose):
    """Por línea: longitud visible (m), distancias adelante mín./máx. y ancho aparente mínimo (px)."""
    res = {}
    for nombre, L in (("interior", LINEA_INT), ("exterior", LINEA_EXT)):
        Pv = mundo_a_vehiculo(L, pose)
        u, v, prof = cam.proyectar_vehiculo(Pv)
        ok = cam.dentro(u, v, prof)
        if not ok.any():
            res[nombre] = dict(longitud=0.0, x_min=float("nan"), x_max=float("nan"), px_ancho_min=float("nan"))
            continue
        P = Pv[ok]
        u2, v2, _ = cam.proyectar_vehiculo(P + np.array([0, LINEA, 0]))
        anchos = np.hypot(u2 - u[ok], v2 - v[ok])
        res[nombre] = dict(longitud=ok.sum() * PASO_LINEA, x_min=float(P[:, 0].min()), x_max=float(P[:, 0].max()),
                           px_ancho_min=float(anchos.min()))
    return res


def caja_en_imagen(cam, pose):
    """(muestras visibles, base visible, filas ocupadas, distancia adelante a la cara cercana, lateral del centro)."""
    cx, cy = CAJA_CENTRO
    s = CAJA_LADO / 2
    g = np.linspace(-s, s, 11)
    gz = np.linspace(0, CAJA_LADO, 11)
    pts = [(cx + a, cy + b, z) for a in (-s, s) for b in g for z in gz] + \
          [(cx + b, cy + a, z) for a in (-s, s) for b in g for z in gz] + \
          [(cx + a, cy + b, CAJA_LADO) for a in g for b in g]
    P = np.array(pts)
    Pv = mundo_a_vehiculo(P, pose)
    u, v, prof = cam.proyectar_vehiculo(Pv)
    ok = cam.dentro(u, v, prof)
    base = ok & (P[:, 2] == 0)
    filas = float(v[ok].max() - v[ok].min()) if ok.any() else 0.0
    centro = mundo_a_vehiculo(np.array([[cx, cy]]), pose)[0]
    return int(ok.sum()), bool(base.any()), filas, float(centro[0] - s), float(centro[1])


def sale_del_plano(cam, poses):
    """Máximo exceso (m) de la huella de las esquinas superiores de la imagen fuera del plano texturizado
    en cualquiera de las poses (0 si siempre queda dentro; inf si la fila superior no corta el suelo)."""
    peor = 0.0
    for u in (0, cam.W - 1, cam.W / 2):
        p = cam.pixel_a_suelo(u + 0.5, 0.5)
        if p is None:
            return float("inf")
        for (x, y, yaw) in poses:
            gx = x + p[0] * math.cos(yaw) - p[1] * math.sin(yaw)
            gy = y + p[0] * math.sin(yaw) + p[1] * math.cos(yaw)
            peor = max(peor, abs(gx) - PLANO[0], abs(gy) - PLANO[1])
    return peor
