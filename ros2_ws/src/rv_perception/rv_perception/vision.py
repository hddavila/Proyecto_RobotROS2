"""Percepción visual de Robot-Vision: funciones puras, sin ROS (diseño: doc/fase3_diseno.md, §2 y §3).

Marco del vehículo (el mismo en todo el proyecto): x hacia delante, y hacia la izquierda, origen en el suelo bajo el
eje de las ruedas; unidades en metros. Ninguna función usa odometría ni información del simulador: solo la imagen
de la cámara y los parámetros fijos de la cámara.
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class Parametros:
    """Parámetros de la percepción. El nodo los declara como parámetros ROS con estos mismos nombres."""
    # Cámara aprobada en la Fase 2 (model.sdf): altura (m), inclinación hacia abajo (rad), campo horizontal (rad)
    camara_altura: float = 0.40
    camara_inclinacion: float = 0.8552
    camara_hfov: float = 1.4835
    camara_x: float = 0.09            # adelanto de la cámara respecto al eje de las ruedas (m)
    imagen_ancho: int = 320
    imagen_alto: int = 240
    # Región de interés: filas de la imagen cuyo suelo está entre estas distancias (m)
    roi_x_min: float = 0.12
    roi_x_max: float = 0.90
    # Segmentación de las líneas blancas
    contraste_min: float = 25.0       # p99,5 − mediana del canal V
    s_max_linea: int = 60             # saturación máxima del blanco
    # Selección de candidatas
    n_min_puntos: int = 15            # puntos (uno por fila) mínimos por componente
    x_referencia: float = 0.40        # x donde se evalúan pendiente, posición y separación (m)
    pendiente_max: float = 1.0
    y_max_candidata: float = 0.80     # |y| máximo en x_referencia (m)
    tramo_min_cuadratico: float = 0.25  # tramo en x mínimo para ajustar una parábola en lugar de una recta (m)
    separacion_min: float = 0.50      # separación aceptada entre las dos líneas de una pareja (m)
    separacion_max: float = 0.70
    # Centro del carril
    semiancho_carril: float = 0.30    # del centro de una línea al centro del carril (m)
    centro_x_inicio: float = 0.15
    centro_x_fin: float = 0.90
    centro_paso: float = 0.05
    centro_inicio_max: float = 0.25   # el centro debe empezar a esta x o antes (m)
    centro_alcance_min: float = 0.40  # y llegar al menos a esta x (m)
    # Una sola línea (la memoria la guarda el nodo)
    x_memoria: float = 0.20           # x donde se mide y_c para la memoria (m)
    compuerta_una_linea: float = 0.15  # diferencia máxima con la memoria (m)
    memoria_max: float = 0.30         # antigüedad máxima de la memoria (s)
    # Caja roja
    rojo_h_bajo: int = 10
    rojo_h_alto: int = 170
    rojo_s_min: int = 100
    rojo_v_min: int = 25
    area_min_rojo: int = 20           # píxeles
    frente_vehiculo: float = 0.10     # x del frontal del vehículo (m): distancia = x_frente_caja − frente


class Geometria:
    """Homografía imagen → suelo calculada SOLO con los parámetros de la cámara (modelo estenopeico), y región
    de interés. Es el mismo cálculo que test/herramientas/camara.py, copiado para que el nodo no dependa de las
    herramientas de prueba (probar_percepcion.py comprueba que ambos coinciden)."""

    def __init__(self, p):
        self.p = p
        self.ancho, self.alto = p.imagen_ancho, p.imagen_alto
        self.f = (self.ancho / 2) / math.tan(p.camara_hfov / 2)
        s, c = math.sin(p.camara_inclinacion), math.cos(p.camara_inclinacion)
        self._optico = np.array([c, 0.0, -s])
        self._derecha = np.array([0.0, -1.0, 0.0])
        self._abajo = np.array([-s, 0.0, -c])
        self._origen = np.array([p.camara_x, 0.0, p.camara_altura])
        img, suelo = [], []
        for u, v in ((20, self.alto - 10), (self.ancho - 20, self.alto - 10),
                     (20, self.alto * 0.55), (self.ancho - 20, self.alto * 0.55)):
            img.append((u, v))
            suelo.append(self.pixel_a_suelo(u, v))
        self.H = cv2.getPerspectiveTransform(np.float32(img), np.float32(suelo))
        self.H_inv = np.linalg.inv(self.H)
        x_fila = np.array([(self.pixel_a_suelo(self.ancho / 2, v + 0.5) or (np.inf, 0))[0] for v in range(self.alto)])
        self.roi = (x_fila >= p.roi_x_min) & (x_fila <= p.roi_x_max)   # x del suelo depende solo de la fila

    def pixel_a_suelo(self, u, v):
        """Punto del suelo (x, y) que ve el píxel (u, v); None si el rayo no corta el suelo."""
        rayo = (self._optico + ((u - self.ancho / 2) / self.f) * self._derecha
                + ((v - self.alto / 2) / self.f) * self._abajo)
        if rayo[2] >= -1e-9:
            return None
        q = self._origen + (self.p.camara_altura / -rayo[2]) * rayo
        return float(q[0]), float(q[1])

    def a_suelo(self, u, v):
        pts = np.c_[u, v].reshape(-1, 1, 2).astype(np.float64)
        return cv2.perspectiveTransform(pts, self.H).reshape(-1, 2)

    def a_imagen(self, P):
        pts = np.asarray(P, np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H_inv).reshape(-1, 2)

    def filas_roi(self):
        f = np.nonzero(self.roi)[0]
        return int(f.min()), int(f.max())


@dataclass
class Linea:
    """Componente blanca candidata a línea del carril."""
    coef: np.ndarray          # y(x) = polyval(coef, x)
    n: int                    # puntos (uno por tramo blanco y fila)
    y_ref: float              # y en x_referencia
    pendiente: float          # dy/dx en x_referencia
    x_min: float              # tramo observado en el suelo
    x_max: float
    imagen: np.ndarray = field(repr=False)   # (u, v) de los puntos, para la depuración


@dataclass
class ResultadoCarril:
    modo: str                 # dos | una | sin_contraste | sin_lineas | ambiguo | corto
    centro: np.ndarray = None  # (N, 2) puntos (x, y) del centro del carril; None si no hay carril válido
    y_memoria: float = None   # y_c(x_memoria)
    y_ref: float = None       # y_c(x_referencia)
    angulo: float = None      # dirección del centro en x_memoria respecto al eje x del vehículo (grados)
    lineas: list = field(default_factory=list)       # [(Linea, 'int' | 'ext')]
    candidatas: list = field(default_factory=list)
    motivo: str = ""

    @property
    def valido(self):
        return self.centro is not None


@dataclass
class Caja:
    x_frente: float           # x del borde frontal de la base (m)
    y_izq: float              # borde izquierdo (y mayor) y derecho (y menor) de la base (m)
    y_der: float
    distancia: float          # x_frente − frente del vehículo (m)
    area: int                 # píxeles
    contorno: np.ndarray = field(repr=False)


# ---------------------------------------------------------------- carril
def segmentar_lineas(hsv, geo):
    """Máscara de líneas blancas dentro de la región de interés; None si el contraste es insuficiente."""
    p = geo.p
    S, V = hsv[..., 1], hsv[..., 2]
    if np.percentile(V, 99.5) - np.median(V) < p.contraste_min:
        return None
    t, _ = cv2.threshold(V, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    m = ((V > t) & (S < p.s_max_linea)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m[~geo.roi, :] = 0
    return m


def candidatas(mascara, geo):
    """Componentes conexas que pasan el filtro geométrico, de mayor a menor número de puntos."""
    p = geo.p
    n, lab = cv2.connectedComponents(mascara, connectivity=8)
    if n <= 1:
        return []
    dif = np.diff(np.pad(mascara.astype(np.int8), ((0, 0), (1, 1))), axis=1)
    fila, ini = np.nonzero(dif == 1)          # primera columna de cada tramo blanco
    _, fin = np.nonzero(dif == -1)            # columna siguiente a la última
    u = (ini + fin - 1) / 2 + 0.5             # centro del tramo
    v = fila + 0.5
    etiqueta = lab[fila, ini]
    res = []
    for k in range(1, n):
        sel = etiqueta == k
        if sel.sum() < p.n_min_puntos:
            continue
        P = geo.a_suelo(u[sel], v[sel])
        grado = 2 if np.ptp(P[:, 0]) >= p.tramo_min_cuadratico else 1
        coef = np.polyfit(P[:, 0], P[:, 1], grado)
        pendiente = float(np.polyval(np.polyder(coef), p.x_referencia))
        y_ref = float(np.polyval(coef, p.x_referencia))
        if abs(pendiente) >= p.pendiente_max or abs(y_ref) >= p.y_max_candidata:
            continue
        res.append(Linea(coef, int(sel.sum()), y_ref, pendiente, float(P[:, 0].min()), float(P[:, 0].max()),
                         np.c_[u[sel], v[sel]]))
    return sorted(res, key=lambda c: -c.n)


def _rejilla(p):
    return np.round(np.arange(p.centro_x_inicio, p.centro_x_fin + 1e-6, p.centro_paso), 3)


def _muestras_centro(linea, lado, p):
    """Puntos del centro según una línea, SOLO dentro de su tramo observado (sin extrapolar).
    lado = +1 si es la interior (izquierda): el centro queda a su derecha; −1 si es la exterior."""
    x = _rejilla(p)
    x = x[(x >= linea.x_min - 1e-9) & (x <= linea.x_max + 1e-9)]
    y = np.polyval(linea.coef, x)
    yp = np.polyval(np.polyder(linea.coef), x)
    nx, ny = -yp / np.hypot(1, yp), 1 / np.hypot(1, yp)          # normal hacia la izquierda de la línea
    return dict(zip(x, zip(x - lado * p.semiancho_carril * nx, y - lado * p.semiancho_carril * ny)))


def _centro(lineas_lado, p):
    muestras = [_muestras_centro(c, lado, p) for c, lado in lineas_lado]
    pts = []
    for x in _rejilla(p):
        v = [m[x] for m in muestras if x in m]
        if v:
            pts.append(np.mean(v, axis=0))     # promedio donde hay dos líneas
    return np.array(pts).reshape(-1, 2)


def _medir(C, p):
    """(y_c(x_memoria), y_c(x_referencia), ángulo) si el centro cumple el tramo mínimo; si no, None."""
    if len(C) < 4 or C[:, 0].min() > p.centro_inicio_max or C[:, 0].max() < p.centro_alcance_min:
        return None
    coef = np.polyfit(C[:, 0], C[:, 1], 2 if np.ptp(C[:, 0]) >= p.tramo_min_cuadratico else 1)
    return (float(np.polyval(coef, p.x_memoria)), float(np.polyval(coef, p.x_referencia)),
            math.degrees(math.atan(np.polyval(np.polyder(coef), p.x_memoria))))


def seleccionar(cands, p, memoria=None):
    """Pareja de líneas o, si no hay, una sola línea identificada con la memoria (y_c(x_memoria) reciente)."""
    for i in range(len(cands)):
        for j in range(i + 1, len(cands)):
            a, b = cands[i], cands[j]
            sep = abs(a.y_ref - b.y_ref) * math.cos(math.atan((a.pendiente + b.pendiente) / 2))
            if p.separacion_min <= sep <= p.separacion_max:
                izq, der = (a, b) if a.y_ref > b.y_ref else (b, a)
                C = _centro([(izq, +1), (der, -1)], p)
                m = _medir(C, p)
                lineas = [(izq, "int"), (der, "ext")]
                if m is None:
                    return ResultadoCarril("corto", lineas=lineas, candidatas=cands, motivo="centro demasiado corto")
                return ResultadoCarril("dos", C, *m, lineas=lineas, candidatas=cands)
    if not cands:
        return ResultadoCarril("sin_lineas", candidatas=cands)
    if memoria is None:
        return ResultadoCarril("ambiguo", candidatas=cands, motivo="una línea sin memoria reciente")
    L = cands[0]
    hip = {}
    for rol, lado in (("int", +1), ("ext", -1)):
        C = _centro([(L, lado)], p)
        m = _medir(C, p)
        if m is not None:
            hip[rol] = (C, m)
    if not hip:
        return ResultadoCarril("corto", candidatas=cands, motivo="línea única demasiado corta")
    rol = min(hip, key=lambda r: abs(hip[r][1][0] - memoria))
    if abs(hip[rol][1][0] - memoria) >= p.compuerta_una_linea:
        return ResultadoCarril("ambiguo", candidatas=cands, motivo="línea única lejos de la memoria")
    C, m = hip[rol]
    return ResultadoCarril("una", C, *m, lineas=[(L, rol)], candidatas=cands)


def percibir_carril(hsv, geo, memoria=None):
    m = segmentar_lineas(hsv, geo)
    if m is None:
        return ResultadoCarril("sin_contraste")
    return seleccionar(candidatas(m, geo), geo.p, memoria)


# ---------------------------------------------------------------- caja roja
def detectar_caja(hsv, geo):
    """Contorno rojo mayor (≥ area_min_rojo px): su base (píxel más bajo de cada columna) proyectada al suelo."""
    p = geo.p
    Hh, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    m = (((Hh < p.rojo_h_bajo) | (Hh > p.rojo_h_alto)) & (S > p.rojo_s_min) & (V > p.rojo_v_min)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contornos, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contornos:
        return None
    c = max(contornos, key=cv2.contourArea)
    relleno = np.zeros_like(m)
    cv2.drawContours(relleno, [c], -1, 1, thickness=cv2.FILLED)
    relleno &= m
    area = int(relleno.sum())
    if area < p.area_min_rojo:
        return None
    v, u = np.nonzero(relleno)
    v_base = np.full(geo.ancho, -1)
    np.maximum.at(v_base, u, v)
    cols = np.nonzero(v_base >= 0)[0]
    P = geo.a_suelo(cols + 0.5, v_base[cols] + 1.0)          # borde inferior del píxel más bajo
    x_frente = float(P[:, 0].min())
    return Caja(x_frente, float(P[:, 1].max()), float(P[:, 1].min()), x_frente - p.frente_vehiculo, area, c)


# ---------------------------------------------------------------- depuración
def dibujar(bgr, geo, res, caja):
    img = bgr.copy()
    f0, f1 = geo.filas_roi()
    for f in (f0, f1):
        cv2.line(img, (0, f), (geo.ancho - 1, f), (128, 128, 128), 1)
    roles = {id(c): r for c, r in res.lineas}
    for c in res.candidatas:
        color = {"int": (0, 255, 255), "ext": (255, 255, 0)}.get(roles.get(id(c)), (160, 160, 160))
        for u, v in c.imagen.astype(int):
            img[v, u] = color
    if res.valido:
        q = geo.a_imagen(res.centro).astype(int)
        cv2.polylines(img, [q.reshape(-1, 1, 2)], False, (0, 255, 0), 1)
        o = geo.a_imagen([[geo.p.x_referencia, res.y_ref]])[0].astype(int)
        cv2.circle(img, tuple(int(k) for k in o), 3, (0, 255, 0), -1)
    if caja is not None:
        cv2.drawContours(img, [caja.contorno], -1, (255, 0, 255), 1)
    txt = f"{res.modo}"
    if res.valido:
        txt += f" yc({geo.p.x_memoria:.1f})={res.y_memoria * 100:+.1f}cm"
    cv2.putText(img, txt, (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1)
    if caja is not None:
        cv2.putText(img, f"caja {caja.distancia:.2f}m", (3, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 0, 255), 1)
    return img
