"""Poses de captura de los cuadros de prueba (marco del mundo, sentido antihorario).

Cada entrada: (nombre, (x, y, yaw), condición visual prevista). `lat` es el desplazamiento respecto al eje
del carril (positivo hacia la izquierda = interior del óvalo) y `drumbo` el error de rumbo respecto a la tangente.
"""
import math

from camara import FRENTE, RADIO, RECTA

D = math.radians
LAT_EVA = 0.169   # centro del hueco libre entre la caja y el borde interior de la línea


def recta_inf(x, lat=0.0, drumbo=0.0):
    return (x, -RADIO + lat, drumbo)


def recta_sup(x, lat=0.0, drumbo=0.0):
    return (x, RADIO - lat, math.pi + drumbo)


def curva_der(phi_deg, lat=0.0, drumbo=0.0):
    """Curva derecha (centro en (+RECTA/2, 0)); phi = −90° es la entrada desde la recta inferior."""
    r, p = RADIO - lat, D(phi_deg)
    return (RECTA / 2 + r * math.cos(p), r * math.sin(p), p + math.pi / 2 + drumbo)


def curva_izq(phi_deg, lat=0.0, drumbo=0.0):
    """Curva izquierda (centro en (−RECTA/2, 0)); phi = 90° es la entrada desde la recta superior."""
    r, p = RADIO - lat, D(phi_deg)
    return (-RECTA / 2 + r * math.cos(p), r * math.sin(p), p + math.pi / 2 + drumbo)


def frente(d):
    """x del vehículo en la recta inferior para que su frente quede a d m de la cara de la caja (x = 0,75)."""
    return 0.75 - FRENTE - d


POSES = [
    ("recta_centrada", recta_inf(-1.2), "recta, centrado, sin obstáculo"),
    ("recta_lat_izq_08", recta_inf(-1.0, 0.08), "recta, desplazado 8 cm a la izquierda"),
    ("recta_lat_der_08", recta_inf(-1.0, -0.08), "recta, desplazado 8 cm a la derecha"),
    ("recta_lat_izq_17", recta_inf(-1.0, 0.17), "recta, desplazado 17 cm a la izquierda"),
    ("recta_lat_der_17", recta_inf(-1.0, -0.17), "recta, desplazado 17 cm a la derecha"),
    ("recta_rumbo_izq_10", recta_inf(-1.0, 0, D(10)), "recta, rumbo +10°"),
    ("recta_rumbo_der_10", recta_inf(-1.0, 0, D(-10)), "recta, rumbo −10°"),
    ("recta_rumbo_izq_25", recta_inf(-1.0, 0, D(25)), "recta, rumbo +25°"),
    ("recta_rumbo_der_25", recta_inf(-1.0, 0, D(-25)), "recta, rumbo −25°"),
    ("recta_superior", recta_sup(0.0), "recta superior, centrado"),
    ("curva_previa_0p3", recta_inf(1.2), "recta, 0,3 m antes de la curva"),
    ("curva_entrada", curva_der(-90), "inicio de la curva derecha (giro a la izquierda)"),
    ("curva_30", curva_der(-60), "curva, 30° recorridos"),
    ("curva_60", curva_der(-30), "curva, 60° recorridos"),
    ("curva_90", curva_der(0), "curva, mitad"),
    ("curva_135", curva_der(45), "curva, 135° recorridos"),
    ("curva_salida", curva_der(90), "fin de la curva"),
    ("curva_90_lat_int_12", curva_der(0, 0.12), "curva, desplazado 12 cm hacia dentro"),
    ("curva_90_lat_ext_12", curva_der(0, -0.12), "curva, desplazado 12 cm hacia fuera"),
    ("curva_90_rumbo_int_15", curva_der(0, 0, D(15)), "curva, rumbo 15° hacia dentro"),
    ("curva_90_rumbo_ext_15", curva_der(0, 0, D(-15)), "curva, rumbo 15° hacia fuera"),
    ("curva_izq_90", curva_izq(180), "curva izquierda, mitad"),
] + [
    (f"obst_frente_{d:.2f}".replace(".", "p"), recta_inf(frente(d)), f"obstáculo centrado, frente a {d:.2f} m")
    for d in (1.40, 1.20, 1.00, 0.80, 0.60, 0.40, 0.20)
] + [
    ("evasion_izq_frente_0p80", recta_inf(frente(0.80), LAT_EVA), "evasión por la izquierda, frente a 0,80 m"),
    ("evasion_izq_frente_0p40", recta_inf(frente(0.40), LAT_EVA), "evasión por la izquierda, frente a 0,40 m"),
    ("evasion_izq_lateral", recta_inf(0.80, LAT_EVA), "evasión por la izquierda, caja al costado"),
    ("evasion_izq_rebasado", recta_inf(1.05, LAT_EVA), "evasión por la izquierda, caja ya rebasada"),
    ("evasion_der_frente_0p60", recta_inf(frente(0.60), -LAT_EVA), "evasión por la derecha, frente a 0,60 m"),
    ("evasion_der_lateral", recta_inf(0.80, -LAT_EVA), "evasión por la derecha, caja al costado"),
    ("evasion_transicion_izq", recta_inf(frente(0.55), 0.08, D(15)), "transición hacia la izquierda, rumbo +15°"),
    ("reincorporacion_curva", curva_der(-75, 0.10, D(-10)), "reincorporación al entrar en la curva"),
    ("sin_lineas_interior", (0.0, 0.0, 0.0), "dentro del óvalo, lejos del carril"),
    ("perpendicular_linea", recta_inf(-0.5, 0, D(90)), "perpendicular a la línea interior"),
    ("fuera_carril_exterior", recta_inf(-1.0, -0.45), "fuera del carril, por el exterior"),
]
