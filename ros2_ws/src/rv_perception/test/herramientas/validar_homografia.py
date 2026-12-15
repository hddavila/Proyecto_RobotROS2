#!/usr/bin/env python3
"""Valida la homografía imagen → suelo (calculada SOLO con los parámetros de la cámara) con cuadros reales.

1. Rectas: píxeles blancos → suelo con H; se ajustan dos rectas por RANSAC SIN usar la verdad y se miden
   el ancho del carril, el desplazamiento lateral y el error de rumbo; luego se comparan con los metadatos.
2. Caja: la base del componente rojo más grande se proyecta al suelo y se compara la distancia con la real.
3. Opcional (--cenital): guarda una vista cenital de algunos cuadros (0–1,6 m adelante, ±0,8 m, 200 px/m).

No es el algoritmo de percepción del proyecto: solo comprueba que la transformación es geométricamente correcta.

Uso: python3 validar_homografia.py <datos> [--sdf model.sdf | --camara h,pitch,hfov] [--cenital salida.png]
         [--mundo pista_ovalada] [--cuadros recta_centrada,curva_90,...]
Código de salida 1 si el ancho medio difiere más de 2 cm de 0,60 m.
"""
import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camara as G  # noqa: E402
from validar_modelo import leer_metadatos, mascara_blanco, mascara_roja  # noqa: E402

RNG = np.random.default_rng(0)
SEPARACION_MIN = 0.20   # m: dos rectas más próximas se consideran la misma línea


def a_suelo(Hm, u, v):
    pts = np.c_[u, v].reshape(-1, 1, 2).astype(np.float64)
    return cv2.perspectiveTransform(pts, Hm).reshape(-1, 2)


def ransac_recta(P, tol=0.015, iteraciones=300):
    """Recta y = a·x + b (x adelante) por RANSAC y reajuste por mínimos cuadrados; devuelve (a, b, inliers)."""
    mejor = None
    for _ in range(iteraciones):
        i, j = RNG.choice(len(P), 2, replace=False)
        if abs(P[j, 0] - P[i, 0]) < 0.05:
            continue
        a = (P[j, 1] - P[i, 1]) / (P[j, 0] - P[i, 0])
        b = P[i, 1] - a * P[i, 0]
        inl = np.abs(P[:, 1] - (a * P[:, 0] + b)) / math.hypot(1, a) < tol
        if mejor is None or inl.sum() > mejor[2].sum():
            mejor = (a, b, inl)
    inl = mejor[2]
    a, b = np.polyfit(P[inl, 0], P[inl, 1], 1)
    return a, b, inl


def medir_recta(Hm, img):
    """(ancho, desplazamiento_izq, rumbo_deg) o None si no hay dos líneas."""
    v, u = np.nonzero(mascara_blanco(img))
    if len(u) < 50:
        return None
    P = a_suelo(Hm, u + 0.5, v + 0.5)
    P = P[(P[:, 0] > 0) & (P[:, 0] < 2.5)]
    a1, b1, in1 = ransac_recta(P)
    resto = P[~in1]
    if len(resto) < 50:
        return None
    a2, b2, _ = ransac_recta(resto)
    am = (a1 + a2) / 2
    ancho = abs((a1 * 0.5 + b1) - (a2 * 0.5 + b2)) / math.hypot(1, am)
    if ancho < SEPARACION_MIN:          # dos bordes de UNA línea gruesa (cercana): no son dos líneas
        return None
    rumbo = -math.degrees(math.atan(am))
    despl = -((b1 + b2) / 2) * math.cos(math.radians(rumbo))
    return ancho, despl, rumbo


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datos", type=Path)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sdf", type=Path, default=G.SDF_VEHICULO)
    g.add_argument("--camara", help="h,pitch_grados,hfov_grados")
    ap.add_argument("--cenital", type=Path, help="PNG de salida con vistas cenitales de ejemplo")
    ap.add_argument("--mundo", default="pista_ovalada")
    ap.add_argument("--cuadros", default="recta_centrada,curva_90,evasion_izq_frente_0p40")
    ap.add_argument("--detalle", action="store_true", help="imprimir una línea por cuadro")
    a = ap.parse_args()
    cam = G.Camara.desde_texto(a.camara) if a.camara else G.Camara.desde_sdf(a.sdf)
    Hm = cam.homografia_suelo()
    filas = leer_metadatos(a.datos)
    print(f"Cámara: {cam}\nHomografía calculada solo con los parámetros de la cámara")

    anchos, e_d, e_r, una = [], [], [], []
    for fl in filas:
        if not (fl["nombre"].startswith("recta_") or fl["nombre"].startswith("obst_frente")):
            continue
        r = medir_recta(Hm, cv2.imread(str(a.datos / fl["archivo"])))
        if r is None:
            una.append(fl["archivo"])
            continue
        dr, rr = float(fl["desplazamiento_izq_m"]), float(fl["error_rumbo_deg"])
        anchos.append(r[0]); e_d.append(r[1] - dr); e_r.append(r[2] - rr)
        if a.detalle:
            print(f"  {fl['archivo']:48s} ancho {r[0]:.3f} · despl {r[1]:+.3f} (real {dr:+.3f}) · rumbo {r[2]:+.2f}° (real {rr:+.2f}°)")
    anchos = np.array(anchos)
    print(f"Rectas: {len(anchos)} cuadros con dos líneas, {len(una)} con una o ninguna")
    print(f"  ancho de carril: media {anchos.mean():.3f} m, desv. {anchos.std():.3f}, rango {anchos.min():.3f}–{anchos.max():.3f}")
    print(f"  error de desplazamiento: máx. {np.abs(e_d).max():.3f} m · error de rumbo: máx. {np.abs(e_r).max():.2f}°")

    errores = []
    for fl in filas:
        if not ((fl["nombre"].startswith("obst_frente") or fl["nombre"].startswith("evasion_")) and int(fl["rojo_px_hsv"]) > 20):
            continue
        r = mascara_roja(cv2.imread(str(a.datos / fl["archivo"]))).astype(np.uint8)
        _, lab, st, _ = cv2.connectedComponentsWithStats(r)
        k = 1 + np.argmax(st[1:, cv2.CC_STAT_AREA])
        vv, uu = np.nonzero(lab == k)
        sel = vv >= vv.max() - 1
        Pb = a_suelo(Hm, uu[sel] + 0.5, vv[sel] + 1.0)
        medida = Pb[:, 0].min() - G.FRENTE
        real = float(fl["obst_frente_a_cara_m"])
        errores.append(medida - real)
        if a.detalle:
            print(f"  {fl['archivo']:48s} frente→caja real {real:.3f} m · medido {medida:.3f} m")
    if errores:
        print(f"Caja: {len(errores)} cuadros, error de distancia máx. {np.abs(errores).max():.3f} m "
              f"(evasion_transicion: base oblicua por el rumbo de 15°)")

    if a.cenital:
        esc = 200.0
        S = np.array([[0, -esc, 0.8 * esc], [-esc, 0, 1.6 * esc], [0, 0, 1]])  # suelo (x, y) → píxel cenital
        ims = []
        for n in a.cuadros.split(","):
            fl = next(x for x in filas if x["nombre"] == n and x["mundo"] == a.mundo)
            bev = cv2.warpPerspective(cv2.imread(str(a.datos / fl["archivo"])), S @ Hm, (int(1.6 * esc), int(1.6 * esc)))
            for yy in (-G.ANCHO / 2, G.ANCHO / 2):
                c = int(0.8 * esc - yy * esc)
                cv2.line(bev, (c, 0), (c, bev.shape[0]), (0, 255, 255), 1)
            cv2.putText(bev, n, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
            ims.append(bev)
        cv2.imwrite(str(a.cenital), np.hstack(ims))
        print(f"Vista cenital guardada en {a.cenital}")
    return 0 if abs(anchos.mean() - G.ANCHO) <= 0.02 else 1


if __name__ == "__main__":
    sys.exit(main())
