#!/usr/bin/env python3
"""Valida el modelo de cámara (camara.py) contra cuadros reales: líneas y caja proyectadas vs segmentación.

Para cada cuadro de <datos>/metadatos.csv proyecta las líneas de la pista y la caja con la pose real registrada
y las compara con el blanco y el rojo segmentados en la imagen. No es un algoritmo de percepción: la
segmentación es la mínima necesaria para comprobar la geometría.

Uso: python3 validar_modelo.py <datos> [--sdf model.sdf | --camara h,pitch_deg,hfov_deg]
Resultados (consola): precisión y exhaustividad de las líneas, IoU de la caja y cuadros anómalos.
Código de salida 1 si la exhaustividad media < 0,90 o la IoU media de la caja < 0,90.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camara as G  # noqa: E402


def mascara_prevista_lineas(cam, pose):
    """Píxeles donde el modelo prevé las líneas (ancho real de 2,5 cm muestreado en 11 desplazamientos radiales)."""
    m = np.zeros((cam.H, cam.W), np.uint8)
    for L in (G.LINEA_INT, G.LINEA_EXT):
        dx = L[:, 0] - np.clip(L[:, 0], -G.RECTA / 2, G.RECTA / 2)
        n = np.c_[dx, L[:, 1]] / np.hypot(dx, L[:, 1])[:, None]      # normal radial hacia fuera
        for off in np.linspace(-G.LINEA / 2, G.LINEA / 2, 11):
            u, v, prof = cam.proyectar_vehiculo(G.mundo_a_vehiculo(L + off * n, pose))
            ok = cam.dentro(u, v, prof)
            m[v[ok].astype(int), u[ok].astype(int)] = 255
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))


def mascara_prevista_caja(cam, pose):
    cx, cy = G.CAJA_CENTRO
    s = G.CAJA_LADO / 2
    g, gz = np.linspace(-s, s, 41), np.linspace(0, G.CAJA_LADO, 41)
    pts = [(cx + a, cy + b, z) for a in (-s, s) for b in g for z in gz] + \
          [(cx + b, cy + a, z) for a in (-s, s) for b in g for z in gz] + \
          [(cx + a, cy + b, G.CAJA_LADO) for a in g for b in g]
    u, v, prof = cam.proyectar_vehiculo(G.mundo_a_vehiculo(np.array(pts), pose))
    ok = cam.dentro(u, v, prof)
    m = np.zeros((cam.H, cam.W), np.uint8)
    if ok.any():
        hull = cv2.convexHull(np.c_[u[ok], v[ok]].astype(np.float32))
        cv2.fillConvexPoly(m, hull.astype(np.int32), 255)
    return m


def mascara_blanco(img):
    """Blanco relativo al fondo (V por encima del punto medio entre la mediana y el p99,5) y poco saturado."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    S, V = hsv[..., 1], hsv[..., 2]
    fondo, alto = np.median(V), np.percentile(V, 99.5)
    if alto < fondo + 25:
        return np.zeros(V.shape, bool)
    return (V.astype(int) > fondo + 0.5 * (alto - fondo)) & (S < 60)


def mascara_roja(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    Hh, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    return ((Hh < 10) | (Hh > 170)) & (S > 100) & (V > 25)


def pose_de(fila):
    return float(fila["x_real"]), float(fila["y_real"]), math.radians(float(fila["yaw_real_deg"]))


def leer_metadatos(datos):
    with open(datos / "metadatos.csv", encoding="utf-8") as fh:
        return [f for f in csv.DictReader(fh) if f["archivo"]]


def evaluar(datos, cam):
    res_l, res_c = [], []
    for fila in leer_metadatos(datos):
        img = cv2.imread(str(datos / fila["archivo"]))
        pose = pose_de(fila)
        blanco, rojo = mascara_blanco(img), mascara_roja(img)
        pl = mascara_prevista_lineas(cam, pose) > 0
        pc = mascara_prevista_caja(cam, pose) > 0
        blanco &= ~cv2.dilate(pc.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        tp = int((blanco & pl).sum())
        prec = tp / blanco.sum() if blanco.any() else float("nan")
        exh = tp / pl.sum() if pl.any() else float("nan")
        res_l.append((fila["archivo"], int(blanco.sum()), int(pl.sum()), prec, exh))
        union = int((rojo | pc).sum())
        if union:
            res_c.append((fila["archivo"], int(rojo.sum()), int(pc.sum()), (rojo & pc).sum() / union))
    return res_l, res_c


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datos", type=Path, help="carpeta con metadatos.csv (p. ej. test/datos/camara_propuesta)")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sdf", type=Path, default=G.SDF_VEHICULO)
    g.add_argument("--camara", help="h,pitch_grados,hfov_grados")
    a = ap.parse_args()
    cam = G.Camara.desde_texto(a.camara) if a.camara else G.Camara.desde_sdf(a.sdf)
    print(f"Cámara: {cam}")
    res_l, res_c = evaluar(a.datos, cam)
    v = [r for r in res_l if r[1] and r[2]]
    exh = float(np.mean([r[4] for r in v]))
    print(f"Líneas ({len(v)} cuadros): precisión media {np.mean([r[3] for r in v]):.3f} (mín {min(r[3] for r in v):.3f}), "
          f"exhaustividad media {exh:.3f} (mín {min(r[4] for r in v):.3f})")
    for r in v:
        if r[3] < 0.9 or r[4] < 0.8:
            print(f"   anómalo: {r[0]:48s} blanco={r[1]:5d} previsto={r[2]:5d} prec={r[3]:.3f} exh={r[4]:.3f}")
    incoh = [r[0] for r in res_l if (r[1] == 0) != (r[2] == 0)]
    print(f"Cuadros donde el modelo y la imagen discrepan en si hay líneas: {incoh or 'ninguno'}")
    iou = float(np.mean([r[3] for r in res_c])) if res_c else float("nan")
    if res_c:
        print(f"Caja: {len(res_c)} cuadros, IoU media {iou:.3f}, mínima {min(r[3] for r in res_c):.3f}")
    return 0 if exh >= 0.90 and (not res_c or iou >= 0.90) else 1


if __name__ == "__main__":
    sys.exit(main())
