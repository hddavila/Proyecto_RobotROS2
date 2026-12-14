#!/usr/bin/env python3
"""Mosaico etiquetado de cuadros (revisión visual), con superposición opcional de las líneas previstas.

Uso: python3 mosaico.py <datos> <mundo> <nombre1,nombre2,...> <salida.png> [--superponer] [--sdf … | --camara …]
  --superponer  dibuja el contorno de las líneas previstas por el modelo (verde) y marca en magenta el
                blanco real que cae fuera de ellas.
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camara as G  # noqa: E402
from validar_modelo import leer_metadatos, mascara_blanco, mascara_prevista_lineas, pose_de  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datos", type=Path)
    ap.add_argument("mundo")
    ap.add_argument("nombres")
    ap.add_argument("salida", type=Path)
    ap.add_argument("--superponer", action="store_true")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sdf", type=Path, default=G.SDF_VEHICULO)
    g.add_argument("--camara")
    a = ap.parse_args()
    cam = G.Camara.desde_texto(a.camara) if a.camara else G.Camara.desde_sdf(a.sdf)
    filas = {(f["mundo"], f["nombre"]): f for f in leer_metadatos(a.datos)}
    ims = []
    for n in a.nombres.split(","):
        f = filas[(a.mundo, n)]
        img = cv2.imread(str(a.datos / f["archivo"]))
        if a.superponer:
            pl = mascara_prevista_lineas(cam, pose_de(f))
            img[mascara_blanco(img) & (pl == 0)] = (255, 0, 255)
            cont, _ = cv2.findContours(pl, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(img, cont, -1, (0, 255, 0), 1)
        cv2.putText(img, n, (4, img.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
        ims.append(img)
    while len(ims) % 3:
        ims.append(np.zeros_like(ims[0]))
    cv2.imwrite(str(a.salida), np.vstack([np.hstack(ims[i:i + 3]) for i in range(0, len(ims), 3)]))
    print(f"Mosaico guardado en {a.salida}")


if __name__ == "__main__":
    main()
