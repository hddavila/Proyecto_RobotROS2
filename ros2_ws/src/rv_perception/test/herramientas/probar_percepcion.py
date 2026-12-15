#!/usr/bin/env python3
"""Prueba SIN ROS de la percepción (Fase 4) con las capturas reales de la cámara aprobada.

Aplica rv_perception/vision.py, con los parámetros de config/percepcion.yaml, a cada PNG de <datos> y comprueba
los criterios de doc/fase3_diseno.md §7 (Fase 4):
  1. centro del carril con la pareja de líneas: error ≤ 1 cm a 0,2 m y ≤ 2 cm a 0,4 m;
  2. 0 identificaciones erróneas de las líneas (pareja, y una línea con memoria ±2 cm);
  3. poses inválidas (sin_lineas_interior, perpendicular_linea) sin carril; una sola candidata sin memoria: ambiguo;
  4. distancia a la caja con error ≤ 3 cm cuando su base es visible; 0 detecciones cuando no se ve.
Además informa: errores de los bordes de la caja, prueba de una sola línea simulada y tiempo de proceso.

La verdad (pose real de metadatos.csv y geometría de camara.py) se usa SOLO para medir; la percepción no la
recibe. Solo lee las capturas: no escribe ningún archivo.

Uso: python3 -I probar_percepcion.py [carpeta_datos] [--detalle]
Código de salida 0 si se cumplen todos los criterios; 1 si no.
"""
import csv
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

AQUI = Path(__file__).resolve().parent
PAQUETE = AQUI.parents[1]                               # …/rv_perception
sys.path.insert(0, str(AQUI))
sys.path.insert(0, str(PAQUETE))
import camara as G  # noqa: E402  (verdad geométrica, solo para medir)
from rv_perception import vision  # noqa: E402

DATOS = AQUI.parent / "datos" / "camara_propuesta"
CONFIG = PAQUETE / "config" / "percepcion.yaml"
# Criterios de doc/fase3_diseno.md §7 (no se ajustan para hacer pasar la prueba)
MAX_ERROR_Y02 = 0.01
MAX_ERROR_Y04 = 0.02
MAX_ERROR_CAJA = 0.03
DESVIO_MEMORIA = 0.02
POSES_INVALIDAS = {"sin_lineas_interior", "perpendicular_linea"}
EJE = G.puntos_linea(0.0, 0.005)


def parametros():
    cfg = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))["percepcion"]["ros__parameters"]
    nombres = {f for f in vision.Parametros.__dataclass_fields__}
    return vision.Parametros(**{k: v for k, v in cfg.items() if k in nombres})


def centro_real(pose, p):
    """y del eje real del carril en x_memoria y x_referencia, y su dirección en x_memoria (grados)."""
    E = G.mundo_a_vehiculo(EJE, pose)[:, :2]

    def y_en(x, cerca=0.0):
        s = E[np.abs(E[:, 0] - x) < 0.006]
        return s[np.argmin(np.abs(s[:, 1] - cerca)), 1]
    y2, y4 = y_en(p.x_memoria), y_en(p.x_referencia)
    a = math.degrees(math.atan((y_en(p.x_memoria + 0.03, y2) - y_en(p.x_memoria - 0.03, y2)) / 0.06))
    return y2, y4, a


def rol_real(linea, geo, pose):
    """'int' o 'ext' según a qué línea real están más cerca los puntos de la candidata."""
    P = geo.a_suelo(linea.imagen[:, 0], linea.imagen[:, 1])
    d = {}
    for rol, L in (("int", G.LINEA_INT), ("ext", G.LINEA_EXT)):
        Lv = G.mundo_a_vehiculo(L, pose)[:, :2]
        d[rol] = np.median(np.min(np.hypot(P[:, None, 0] - Lv[None, :, 0], P[:, None, 1] - Lv[None, :, 1]), axis=1))
    return min(d, key=d.get)


def caja_real(pose):
    s = G.CAJA_LADO / 2
    cx, cy = G.CAJA_CENTRO
    esquinas = np.array([[cx - s, cy - s], [cx - s, cy + s], [cx + s, cy - s], [cx + s, cy + s]])
    V = G.mundo_a_vehiculo(esquinas, pose)
    return V[:, 1].max(), V[:, 1].min()


def main():
    datos = Path(next((a for a in sys.argv[1:] if not a.startswith("--")), DATOS))
    detalle = "--detalle" in sys.argv
    p = parametros()
    geo = vision.Geometria(p)
    cam = G.Camara.desde_sdf()
    fallos = []

    # 0. La homografía del nodo (parámetros del YAML) coincide con la de las herramientas (model.sdf)
    uu, vv = np.meshgrid(np.arange(0, p.imagen_ancho, 8) + 0.5, np.nonzero(geo.roi)[0] + 0.5)
    pts = np.c_[uu.ravel(), vv.ravel()]
    ref = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), cam.homografia_suelo()).reshape(-1, 2)
    dif_h = np.abs(geo.a_suelo(pts[:, 0], pts[:, 1]) - ref).max()
    f0, f1 = geo.filas_roi()
    print(f"Datos: {datos}\nParámetros: {CONFIG}\nRegión de interés: filas {f0}–{f1} · "
          f"homografía frente a camara.py: diferencia máx. {dif_h * 1000:.3f} mm")
    if dif_h > 0.001:
        fallos.append(f"homografía distinta de la de camara.py ({dif_h * 1000:.2f} mm)")

    filas = [f for f in csv.DictReader(open(datos / "metadatos.csv", encoding="utf-8")) if f["archivo"]]
    e2, e4, ea, malos, modos, t_proc = [], [], [], [], {}, []
    invalidas_mal, unica_mal, caja_err, caja_bordes, caja_fp, caja_falta = [], [], [], [], [], []
    una = {"correcta": 0, "incorrecta": 0, "rechazada": 0}
    u2, u4 = [], []
    for f in filas:
        bgr = cv2.imread(str(datos / f["archivo"]), cv2.IMREAD_COLOR)
        pose = (float(f["x_real"]), float(f["y_real"]), math.radians(float(f["yaw_real_deg"])))
        d_real, psi_real = float(f["desplazamiento_izq_m"]), float(f["error_rumbo_deg"])
        dentro = abs(d_real) <= 0.205 and abs(psi_real) < 45

        t0 = time.perf_counter()
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        res = vision.percibir_carril(hsv, geo)            # cuadro aislado: sin memoria
        caja = vision.detectar_caja(hsv, geo)
        t_proc.append(time.perf_counter() - t0)
        modos[res.modo] = modos.get(res.modo, 0) + 1

        # Criterio 3: poses inválidas y una sola candidata sin memoria
        if f["nombre"] in POSES_INVALIDAS and res.valido:
            invalidas_mal.append(f["archivo"])
        if len(res.candidatas) == 1 and res.valido:
            unica_mal.append(f["archivo"])

        if dentro:
            y2, y4, a = centro_real(pose, p)
            # Criterio 2a: identificación de la pareja
            for linea, rol in res.lineas:
                if rol != rol_real(linea, geo, pose):
                    malos.append(f"{f['archivo']} (pareja)")
            # Criterio 1: error del centro con la pareja
            if res.modo == "dos":
                e2.append(res.y_memoria - y2); e4.append(res.y_ref - y4); ea.append(res.angulo - a)
                if detalle:
                    print(f"  {f['archivo']:50s} yc(0,2) {res.y_memoria:+.4f} (real {y2:+.4f}) · "
                          f"yc(0,4) {res.y_ref:+.4f} (real {y4:+.4f}) · ángulo {res.angulo:+.1f}° (real {a:+.1f}°)")
            # Criterio 2b: con memoria = y_c real ± 2 cm (la memoria solo decide la identidad de una línea)
            for desvio in (-DESVIO_MEMORIA, 0.0, DESVIO_MEMORIA):
                rm = vision.seleccionar(res.candidatas, p, y2 + desvio)
                for linea, rol in rm.lineas:
                    if rol != rol_real(linea, geo, pose):
                        malos.append(f"{f['archivo']} (memoria {desvio:+.2f})")
            # Una sola línea simulada: se quita cada línea de la pareja
            if res.modo == "dos":
                for quitar, _ in res.lineas:
                    resto = [c for c, _ in res.lineas if c is not quitar]
                    for desvio in (-DESVIO_MEMORIA, DESVIO_MEMORIA):
                        ru = vision.seleccionar(resto, p, y2 + desvio)
                        if not ru.valido:
                            una["rechazada"] += 1
                        elif ru.lineas[0][1] == rol_real(ru.lineas[0][0], geo, pose):
                            una["correcta"] += 1
                            u2.append(ru.y_memoria - y2); u4.append(ru.y_ref - y4)
                        else:
                            una["incorrecta"] += 1

        # Criterio 4: caja
        n_vis, base_vis, _, _, _ = G.caja_en_imagen(cam, pose)
        try:
            dist_real = float(f["obst_frente_a_cara_m"])
        except ValueError:
            dist_real = None
        if n_vis == 0 and caja is not None:
            caja_fp.append(f["archivo"])
        if base_vis and dist_real is not None:
            if caja is None:
                caja_falta.append(f["archivo"])
            else:
                caja_err.append(caja.distancia - dist_real)
                yi, yd = caja_real(pose)
                caja_bordes.append((caja.y_izq - yi, caja.y_der - yd, dist_real))
                if detalle:
                    print(f"  {f['archivo']:50s} caja {caja.distancia:.3f} m (real {dist_real:.3f}) · "
                          f"bordes {caja.y_izq:+.3f}/{caja.y_der:+.3f} (real {yi:+.3f}/{yd:+.3f}) · {caja.area} px")

    def p95(x):
        return np.percentile(np.abs(x), 95)

    def ok(cond):
        return "[OK]   " if cond else "[FALLA]"

    print(f"\nCuadros: {len(filas)} · modos sin memoria: {modos}")
    e2, e4, ea = (np.array(v) for v in (e2, e4, ea))
    c1 = len(e2) > 0 and np.abs(e2).max() <= MAX_ERROR_Y02 and np.abs(e4).max() <= MAX_ERROR_Y04
    print(f"{ok(c1)} 1. Centro con pareja ({len(e2)} cuadros): |error| a 0,2 m p95 {p95(e2) * 100:.2f} cm, "
          f"máx {np.abs(e2).max() * 100:.2f} cm (≤ {MAX_ERROR_Y02 * 100:.0f}) · a 0,4 m p95 {p95(e4) * 100:.2f} cm, "
          f"máx {np.abs(e4).max() * 100:.2f} cm (≤ {MAX_ERROR_Y04 * 100:.0f})")
    print(f"        (informativo) dirección del centro a 0,2 m: |error| p95 {p95(ea):.2f}°, máx {np.abs(ea).max():.2f}°")
    c2 = not malos and una["incorrecta"] == 0
    print(f"{ok(c2)} 2. Identificaciones erróneas: {len(malos)} {sorted(set(malos))[:6]} · "
          f"una línea simulada (memoria ±2 cm): {una}")
    if u2:
        print(f"        (informativo) una línea correcta: |error| a 0,2 m máx {np.abs(u2).max() * 100:.2f} cm, "
              f"a 0,4 m máx {np.abs(u4).max() * 100:.2f} cm")
    c3 = not invalidas_mal and not unica_mal
    print(f"{ok(c3)} 3. Poses inválidas con carril: {invalidas_mal or 'ninguna'} · "
          f"una sola candidata aceptada sin memoria: {unica_mal or 'ninguna'}")
    ce = np.array(caja_err)
    c4 = len(ce) > 0 and np.abs(ce).max() <= MAX_ERROR_CAJA and not caja_fp and not caja_falta
    print(f"{ok(c4)} 4. Caja: {len(ce)} cuadros con base visible, |error de distancia| máx "
          f"{np.abs(ce).max() * 100:.2f} cm (≤ {MAX_ERROR_CAJA * 100:.0f}) · no detectada: {caja_falta or 'ninguna'} · "
          f"falsas detecciones: {caja_fp or 'ninguna'}")
    b = np.array(caja_bordes)
    cerca = b[b[:, 2] <= 1.0]
    print(f"        (informativo) bordes de la caja (+ = más a la izquierda que el real), a ≤ 1,0 m: izquierdo "
          f"{cerca[:, 0].min() * 100:+.2f}…{cerca[:, 0].max() * 100:+.2f} cm, derecho "
          f"{cerca[:, 1].min() * 100:+.2f}…{cerca[:, 1].max() * 100:+.2f} cm")
    tp = np.array(t_proc) * 1000
    print(f"        (informativo) tiempo de proceso por cuadro (carril + caja, sin ROS): mediana {np.median(tp):.2f} ms, "
          f"p99 {np.percentile(tp, 99):.2f} ms, máx {tp.max():.2f} ms")
    for c, texto in ((c1, "criterio 1"), (c2, "criterio 2"), (c3, "criterio 3"), (c4, "criterio 4")):
        if not c:
            fallos.append(texto)
    print("\nRESULTADO:", "todos los criterios se cumplen" if not fallos else f"FALLAN {fallos}")
    return 0 if not fallos else 1


if __name__ == "__main__":
    sys.exit(main())
