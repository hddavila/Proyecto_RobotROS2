# Cuadros reales de prueba · cámara propuesta (Fase 2)

Capturas para desarrollar y probar la percepción sin ROS. **Solo locales: no se versionan por ahora.**

- **Fecha:** 2026-12-14. **Base:** commit `9a8eadc` + cambio de cámara aprobado en `model.sdf` (copia del original en `model.sdf.original`).
- **Cámara:** `<pose>0.09 0 0.40 0 0.8552 0</pose>` (h = 0,40 m, 49° hacia abajo), HFOV de 1,4835 rad (85°), VFOV de 69,0°, 320×240 a 30 Hz. Mástil: `<pose>0.07 0 0.225 …>`, longitud 0,32 m.
- **Mundos:** `pista_ovalada`, `pista_ovalada_luz_baja` y `pista_ovalada_luz_alta`, con las mismas 40 poses que `camara_original` (120 cuadros).
- **Lanzamiento:** `ros2 launch rv_gazebo simulacion.launch.py mundo:=…` sin modificar (sin interfaz), con `LIBGL_ALWAYS_SOFTWARE=1` solo en el entorno de la sesión.
- **Frecuencia de la cámara medida** (`ros2 topic hz`, 8 s): 28,96 / 28,99 / 28,94 Hz (normal / baja / alta).
- **Herramienta:** `../../herramientas/captura_mundo.sh` (ver su `LEEME.md`). Registros de la simulación en `registros/`.
- **Método:** igual que en `camara_original`. El vehículo se colocó con `set_pose` y la pose real se leyó de `/verdad/odometria`, **solo para recoger datos de prueba**. Las 120 poses reales coinciden con las pedidas (±5 mm, ±0,5°).

Las columnas de `metadatos.csv` son las descritas en `../camara_original/LEEME.md`. Las columnas «previstas por el modelo» se calcularon con esta cámara, leída del `model.sdf` modificado.

**Validación geométrica** (`validar_modelo.py`, `validar_homografia.py`):
- **Líneas previstas frente a blanco real:** exhaustividad media de 0,957 y precisión media de 0,975.
- **Caja:** IoU medio de 0,978. El mínimo, 0,905, es una caja de 38 px en una esquina.
- **Homografía en 51 cuadros de recta:** ancho de carril de 0,598 ± 0,003 m; error de desplazamiento ≤ 1,0 cm y de rumbo ≤ 0,5°.
- **Distancia a la caja:** error ≤ 1,4 cm.
