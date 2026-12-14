# Cuadros reales de prueba de /camera/image_raw

Capturas para desarrollar y probar la percepción sin ROS (pytest). **Solo locales: no se versionan por ahora.**

- **Fecha:** 2026-12-14. **Commit del entorno:** `9a8eadc` (sin modificar).
- **Cámara:** la genérica de `rv_description/models/rv_vehiculo/model.sdf`: 0,15 m de altura, 30° hacia abajo, HFOV de 60°, 320×240.
- **Mundos:** `pista_ovalada`, `pista_ovalada_luz_baja` y `pista_ovalada_luz_alta`, con 40 poses por mundo (120 cuadros).
- **Render:** `LIBGL_ALWAYS_SOFTWARE=1` en todas las sesiones de captura (columna `libgl_always_software`). Sin esa variable, Gazebo aborta con `Ogre::UnimplementedException` (driver d3d12 de WSL), también sin interfaz. Solo se definió en el entorno de la sesión; el lanzador no se modificó.
- **Método:** el vehículo se colocó con el servicio `/world/pista_ovalada/set_pose` y la pose real se leyó de `/verdad/odometria`. **Ambas cosas se usaron solo para recoger estos datos de prueba**: el sistema autónomo no las usará.
- **Cuadro guardado:** el primero con marca de tiempo al menos 0,4 s (de simulación) posterior a la colocación.

## metadatos.csv

| Columna | Significado |
|---|---|
| `archivo` | Ruta relativa del PNG (BGR, 320×240) |
| `mundo`, `nombre`, `condicion` | Mundo de iluminación, identificador de la pose y descripción de la situación visual |
| `x_pedido`, `y_pedido`, `yaw_pedido_deg` | Pose pedida (marco del mundo; el yaw en grados) |
| `x_real`, `y_real`, `yaw_real_deg` | Pose real según `/verdad/odometria` en el instante de la captura |
| `desplazamiento_izq_m` | Desplazamiento lateral respecto al eje del carril (positivo hacia la izquierda, que es el interior del óvalo en sentido antihorario) |
| `error_rumbo_deg` | Rumbo del vehículo menos el de la tangente al eje (positivo: hacia la izquierda) |
| `obst_frente_a_cara_m` | Distancia longitudinal del frente del vehículo (+0,10 m) a la cara más cercana de la caja; `detrás` si ya se rebasó |
| `obst_lateral_m` | Posición lateral del centro de la caja en el marco del vehículo (positiva hacia la izquierda) |
| `obst_puntos_visibles_modelo`, `obst_base_visible_modelo` | Visibilidad de la caja prevista por el modelo de cámara estenopeica (*pinhole*) |
| `rojo_px_hsv` | Píxeles rojos en HSV (H < 10 o > 170, S > 100, V > 25) |
| `linea_int_visible_m`, `linea_ext_visible_m`, `lineas_visibles_modelo` | Longitud (m) de cada línea dentro de la imagen según el modelo, y líneas visibles (> 5 cm) |
| `v_fondo_mediana`, `v_lineas_p99` | Mediana y percentil 99 del canal V (referencia de iluminación) |
| `stamp_s` | Marca de tiempo del cuadro (tiempo de simulación) |
| `libgl_always_software` | Valor de `LIBGL_ALWAYS_SOFTWARE` durante la captura |
| `observaciones` | Incidencias: vacía si la pose real coincide con la pedida (±5 mm, ±0,5°) |

Validación del modelo de cámara con estas capturas: la caja proyectada coincide con el rojo real (IoU medio de 0,994) y las líneas proyectadas cubren el blanco real (exhaustividad media de 0,978). Las discrepancias son bordes de 1 px por el suavizado (*antialiasing*).
