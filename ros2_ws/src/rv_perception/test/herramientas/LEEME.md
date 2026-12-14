# Herramientas de captura y validación geométrica

Scripts de apoyo para **recoger cuadros reales de la cámara** y **comprobar la geometría** de la cámara y de la homografía imagen → suelo. **No forman parte del sistema autónomo** y ningún nodo los importa.

- Para colocar el vehículo y registrar su pose real usan `set_pose` y `/verdad/odometria`. Eso solo es aceptable aquí, para recoger y etiquetar datos de prueba.
- No son el algoritmo de percepción. La segmentación que contienen (blanco relativo al fondo, rojo en HSV) es la mínima necesaria para medir la geometría.

## Requisitos

- **ROS 2 Humble y el workspace compilado:** solo para `captura_mundo.sh` y `capturar.py`.
- **Python 3 con OpenCV y NumPy:** el resto funciona sin ROS. Se puede ejecutar con `python3 -I` desde cualquier carpeta.
- **Parámetros de la cámara:** se leen por omisión de `rv_description/models/rv_vehiculo/model.sdf`, con ruta relativa a esta carpeta. Con `--sdf <ruta>` se usa otro modelo (por ejemplo, `model.sdf.original`). Con `--camara h,inclinación_grados,hfov_grados` se dan los valores a mano.

## Archivos

| Archivo | Qué hace | Qué genera |
|---|---|---|
| `camara.py` | Módulo: modelo estenopeico (*pinhole*) de la cámara montada en el vehículo y geometría de la pista, la caja y el plano. Incluye proyección, píxel → suelo, homografía, visibilidad de líneas y caja, autooclusión y salida del plano | — (se importa) |
| `poses.py` | Módulo: las 40 poses de captura (recta, curvas, obstáculo, evasión, reincorporación, casos extremos) | — (se importa) |
| `captura_mundo.sh` | Lanza la simulación sin interfaz (`simulacion.launch.py`), comprueba los tópicos y la frecuencia de la cámara, ejecuta `capturar.py` y detiene **solo** los procesos que lanzó | `<salida>/registros/<mundo>.log` + lo de `capturar.py` |
| `capturar.py` | Coloca el vehículo en cada pose, espera un cuadro posterior a la colocación (≥ 0,4 s simulados) y guarda el PNG y sus metadatos | `<salida>/<mundo>/<pose>.png`, filas en `<salida>/metadatos.csv` |
| `validar_modelo.py` | Proyecta las líneas y la caja con la pose real y las compara con el blanco y el rojo de cada cuadro | Consola: precisión/exhaustividad de las líneas, IoU de la caja, anomalías |
| `validar_homografia.py` | Aplica la homografía (calculada solo con los parámetros) a los píxeles blancos. Ajusta dos rectas por RANSAC sin usar la verdad y mide ancho, desplazamiento y rumbo; también la distancia a la caja | Consola; opcional `--cenital salida.png` |
| `mosaico.py` | Mosaico etiquetado de cuadros; con `--superponer` dibuja las líneas previstas | PNG |
| `barrido_camara.py` | Evalúa geometrías de cámara frente a los requisitos R1–R8 (documentados en el propio archivo) | Consola |

## Cómo se usan

Desde la raíz del workspace (`/rv/ros2_ws`), con `H=src/rv_perception/test/herramientas` y `D=src/rv_perception/test/datos`:

```bash
# Capturas (unos 60 s por mundo; no debe haber otro Gazebo corriendo)
bash $H/captura_mundo.sh pista_ovalada.sdf          $D/camara_propuesta
bash $H/captura_mundo.sh pista_ovalada_luz_baja.sdf $D/camara_propuesta
bash $H/captura_mundo.sh pista_ovalada_luz_alta.sdf $D/camara_propuesta
# Variante del vehículo sin tocar el repositorio: carpeta con <carpeta>/rv_vehiculo/model.sdf
bash $H/captura_mundo.sh pista_ovalada.sdf /tmp/prueba --modelos /tmp/modelos --camara 0.40,49,85

# Validación geométrica (sin ROS)
python3 -I $H/validar_modelo.py $D/camara_propuesta
python3 -I $H/validar_modelo.py $D/camara_original --sdf src/rv_description/models/rv_vehiculo/model.sdf.original
python3 -I $H/validar_homografia.py $D/camara_propuesta --cenital /tmp/cenital.png [--detalle]
python3 -I $H/mosaico.py $D/camara_propuesta pista_ovalada recta_centrada,curva_90 /tmp/mosaico.png --superponer

# Geometría de cámara
python3 -I $H/barrido_camara.py --comparar 0.15,30,60 sdf
python3 -I $H/barrido_camara.py --barrido --alturas 0.30,0.35,0.40 --inclinaciones 45:52:1 --hfov 80,85,90
```

**Códigos de salida:**
- `captura_mundo.sh`: 0 si están todos los tópicos, se guardaron las 40 capturas y Gazebo no abortó.
- `validar_modelo.py`: 0 si la exhaustividad media de las líneas y la IoU media de la caja son ≥ 0,90.
- `validar_homografia.py`: 0 si el ancho medio del carril está a menos de 2 cm de 0,60 m.

## Notas

- **`LIBGL_ALWAYS_SOFTWARE`:** `captura_mundo.sh` la define a `1` si no está definida, porque el render por hardware (d3d12 de WSL) aborta Gazebo con `Ogre::UnimplementedException`. El valor queda en la columna `libgl_always_software` de los metadatos.
- **Metadatos:** `capturar.py` **añade** filas a `metadatos.csv`. Para repetir una captura en un mundo ya capturado, use otra carpeta o retire antes sus filas.
- **Rendimiento:** `barrido_camara.py --barrido` con los valores por omisión (8 × 9 × 3 geometrías) tarda unos segundos; la autooclusión solo se calcula para las geometrías que cumplen el resto de requisitos.
- **Datos generados:** cada conjunto tiene su propio `LEEME.md` en `../datos/`.
