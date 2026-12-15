# Robot-Vision

Vehículo diferencial simulado en Gazebo que recorre una pista ovalada **usando solo su cámara frontal**:

- sigue el carril;
- detecta la caja roja;
- la esquiva si hay hueco suficiente (o se detiene antes de ella);
- vuelve al centro del carril.

Proyecto integrador de Visión por Computador (UPS).

> Este archivo explica cómo poner en marcha el proyecto. Los resultados y el detalle técnico están en `doc/` (ver [Documentación](#documentación)).

---

## 1. Requisitos

Hay dos formas de trabajar. Elija **una**:

| Opción | Qué necesita |
|---|---|
| **A. Docker** (recomendada) | Linux, o Windows con WSL2, y Docker. La imagen ya incluye todo lo demás. |
| **B. Instalación directa** | Ubuntu 22.04 con ROS 2 Humble, Gazebo Fortress (Ignition Gazebo 6), `ros-humble-ros-gz`, `ros-humble-cv-bridge`, OpenCV, NumPy y `python3-colcon-common-extensions`. |

Versiones con las que se validó el proyecto:

| Componente | Versión |
|---|---|
| Ubuntu | 22.04.5 |
| ROS 2 | Humble |
| Gazebo | Ignition Gazebo 6.18.0 (Fortress) |
| OpenCV | 4.5.4 |
| NumPy | 1.21.5 |
| `ros-gz-bridge` | 0.244.27 |

---

## 2. Estructura

```
robot-vision/
├── docker/                 Imagen robot-vision:humble y guiones para usarla
├── ros2_ws/src/
│   ├── rv_description/     Modelo del vehículo (cámara frontal a 0,40 m, 49°, HFOV 85°)
│   ├── rv_gazebo/          Pista, caja, mundos (3 iluminaciones), puente ROS↔Gazebo y lanzador
│   ├── rv_perception/      Nodo percepcion: líneas, centro del carril y caja roja
│   └── rv_control/         Nodo seguidor: seguimiento, evasión, reincorporación y paradas
└── doc/                    Diseño, resultados, expediente técnico y evidencias
```

Así se conectan los nodos:

```
Gazebo ──/camera/image_raw──► percepcion ──/percepcion/carril──────► seguidor ──/cmd_vel──► Gazebo
                                          └─/percepcion/obstaculo──►
```

---

## 3. Preparar el entorno

### Opción A: Docker

Desde la carpeta raíz del proyecto:

```bash
cd docker
./construir.sh                               # solo la primera vez: crea la imagen robot-vision:humble
./ejecutar.sh bash /rv/docker/verificar.sh   # opcional: comprueba que el entorno funciona
./ejecutar.sh                                # abre una terminal dentro del contenedor
# ./ejecutar.sh --gui                        # igual, pero permite abrir ventanas (Gazebo, rqt_image_view)
```

Dentro del contenedor, el proyecto está en `/rv`. Para tener **otra terminal** en el mismo contenedor, ejecute en el equipo anfitrión:

```bash
docker exec -it $(docker ps -q --filter ancestor=robot-vision:humble) bash
```

### Opción B: instalación directa

Use la carpeta del proyecto en lugar de `/rv` en todos los comandos. También puede crear un enlace para que las rutas coincidan:

```bash
sudo ln -s ~/robot-vision /rv
```

---

## 4. Compilar

Compile **una vez**, y de nuevo cada vez que cambie el código o los archivos `.yaml`:

```bash
source /opt/ros/humble/setup.bash
cd /rv/ros2_ws
colcon build
source install/setup.bash
```

> En **cada terminal nueva** hay que repetir los dos `source` (el de `/opt/ros/humble` y el de `install/`).
> Si trabaja con varias terminales, use en todas el mismo `export ROS_DOMAIN_ID=42`. Así es como lo configura `ejecutar.sh`.

---

## 5. Ejecutar

Se necesitan **tres terminales**, preparadas como se indica en el apartado 4. Lance los comandos en este orden.

### Terminal 1: simulación

```bash
export LIBGL_ALWAYS_SOFTWARE=1      # en WSL es obligatorio; en Linux con GPU, solo si Gazebo falla al dibujar
ros2 launch rv_gazebo simulacion.launch.py
```

| Opción | Efecto |
|---|---|
| `gui:=true` | Abre la ventana de Gazebo. Sin ella, la simulación corre sin interfaz, que es el modo por defecto. |
| `mundo:=pista_ovalada_luz_baja.sdf` | Iluminación baja. También existen `pista_ovalada_luz_alta.sdf` y la normal, `pista_ovalada.sdf`. |

Espere unos 15 s a que arranque. Puede comprobarlo con `ros2 topic hz /camera/image_raw`, que debe dar unos 29 Hz.

### Terminal 2: percepción

```bash
ros2 run rv_perception percepcion --ros-args \
  --params-file $(ros2 pkg prefix rv_perception)/share/rv_perception/config/percepcion.yaml
```

Para **ver lo que detecta**, añada `-p publicar_depuracion:=true` y abra `rqt_image_view /percepcion/depuracion`. Para abrir esa ventana, en Docker el contenedor debe haberse lanzado con `--gui`.

En la imagen de depuración:
- amarillo: línea interior;
- cian: línea exterior;
- verde: centro del carril;
- magenta: caja;
- arriba se muestran el modo y la posición lateral del centro, `yc(0,2)`.

### Terminal 3: control

**Sin evasión.** Es la configuración por defecto: el vehículo sigue el carril, frena al acercarse a la caja y se detiene a unos 0,30 m de ella.

```bash
ros2 run rv_control seguidor --ros-args \
  --params-file $(ros2 pkg prefix rv_control)/share/rv_control/config/seguidor.yaml
```

**Con evasión.** El vehículo esquiva la caja por el lado con más hueco y vuelve al centro del carril:

```bash
ros2 run rv_control seguidor --ros-args \
  --params-file $(ros2 pkg prefix rv_control)/share/rv_control/config/seguidor.yaml \
  -p evasion_habilitada:=true
```

El vehículo arranca tras recibir 5 imágenes seguidas con el carril bien detectado. En la consola va mostrando el estado en el que está:

| Estado | Significado |
|---|---|
| `ESPERA` | Aún no ha arrancado |
| `SEGUIR` | Sigue el carril |
| `APROXIMAR` | Se acerca a la caja (solo sin evasión) |
| `DESPLAZAR` | Se aparta hacia el hueco libre |
| `PASAR` | Pasa junto a la caja |
| `REINCORPORAR` | Vuelve al centro del carril |
| `PARADA` | Detenido |

### Detener

Pulse **Ctrl+C** primero en la terminal 3; el seguidor envía velocidad cero al cerrarse. Después pulse Ctrl+C en las terminales 2 y 1.

> **Importante:** si el seguidor se cierra de forma brusca, el vehículo **sigue moviéndose** con la última orden recibida. Para detenerlo:
> `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`

---

## 6. Parámetros más útiles

Se pasan en la terminal 3 con `-p nombre:=valor`. Los valores por defecto están en `ros2_ws/src/rv_control/config/seguidor.yaml`.

| Parámetro | Por defecto | Qué controla |
|---|---|---|
| `evasion_habilitada` | `false` | `true`: esquiva la caja; `false`: se detiene ante ella |
| `velocidad` | `0.10` m/s | Velocidad de crucero. El código final está validado a 0,10 m/s. |
| `distancia_parada` | `0.30` m | Distancia a la caja a la que se detiene (sin evasión) |
| `hueco_min` | `0.205` m | Hueco lateral mínimo para decidir esquivar |

**No cambie** los valores de la cámara en `percepcion.yaml` salvo que modifique también el modelo del vehículo: deben coincidir con `rv_description/models/rv_vehiculo/model.sdf`.

---

## 7. Comprobar la percepción sin simulación

`ros2_ws/src/rv_perception/test/` contiene capturas reales de la cámara (40 poses × 3 iluminaciones) y herramientas para evaluarlas sin ROS ni Gazebo:

```bash
cd /rv/ros2_ws/src/rv_perception/test/herramientas
python3 probar_percepcion.py        # errores del centro del carril y de la caja frente a la verdad
```

Las demás herramientas (`validar_modelo.py`, `validar_homografia.py`, `barrido_camara.py`) se describen en `test/herramientas/LEEME.md`.

---

## 8. Problemas frecuentes

| Síntoma | Causa probable | Solución |
|---|---|---|
| Gazebo se cierra al arrancar (en WSL) | Fallo del dibujado por hardware | `export LIBGL_ALWAYS_SOFTWARE=1` antes del `ros2 launch` |
| `Package 'rv_…' not found` | Falta compilar o el `source` | Repita el apartado 4 en esa terminal |
| Los nodos no se ven entre sí (`ros2 topic list` incompleto) | `ROS_DOMAIN_ID` distinto entre terminales | Use el mismo valor en todas |
| El vehículo no arranca (queda en `ESPERA`) | No ve las dos líneas, por ejemplo si empieza desplazado hacia el exterior en una curva | Reinicie la simulación: el vehículo vuelve a la pose inicial (−1,2; −1,0) |
| «ya hay un ign gazebo corriendo» o datos raros | Quedó abierta una simulación anterior | Ciérrela con Ctrl+C. Compruebe que no queda ninguna con `pgrep -af "ign gazebo"`. |

---

## 9. Restricción de diseño

El vehículo navega **solo con la cámara frontal**. Los temas `/verdad/odometria` (pose real), `/odom`, `/joint_states` y `/camara_cenital/image_raw` también se publican, pero **solo se usan para evaluar y documentar**, nunca para decidir el movimiento.

---

## Documentación

| Archivo | Contenido |
|---|---|
| `doc/fase3_diseno.md` | Diseño de la percepción y el control |
| `doc/fase7_resultados.md` | Resultados de la validación final (3 vueltas con evasión y parada ante la caja) |
| `doc/expediente_tecnico_robot_vision.md` | Expediente técnico completo: parámetros, ecuaciones, resultados y limitaciones |
| `doc/evidencias/` | Registros, datos y capturas de todas las pruebas |
| `LEEME.md`, `docker/README.md`, `ros2_ws/src/rv_gazebo/README.md` | Notas del entorno base |
