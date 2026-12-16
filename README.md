# Robot-Vision

Vehículo diferencial simulado en Gazebo que recorre una pista ovalada de forma autónoma **usando solo su cámara frontal**. El proyecto está formado por cuatro paquetes de ROS 2: el modelo del vehículo, el mundo de simulación, un nodo de percepción y un nodo de control.

---

## 1. Funcionalidades

Con la evasión habilitada, el vehículo:

1. Inicia y avanza de forma autónoma.
2. Detecta y sigue las líneas de la pista.
3. Detecta el obstáculo (caja roja).
4. Lo esquiva.
5. Se reincorpora a la pista.
6. Continúa siguiendo las líneas sin salirse.
7. Completa varias vueltas de manera autónoma.

---

## 2. Tecnologías utilizadas

| Tecnología | Uso en el proyecto |
|---|---|
| Ubuntu 22.04 | Sistema operativo |
| ROS 2 Humble | Comunicación entre nodos, compilación y ejecución |
| Gazebo Fortress (`ign gazebo`) + `ros_gz` | Simulación y puente Gazebo ↔ ROS 2 |
| OpenCV y NumPy | Procesamiento de imagen |
| `cv_bridge` | Conversión de imágenes ROS ↔ OpenCV |
| colcon | Compilación del workspace |
| Python 3 | Nodos de percepción y control |

Paquetes del workspace (`ros2_ws/src/`):

| Paquete | Contenido |
|---|---|
| `rv_description` | Modelo del vehículo con cámara frontal |
| `rv_gazebo` | Pista, obstáculo, mundos, puente ROS ↔ Gazebo y lanzador `simulacion.launch.py` |
| `rv_perception` | Nodo `percepcion`: detecta las líneas, el centro del carril y la caja |
| `rv_control` | Nodo `seguidor`: sigue el carril, esquiva la caja y se reincorpora |

```
Gazebo ──/camera/image_raw──► percepcion ──/percepcion/carril──────► seguidor ──/cmd_vel──► Gazebo
                                          └─/percepcion/obstaculo──►
```

---

## 3. Requisitos del sistema

- **Ubuntu 22.04**, instalado de forma nativa o dentro de **WSL2** en Windows.
  - En WSL2, para ver la ventana de Gazebo se necesita soporte gráfico (WSLg, incluido en las versiones actuales de WSL).
- ROS 2 Humble.
- Gazebo Fortress y el puente `ros_gz`.
- OpenCV, NumPy y `cv_bridge`.
- colcon.

> El proyecto se ha probado satisfactoriamente en el entorno actual del equipo. No se ha comprobado en todas las configuraciones posibles.

---

## 4. Instalación y preparación del entorno

### 4.1 Comprobar qué está instalado

Ejecute estos comandos en una terminal de Ubuntu:

```bash
# ROS 2 Humble
ls /opt/ros/humble/setup.bash

# Cargar ROS 2 para las siguientes comprobaciones
source /opt/ros/humble/setup.bash

# Gazebo Fortress
ign gazebo --version

# Puente ros_gz y cv_bridge
ros2 pkg list | grep -E "ros_gz|cv_bridge"

# OpenCV y NumPy
python3 -c "import cv2, numpy; print(cv2.__version__, numpy.__version__)"

# colcon
colcon --help
```

Si alguno falla o no devuelve resultados, instale lo que falte según los apartados siguientes.

### 4.2 Instalar ROS 2 Humble

Si `/opt/ros/humble/setup.bash` no existe, instale ROS 2 Humble siguiendo la guía oficial para Ubuntu 22.04:
<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>

### 4.3 Instalar las dependencias del proyecto

Con ROS 2 Humble ya instalado:

```bash
sudo apt update
sudo apt install ros-humble-ros-gz ros-humble-cv-bridge \
  python3-opencv python3-numpy python3-colcon-common-extensions
```

`ros-humble-ros-gz` instala los paquetes `ros_gz_sim` y `ros_gz_bridge` que usa el lanzador. En una instalación estándar de ROS 2 Humble desde los paquetes oficiales, estos paquetes están emparejados con **Gazebo Fortress**, pero no todas las instalaciones son iguales. Compruebe siempre la versión de Gazebo después de instalar:

```bash
ign gazebo --version
```

- Si muestra una versión **6.x**, tiene Gazebo Fortress y puede continuar.
- Si el comando `ign` no existe, o muestra otra versión, Gazebo Fortress no está disponible en su sistema. Consulte la guía oficial de instalación de Gazebo Fortress para Ubuntu (<https://gazebosim.org/docs/fortress/install_ubuntu>) o pida ayuda al equipo antes de continuar. El lanzador del proyecto usa el comando `ign gazebo`, propio de Fortress.

### 4.4 Alternativa: instalar dependencias con rosdep

`rosdep` lee los archivos `package.xml` del proyecto e instala lo que falte. Debe ejecutarse **desde la carpeta `ros2_ws`** del repositorio (después de descargarlo, ver apartado 5).

Si nunca ha usado rosdep en esa computadora, primero inicialícelo y actualícelo:

```bash
sudo apt install python3-rosdep   # si no está instalado
sudo rosdep init                   # solo la primera vez en la computadora
rosdep update
```

Después, desde `ros2_ws`:

```bash
cd Proyecto_RobotROS2/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

> Si `sudo rosdep init` indica que el archivo ya existe, rosdep ya estaba inicializado: continúe con `rosdep update`.

---

## 5. Descarga del repositorio

Elija cualquier carpeta de su computadora y clone allí el repositorio:

```bash
git clone https://github.com/hddavila/Proyecto_RobotROS2.git
```

Se creará la carpeta `Proyecto_RobotROS2`. **Todos los comandos de esta guía se ejecutan desde la carpeta que contiene `Proyecto_RobotROS2`** (la misma desde la que ejecutó `git clone`). No es necesario usar ninguna ruta concreta.

---

## 6. Compilación del workspace

```bash
cd Proyecto_RobotROS2/ros2_ws

source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42

colcon build
```

La primera compilación puede tardar varios minutos. Espere a que `colcon` termine y compruebe que el resumen final indica que los cuatro paquetes terminaron correctamente (`Summary: 4 packages finished`) y que no muestra paquetes fallidos. No continúe si la compilación falla.

Después de compilar:

```bash
source install/setup.bash
```

Vuelva a ejecutar `colcon build` cada vez que cambie el código o los archivos `.yaml` de configuración.

---

## 7. Ejecución de la simulación

Se necesitan **tres terminales**. Lance los comandos en este orden: Gazebo, percepción y controlador.

> ### ⚠️ Importante: preparar cada terminal nueva
>
> Cada terminal nueva empieza sin ROS 2 ni el workspace cargados. En **todas** las terminales, antes de cualquier comando `ros2`, ejecute en este orden:
>
> 1. `cd Proyecto_RobotROS2/ros2_ws`
> 2. `source /opt/ros/humble/setup.bash` → **primero** ROS 2 Humble.
> 3. `source install/setup.bash` → **después** el workspace del equipo.
> 4. `export ROS_DOMAIN_ID=42` → el mismo valor en todas las terminales.
>
> Si se omite el paso 3, o se carga otro workspace después, ROS 2 puede usar los paquetes de **otro workspace** (por ejemplo, el entorno base original) en lugar de los del equipo. Compruébelo con el apartado 9.2.

### Terminal 1: Gazebo

Puede usar la misma terminal en la que compiló. Si es una terminal nueva, prepárela primero:

```bash
cd Proyecto_RobotROS2/ros2_ws

source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
```

Lance la simulación:

```bash
export LIBGL_ALWAYS_SOFTWARE=1

ros2 launch rv_gazebo simulacion.launch.py gui:=true
```

Se abrirá la ventana de Gazebo con la pista, el vehículo y la caja roja. Espere unos 15 segundos a que la simulación esté en marcha antes de continuar.

### Terminal 2: percepción

```bash
cd Proyecto_RobotROS2/ros2_ws

source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42

ros2 run rv_perception percepcion --ros-args \
--params-file $(ros2 pkg prefix rv_perception)/share/rv_perception/config/percepcion.yaml
```

### Terminal 3: controlador con evasión habilitada

```bash
cd Proyecto_RobotROS2/ros2_ws

source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42

ros2 run rv_control seguidor --ros-args \
--params-file $(ros2 pkg prefix rv_control)/share/rv_control/config/seguidor.yaml \
-p evasion_habilitada:=true
```

> El parámetro `-p evasion_habilitada:=true` es imprescindible. En `seguidor.yaml` la evasión está desactivada por defecto y, sin este parámetro, el vehículo se detiene delante de la caja en lugar de esquivarla.

### Qué debe ocurrir

El vehículo arranca solo después de recibir 5 imágenes seguidas con el carril bien detectado. La terminal 3 muestra el estado del controlador:

| Estado | Significado |
|---|---|
| `ESPERA` | Todavía no ha arrancado |
| `SEGUIR` | Sigue el carril |
| `DESPLAZAR` | Se aparta hacia el lado libre de la caja |
| `PASAR` | Pasa junto a la caja |
| `REINCORPORAR` | Vuelve al centro del carril |
| `PARADA` | Detenido (se mantiene hasta reiniciar el nodo) |

En una ejecución correcta, el ciclo `SEGUIR → DESPLAZAR → PASAR → REINCORPORAR → SEGUIR` se repite en cada vuelta.

> **Objetivo de validación:** la prueba se considera correcta cuando el vehículo completa **al menos tres vueltas consecutivas** esquivando la caja sin salirse de la pista. El controlador **no tiene un contador de vueltas** y **no se detiene automáticamente** al completarlas: cuente las vueltas observando Gazebo y detenga la simulación manualmente (apartado 10).

---

## 8. Verificación del funcionamiento

Abra una **cuarta terminal**, prepárela como se indica en el apartado 7 y ejecute:

```bash
ros2 node list
```

Debe incluir:

```
/percepcion
/puente
/seguidor
```

```bash
ros2 topic list
```

Debe incluir, entre otros: `/camera/image_raw`, `/clock`, `/cmd_vel`, `/percepcion/carril` y `/percepcion/obstaculo`.

```bash
ros2 param get /seguidor evasion_habilitada
```

Debe devolver `True`:

```
Boolean value is: True
```

Si devuelve `False`, la evasión no está habilitada: vea el apartado 9.5.

---

## 9. Solución de problemas frecuentes

### 9.1 No se encuentra un paquete ROS 2 (general)

Síntoma: `Package 'rv_gazebo' not found` (o `rv_perception`, `rv_control`).

- Falta compilar o falta cargar el workspace en esa terminal.
- Prepare la terminal como en el apartado 7 (ROS 2 primero, workspace después).
- Si sigue fallando, compruebe que `colcon build` terminó sin errores (apartado 6).

### 9.2 `ros2 pkg prefix` apunta a otro workspace (general)

Compruebe a qué carpeta apunta cada paquete:

```bash
ros2 pkg prefix rv_control
ros2 pkg prefix rv_perception
```

Ambas rutas deben terminar en `Proyecto_RobotROS2/ros2_ws/install/<paquete>`. Si aparece otra carpeta, se está usando otro workspace (por ejemplo, el del entorno base original). Para corregirlo:

1. Cierre la terminal y abra una nueva.
2. Revise si `~/.bashrc` carga automáticamente otro workspace (líneas con `source .../install/setup.bash`). Si es así, coméntelas o tenga en cuenta que se cargan al abrir la terminal.
3. Prepare la terminal en el orden del apartado 7: **primero** `source /opt/ros/humble/setup.bash`, **después** `source install/setup.bash` del equipo.
4. Puede revisar los workspaces cargados con `echo $AMENT_PREFIX_PATH`.
5. Si el problema persiste, **no borre por su cuenta** las carpetas de compilación del workspace. Solicite asistencia al equipo antes de realizar esa operación, indicando la salida de `ros2 pkg prefix` y de `echo $AMENT_PREFIX_PATH`.

### 9.3 Gazebo se cierra o presenta problemas gráficos

**Solo WSL2:**

- `export LIBGL_ALWAYS_SOFTWARE=1` es **obligatorio** antes del `ros2 launch`, en la misma terminal.
- Si no aparece ninguna ventana, actualice WSL desde PowerShell de Windows con `wsl --update` y reinicie WSL con `wsl --shutdown`.
- Si la ventana sigue sin funcionar, puede lanzar la simulación sin interfaz omitiendo `gui:=true`. El vehículo funciona igual, pero no verá la ventana de Gazebo.

**Ubuntu nativo:**

- Con tarjeta gráfica normalmente no hace falta `LIBGL_ALWAYS_SOFTWARE=1`. Úselo solo si Gazebo falla al dibujar o se cierra al arrancar.

**General:** si queda abierta una simulación anterior, ciérrela con Ctrl+C y compruebe que no queda ninguna en ejecución:

```bash
pgrep -af "ign gazebo"
```

### 9.4 El vehículo no detecta las líneas (general)

Síntoma: el controlador se queda en `ESPERA` o pasa a `PARADA` porque pierde el carril.

- Compruebe que llegan imágenes de la cámara (debe dar unos 29 Hz):

  ```bash
  ros2 topic hz /camera/image_raw
  ```

- Compruebe que la percepción se lanzó con `--params-file .../percepcion.yaml` exactamente como en el apartado 7.
- Compruebe que `/percepcion/carril` aparece en `ros2 topic list`.
- Si el vehículo quedó en una posición extraña, detenga todo (apartado 10) y vuelva a lanzar la simulación: el vehículo regresa a su posición inicial.

### 9.5 El vehículo se detiene ante el obstáculo (general)

Causa: la evasión no está habilitada.

1. Compruébelo con `ros2 param get /seguidor evasion_habilitada`. Si devuelve `False`, detenga la terminal 3 con Ctrl+C.
2. Vuelva a lanzar el controlador con el comando completo del apartado 7, incluyendo `-p evasion_habilitada:=true`.

El estado `PARADA` se mantiene hasta reiniciar el nodo; por eso hay que relanzarlo.

### 9.6 No aparecen los nodos o tópicos esperados (general)

- Todas las terminales deben tener el mismo `export ROS_DOMAIN_ID=42`. Si una terminal usa otro valor, no verá los nodos de las demás.
- Todas las terminales deben estar preparadas como indica el apartado 7.
- Compruebe que las terminales 1, 2 y 3 siguen en ejecución y no muestran errores.
- Espere unos segundos tras lanzar cada nodo y repita `ros2 node list`.

---

## 10. Cómo detener la simulación

Pulse **Ctrl+C** en este orden:

1. **Terminal 3** (controlador): al cerrarse, envía velocidad cero al vehículo.
2. **Terminal 2** (percepción).
3. **Terminal 1** (Gazebo y el puente).

### Parada de emergencia

Si el controlador se cerró de forma brusca, el vehículo puede **seguir moviéndose** con la última orden recibida. Para detenerlo, mientras **Gazebo y el puente siguen activos** (terminal 1 en ejecución), abra **otra terminal**, cárguela como en el apartado 7 (ROS 2 Humble primero, después el workspace y el mismo `ROS_DOMAIN_ID=42`) y ejecute:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Este comando solo tiene efecto si el puente está activo, porque es el que transmite `/cmd_vel` a Gazebo.
