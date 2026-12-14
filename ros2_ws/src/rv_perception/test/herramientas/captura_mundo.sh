#!/bin/bash
# Lanza la simulación SIN interfaz en un mundo, comprueba los tópicos y la frecuencia de la cámara,
# ejecuta capturar.py y detiene la simulación (solo los procesos que lanzó).
#
# Uso: bash captura_mundo.sh <mundo.sdf> <carpeta_salida> [--modelos <carpeta>] [argumentos de capturar.py]
#   --modelos <carpeta>  antepone una carpeta de modelos a IGN_GAZEBO_RESOURCE_PATH (para probar una variante
#                        del vehículo SIN tocar el model.sdf del repositorio); el mundo y el puente son los mismos.
# Variables: LIBGL_ALWAYS_SOFTWARE (por omisión 1: el render por hardware d3d12 de WSL aborta Gazebo).
# Salida: la de capturar.py y el registro de la simulación en <carpeta_salida>/registros/.
# (sin set -u: el setup.bash de ROS usa variables no definidas)
AQUI="$(cd "$(dirname "$0")" && pwd)"
MUNDO=$1; SAL=$2; shift 2
MODELOS=""
if [ "$1" == "--modelos" ]; then MODELOS=$(cd "$2" && pwd); shift 2; fi

source /opt/ros/humble/setup.bash
source /rv/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
mkdir -p "$SAL/registros"
REG="$SAL/registros/${MUNDO%.sdf}.log"
if pgrep -f "ign gazebo" >/dev/null; then echo "ABORTO: ya hay un ign gazebo corriendo"; pgrep -af "ign gazebo"; exit 1; fi
echo "=== $MUNDO · LIBGL_ALWAYS_SOFTWARE=$LIBGL_ALWAYS_SOFTWARE · ROS_DOMAIN_ID=$ROS_DOMAIN_ID · $(date -Iseconds) · modelos extra: ${MODELOS:-ninguno}"
if [ -z "$MODELOS" ]; then
  setsid ros2 launch rv_gazebo simulacion.launch.py mundo:=$MUNDO > "$REG" 2>&1 &
else
  GZ=$(ros2 pkg prefix rv_gazebo)/share/rv_gazebo
  export IGN_GAZEBO_RESOURCE_PATH="$MODELOS:$GZ/models:$(ros2 pkg prefix rv_description)/share/rv_description/models"
  setsid bash -c "ign gazebo -s -r --headless-rendering $GZ/worlds/$MUNDO & ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=$GZ/config/puente.yaml -p use_sim_time:=true & wait" > "$REG" 2>&1 &
fi
LANZ=$!
sleep 15
MIS_GZ=$(pgrep -f "ign gazebo")
ESTADO=0
if [ -z "$MIS_GZ" ]; then
  echo "ERROR: Gazebo no está corriendo (ver $REG)"; ESTADO=1
else
  TOPICOS=$(ros2 topic list)
  for t in /camera/image_raw /cmd_vel /verdad/odometria /clock; do
    echo "$TOPICOS" | grep -qx "$t" && echo "  [OK] tópico $t" || { echo "  [FALLA] falta $t"; ESTADO=1; }
  done
  echo "  frecuencia de /camera/image_raw: $(timeout 8 ros2 topic hz /camera/image_raw 2>&1 | grep 'average rate' | tail -1)"
  [ $ESTADO -eq 0 ] && { python3 "$AQUI/capturar.py" "$MUNDO" "$SAL" "$@" || ESTADO=1; }
fi
kill -INT -$LANZ 2>/dev/null; sleep 4; kill -TERM -$LANZ 2>/dev/null; sleep 1
for p in $MIS_GZ; do kill -INT $p 2>/dev/null; done; sleep 3
for p in $MIS_GZ; do kill -KILL $p 2>/dev/null; done; sleep 1
pgrep -af "ign gazebo|parameter_bridge" && echo "ATENCION: quedan procesos de simulación" || echo "simulación detenida"
grep -E "UnimplementedException|process has died" "$REG" && ESTADO=1
exit $ESTADO
