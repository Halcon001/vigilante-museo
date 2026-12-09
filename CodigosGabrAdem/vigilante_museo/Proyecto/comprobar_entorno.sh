#!/usr/bin/env bash
# Comprueba que el portátil tiene todo lo necesario para el detector de personas.
# Uso:  bash comprobar_entorno.sh
# No instala nada, solo informa.

ok()   { echo "  [OK]    $*"; }
mal()  { echo "  [FALTA] $*"; }
aviso(){ echo "  [AVISO] $*"; }

echo "== Sistema"
. /etc/os-release 2>/dev/null && ok "$PRETTY_NAME"

echo "== Conda (puede romper ROS 2)"
if [ -n "$CONDA_PREFIX" ]; then
  aviso "Hay un entorno conda activo ($CONDA_DEFAULT_ENV). Haz 'conda deactivate' y vuelve a ejecutar."
else
  ok "ningún entorno conda activo"
fi
PY=$(command -v python3)
[ "$PY" = "/usr/bin/python3" ] && ok "python3 = $PY ($($PY --version 2>&1))" \
  || aviso "python3 = $PY ; ROS 2 usa /usr/bin/python3, usa ese"

echo "== ROS 2"
if [ -z "$ROS_DISTRO" ]; then
  for d in jazzy humble; do [ -f /opt/ros/$d/setup.bash ] && . /opt/ros/$d/setup.bash && break; done
  [ -n "$ROS_DISTRO" ] && aviso "ROS 2 $ROS_DISTRO instalado pero no estaba en el .bashrc (source /opt/ros/$ROS_DISTRO/setup.bash)"
fi
[ -n "$ROS_DISTRO" ] && ok "ROS 2 $ROS_DISTRO" || mal "ROS 2 no encontrado en /opt/ros"
[ -n "$ROS_DOMAIN_ID" ] && ok "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
  || aviso "ROS_DOMAIN_ID sin definir (hará falta el número del robot al conectarte)"

if [ -n "$ROS_DISTRO" ]; then
  for pkg in cv_bridge image_transport rqt_image_view tf2_ros tf2_geometry_msgs nav2_msgs nav2_bringup py_trees_ros kobuki_ros_interfaces; do
    if [ -d /opt/ros/$ROS_DISTRO/share/$pkg ]; then ok "paquete ROS $pkg"
    else mal "paquete ROS $pkg  ->  sudo apt install ros-$ROS_DISTRO-${pkg//_/-}"; fi
  done
fi

echo "== Python (con /usr/bin/python3)"
/usr/bin/python3 - <<'EOF'
import importlib
def prueba(mod, attr='__version__'):
    try:
        m = importlib.import_module(mod)
        v = getattr(m, attr, '?')
        print(f"  [OK]    {mod} {v}  ({getattr(m, '__file__', '')})")
        return m
    except Exception as e:
        print(f"  [FALTA] {mod}: {type(e).__name__}: {e}")
np = prueba('numpy')
if np and int(np.__version__.split('.')[0]) >= 2:
    print("  [AVISO] numpy >= 2: cv_bridge de ROS está compilado con numpy 1.x y puede fallar")
prueba('cv2')
prueba('yaml')
prueba('rclpy', '__name__')
cb = prueba('cv_bridge', '__name__')
if cb:
    try:
        import numpy
        from cv_bridge import CvBridge
        CvBridge().cv2_to_imgmsg(numpy.zeros((4, 4, 3), numpy.uint8), 'bgr8')
        print("  [OK]    cv_bridge convierte imágenes con este numpy")
    except Exception as e:
        print(f"  [FALTA] cv_bridge no funciona con este numpy: {e}")
torch = prueba('torch')
if torch:
    print(f"  [INFO]  CUDA disponible para torch: {torch.cuda.is_available()}")
prueba('ultralytics')
EOF

echo "== GPU"
command -v nvidia-smi >/dev/null && nvidia-smi --query-gpu=name,driver_version --format=csv,noheader \
  | sed 's/^/  [INFO]  /' || aviso "sin nvidia-smi (driver NVIDIA no instalado o sin GPU): YOLO irá en CPU"

echo "== Modelo YOLO"
M="$(dirname "$0")/vigilante_museo/yolov8n-seg.pt"
[ -f "$M" ] && ok "modelo yolov8n-seg.pt descargado" || aviso "yolov8n-seg.pt no descargado (se descarga solo la primera vez, necesita internet)"

echo "== Red (para el Turtlebot: wifi labrobot5-x, IP 192.168.1.XX)"
ip -4 -o addr show | awk '{print "  [INFO]  "$2" "$4}'
