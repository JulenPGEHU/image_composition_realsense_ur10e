#!/usr/bin/env bash
# Preparación (una sola vez) en el PC del laboratorio:
#   1. Comprueba Docker, Docker Compose y el runtime de NVIDIA.
#   2. Crea .env a partir de .env.example con un nombre propio, un ROS_DOMAIN_ID y unos puertos que no
#      estén usando otros contenedores del PC.
#   3. Crea las carpetas de datos (nubes y rosbags).
#   4. Descarga las imágenes del robot y la cámara (registro interno de Ikerlan) y construye la del escaneo.
#
# Uso: ./setup.bash [--no-pull]
# Se puede volver a ejecutar: si .env ya existe, no lo toca.
set -euo pipefail
ROOT="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
ENV_FILE="$ROOT/.env"

PULL=true
for arg in "$@"; do
    case "$arg" in
        --no-pull) PULL=false ;;
        -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
        *) echo "Uso: $0 [--no-pull]"; exit 1 ;;
    esac
done

ok()   { echo -e "\e[32m✔\e[0m $*"; }
warn() { echo -e "\e[33m!\e[0m $*"; }
fail() { echo -e "\e[31m✘ $*\e[0m" >&2; exit 1; }

# ---------------------------------------------------------------- 1. Requisitos
command -v docker > /dev/null || fail "Docker no está instalado."
docker info > /dev/null 2>&1 || fail "No se puede hablar con Docker. ¿Estás en el grupo 'docker'? (sudo usermod -aG docker \$USER y volver a entrar)"
docker compose version > /dev/null 2>&1 || fail "Falta el plugin Docker Compose ('docker compose')."
ok "Docker y Compose disponibles"
if docker info --format '{{json .Runtimes}}' | grep -q nvidia; then ok "Runtime de NVIDIA disponible"
else warn "No hay runtime 'nvidia': ur_bringup y realsense no arrancarán (hace falta nvidia-container-toolkit)."; fi

# ---------------------------------------------------------------- 2. .env
# Valores en uso por otros contenedores, en marcha o parados (para no repetirlos)
used_env() {
    local ids; ids=$(docker ps -aq)
    [ -z "$ids" ] && return 0
    docker inspect $ids --format '{{range .Config.Env}}{{println .}}{{end}}' 2>/dev/null | sed -n "s/^$1=//p" | sort -u
}
port_busy() { ss -ltnH 2>/dev/null | awk '{print $4}' | grep -qE "[:.]$1\$"; }

if [ -f "$ENV_FILE" ]; then
    ok ".env ya existe: no se toca (bórralo y vuelve a ejecutar para regenerarlo)"
else
    stack=$(echo "${USER:-user}" | tr '[:upper:]' '[:lower:]' | tr -c 'a-z0-9_\n' '_')

    used_domains=$(used_env ROS_DOMAIN_ID)
    domain=""
    for d in $(seq 110 200); do
        echo "$used_domains" | grep -qx "$d" || { domain=$d; break; }
    done
    [ -n "$domain" ] || fail "No encuentro un ROS_DOMAIN_ID libre entre 110 y 200."

    used_displays=$(used_env VNC_DISPLAY)
    used_vnc_ports=$(used_env VNC_PORT)
    display=""
    for d in $(seq 40 99); do
        echo "$used_displays" | grep -qx "$d" && continue
        port_busy $((5900 + d)) && continue
        port_busy $((6000 + d)) && continue
        display=$d; break
    done
    [ -n "$display" ] || fail "No encuentro un VNC_DISPLAY libre."
    vnc_port=""
    for p in $(seq 10060 10200); do
        echo "$used_vnc_ports" | grep -qx "$p" && continue
        port_busy "$p" && continue
        vnc_port=$p; break
    done
    [ -n "$vnc_port" ] || fail "No encuentro un VNC_PORT libre."

    sed -e "s|^STACK_NAME=.*|STACK_NAME=$stack|" \
        -e "s|^ROS_DOMAIN_ID=.*|ROS_DOMAIN_ID=$domain|" \
        -e "s|^VER_URDF_DOMAIN=.*|VER_URDF_DOMAIN=$((domain + 100))|" \
        -e "s|^VNC_DISPLAY=.*|VNC_DISPLAY=$display|" \
        -e "s|^VNC_PORT=.*|VNC_PORT=$vnc_port|" \
        -e "s|^DATA_DIR=.*|DATA_DIR=$HOME/scan_data|" \
        "$ROOT/.env.example" > "$ENV_FILE"
    ok ".env creado: STACK_NAME=$stack, ROS_DOMAIN_ID=$domain, VNC :$display en el puerto $vnc_port"
    warn "Revisa en .env CAMERA_SERIAL (tu D435) y UR_ROBOT_IP antes de usar el robot real."
fi

set -a; source "$ENV_FILE"; set +a

# ---------------------------------------------------------------- 3. Carpetas de datos
mkdir -p "$DATA_DIR/clouds" "$DATA_DIR/bags"
ok "Datos en $DATA_DIR/{clouds,bags}"

# ---------------------------------------------------------------- 4. Imágenes
if [ "$PULL" = true ]; then
    for img in "$UR_IMG" "$RS_IMG"; do
        if docker image inspect "$img" > /dev/null 2>&1; then ok "Imagen ya descargada: $img"
        else
            echo "Descargando $img ..."
            docker pull "$img" || fail "No se pudo descargar $img (¿estás en la red de Ikerlan? ¿registro ker-aiprism-ws:5000 accesible?)"
        fi
    done
fi

cd "$ROOT"
docker compose build scan
ok "Imagen del escaneo construida: ${STACK_NAME}_scan:jazzy"

cat <<EOF

Listo. Para probar el escaneo en simulación (Gazebo + cámara falsa):
  docker compose up -d ur_bringup scan
  scripts/shell.bash ros2 launch scan_bringup scan_sim.launch.py
  RViz: http://localhost:${VNC_PORT}/vnc.html
Robot y cámara reales: ver README.md.
EOF
