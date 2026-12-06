#!/usr/bin/env bash
# run_px4_sim_oak_vio.sh — HOST-side wrapper. Odpala PX4 SITL + Gazebo z x500_oak_d,
# ros_gz_bridge (stereo OAK-D + IMU + ground truth) i OpenVINS w kontenerze.
#
#   ./run_px4_sim_oak_vio.sh                      # swiat ERC_test + bridge + OpenVINS
#   ./run_px4_sim_oak_vio.sh --headless           # bez GUI Gazebo
#   OV=0 ./run_px4_sim_oak_vio.sh                 # bez OpenVINS (tylko sim + bridge)
#   BRIDGE=0 OV=0 ./run_px4_sim_oak_vio.sh        # sam PX4 + Gazebo
#   OV_RVIZ=true ./run_px4_sim_oak_vio.sh         # OpenVINS z RViz
#   PX4_GZ_WORLD=default ./run_px4_sim_oak_vio.sh # inny swiat
#   PX4_GZ_MODEL_POSE="2,3,0.3,0,0,1.57" ./run_px4_sim_oak_vio.sh
#
# Logi (w kontenerze): /tmp/gz_bridge.log, /tmp/openvins.log
#   docker exec -it knr_drone_px4 tail -f /tmp/openvins.log
# Jak Docker wymaga sudo:  DOCKER="sudo docker" ./run_px4_sim_oak_vio.sh
set -euo pipefail

DOCKER="${DOCKER:-docker}"
CONTAINER="${CONTAINER:-knr_drone_px4}"
IMAGE="${IMAGE:-knr_px4_sim:fixed}"
PX4_DIR="${PX4_DIR:-/root/KNR_Drone_PX4_Autopilot}"
REPO="${REPO:-$HOME/Dron_symulacja}"

# --- swiat / model ---
PX4_GZ_WORLD="${PX4_GZ_WORLD:-ERC_test}"
TARGET="${TARGET:-gz_x500_oak_d}"
PX4_GZ_MODEL_POSE="${PX4_GZ_MODEL_POSE:-0,0,0.3}"

# --- bridge gz -> ROS2 (z pliku yaml) ---
BRIDGE="${BRIDGE:-1}"
OV_CFG_DIR="${OV_CFG_DIR:-/root/ros_ws/src/openvins_cfg}"
BRIDGE_CONFIG="${BRIDGE_CONFIG:-$OV_CFG_DIR/gz_bridge.yaml}"

# --- OpenVINS ---
OV="${OV:-1}"
OV_WS="${OV_WS:-/root/ov_ws}"
OV_CONFIG="${OV_CONFIG:-$OV_CFG_DIR/oak_d_sim/estimator_config.yaml}"
OV_RVIZ="${OV_RVIZ:-false}"
OV_DELAY="${OV_DELAY:-15}"   # [s] start OpenVINS po tylu sekundach (PX4 build + spawn modelu)

HEADLESS="${HEADLESS:-0}"
if [[ "${1:-}" == "-h" || "${1:-}" == "--headless" ]]; then
    HEADLESS=1
fi

# --- 1. Czy kontener istnieje / dziala? ---
if ! $DOCKER ps -a --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "BLAD: kontener '$CONTAINER' nie istnieje." >&2
    echo "Odpal go najpierw (oba mounty PX4!):" >&2
    cat >&2 <<EOF
  $DOCKER run --gpus all --shm-size=1g -dit \\
    --env=NVIDIA_DRIVER_CAPABILITIES=all --env=NVIDIA_VISIBLE_DEVICES=all \\
    -e DISPLAY=\$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \\
    --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro \\
    --name $CONTAINER \\
    -v $REPO/src:/root/ros_ws/src:rw \\
    -v $REPO/KNR_Drone_PX4_Autopilot:$PX4_DIR:rw \\
    --network host \\
    $IMAGE
EOF
    exit 1
fi

if ! $DOCKER ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo ">> kontener zatrzymany — startuje..."
    $DOCKER start "$CONTAINER" >/dev/null
fi

# --- 2. Komenda wykonywana W KONTENERZE ---
REMOTE_CMD=$(cat <<EOF
set -e
export GZ_CONFIG_PATH=/usr/share/gz
export DISPLAY=\${DISPLAY:-:0}
[ "$HEADLESS" = "1" ] && export HEADLESS=1 || unset HEADLESS
export PX4_GZ_WORLD="$PX4_GZ_WORLD"
export PX4_GZ_MODEL_POSE="$PX4_GZ_MODEL_POSE"

if [ -e /dev/dxg ] && [ -f /usr/lib/wsl/lib/libd3d12.so ]; then
    export LD_LIBRARY_PATH=/usr/lib/wsl/lib:\${LD_LIBRARY_PATH:-}
    export GALLIUM_DRIVER=d3d12
    export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
else
    echo "UWAGA: brak /dev/dxg lub /usr/lib/wsl w kontenerze - render na CPU (llvmpipe), kamery stereo beda wolne" >&2
fi

if ! gz sim --help 2>/dev/null | grep -q 'Run and manage Gazebo'; then
    echo "BLAD: 'gz sim' niewidoczne w kontenerze (GZ_CONFIG_PATH zle)." >&2
    exit 1
fi
if [ ! -f "$PX4_DIR/Makefile" ]; then
    echo "BLAD: brak $PX4_DIR/Makefile — PX4 nie zamontowany w kontenerze." >&2
    exit 1
fi
WORLD_SDF="$PX4_DIR/Tools/simulation/gz/worlds/\$PX4_GZ_WORLD.sdf"
if [ ! -f "\$WORLD_SDF" ]; then
    echo "BLAD: brak \$WORLD_SDF" >&2
    exit 1
fi
WORLD_NAME=\$(grep -oP '<world\s+name="\K[^"]+' "\$WORLD_SDF" | head -1)
if [ "\$WORLD_NAME" != "\$PX4_GZ_WORLD" ]; then
    echo "BLAD: w \$PX4_GZ_WORLD.sdf jest <world name=\"\$WORLD_NAME\">, a musi byc \"\$PX4_GZ_WORLD\"." >&2
    exit 1
fi
AIRFRAME=\$(ls "$PX4_DIR"/ROMFS/px4fmu_common/init.d-posix/airframes/ 2>/dev/null | grep -E "_${TARGET#gz_}\$" || true)
if [ -z "\$AIRFRAME" ]; then
    echo "BLAD: brak airframe'u dla targetu $TARGET w ROMFS/px4fmu_common/init.d-posix/airframes" >&2
    exit 1
fi
MODELS="$PX4_DIR/Tools/simulation/gz/models"
for m in ${TARGET#gz_} oak_d; do
    if [ ! -f "\$MODELS/\$m/model.sdf" ] || [ ! -f "\$MODELS/\$m/model.config" ]; then
        echo "BLAD: brak \$MODELS/\$m/model.sdf lub model.config" >&2
        exit 1
    fi
done

ROS_SETUP=\$(ls /opt/ros/*/setup.bash 2>/dev/null | head -1)
PIDS=""
trap 'for p in \$PIDS; do kill \$p 2>/dev/null || true; done' EXIT

# --- bridge gz -> ROS2 w tle ---
if [ "$BRIDGE" = "1" ]; then
    if [ -z "\$ROS_SETUP" ]; then
        echo "UWAGA: brak /opt/ros/*/setup.bash - bridge pominiety" >&2
    elif [ ! -f "$BRIDGE_CONFIG" ]; then
        echo "UWAGA: brak $BRIDGE_CONFIG - bridge pominiety" >&2
    else
        ( set +eu -f; source "\$ROS_SETUP"; exec ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=$BRIDGE_CONFIG ) > /tmp/gz_bridge.log 2>&1 &
        PIDS="\$PIDS \$!"
        echo ">> ros_gz_bridge PID=\$!, log: /tmp/gz_bridge.log"
    fi
fi

# --- OpenVINS w tle (z opoznieniem, czeka na sim) ---
if [ "$OV" = "1" ]; then
    if [ -z "\$ROS_SETUP" ] || [ ! -f "$OV_WS/install/setup.bash" ]; then
        echo "UWAGA: brak ROS albo $OV_WS/install/setup.bash - OpenVINS pominiety" >&2
    elif [ ! -f "$OV_CONFIG" ]; then
        echo "UWAGA: brak $OV_CONFIG - OpenVINS pominiety" >&2
    else
        ( set +eu -f; sleep $OV_DELAY; source "\$ROS_SETUP"; source "$OV_WS/install/setup.bash"; \
          exec ros2 launch ov_msckf subscribe.launch.py config_path:=$OV_CONFIG rviz_enable:=$OV_RVIZ ) > /tmp/openvins.log 2>&1 &
        PIDS="\$PIDS \$!"
        echo ">> OpenVINS PID=\$! (start za ${OV_DELAY}s), log: /tmp/openvins.log"
    fi
fi

echo ">> world=\$PX4_GZ_WORLD pose=\$PX4_GZ_MODEL_POSE target=$TARGET HEADLESS=\${HEADLESS:-0} BRIDGE=$BRIDGE OV=$OV"
echo ">> GALLIUM_DRIVER=\${GALLIUM_DRIVER:-brak}"
cd "$PX4_DIR"
# bez exec: po wyjsciu z PX4 trap EXIT ubija bridge i OpenVINS
make px4_sitl $TARGET
EOF
)

exec $DOCKER exec -it \
    -e DISPLAY="${DISPLAY:-:0}" \
    "$CONTAINER" bash -lc "$REMOTE_CMD"
