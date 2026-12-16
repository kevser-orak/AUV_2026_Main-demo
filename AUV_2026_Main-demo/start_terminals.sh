#!/bin/bash

# ==============================================================================
# Jetson AUV 2026 Terminal Başlatıcı (5 Ayrı Pencere)
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COMPOSE_FILE="$SCRIPT_DIR/docker/docker-compose.yml"
CONTAINER_NAME="auv_dev_container"

echo "=================================================="
echo "🚀 Jetson AUV Ortamı Hazırlanıyor..."
echo "=================================================="

# Docker komutunu belirle (sudo gerekiyor mu?)
DOCKER_BIN="docker"
if ! docker ps &>/dev/null; then
    if sudo docker ps &>/dev/null; then
        DOCKER_BIN="sudo docker"
    fi
fi

# 1. Docker Konteyner Kontrolü ve Başlatılması
echo "📦 Docker konteyneri durumu kontrol ediliyor ($DOCKER_BIN)..."

# X11 için yetki ver
xhost +local:root || true

if ! $DOCKER_BIN ps -q -f name=^/${CONTAINER_NAME}$ | grep -q .; then
    if $DOCKER_BIN ps -aq -f status=exited -f name=^/${CONTAINER_NAME}$ | grep -q .; then
        echo "🔄 Durdurulmuş konteyner başlatılıyor..."
        $DOCKER_BIN start "$CONTAINER_NAME"
    else
        echo "🔨 Docker konteyneri oluşturulup ayağa kaldırılıyor..."
        if command -v docker-compose &> /dev/null; then
            $DOCKER_BIN-compose -f "$COMPOSE_FILE" up -d
        else
            $DOCKER_BIN compose -f "$COMPOSE_FILE" up -d
        fi
    fi
else
    echo "✅ Docker konteyneri zaten çalışıyor ($CONTAINER_NAME)."
fi

# 2. ROS2 Workspace Otomatik Derleme (colcon build)
echo "=================================================="
echo "🛠️ ROS2 Workspace Derleniyor (colcon build)..."
echo "=================================================="
$DOCKER_BIN exec -w /workspace/ros2_ws "$CONTAINER_NAME" bash -c "
    source /opt/ros/humble/setup.bash
    colcon build
"

echo "=================================================="
echo "🖥️ 5 Ayrı Terminal Penceresi Açılıyor..."
echo "=================================================="

# Terminal Komutları
MAIN_CMD="cd '$SCRIPT_DIR'; echo '=================================================='; echo '🖥️ ANA MAKİNE (JETSON HOST)'; echo '📍 Dizin: $SCRIPT_DIR'; echo '=================================================='; exec bash"

DOCKER_CMD="$DOCKER_BIN exec -it -w /workspace/ros2_ws '$CONTAINER_NAME' bash -c \"
    source /opt/ros/humble/setup.bash 2>/dev/null
    if [ ! -f /workspace/ros2_ws/install/setup.bash ]; then
        echo '⚙️ Workspace derleniyor...'
        colcon build
    fi
    source /workspace/ros2_ws/install/setup.bash 2>/dev/null
    echo '=================================================='
    echo '✅ DOCKER KONTEYNERİ (ROS2 HUMBLE ORTAMI AKTİF)'
    echo '📍 Dizin: /workspace/ros2_ws'
    echo '💡 Paketler: auv_core, auv_hw_bridge yüklendi.'
    echo '=================================================='
    exec bash
\""

# YÖNTEM 1: GNOME Terminal (5 Ayrı Bağımsız Pencere)
if command -v gnome-terminal &> /dev/null; then
    gnome-terminal --title="1. Ana Makine (Host)" -- bash -c "$MAIN_CMD" &
    sleep 0.3
    gnome-terminal --title="2. Docker (ROS2 - 1)" -- bash -c "$DOCKER_CMD" &
    sleep 0.2
    gnome-terminal --title="3. Docker (ROS2 - 2)" -- bash -c "$DOCKER_CMD" &
    sleep 0.2
    gnome-terminal --title="4. Docker (ROS2 - 3)" -- bash -c "$DOCKER_CMD" &
    sleep 0.2
    gnome-terminal --title="5. Docker (ROS2 - 4)" -- bash -c "$DOCKER_CMD" &
    
    echo "✅ 5 Ayrı GNOME Terminal penceresi başarıyla açıldı!"
    exit 0
fi

# YÖNTEM 2: Terminator (Kuruluysa)
if command -v terminator &> /dev/null; then
    terminator -T "1. Ana Makine" -e "bash -c \"$MAIN_CMD\"" &
    for i in {1..4}; do
        sleep 0.2
        terminator -T "Docker ($i)" -e "bash -c \"$DOCKER_CMD\"" &
    done
    echo "✅ 5 Ayrı Terminator penceresi açıldı!"
    exit 0
fi

# YÖNTEM 3: Tmux
if command -v tmux &> /dev/null; then
    SESSION_NAME="auv_dev"
    tmux kill-session -t "$SESSION_NAME" 2>/dev/null
    
    tmux new-session -d -s "$SESSION_NAME" -n "Main_Machine" "bash -c '$MAIN_CMD'"
    tmux new-window -t "$SESSION_NAME" -n "Docker_1" "bash -c '$DOCKER_CMD'"
    tmux new-window -t "$SESSION_NAME" -n "Docker_2" "bash -c '$DOCKER_CMD'"
    tmux new-window -t "$SESSION_NAME" -n "Docker_3" "bash -c '$DOCKER_CMD'"
    tmux new-window -t "$SESSION_NAME" -n "Docker_4" "bash -c '$DOCKER_CMD'"
    
    echo "✅ Tmux oturumu oluşturuldu!"
    tmux attach-session -t "$SESSION_NAME"
    exit 0
fi

# YÖNTEM 4: Xterm Fallback
if command -v xterm &> /dev/null; then
    xterm -title "1. Ana Makine" -e bash -c "$MAIN_CMD" &
    for i in {1..4}; do
        xterm -title "Docker ($i)" -e bash -c "$DOCKER_CMD" &
    done
    echo "✅ xterm ile 5 pencere açıldı!"
    exit 0
fi

echo "⚠️ HATA: Sistemde uygun bir terminal emülatörü bulunamadı."
exit 1
