#!/bin/bash
# Cài toàn bộ môi trường mô phỏng trên Ubuntu 24.04 (cài thẳng hoặc trong WSL2)
# Chạy: bash setup/install.sh        (không dùng sudo, lúc cần nó sẽ tự hỏi mật khẩu)
# Lỗi giữa chừng thì sửa rồi chạy lại, phần nào tải xong rồi sẽ được bỏ qua
set -e

PX4_COMMIT=4357049045
REPO_DIR=$(cd "$(dirname "$0")/.." && pwd)
WORK_DIR=~/DroneProject
PX4_DIR=$WORK_DIR/PX4-Autopilot

if [ "$(lsb_release -rs)" != "24.04" ]; then
    echo "This script only supports Ubuntu 24.04"
    exit 1
fi

echo "=== 1/5 Download PX4 ==="
sudo apt-get update
sudo apt-get install -y git wget python3-venv
mkdir -p $WORK_DIR
if [ ! -d $PX4_DIR ]; then
    git clone https://github.com/PX4/PX4-Autopilot.git $PX4_DIR
fi
cd $PX4_DIR
git checkout $PX4_COMMIT
git submodule update --init --recursive

echo "=== 2/5 Install build tools ==="
bash Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools

echo "=== 3/5 Install Gazebo 8.11.0 ==="
# Kho của Gazebo chỉ giữ bản mới nhất, nên bản 8.11.0 được để sẵn trong thư mục setup
sudo wget -q https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt-get update
tar -xf $REPO_DIR/setup/gazebo-8.11.0.tar -C /tmp
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends /tmp/gazebo-8.11.0/*.deb \
    bc cppzmq-dev dmidecode libunwind-dev libeigen3-dev libopencv-dev libimage-exiftool-perl \
    pkg-config protobuf-compiler libgstreamer-plugins-base1.0-dev gstreamer1.0-libav \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly
# giữ nguyên phiên bản, để sau này apt upgrade không tự nâng Gazebo lên
sudo apt-mark hold $(ls /tmp/gazebo-8.11.0 | cut -d_ -f1) > /dev/null
rm -r /tmp/gazebo-8.11.0

echo "=== 4/5 Install Python packages ==="
if [ ! -d $WORK_DIR/mavsdk_env ]; then
    python3 -m venv $WORK_DIR/mavsdk_env
fi
$WORK_DIR/mavsdk_env/bin/pip install -r $REPO_DIR/requirements.txt

echo "=== 5/5 Build PX4 ==="
cd $PX4_DIR
PATCH=$REPO_DIR/patches/fix_optical_flow_treo.patch
# đã vá rồi thì thôi, vá lần nữa sẽ báo lỗi
if git apply --check $PATCH 2> /dev/null; then
    git apply $PATCH
fi
make px4_sitl_default

echo
echo "PX4:    $(git describe --tags)"
echo "Gazebo: $(gz sim --versions)"
echo "MAVSDK: $($WORK_DIR/mavsdk_env/bin/pip show mavsdk | grep ^Version)"
echo "Installed in $((SECONDS / 60)) minutes"
