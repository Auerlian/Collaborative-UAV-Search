#!/usr/bin/env bash
# One-shot Ubuntu 24.04 Google Colab setup for Distributed Bayesian Optimization Workers.
# Supports Google Drive prebuilt caching so Colab #2, #3, #4 boot in ~3 minutes.
set -euo pipefail

WORK_ROOT="${WORK_ROOT:-/content/uav_work}"
REPO_DIR="${WORK_ROOT}/Collaborative-UAV-Search"
PX4_DIR="${WORK_ROOT}/PX4-Autopilot"
CACHE_DIR="${CACHE_DIR:-/content/drive/MyDrive/uav_bo_cache}"
CACHE_TAR="${CACHE_DIR}/uav_prebuilt_2404.tar.gz"
NPROC="$(nproc)"

# ROS 2 Jazzy requires Ubuntu 24.04's Python 3.12 (Colab defaults python3 -> 3.13)
PY312="/usr/bin/python3.12"
if [ ! -x "${PY312}" ]; then
    PY312="/usr/bin/python3"
fi
PY_SHIM_DIR="${WORK_ROOT}/py312_bin"
mkdir -p "${PY_SHIM_DIR}"
ln -sf "${PY312}" "${PY_SHIM_DIR}/python3"
ln -sf "${PY312}" "${PY_SHIM_DIR}/python"
cat > "${PY_SHIM_DIR}/ros2" <<EOF
#!/usr/bin/env bash
exec ${PY312} /opt/ros/jazzy/bin/ros2 "\$@"
EOF
cat > "${PY_SHIM_DIR}/colcon" <<EOF
#!/usr/bin/env bash
exec ${PY312} /usr/bin/colcon "\$@"
EOF
chmod +x "${PY_SHIM_DIR}/ros2" "${PY_SHIM_DIR}/colcon"
export PATH="${PY_SHIM_DIR}:/usr/bin:/bin:/usr/sbin:/sbin:${PATH}"

echo "================================================================"
echo " Colab UAV BO Worker Setup (Ubuntu $(lsb_release -rs), ${NPROC} CPUs)"
echo " Work root : ${WORK_ROOT}"
echo " Cache tar : ${CACHE_TAR}"
echo "================================================================"

if [ ! -d "${REPO_DIR}" ]; then
    echo "ERROR: Expected repo at ${REPO_DIR}. Clone Collaborative-UAV-Search there first."
    exit 1
fi

export DEBIAN_FRONTEND=noninteractive

# --- 1. System + ROS 2 Jazzy + Gazebo Harmonic apt packages ---
if [ ! -f /opt/ros/jazzy/setup.bash ] || ! command -v gz >/dev/null 2>&1; then
    echo "[1/5] Installing ROS 2 Jazzy + Gazebo Harmonic apt packages..."
    apt-get update -qq
    apt-get install -y -qq \
        curl gnupg lsb-release ca-certificates software-properties-common \
        git cmake ninja-build build-essential astyle pkg-config \
        python3-pip python3-dev libeigen3-dev libpcl-dev libyaml-cpp-dev \
        libegl1 libgl1 libgles2 libglvnd0 mesa-utils xvfb

    # ROS 2 Jazzy apt repo
    if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
        curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
            -o /usr/share/keyrings/ros-archive-keyring.gpg
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
            > /etc/apt/sources.list.d/ros2.list
    fi

    # OSRF Gazebo Harmonic apt repo
    if [ ! -f /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg ]; then
        curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
            -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
            > /etc/apt/sources.list.d/gazebo-stable.list
    fi

    apt-get update -qq
    apt-get install -y -qq \
        ros-jazzy-ros-base \
        ros-jazzy-octomap-server \
        ros-jazzy-octomap-msgs \
        ros-jazzy-tf2-ros \
        ros-jazzy-tf2-geometry-msgs \
        ros-jazzy-pcl-ros \
        ros-jazzy-pcl-conversions \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-ros-gz-sim \
        ros-jazzy-visualization-msgs \
        ros-jazzy-sensor-msgs-py \
        python3-colcon-common-extensions \
        gz-harmonic
else
    echo "[1/5] ROS 2 Jazzy & Gazebo Harmonic already installed."
fi

# Ensure PX4 SITL & MicroXRCEAgent build dependencies are always present (even on re-runs)
if ! command -v ccache >/dev/null 2>&1 || ! dpkg -s cppzmq-dev >/dev/null 2>&1 || ! dpkg -s libasio-dev >/dev/null 2>&1; then
    echo "[1b/5] Installing PX4 SITL & MicroXRCEAgent build dependencies..."
    apt-get update -qq
    apt-get install -y -qq --no-install-recommends \
        ccache bc bison flex file rsync unzip zip \
        libssl-dev libxml2-dev libxml2-utils libunwind-dev cppzmq-dev protobuf-compiler \
        libopencv-dev libgstreamer-plugins-base1.0-dev \
        gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \
        gstreamer1.0-plugins-ugly gstreamer1.0-libav \
        libasio-dev libtinyxml2-dev
fi

# --- 2. Python dependencies (installed for Ubuntu 24.04 Python 3.12 used by ROS 2 Jazzy) ---
echo "[2/5] Installing Python dependencies into ${PY312}..."
if ! "${PY312}" -c "import open3d, gtsam, skopt, kconfiglib, jinja2, jsonschema, em, lark, catkin_pkg, pymavlink" 2>/dev/null; then
    "${PY312}" -m pip install --quiet --break-system-packages --ignore-installed \
        "setuptools<80" wheel "numpy<2" scipy matplotlib \
        open3d gtsam scikit-optimize \
        kconfiglib jinja2 jsonschema pyros-genmsg "empy==3.3.4" packaging toml lark catkin_pkg \
        cerberus future lxml nunavut pkgconfig psutil pycryptodome pygments \
        pymavlink pynacl pyserial pyulog pyyaml requests six sympy
fi
"${PY312}" -c "import torch" 2>/dev/null || \
    "${PY312}" -m pip install --quiet --break-system-packages torch --index-url https://download.pytorch.org/whl/cpu

# --- 3. Restore prebuilt cache from Google Drive if available (and not already on disk) ---
RESTORED_CACHE=0
if [ -d "${PX4_DIR}/build/px4_sitl_default/src/modules/simulation/gz_plugins" ] && command -v MicroXRCEAgent >/dev/null 2>&1; then
    echo "[3/5] Prebuilt PX4 & MicroXRCEAgent already present locally; skipping cache extract."
    RESTORED_CACHE=1
elif [ -f "${CACHE_TAR}" ]; then
    echo "[3/5] Found Google Drive prebuilt cache (${CACHE_TAR}); extracting..."
    tar -xzf "${CACHE_TAR}" -C /
    ldconfig
    RESTORED_CACHE=1
    echo "      Cache extracted successfully!"
else
    echo "[3/5] No Drive cache found at ${CACHE_TAR}; will build from source once and save cache."
fi

# --- 4. Build PX4 SITL + MicroXRCEAgent + ROS 2 workspace (only what is missing) ---
if [ ! -d "${PX4_DIR}/build/px4_sitl_default/src/modules/simulation/gz_plugins" ]; then
    echo "[4a/5] Cloning & building PX4-Autopilot (first-time only, ~10-15 min)..."
    if [ ! -d "${PX4_DIR}" ]; then
        git clone --depth 1 --recursive --shallow-submodules \
            https://github.com/PX4/PX4-Autopilot.git "${PX4_DIR}"
    fi
    rm -rf "${PX4_DIR}/build/px4_sitl_default"
    (cd "${PX4_DIR}" && CMAKE_ARGS="-DPython3_EXECUTABLE=${PY312}" make px4_sitl_default)
else
    echo "[4a/5] PX4-Autopilot SITL already built."
fi

if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
    echo "[4b/5] Building & installing MicroXRCEAgent..."
    AGENT_SRC="${REPO_DIR}/ros2_ws/src/Micro-XRCE-DDS-Agent"
    mkdir -p "${AGENT_SRC}/build"
    (cd "${AGENT_SRC}/build" && cmake .. && make -j"${NPROC}" && make install && ldconfig)
else
    echo "[4b/5] MicroXRCEAgent already installed."
fi

echo "[4c/5] Building ROS 2 workspace (Python: $(${PY312} --version))..."
set +u
source /opt/ros/jazzy/setup.bash
set -u
cd "${REPO_DIR}/ros2_ws"
NEED_CACHE_REFRESH=0
if [ -d "${REPO_DIR}/ros2_ws/install" ] && find "${REPO_DIR}/ros2_ws/install" -maxdepth 4 -name 'python3.13' 2>/dev/null | grep -q .; then
    echo "      Detected Python 3.13 artifacts in ros2_ws/install; rebuilding cleanly for Python 3.12..."
    rm -rf "${REPO_DIR}/ros2_ws/build" "${REPO_DIR}/ros2_ws/install" "${REPO_DIR}/ros2_ws/log"
    NEED_CACHE_REFRESH=1
fi
CMAKE_PY_ARGS="-DPython3_EXECUTABLE=${PY312} -DPYTHON_EXECUTABLE=${PY312}"
if [ "${RESTORED_CACHE}" -eq 1 ] && [ "${NEED_CACHE_REFRESH}" -eq 0 ] && [ -f "${REPO_DIR}/ros2_ws/install/setup.bash" ]; then
    # Quick incremental rebuild of Python + config packages after git pull
    colcon build --packages-select drone_flight fast_lio slam_backend drone_frontend \
        --cmake-args ${CMAKE_PY_ARGS}
else
    colcon build --parallel-workers "${NPROC}" --packages-select \
        custom_action_interfaces px4_msgs drone_measurements \
        fast_lio drone_frontend slam_backend drone_flight \
        --cmake-args ${CMAKE_PY_ARGS}
fi

# --- 5. Save prebuilt cache to Google Drive if mounted & cache doesn't exist yet (or refreshed for py3.12) ---
if { [ "${RESTORED_CACHE}" -eq 0 ] || [ "${NEED_CACHE_REFRESH}" -eq 1 ]; } && [ -d "/content/drive/MyDrive" ]; then
    echo "[5/5] Saving prebuilt cache to Google Drive (${CACHE_TAR}) so future Colab tabs boot in ~3 min..."
    mkdir -p "${CACHE_DIR}"
    tar --exclude='.git' -czf "${CACHE_TAR}.tmp" \
        "${PX4_DIR}" \
        "${REPO_DIR}/ros2_ws/install" \
        /usr/local/bin/MicroXRCEAgent \
        /usr/local/lib/libmicroxrcedds* \
        /usr/local/lib/libfastcdr* \
        /usr/local/lib/libfastrtps* 2>/dev/null || \
    tar --exclude='.git' -czf "${CACHE_TAR}.tmp" \
        "${PX4_DIR}" \
        "${REPO_DIR}/ros2_ws/install" \
        /usr/local/bin/MicroXRCEAgent
    mv "${CACHE_TAR}.tmp" "${CACHE_TAR}"
    echo "      Saved cache: $(du -h "${CACHE_TAR}" | cut -f1)"
else
    echo "[5/5] Cache step complete."
fi

# Ensure NVIDIA EGL ICD config exists so Gazebo Harmonic ogre2 uses the NVIDIA GPU (not CPU llvmpipe)
if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
    NVIDIA_EGL_LIB="$(find /usr/lib64-nvidia /usr/lib /usr/local/nvidia -name 'libEGL_nvidia.so.0' 2>/dev/null | head -n 1 || true)"
    if [ -z "${NVIDIA_EGL_LIB}" ]; then
        NVIDIA_EGL_LIB="$(ldconfig -p | awk '/libEGL_nvidia\.so\.0/{print $NF; exit}')"
    fi
    if [ -n "${NVIDIA_EGL_LIB}" ]; then
        mkdir -p /usr/share/glvnd/egl_vendor.d
        cat > /usr/share/glvnd/egl_vendor.d/10_nvidia.json <<EOF
{
    "file_format_version" : "1.0.0",
    "ICD" : {
        "library_path" : "${NVIDIA_EGL_LIB}"
    }
}
EOF
        echo "[GPU] Configured NVIDIA EGL ICD -> ${NVIDIA_EGL_LIB}"
    else
        echo "[GPU] WARNING: nvidia-smi found GPU but libEGL_nvidia.so.0 not located; Gazebo may fall back to CPU."
    fi
fi

# Ensure identical seed=7 world
cd "${REPO_DIR}"
if [ ! -f "${REPO_DIR}/world.sdf" ]; then
    "${PY312}" generate_world.py --seed 7 --output world.sdf >/dev/null
fi

# Quick sanity check that rclpy + torch + open3d + gtsam + drone_flight load under Python 3.12
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_DIR}/ros2_ws/install/setup.bash"
set -u
"${PY312}" -c "import rclpy, torch, open3d, gtsam, skopt, px4_msgs, custom_action_interfaces, drone_measurements; print('[OK] Python 3.12 + ROS 2 Jazzy + all deps verified!')"

echo "================================================================"
echo " Colab Worker Ready!"
echo " Launch command:"
echo "   unset DISPLAY && source /opt/ros/jazzy/setup.bash && \\"
echo "   source ${REPO_DIR}/ros2_ws/install/setup.bash && \\"
echo "   ros2 run drone_flight drone_flight_test --no-gui --worker <COORDINATOR_URL> --worker-name colab1"
echo "================================================================"
