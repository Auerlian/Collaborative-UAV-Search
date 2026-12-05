#!/usr/bin/env python3
"""Portable environment, GPU, PyTorch, PX4, and ROS 2 workspace bootstrapper.

Automatically ensures all required Python packages (including PyTorch for
drone_flight and optional .venv-yolo for YOLO detection), ROS 2 Jazzy packages,
MicroXRCEAgent, PX4-Autopilot (with px4_msgs MESSAGE_VERSION sync), GPU offload
variables (WSL2 D3D12 or Linux PRIME when an NVIDIA GPU is present, with clean
CPU/iGPU fallback on other laptops), and colcon workspace builds are ready.
"""
from __future__ import annotations

import argparse
from http.cookiejar import CookieJar
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import urllib.request


ROOT = Path(__file__).resolve().parent
ROS2_WS = ROOT / 'ros2_ws'
YOLO_VENV = ROOT / 'mission_planner_handoff' / '.venv-yolo'
YOLO_WEIGHTS_PATH = ROOT / 'mission_planner_handoff' / 'model_weights' / 'chameleon_best.pt'
YOLO_WEIGHTS_GDRIVE_ID = '1nlyUfZxIoIwIZ62qdJ_KCFZi3e-V0jbI'
YOLO_WEIGHTS_URL = (
    f'https://drive.usercontent.google.com/download?id={YOLO_WEIGHTS_GDRIVE_ID}&export=download&confirm=t'
)
PX4_REPO_URL = 'https://github.com/PX4/PX4-Autopilot.git'
PX4_BRANCH = 'v1.17.0'

REQUIRED_APT_PACKAGES = (
    'ros-jazzy-desktop',
    'ros-jazzy-ros-gz',
    'ros-jazzy-pcl-ros',
    'ros-jazzy-pcl-conversions',
    'ros-jazzy-octomap-server',
    'ros-jazzy-octomap-msgs',
    'ros-jazzy-octomap-rviz-plugins',
    'python3.12-venv',
    'ccache',
    'cmake',
    'build-essential',
    'git',
    'patch',
)

WORKSPACE_PACKAGES = (
    'custom_action_interfaces',
    'px4_msgs',
    'drone_measurements',
    'fast_lio',
    'drone_frontend',
    'slam_backend',
    'drone_flight',
)

# Python modules needed by SLAM, drone_flight, PX4 build, and Mission Control
REQUIRED_SYSTEM_MODULES = {
    'numpy': 'numpy<2',
    'scipy': 'scipy',
    'open3d': 'open3d',
    'gtsam': 'gtsam',
    'cv2': 'opencv-python',
    'psutil': 'psutil',
    'yaml': 'pyyaml',
    'jinja2': 'jinja2',
    'kconfiglib': 'kconfiglib',
    'jsonschema': 'jsonschema',
    'genmsg': 'pyros-genmsg',
    'em': 'empy==3.3.4',
    'catkin_pkg': 'catkin_pkg',
    'lark': 'lark',
    'sympy': 'sympy',
    'packaging': 'packaging',
    'toml': 'toml',
    'cerberus': 'cerberus',
    'nunavut': 'nunavut',
    'pymavlink': 'pymavlink',
    'pyulog': 'pyulog',
}


def ros_python() -> str:
    """Return the system Python 3.12 interpreter used by ROS 2 Jazzy."""
    for candidate in ('/usr/bin/python3.12', '/usr/bin/python3', sys.executable):
        if candidate and Path(candidate).is_file() and os.access(candidate, os.X_OK):
            return candidate
    return sys.executable


def has_nvidia_gpu() -> bool:
    """Return True if an NVIDIA GPU is accessible on this machine (WSL2 or native Linux)."""
    smi = shutil.which('nvidia-smi')
    if not smi:
        for extra in ('/usr/lib/wsl/lib/nvidia-smi', '/usr/bin/nvidia-smi'):
            if Path(extra).is_file() and os.access(extra, os.X_OK):
                smi = extra
                break
    if not smi:
        return False
    try:
        res = subprocess.run([smi, '-L'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=5)
        return res.returncode == 0 and 'GPU ' in res.stdout
    except (OSError, subprocess.TimeoutExpired):
        return False


def is_wsl2() -> bool:
    """Return True when running inside WSL2 (DirectX12 /dev/dxg bridge available)."""
    if Path('/dev/dxg').exists() or os.environ.get('WSL_DISTRO_NAME'):
        return True
    try:
        return 'microsoft' in Path('/proc/version').read_text(encoding='utf-8').lower()
    except OSError:
        return False


def has_usable_gazebo_gpu() -> bool:
    """Return True only when an NVIDIA GPU is present AND DRI render nodes (if present) are accessible to EGL."""
    if not has_nvidia_gpu():
        return False
    render_nodes = list(Path('/dev/dri').glob('renderD*'))
    if render_nodes and not any(os.access(p, os.R_OK | os.W_OK) for p in render_nodes):
        return False
    return True


def configure_gpu_env(env: dict[str, str], cpu_mode: bool = False) -> str:
    """Configure Gazebo/OpenGL GPU acceleration when NVIDIA is available; leave untouched otherwise."""
    if cpu_mode:
        for var in ('__NV_PRIME_RENDER_OFFLOAD', '__GLX_VENDOR_LIBRARY_NAME',
                    'LIBGL_ALWAYS_SOFTWARE', 'MESA_D3D12_DEFAULT_ADAPTER_NAME'):
            env.pop(var, None)
        env['GALLIUM_DRIVER'] = 'llvmpipe'
        env['MESA_LOADER_DRIVER_OVERRIDE'] = 'llvmpipe'
        return 'cpu/llvmpipe (forced via --cpu-mode)'

    # Ensure WSL2 libcuda/nvidia-smi path is on PATH and LD_LIBRARY_PATH if present
    wsl_lib = Path('/usr/lib/wsl/lib')
    if wsl_lib.is_dir():
        ld = env.get('LD_LIBRARY_PATH', '')
        if str(wsl_lib) not in ld.split(':'):
            env['LD_LIBRARY_PATH'] = f'{wsl_lib}:{ld}' if ld else str(wsl_lib)

    if not has_nvidia_gpu():
        return 'cpu/igpu (no NVIDIA GPU detected; CPU RTF pacing active)'

    if not has_usable_gazebo_gpu():
        return 'cpu/kms_swrast (/dev/dri/renderD* not accessible; CPU RTF pacing active)'

    if is_wsl2():
        env.setdefault('GALLIUM_DRIVER', 'd3d12')
        env.setdefault('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA')
        return 'WSL2 NVIDIA GPU (GALLIUM_DRIVER=d3d12, MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA)'

    env.setdefault('__NV_PRIME_RENDER_OFFLOAD', '1')
    env.setdefault('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')
    return 'Native Linux NVIDIA GPU (__NV_PRIME_RENDER_OFFLOAD=1)'


def _pip_install(py_bin: str, packages: list[str], extra_args: list[str] | None = None,
                 system_packages: bool = True) -> None:
    base = [py_bin, '-m', 'pip', 'install', '--quiet']
    if system_packages:
        base.append('--break-system-packages')
    if extra_args:
        base.extend(extra_args)
    cmd = base + packages
    try:
        subprocess.check_call(cmd)
    except subprocess.CalledProcessError:
        if system_packages:
            fallback = [py_bin, '-m', 'pip', 'install', '--quiet'] + (extra_args or []) + packages
            subprocess.check_call(fallback)
        else:
            raise


def ensure_apt_deps(auto_install: bool = True) -> list[str]:
    """Check and optionally install required Ubuntu/ROS 2 Jazzy APT packages."""
    if not sys.platform.startswith('linux') or not shutil.which('dpkg-query'):
        return []

    missing: list[str] = []
    for pkg in REQUIRED_APT_PACKAGES:
        res = subprocess.run(
            ['dpkg-query', '-W', '-f=${Status}', pkg],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        if res.returncode != 0 or 'install ok installed' not in res.stdout:
            missing.append(pkg)

    if not missing:
        return []

    install_cmd_str = f"sudo apt update && sudo apt install -y {' '.join(missing)}"
    if not auto_install:
        raise RuntimeError(f'Missing APT packages: {", ".join(missing)}. Run: {install_cmd_str}')

    is_root = hasattr(os, 'geteuid') and os.geteuid() == 0
    can_sudo = False
    if not is_root and shutil.which('sudo'):
        if sys.stdin.isatty():
            can_sudo = True
        else:
            can_sudo = subprocess.run(
                ['sudo', '-n', 'true'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            ).returncode == 0

    if not is_root and not can_sudo:
        raise RuntimeError(
            f'Missing APT packages ({", ".join(missing)}) and cannot prompt for sudo in a non-interactive session. '
            f'Run manually: {install_cmd_str}'
        )

    prefix = [] if is_root else ['sudo']
    print(f'[setup_env] Installing missing APT packages: {", ".join(missing)} ...', flush=True)
    subprocess.check_call([*prefix, 'apt-get', 'update'])
    subprocess.check_call([*prefix, 'apt-get', 'install', '-y', *missing])
    return missing


def ensure_yolo_weights(
    weights_path: Path = YOLO_WEIGHTS_PATH,
    url: str = YOLO_WEIGHTS_URL,
    auto_download: bool = True,
) -> Path:
    """Ensure chameleon_best.pt weights exist, downloading from Google Drive if missing."""
    if weights_path.is_file() and weights_path.stat().st_size > 1_000_000:
        return weights_path

    if not auto_download:
        raise RuntimeError(f'YOLO weights missing at {weights_path}. Download from {url}')

    weights_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = weights_path.with_suffix(weights_path.suffix + '.tmp')
    print(f'[setup_env] Downloading YOLO weights to {weights_path} ...', flush=True)
    try:
        opener = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(CookieJar()))
        req = urllib.request.Request(url, headers={'User-Agent': 'Mozilla/5.0'})
        with opener.open(req, timeout=180) as resp, tmp_path.open('wb') as out:
            shutil.copyfileobj(resp, out, length=1024 * 1024)
        size = tmp_path.stat().st_size
        head = tmp_path.read_bytes()[:256].lstrip().lower()
        if size < 1_000_000 or head.startswith((b'<!doctype', b'<html')):
            raise RuntimeError(
                f'Downloaded weights from {url} look invalid ({size} bytes; ensure the Google Drive link is public)'
            )
        tmp_path.replace(weights_path)
    except Exception:
        if tmp_path.exists():
            tmp_path.unlink(missing_ok=True)
        raise
    print(f'[setup_env] Saved YOLO weights ({weights_path.stat().st_size / (1024 * 1024):.1f} MB).', flush=True)
    return weights_path


def ensure_python_deps(auto_install: bool = True) -> None:
    """Verify and install required Python packages (including PyTorch) for ROS 2 Python."""
    py_bin = ros_python()
    check_code = (
        'import importlib.util, json; '
        f'mods = {list(REQUIRED_SYSTEM_MODULES.keys())!r}; '
        'missing = [m for m in mods if importlib.util.find_spec(m) is None]; '
        'print(json.dumps(missing))'
    )
    out = subprocess.check_output([py_bin, '-c', check_code], text=True).strip()
    missing_mods = eval(out) if out.startswith('[') else []  # noqa: S307 - controlled output
    if missing_mods:
        pkgs = [REQUIRED_SYSTEM_MODULES[m] for m in missing_mods]
        if not auto_install:
            raise RuntimeError(f'Missing Python packages in {py_bin}: {pkgs}')
        print(f'[setup_env] Installing missing Python packages into {py_bin}: {pkgs} ...', flush=True)
        _pip_install(py_bin, ['numpy<2', *pkgs], system_packages=True)

    # Check torch separately so we pick GPU-capable or lightweight CPU wheel cleanly
    has_torch = subprocess.run(
        [py_bin, '-c', 'import torch'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    ).returncode == 0
    if not has_torch:
        if not auto_install:
            raise RuntimeError(f'PyTorch (torch) is missing in {py_bin}')
        if has_nvidia_gpu():
            print(f'[setup_env] NVIDIA GPU detected — installing CUDA-capable PyTorch + numpy<2 into {py_bin} ...',
                  flush=True)
            try:
                _pip_install(
                    py_bin,
                    ['numpy<2', 'torch'],
                    extra_args=['--index-url', 'https://download.pytorch.org/whl/cu124'],
                    system_packages=True,
                )
            except subprocess.CalledProcessError:
                print('[setup_env] cu124 wheel unavailable; installing portable CPU PyTorch ...', flush=True)
                _pip_install(
                    py_bin,
                    ['numpy<2', 'torch'],
                    extra_args=['--index-url', 'https://download.pytorch.org/whl/cpu'],
                    system_packages=True,
                )
        else:
            print(f'[setup_env] Installing portable PyTorch (CPU) + numpy<2 into {py_bin} ...', flush=True)
            _pip_install(
                py_bin,
                ['numpy<2', 'torch'],
                extra_args=['--index-url', 'https://download.pytorch.org/whl/cpu'],
                system_packages=True,
            )
        # Re-pin numpy<2 in case pip upgraded numpy during torch resolution
        _pip_install(py_bin, ['numpy<2'], system_packages=True)


def ensure_yolo_venv(auto_install: bool = True) -> Path:
    """Ensure mission_planner_handoff/.venv-yolo has torch + ultralytics + cv2 + rclpy."""
    venv_py = YOLO_VENV / 'bin' / 'python'
    if venv_py.is_file():
        ok = subprocess.run(
            [str(venv_py), '-c', 'import cv2, torch, ultralytics, rclpy'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        ).returncode == 0
        if ok:
            return venv_py

    if not auto_install:
        raise RuntimeError(f'YOLO inference venv is missing or incomplete at {YOLO_VENV}')

    py_bin = ros_python()
    print(f'[setup_env] Setting up YOLO inference venv at {YOLO_VENV} ...', flush=True)
    YOLO_VENV.parent.mkdir(parents=True, exist_ok=True)
    if not venv_py.is_file():
        subprocess.check_call([py_bin, '-m', 'venv', '--system-site-packages', str(YOLO_VENV)])

    if has_nvidia_gpu():
        try:
            _pip_install(
                str(venv_py),
                ['torch', 'torchvision'],
                extra_args=['--index-url', 'https://download.pytorch.org/whl/cu124'],
                system_packages=False,
            )
        except subprocess.CalledProcessError:
            _pip_install(
                str(venv_py),
                ['torch', 'torchvision'],
                extra_args=['--index-url', 'https://download.pytorch.org/whl/cpu'],
                system_packages=False,
            )
    else:
        _pip_install(
            str(venv_py),
            ['torch', 'torchvision'],
            extra_args=['--index-url', 'https://download.pytorch.org/whl/cpu'],
            system_packages=False,
        )

    _pip_install(
        str(venv_py),
        ['numpy<2', 'opencv-python', 'ultralytics', 'cffi', 'tzdata'],
        system_packages=False,
    )
    return venv_py


def locate_px4_dir(explicit: Path | str | None = None) -> Path:
    """Locate an existing PX4-Autopilot checkout or return the default sibling target path."""
    candidates: list[Path] = []
    if explicit:
        candidates.append(Path(explicit).expanduser().resolve())
    if os.environ.get('PX4_DIR'):
        candidates.append(Path(os.environ['PX4_DIR']).expanduser().resolve())

    candidates.extend([
        (ROOT.parent / 'PX4-Autopilot').resolve(),
        (ROOT.parent.parent / 'PX4-Autopilot').resolve(),
        (Path.home() / 'PX4-Autopilot').resolve(),
        (Path.home() / 'IntelRobotics_project' / 'PX4-Autopilot').resolve(),
        Path('/mnt/robotics/PX4-Autopilot'),
    ])
    for cand in candidates:
        if (cand / 'Tools' / 'simulation' / 'gz').is_dir():
            return cand
    return (Path(explicit).expanduser().resolve() if explicit else (ROOT.parent / 'PX4-Autopilot').resolve())


def ensure_px4_built(px4_dir: Path, auto_build: bool = True) -> Path:
    """Clone and build PX4-Autopilot px4_sitl_default if not already built."""
    if not (px4_dir / 'Tools' / 'simulation' / 'gz').is_dir():
        if not auto_build:
            raise RuntimeError(f'PX4-Autopilot not found at {px4_dir}')
        print(
            f'[setup_env] PX4-Autopilot not found at {px4_dir}; cloning {PX4_BRANCH} from {PX4_REPO_URL} ...',
            flush=True,
        )
        px4_dir.parent.mkdir(parents=True, exist_ok=True)
        subprocess.check_call([
            'git', 'clone', '--branch', PX4_BRANCH, '--depth', '1',
            '--recursive', '--shallow-submodules',
            PX4_REPO_URL, str(px4_dir),
        ])

    plugins_dir = px4_dir / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_plugins'
    px4_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4'
    if not plugins_dir.is_dir() or not px4_bin.is_file():
        if not auto_build:
            raise RuntimeError(f'PX4 SITL target is not built in {px4_dir}')
        print(f'[setup_env] Building PX4 SITL default target in {px4_dir} ...', flush=True)
        env = os.environ.copy()
        env['CMAKE_ARGS'] = f'-DPython3_EXECUTABLE={ros_python()}'
        subprocess.check_call(['make', 'px4_sitl_default'], cwd=str(px4_dir), env=env)
    return px4_dir


def _msg_version(msg_file: Path) -> int:
    if not msg_file.is_file():
        return 0
    m = re.search(r'^\s*uint32\s+MESSAGE_VERSION\s*=\s*(\d+)', msg_file.read_text(encoding='utf-8'), re.MULTILINE)
    return int(m.group(1)) if m else 0


def sync_px4_msgs_with_checkout(px4_dir: Path) -> bool:
    """Ensure ros2_ws/src/px4_msgs/msg/*.msg matches the active PX4-Autopilot checkout."""
    px4_msg_dir = px4_dir / 'msg'
    ws_msg_dir = ROS2_WS / 'src' / 'px4_msgs' / 'msg'
    if not px4_msg_dir.is_dir() or not ws_msg_dir.is_dir():
        return False

    # Locate VehicleStatus.msg (either in msg/ or msg/versioned/)
    candidates = list(px4_msg_dir.glob('**/VehicleStatus.msg'))
    if not candidates:
        return False
    src_status = candidates[0]
    dst_status = ws_msg_dir / 'VehicleStatus.msg'
    if _msg_version(src_status) == _msg_version(dst_status):
        return False

    print(
        f'[setup_env] Aligning px4_msgs VehicleStatus MESSAGE_VERSION '
        f'({_msg_version(dst_status)} -> {_msg_version(src_status)}) with {px4_dir} ...',
        flush=True,
    )
    shutil.copy2(src_status, dst_status)
    for msg_name in ('VehicleCommand.msg', 'VehicleOdometry.msg', 'VehicleLocalPosition.msg',
                     'VehicleAttitude.msg', 'TrajectorySetpoint.msg', 'OffboardControlMode.msg',
                     'SensorCombined.msg'):
        found = list(px4_msg_dir.glob(f'**/{msg_name}'))
        if found and (ws_msg_dir / msg_name).is_file():
            shutil.copy2(found[0], ws_msg_dir / msg_name)
    return True


def px4_magnetometer_use_gauss(px4_dir: Path) -> bool:
    """Return True if PX4's Gazebo bridge passes magnetometer values directly in Gauss (older PX4),
    or False if PX4's GZBridge converts Gazebo Tesla to Gauss via 1e4 (newer PX4 + x500_06)."""
    gz_bridge_cpp = px4_dir / 'src' / 'modules' / 'simulation' / 'gz_bridge' / 'GZBridge.cpp'
    if gz_bridge_cpp.is_file():
        text = gz_bridge_cpp.read_text(encoding='utf-8', errors='ignore')
        # Newer PX4 converts Tesla -> Gauss (* 1e4f) in magnetometerCallback and sets use_units_gauss=false
        if '1e4' in text and 'magnetometer' in text.lower():
            return False
    server_cfg = px4_dir / 'src' / 'modules' / 'simulation' / 'gz_bridge' / 'server.config'
    if server_cfg.is_file():
        cfg_txt = server_cfg.read_text(encoding='utf-8', errors='ignore')
        if 'use_units_gauss' in cfg_txt and 'false' in cfg_txt.lower():
            return False
    return True


def _xrce_has_missing_libs(binary: Path) -> bool:
    ldd = shutil.which('ldd')
    if not ldd or not binary.is_file():
        return False
    res = subprocess.run([ldd, str(binary)], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    return 'not found' in res.stdout


def resolve_xrce_agent(explicit: Path | str | None = None, auto_build: bool = True) -> Path:
    """Locate or build MicroXRCEAgent into ~/.local with embedded RPATH (no sudo ldconfig needed)."""
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if p.is_file() and os.access(p, os.X_OK):
            return p
        raise RuntimeError(f'MicroXRCEAgent is not executable: {p}')

    local_prefix = Path.home() / '.local'
    for cand_str in (shutil.which('MicroXRCEAgent'), '/usr/local/bin/MicroXRCEAgent',
                     str(local_prefix / 'bin' / 'MicroXRCEAgent')):
        if cand_str:
            p = Path(cand_str).resolve()
            if p.is_file() and os.access(p, os.X_OK) and not _xrce_has_missing_libs(p):
                return p

    agent_src = ROS2_WS / 'src' / 'Micro-XRCE-DDS-Agent'
    if not auto_build or not agent_src.is_dir():
        local_bin = agent_src / 'build' / 'MicroXRCEAgent'
        if local_bin.is_file() and os.access(local_bin, os.X_OK):
            return local_bin
        raise RuntimeError('MicroXRCEAgent not found on PATH and cannot be built')

    jobs = str(min(2, os.cpu_count() or 2))
    build_dir = agent_src / 'build'
    install_lib = local_prefix / 'lib'
    # Remove stale CMake package configs from a partial previous install in ~/.local
    for stale_pkg in ('microxrcedds_client', 'microxrcedds_agent', 'microcdr'):
        stale_dir = local_prefix / 'share' / stale_pkg
        if stale_dir.is_dir():
            shutil.rmtree(stale_dir, ignore_errors=True)
    print(f'[setup_env] Building and installing MicroXRCEAgent to {local_prefix} (-j {jobs}) ...', flush=True)
    subprocess.check_call([
        'cmake', '-S', str(agent_src), '-B', str(build_dir),
        f'-DCMAKE_INSTALL_PREFIX={local_prefix}',
        f'-DCMAKE_IGNORE_PREFIX_PATH={local_prefix}',
        f'-DCMAKE_INSTALL_RPATH={install_lib}',
        '-DCMAKE_BUILD_WITH_INSTALL_RPATH=ON',
    ])
    subprocess.check_call(['cmake', '--build', str(build_dir), '-j', jobs])
    subprocess.check_call(['cmake', '--install', str(build_dir)])
    installed_bin = local_prefix / 'bin' / 'MicroXRCEAgent'
    if installed_bin.is_file() and os.access(installed_bin, os.X_OK):
        return installed_bin
    return build_dir / 'MicroXRCEAgent'


def _latest_mtime(folder: Path) -> float:
    latest = 0.0
    for root, dirs, files in os.walk(folder):
        dirs[:] = [d for d in dirs if d not in ('__pycache__', '.git', 'build', 'log', 'PCD')]
        for f in files:
            if f.endswith(('.py', '.cpp', '.hpp', '.h', '.msg', '.action', '.yaml', '.xml', 'CMakeLists.txt')):
                try:
                    latest = max(latest, (Path(root) / f).stat().st_mtime)
                except OSError:
                    pass
    return latest


def ensure_ros2_ws_built(force_pkgs: list[str] | None = None) -> None:
    """Build missing or modified ROS 2 workspace packages under ROS 2 Jazzy Python 3.12."""
    install_dir = ROS2_WS / 'install'
    src_dir = ROS2_WS / 'src'
    pkg_folder_map = {
        'fast_lio': src_dir / 'FAST_LIO_ROS2',
    }
    stale: list[str] = list(force_pkgs or [])
    for pkg in WORKSPACE_PACKAGES:
        if pkg in stale:
            continue
        pkg_install = install_dir / pkg / 'share' / pkg / 'package.xml'
        pkg_src = pkg_folder_map.get(pkg, src_dir / pkg)
        if not pkg_install.is_file():
            stale.append(pkg)
            continue
        try:
            if _latest_mtime(pkg_src) > pkg_install.stat().st_mtime + 1.0:
                stale.append(pkg)
        except OSError:
            stale.append(pkg)

    if not stale:
        return

    # Preserve dependency order
    ordered = [p for p in WORKSPACE_PACKAGES if p in stale]
    py_bin = ros_python()
    print(f'[setup_env] Building ROS 2 workspace packages: {", ".join(ordered)} ...', flush=True)
    cmd = (
        f'source /opt/ros/jazzy/setup.bash && '
        f'cd "{ROS2_WS}" && '
        f'colcon build --packages-select {" ".join(ordered)} '
        f'--cmake-args -DPython3_EXECUTABLE={py_bin} -DPYTHON_EXECUTABLE={py_bin}'
    )
    subprocess.check_call(['bash', '-c', cmd])


def ensure_environment(
    px4_dir: Path | str | None = None,
    need_px4: bool = True,
    need_yolo: bool = False,
    need_apt: bool = False,
    need_weights: bool = False,
    auto_install: bool = True,
) -> dict[str, object]:
    """One-call verification & setup of APT, Python/Torch, PX4, px4_msgs, MicroXRCEAgent, ros2_ws, and YOLO."""
    if need_apt:
        ensure_apt_deps(auto_install=auto_install)
    ensure_python_deps(auto_install=auto_install)
    resolved_px4 = locate_px4_dir(px4_dir)
    force_pkgs: list[str] = []
    use_gauss = False
    if need_px4:
        resolved_px4 = ensure_px4_built(resolved_px4, auto_build=auto_install)
        if sync_px4_msgs_with_checkout(resolved_px4):
            force_pkgs.extend(['px4_msgs', 'drone_flight'])
        use_gauss = px4_magnetometer_use_gauss(resolved_px4)

    ensure_ros2_ws_built(force_pkgs=force_pkgs)
    xrce_path = resolve_xrce_agent(auto_build=auto_install) if need_px4 else None
    yolo_py = ensure_yolo_venv(auto_install=auto_install) if need_yolo else (YOLO_VENV / 'bin' / 'python')
    weights_path = ensure_yolo_weights(auto_download=auto_install) if need_weights else YOLO_WEIGHTS_PATH
    return {
        'px4_dir': resolved_px4,
        'use_units_gauss': use_gauss,
        'xrce_agent': xrce_path,
        'yolo_python': yolo_py,
        'yolo_weights': weights_path,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4-dir', type=Path, default=None, help='Path to PX4-Autopilot checkout')
    parser.add_argument('--no-px4', action='store_true', help='Skip PX4 SITL check/build')
    parser.add_argument('--with-yolo', action='store_true', help='Also set up .venv-yolo inference venv')
    parser.add_argument('--verify-all', action='store_true', help='Verify APT, Python/Torch, ROS2 ws, PX4, YOLO, and weights')
    args = parser.parse_args(argv)

    env_preview = os.environ.copy()
    gpu_desc = configure_gpu_env(env_preview)
    print(f'[setup_env] Graphics mode: {gpu_desc}', flush=True)

    info = ensure_environment(
        px4_dir=args.px4_dir,
        need_px4=not args.no_px4,
        need_yolo=args.with_yolo or args.verify_all,
        need_apt=args.verify_all,
        need_weights=args.with_yolo or args.verify_all,
        auto_install=True,
    )
    print(f'[setup_env] Ready: {info}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
