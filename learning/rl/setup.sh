#!/usr/bin/env bash
# Called from the project root by ./sim rl setup. Keep Python dependencies
# separate from both the simulator's ordinary build and the SLAM worker.
set -euo pipefail
if ! command -v cmake >/dev/null; then
    python3 -m pip install --no-cache-dir --target build/tools cmake==3.31.6
fi
venv="$PWD/build/rl-venv"
if [[ ! -x "$venv/bin/python" ]]; then python3 -m venv "$venv"; fi
python="$venv/bin/python"
"$python" -m pip install --disable-pip-version-check -r learning/rl/requirements.txt
cmake -S . -B build/rl-native -DCMAKE_BUILD_TYPE=Release -DVD_RL=ON \
    -DPython_EXECUTABLE="$python" -Dpybind11_DIR="$("$python" -m pybind11 --cmakedir)"
cmake --build build/rl-native --target _vd_rl --parallel "${VD_JOBS:-3}"
site=$("$python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
printf '%s\n' "$PWD/build/rl-native" > "$site/vd_rl.pth"
"$python" -c 'import learning.rl; print("Vautonomous-Steering-v0 ready")'
