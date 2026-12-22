#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
D=${ROBOTLINK_HOME:-$HOME/.cache/robotlink-v5}
export PATH=/usr/local/bin:/usr/bin:/bin
mkdir -p "$D"
if [[ ! -f "$D/env/bin/pip" ]]; then
    python3 -m venv --without-pip "$D/env"
    curl -fsSL --retry 3 https://bootstrap.pypa.io/get-pip.py -o "$D/get-pip.py"
    "$D/env/bin/python" "$D/get-pip.py" --no-cache-dir
fi
if ! "$D/env/bin/python" -c 'import torch,torch_geometric,gymnasium,numpy' 2>/dev/null; then
    "$D/env/bin/pip" install --no-cache-dir --timeout 120 torch==2.6.0+cpu --index-url https://download.pytorch.org/whl/cpu
    "$D/env/bin/pip" install --no-cache-dir numpy==1.26.4 torch-geometric==2.6.1 gymnasium==1.0.0
fi
S="$D/scenario-c-src"
B="$S/build"
if [[ ! -e "$S/.robotlink-private" ]]; then
    if [[ ! -f "$D/ns.tar.gz" ]]; then
        curl -fsSL --retry 3 https://gitlab.com/nsnam/ns-3-dev/-/archive/ns-3.43/ns-3-dev-ns-3.43.tar.gz -o "$D/ns.tar.gz"
    fi
    echo "45c33fddf95195a51a5929341fa3e1ff0f1e6f01e7049a06216ced509256c7f3  $D/ns.tar.gz" | sha256sum -c -
    mkdir -p "$S"
    tar -xzf "$D/ns.tar.gz" -C "$S" --strip-components=1
    touch "$S/.robotlink-private"
fi
if [[ ! -e "$S/.patch" ]] || ! cmp -s "$S/.patch" ns3/sta_patch.py; then
    tar -xzf "$D/ns.tar.gz" -C "$S" --strip-components=1 --wildcards '*/src/wifi/model/sta-wifi-mac.cc'
    python3 ns3/sta_patch.py "$S"
    cp ns3/sta_patch.py "$S/.patch"
fi
cmake -S "$S" -B "$D/scenario-c-build" -DCMAKE_BUILD_TYPE=release -DNS3_ENABLED_MODULES="wifi;internet;mobility" -DNS3_EXAMPLES=OFF -DNS3_TESTS=OFF -DNS3_PRECOMPILE_HEADERS=ON -DNS3_WARNINGS_AS_ERRORS=OFF
cmake --build "$D/scenario-c-build" -j5
if [[ ${1:-} == --library ]]; then exit 0;fi
bash ns3/compile.sh
