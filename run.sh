#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
if [[ ${1:-} == --answers ]]; then
    export ROBOTLINK_ANSWERS=${2:?Supply a team YAML overlay}
    shift 2
fi
export ROBOTLINK_HOME=${ROBOTLINK_HOME:-$HOME/.cache/robotlink-v5}
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1
D="$ROBOTLINK_HOME"
py="$D/env/bin/python"
if [[ ! -x "$py" || ! -x "$D/radio-v5" || ! -f "$D/scenario-c-src/build/lib/libns3.43-wifi.so" ]] || ! cmp -s ns3/sta_patch.py "$D/scenario-c-src/.patch"; then
  bash setup.sh
elif [[ ns3/radio.cc -nt "$D/radio-v5" ]]; then
  bash ns3/compile.sh
fi
export PYTHONPATH="$D/python-deps${PYTHONPATH:+:$PYTHONPATH}"
if ! "$py" -c 'import yaml' 2>/dev/null; then
    "$py" -m pip install --no-cache-dir --target "$D/python-deps" PyYAML==6.0.2
fi
case "${1:-test}" in
 test) exec "$py" -m unittest discover -s tests -v;;
 infer) exec "$py" -m robotlink.adapters.infer "${@:2}";;
 train|benchmark|generate|report|verify|priority_test) exec "$py" "$1.py" "${@:2}";;
 full) out="runs/$(date +%Y%m%d-%H%M%S)"
       "$py" train.py --out "$out/training"
       "$py" benchmark.py --weights "$out/training/policy.pt" --out "$out/evaluation"
       "$py" verify.py --weights "$out/training/policy.pt" --out "$out/evaluation"
       echo "Open $out/evaluation/RobotLink-V5.html to view the new run.";;
 *) echo "Expected test|full|train|benchmark|generate|infer|report|verify|priority_test";exit 2;;
esac
