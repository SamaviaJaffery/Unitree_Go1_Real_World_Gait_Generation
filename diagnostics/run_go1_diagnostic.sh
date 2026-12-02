#!/usr/bin/env bash
set -euo pipefail
gait=${1:-trot}
trial=${2:-}
if [[ $# -gt 2 || ( "$gait" != trot && "$gait" != walk && "$gait" != canter ) || ( -n "$trial" && ( "$gait" != canter || "$trial" != --80mm ) ) ]]; then
    echo 'Usage: ./diagnostics/run_go1_diagnostic.sh [walk|trot|canter [--80mm]]' >&2
    exit 2
fi
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$workspace"
if pgrep -x junior_ctrl >/dev/null; then
    echo 'junior_ctrl is already running. Stop that controller before launching another.' >&2
    exit 1
fi

cmake -S src/unitree_guide/unitree_guide -B build/go1-hardware \
    -DCATKIN_MAKE=OFF -DSIMULATION=OFF -DREAL_ROBOT=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/go1-hardware --target junior_ctrl -j1

cat <<'TEXT'
Support the Go1 and enter low-level mode before starting the controller.
Wait for Go1 feedback received. Press L2+A for FixedStand, then START for the selected gait.
The CSV holds up to 60000 gait samples. FixedStand and Passive are logged as transitions.
Press L2+B for Passive before pressing Ctrl+C to save the buffered CSV.
TEXT
if [[ "$gait" == canter ]]; then
    if [[ "$trial" == --80mm ]]; then echo 'First diagonal swing trial: 80 mm over 216 ms.'; fi
    echo 'Experimental canter. Use a support rig and wait for stable fixed stand before pressing START.'
    echo 'Stick input starts supported canter. Hold the stick to repeat successful cycles.'
    echo 'Center the stick to hold after the current cycle. Flight is disabled.'
    echo 'L2+A requests fixed stand, and L2+B selects passive damping.'
fi
read -r -p 'Press Enter to start the controller, or Ctrl+C to cancel. '
mkdir -p diagnostics/recordings
recording=$(mktemp "$workspace/diagnostics/recordings/$gait-$(date +%Y%m%d-%H%M%S)-XXXXXX.csv")
echo "Recording: $recording"

run_controller() {
    sudo env GO1_GAIT="$gait" GO1_CANTER_TRIAL="$trial" GO1_DIAGNOSTIC_CSV="$recording" "$workspace/build/go1-hardware/junior_ctrl" 2>&1 | tee -i "${recording%.csv}.log"
}

if [[ "$gait" != canter ]]; then
    run_controller
    exit
fi

# Let Ctrl+C reach the controller and flush the CSV before plotting.
trap ':' INT
status=0
run_controller || status=$?
trap - INT
if [[ -s "$recording" ]]; then
    python3 "$workspace/diagnostics/plot_go1_canter.py" "$recording" ||
        echo 'Canter plots could not be generated. The CSV and log are available.' >&2
fi
exit "$status"
