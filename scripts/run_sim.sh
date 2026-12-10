#!/bin/sh
# POSIX counterpart of scripts/run_sim.bat for the Linux/WSL2 dev box.
# Same steps, same tool requirements; missing tools are reported, not
# installed, and no Docker/WSL indirection is used.
set -eu
cd "$(dirname "$0")/.."

for t in iverilog vvp python3; do
    command -v "$t" >/dev/null 2>&1 || { echo "MISSING TOOL: $t"; exit 2; }
done

mkdir -p sim build

echo "[1/4] generating integer stimulus"
python3 -I tools/gen_stimulus.py sim/stimulus.vh

echo "[2/4] compiling"
iverilog -g2012 -Wall -o sim/tb.vvp -I sim -I tb \
    rtl/stereo_pair_align.v rtl/frame_store.v rtl/stereo_delivery.v \
    tb/tb_stereo_delivery.v

echo "[3/4] simulating"
vvp sim/tb.vvp

echo "[4/4] checking waveform"
python3 -I tools/check_wave.py sim/tb_stereo_delivery.vcd

if [ "${1:-}" = "synth" ]; then
    command -v yosys >/dev/null 2>&1 || { echo "MISSING TOOL: yosys"; exit 2; }
    echo "[5/5] generic synthesis"
    yosys -s synth/synth.ys > build/synth.log 2>&1
    echo "synth log: build/synth.log"
fi

echo DONE
