#!/usr/bin/env bash
# Generic synthesis + latch/loop audit (Yosys).
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p syn
yosys -s syn/synth.ys -l syn/synth.log
echo "Synthesis passed; netlist in syn/pos_cdc_netlist.v, log in syn/synth.log"
