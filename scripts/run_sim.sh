#!/usr/bin/env bash
# Compile and run the self-checking testbench (Icarus Verilog).
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p sim
iverilog -g2001 -Wall -o sim/sim.out \
    rtl/sync_reg.v rtl/qdec_sample.v rtl/async_fifo.v rtl/pos_cdc_top.v \
    tb/tb_pos_cdc.v
vvp -l sim/run.log sim/sim.out
echo "Simulation passed; log in sim/run.log"
