@echo off
REM ============================================================================
REM  run_sim.bat - compile and run the self-checking testbench on Windows.
REM  Requires Icarus Verilog (iverilog/vvp) on PATH.
REM  No Docker / WSL needed.
REM ============================================================================
setlocal
cd /d "%~dp0\.."

if not exist sim mkdir sim

echo [1/2] Compiling RTL + testbench with Icarus Verilog...
iverilog -g2001 -Wall -o sim\sim.out ^
    rtl\sync_reg.v ^
    rtl\qdec_sample.v ^
    rtl\async_fifo.v ^
    rtl\pos_cdc_top.v ^
    tb\tb_pos_cdc.v
if errorlevel 1 (
    echo COMPILE FAILED
    exit /b 1
)

echo [2/2] Running simulation...
vvp -l sim\run.log sim\sim.out
set RC=%errorlevel%

echo.
echo ============================================================
if %RC%==0 (
    echo SIMULATION PASSED  (see sim\run.log)
) else (
    echo SIMULATION FAILED  rc=%RC%  (see sim\run.log)
)
echo ============================================================
exit /b %RC%
