@echo off
REM ============================================================================
REM  run_synth.bat - generic synthesis + latch/loop audit on Windows.
REM  Requires Yosys on PATH. Produces syn\pos_cdc_netlist.v and syn\synth.log.
REM  The Yosys script asserts zero inferred latches and runs "check -assert".
REM ============================================================================
setlocal
cd /d "%~dp0\.."

if not exist syn mkdir syn

echo Running Yosys synthesis (see syn\synth.log)...
yosys -s syn\synth.ys -l syn\synth.log
set RC=%errorlevel%

echo.
echo ============================================================
if %RC%==0 (
    echo SYNTHESIS PASSED - no latches, check -assert clean
    echo Netlist: syn\pos_cdc_netlist.v
) else (
    echo SYNTHESIS FAILED rc=%RC% - see syn\synth.log
)
echo ============================================================
exit /b %RC%
