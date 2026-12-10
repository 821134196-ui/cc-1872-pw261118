@echo off
rem ---------------------------------------------------------------------------
rem Windows batch entry point (bash users: run ./scripts/run_sim.sh).
rem Requires Icarus Verilog (iverilog + vvp), Yosys and Python 3 on PATH.
rem Nothing is installed by this script; missing tools are reported, not
rem substituted (no Docker, no WSL).
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0.."

where iverilog >nul 2>nul || (echo MISSING TOOL: iverilog & exit /b 2)
where vvp      >nul 2>nul || (echo MISSING TOOL: vvp & exit /b 2)
where python   >nul 2>nul || (echo MISSING TOOL: python & exit /b 2)

if not exist sim   mkdir sim
if not exist build mkdir build

echo [1/4] generating integer stimulus
python -I tools\gen_stimulus.py sim\stimulus.vh || exit /b 1

echo [2/4] compiling
iverilog -g2012 -Wall -o sim\tb.vvp -I sim -I tb ^
    rtl\stereo_pair_align.v rtl\frame_store.v rtl\stereo_delivery.v ^
    tb\tb_stereo_delivery.v || exit /b 1

echo [3/4] simulating
vvp sim\tb.vvp || exit /b 1

echo [4/4] checking waveform
python -I tools\check_wave.py sim\tb_stereo_delivery.vcd || exit /b 1

if /I "%1"=="synth" (
    where yosys >nul 2>nul || (echo MISSING TOOL: yosys & exit /b 2)
    echo [5/5] generic synthesis
    yosys -s synth\synth.ys > build\synth.log 2>&1 || (echo SYNTH FAILED & exit /b 1)
    echo synth log: build\synth.log
)

echo DONE
endlocal
