@echo off
setlocal
title Muzi Dummy v1 - PyBullet 3D Simulator
cd /d "%~dp0"
set "ENV_DIR=C:\Programs\miniconda3\envs\arm_sim"
set "PY_EXE=%ENV_DIR%\python.exe"
set "PATH=%ENV_DIR%;%ENV_DIR%\Library\bin;%ENV_DIR%\Scripts;%PATH%"

if not exist "%PY_EXE%" (
    echo [ERROR] Python not found: %PY_EXE%
    pause
    exit /b 1
)

echo ========================================================
echo   Muzi Xiaowen v1 (switchpi-dummy) 6-DOF 3D Simulator
echo   Controls:
echo     - Ctrl + Left Drag / Wheel : Rotate and Zoom camera
echo     - Left Panel Sliders       : Joint / XYZ IK control
echo     - Run Auto Sort Demo       : Auto 4-bin sorting demo
echo ========================================================
"%PY_EXE%" "%~dp0run_sim.py" %*

if errorlevel 1 (
    echo.
    echo [ERROR] Simulator exited with error code %errorlevel%.
    pause
)
