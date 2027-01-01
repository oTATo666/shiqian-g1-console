@echo off
REM ============================================================
REM  G1 Reception launcher  (LidarNav desktop app + reception)
REM
REM  This file MUST stay pure ASCII.
REM  cmd.exe parses .bat with the system ANSI codepage (GBK on
REM  Chinese Windows). UTF-8 Chinese text here breaks parsing.
REM  All Chinese output is printed by Python (UTF-8) instead.
REM
REM  What it does (in order):
REM    0. ollama on GPU (for LLM / ticket)
REM    1. sensor_bridge 5011  (speech/state; lidar worker OFF so
REM       LidarNav can own MID-360 UDP 56301 exclusively)
REM    2. vision_bridge 5013  (optional)
REM    3. start LidarNav desktop app  (single independent window;
REM       reception + lidar navigation + dual-mode UI)
REM  No browser is opened: this is a native desktop app now.
REM ============================================================

setlocal
cd /d "%~dp0"

chcp 65001 >nul 2>&1
set PYTHONIOENCODING=utf-8
set PYTHONUTF8=1

set "PY=%~dp0..\bridge_env\python.exe"
if exist "%PY%" goto has_py
set "PY=C:\Users\<user>\miniconda3\envs\g1\python.exe"
REM ---- fallback: if the hard-coded env is absent, use python on PATH ----
if exist "%PY%" goto has_py
for /f "delims=" %%I in ('where python 2^>nul') do if not defined PY_FOUND set "PY_FOUND=%%I"
if defined PY_FOUND set "PY=%PY_FOUND%"
:has_py

REM ---- force ollama onto GPU (CPU inference is forbidden) ----
set OLLAMA_VULKAN=0
set OLLAMA_CONTEXT_LENGTH=2048
set OLLAMA_KEEP_ALIVE=10m
set OLLAMA_HOST=127.0.0.1:11434
REM Leave CUDA_VISIBLE_DEVICES EMPTY (setting 0 makes llama-server exit 5)
set CUDA_VISIBLE_DEVICES=

if not exist "%PY%" goto no_python

REM ---- 0) ollama on GPU (optional but needed for LLM/ticket) ----
echo [0/3] checking ollama (GPU only) ...
"%PY%" -u helpers\ollama_radio.py
ping -n 3 127.0.0.1 >nul 2>&1

REM ---- 1) sensor bridge 5011 (speech / body state / volume) ----
"%PY%" -c "import urllib.request,sys;urllib.request.urlopen('http://127.0.0.1:5011/state',timeout=2);sys.exit(0)" 2>nul
if not errorlevel 1 goto has_sensor
echo [1/3] starting sensor_bridge on 5011 ...
"%PY%" -u helpers\start_bridge.py sensor
ping -n 8 127.0.0.1 >nul 2>&1
goto check_vision

:has_sensor
echo [1/3] sensor_bridge already running

:check_vision
REM ---- 2) vision bridge 5013 (optional) ----
"%PY%" -c "import urllib.request,sys;urllib.request.urlopen('http://127.0.0.1:5013/state',timeout=2);sys.exit(0)" 2>nul
if not errorlevel 1 goto has_vision
echo [2/3] starting vision_bridge on 5013 ...
"%PY%" -u helpers\start_bridge.py vision
ping -n 6 127.0.0.1 >nul 2>&1
goto start_app

:has_vision
echo [2/3] vision_bridge already running

:start_app
echo.
echo ---- starting LidarNav desktop app ----
echo.
echo  * 1 window, 2 modes (compact / detailed parameters)
echo  * Real robot: click "Connect Robot" (needs NIC 192.168.123.x)
echo  * Reception: "Start Searching" then "Begin Reception"
echo  * Stop / close only sends StopMove (never Damp)
echo.

pushd "%~dp0lidar_nav"
"%PY%" -u main.py %*
set RC=%ERRORLEVEL%
popd
if not "%RC%"=="0" (
  echo.
  echo [ERROR] LidarNav exited with code %RC%
  pause
)
exit /b %RC%

:no_python
echo.
echo [ERROR] python not found:
echo   %PY%
echo edit this file and change the PY variable.
pause
exit /b 1
