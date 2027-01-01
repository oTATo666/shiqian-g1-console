@echo off
REM ============================================================
REM  G1 Reception App launcher
REM
REM  This file MUST stay pure ASCII.
REM  cmd.exe parses .bat with the system ANSI codepage (GBK on
REM  Chinese Windows). If the file is saved as UTF-8 with Chinese
REM  text, cmd mis-decodes the bytes: "echo" becomes "cho", lines
REM  split at random places, and you get a wall of
REM  "'xxx' is not recognized as an internal or external command".
REM  chcp 65001 does NOT help because cmd already parsed the file
REM  by the time chcp runs.
REM  All Chinese output is printed by Python (UTF-8) instead.
REM ============================================================

setlocal
cd /d "%~dp0"

REM Switch console to UTF-8 so Python's Chinese output renders correctly.
REM Safe now: this file is pure ASCII, so cmd's own parsing is unaffected.
chcp 65001 >nul 2>&1
set PYTHONIOENCODING=utf-8
set PYTHONUTF8=1

set "PY=C:\Users\<user>\miniconda3\envs\g1\python.exe"
set "PORT=5020"
set "BRIDGE_DIR=%~dp0shi_qian_bridge_dir.txt"

REM ---- MANDATORY: force ollama onto GPU ----
REM Ollama enables Vulkan by default and that KILLS the CUDA backend:
REM   load_backend: failed to load ggml-cuda.dll:   (error message empty)
REM   llama-server process has terminated: exit status 5  ->  HTTP 500
REM With OLLAMA_VULKAN=0 we get "offloaded 33/33 layers to GPU".
REM NEVER let it fall back to CPU: 9B on CPU takes ~200 s per call
REM and drags the whole machine down.
set OLLAMA_VULKAN=0
set OLLAMA_CONTEXT_LENGTH=2048
set OLLAMA_KEEP_ALIVE=10m
set OLLAMA_HOST=127.0.0.1:11434
REM Clear the device filter: CUDA_VISIBLE_DEVICES=0 made llama-server
REM exit 5 during --list-devices. Empty = let it auto-pick.
set CUDA_VISIBLE_DEVICES=

if not exist "%PY%" goto no_python

REM ---- 0) ollama on GPU (optional but needed for LLM/ticket) ----
echo [0/4] checking ollama (GPU only) ...
pushd "%~dp0"
"%PY%" -u helpers\ollama_radio.py
popd
ping -n 3 127.0.0.1 >nul 2>&1

REM ---- 1) sensor bridge 5011 (required) ----
"%PY%" -c "import urllib.request,sys;urllib.request.urlopen('http://127.0.0.1:5011/state',timeout=2);sys.exit(0)" 2>nul
if not errorlevel 1 goto has_sensor
echo [1/4] starting sensor_bridge on 5011 ...
pushd "%~dp0"
"%PY%" -u helpers\start_bridge.py sensor
popd
ping -n 8 127.0.0.1 >nul 2>&1
goto check_vision

:has_sensor
echo [1/4] sensor_bridge already running

:check_vision
REM ---- 2) vision bridge 5013 (optional) ----
"%PY%" -c "import urllib.request,sys;urllib.request.urlopen('http://127.0.0.1:5013/state',timeout=2);sys.exit(0)" 2>nul
if not errorlevel 1 goto has_vision
echo [2/4] starting vision_bridge on 5013 ...
pushd "%~dp0"
"%PY%" -u helpers\start_bridge.py vision
popd
ping -n 6 127.0.0.1 >nul 2>&1
goto check_motion

:has_vision
echo [2/4] vision_bridge already running

:check_motion
REM ---- 3) motion bridge 5012 (optional) ----
"%PY%" -c "import urllib.request,sys;urllib.request.urlopen('http://127.0.0.1:5012/health',timeout=2);sys.exit(0)" 2>nul
if not errorlevel 1 goto has_motion
echo [3/4] motion_bridge not running (optional, only affects wave/bow)

:has_motion
set PYTHONIOENCODING=utf-8
set PYTHONUTF8=1
echo.
echo ---- starting main app (no console window) ----
echo.

REM Start the app DETACHED with no visible console, then return immediately.
REM helpers\run_hidden.py uses CREATE_NO_WINDOW (0x08000000), NOT
REM DETACHED_PROCESS (0x8). DETACHED makes the child allocate its own
REM console, which is why a black box kept flashing on screen and
REM stealing keyboard focus. CREATE_NO_WINDOW gives it a hidden console.
REM run_hidden.py also waits until HTTP is up before returning, so the
REM browser never opens on a blank page.
"%PY%" -u helpers\run_hidden.py reception_app.py --port %PORT%

REM Only open the browser if the launcher reported success.
if errorlevel 1 goto app_failed
start "" "http://127.0.0.1:%PORT%/"
echo.
echo app is running at http://127.0.0.1:%PORT%/
echo log: output\app.log
echo.
echo This window will close by itself. Close the app from the web page.
ping -n 3 127.0.0.1 >nul 2>&1
exit /b 0

:app_failed
echo.
echo [ERROR] app did not start. See output\app.log
pause
exit /b 1

:no_python
echo.
echo [ERROR] python not found:
echo   %PY%
echo.
echo edit this file and change the PY variable.
pause
exit /b 1