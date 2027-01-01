@echo off
REM ============================================================
REM  LidarNav launcher (independent desktop app)
REM
REM  This file MUST stay pure ASCII. cmd.exe parses .bat using the
REM  system ANSI codepage (GBK on Chinese Windows); UTF-8 Chinese
REM  text here breaks parsing ("'xxx' is not recognized...").
REM  All Chinese output is printed by Python (UTF-8) instead.
REM ============================================================

setlocal
cd /d "%~dp0"

chcp 65001 >nul 2>&1
set PYTHONIOENCODING=utf-8
set PYTHONUTF8=1

set "PY=%~dp0..\..\bridge_env\python.exe"
if exist "%PY%" goto has_py
set "PY=C:\Users\<user>\miniconda3\envs\g1\python.exe"
REM ---- fallback: if the hard-coded env is absent, use python on PATH ----
if exist "%PY%" goto has_py
for /f "delims=" %%I in ('where python 2^>nul') do if not defined PY_FOUND set "PY_FOUND=%%I"
if defined PY_FOUND set "PY=%PY_FOUND%"
:has_py
if not exist "%PY%" (
  echo.
  echo [ERROR] Python not found: %PY%
  echo LidarNav needs the g1 env with PySide6 / pyqtgraph / numpy / opencv.
  echo Edit the PY variable in this file.
  echo.
  pause
  exit /b 1
)

echo.
echo ============================================================
echo    LidarNav - G1 lidar autonomous navigation (desktop app)
echo ============================================================
echo    1. Click "Load Sim" in the toolbar to try offline first
echo    2. Real robot: set NIC to 192.168.123.x then "Connect Robot"
echo    3. In the 2D map: left-click = goal, left-drag = draw route
echo    4. Stop / pause / close only sends StopMove (never Damp)
echo ============================================================
echo.

"%PY%" -u main.py %*
set RC=%ERRORLEVEL%
echo.
if not "%RC%"=="0" (
  echo [ERROR] LidarNav exited with code %RC%
  pause
)
