@echo off
title G1 Gamepad Console
cd /d "%~dp0"

set PY=C:\Users\<user>\miniconda3\envs\g1\python.exe
set PORT=8090

echo ============================================================
echo   G1 Gamepad Console
echo ============================================================
echo.
echo  Before starting:
echo   1. Connect robot by ethernet, robot powered on
echo   2. Start Shiqian console + sensor bridge (camera/lidar via port 5011)
echo.
echo  Browser opens automatically. If not, open manually:
echo       http://127.0.0.1:%PORT%/
echo.
echo  Default: LOCKED. Click "Unlock Control" before moving.
echo  Closing this window = exit (auto StopMove, never Damp).
echo ============================================================
echo.

start "" http://127.0.0.1:%PORT%/

"%PY%" game_server.py --port %PORT%

echo.
echo Server exited. Press any key to close...
pause >nul
