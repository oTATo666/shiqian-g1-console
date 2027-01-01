@echo off
chcp 65001 >nul
title LiDAR Studio
cd /d "%~dp0"

set PY=C:\Users\<user>\miniconda3\envs\g1\python.exe
if not exist "%PY%" (
  echo.
  echo   [错误] 找不到 Python 解释器: %PY%
  echo   雷达驱动依赖 cyclonedds 和 numpy，必须用 g1 环境。
  echo   请修改本文件里的 PY 变量指向正确路径。
  echo.
  pause
  exit /b 1
)

echo.
echo ============================================================
echo    LiDAR Studio  ·  MID-360 工作站
echo ============================================================
echo    界面会自动在浏览器打开，关闭本窗口即停止服务
echo ============================================================
echo.

start "" /b cmd /c "timeout /t 4 >nul & start http://127.0.0.1:8770/"

"%PY%" -u server.py --port 8770
set RC=%ERRORLEVEL%

echo.
if %RC%==1 (
  echo   HTTP 端口被占用，可能已有一个 LiDAR Studio 在运行。
  echo   直接访问 http://127.0.0.1:8770/ 试试，或先关掉那个窗口。
)
if %RC%==2 (
  echo   UDP 56301 被占用 —— 雷达点云只能推给一个进程。
  echo   请先关掉「时迁主控台」的传感器桥，再启动本程序。
)
if %RC%==0 echo   服务已停止
echo.
pause