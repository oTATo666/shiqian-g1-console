@echo off
chcp 65001 >nul
title 停止 LiDAR Studio

echo.
echo   正在查找 LiDAR Studio 进程...
echo.

powershell -NoProfile -Command ^
  "$ps = Get-CimInstance Win32_Process -Filter \"Name='python.exe'\" | Where-Object { $_.CommandLine -like '*server.py*' }; ^
   if (-not $ps) { Write-Host '   没有找到运行中的实例。' -ForegroundColor Yellow } ^
   else { $ps | ForEach-Object { Write-Host ('   停止 PID ' + $_.ProcessId) -ForegroundColor Cyan; Stop-Process -Id $_.ProcessId -Force -Confirm:$false } }"

echo.
echo   已停止。雷达会在进程退出时自动转待机。
echo.
pause