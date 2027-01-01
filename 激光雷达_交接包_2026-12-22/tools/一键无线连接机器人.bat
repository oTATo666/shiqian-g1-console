@echo off
setlocal
set "ROOT=%~dp0.."
set "PS1=%~dp0connect_g1_wifi.ps1"
set "CYCLONEDDS_URI=file:///%ROOT:\=/%/config/cyclonedds_wifi.xml"
echo ============================================================
echo   G1 Wireless / Wired Bridge Connect + Read-Only Link Check
echo ============================================================
powershell -NoProfile -ExecutionPolicy Bypass -File "%PS1%"
ping -n 2 127.0.0.1 >nul
pause
endlocal
