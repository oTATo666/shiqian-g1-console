@echo off
chcp 65001 >nul
title G1 Reception Mode
call "C:\Users\<user>\miniconda3\Scripts\activate.bat" g1
cd /d D:\DATAWORK\G1

echo ============================================================
echo   G1 校园接待 / 跟随
echo   1  check   只连接看状态（不动）
echo   2  stand   站起来
echo   3  pose    单个动作试水（比心）
echo   4  serve   完整接待流程
echo   5  dry     不接机器人空跑整条流程
echo   6  follow  跟着人走（电脑摄像头，dry-run 不发指令）
echo   7  verify  验证一段动作（限位/角速度/平衡/拼图）
echo   9  poses   动作库清单
echo ============================================================
set /p CHOICE=请选择:

if "%CHOICE%"=="1" python -m pipeline.reception check
if "%CHOICE%"=="2" python -m pipeline.reception stand
if "%CHOICE%"=="3" python -m pipeline.reception pose heart --kp-scale 0.6
if "%CHOICE%"=="4" python -m pipeline.reception serve --school "校园开放日"
if "%CHOICE%"=="5" python -m pipeline.reception --dry-run serve --school "示例大学" --say "你好" --say "帮我比个心" --say "跳个舞" --say "再见"
if "%CHOICE%"=="6" python -m pipeline.reception --dry-run follow --cam 0
if "%CHOICE%"=="7" set /p MOTION=动作文件路径: & python -m pipeline.reception verify "%MOTION%"
if "%CHOICE%"=="9" python -m pipeline.reception poses

echo.
pause
