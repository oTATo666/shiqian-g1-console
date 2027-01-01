@echo off
title G1 BVH Retarget Pipeline
call "C:\Users\<user>\miniconda3\Scripts\activate.bat" g1
cd /d D:\DATAWORK\G1
python -m pipeline.gui
if errorlevel 1 (
    echo.
    echo [ERROR] GUI exited with an error. See message above.
    pause
)
