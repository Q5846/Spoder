@echo off
rem 双击启动 OpenMV 图传监视器
cd /d "%~dp0"
py -3 vision_monitor.py
if errorlevel 1 (
    echo.
    echo Failed to start. Try manually:
    echo     C:\Python314\python.exe vision_monitor.py
    echo.
    pause
)
