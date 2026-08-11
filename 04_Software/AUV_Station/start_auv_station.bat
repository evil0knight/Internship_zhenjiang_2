@echo off
setlocal

cd /d "%~dp0"

set "AUV_PYTHON=C:\Users\17443\AppData\Local\Programs\Python\Python313\python.exe"
if not exist "%AUV_PYTHON%" set "AUV_PYTHON=python"

"%AUV_PYTHON%" "auv_station_gui.py" %*
if errorlevel 1 (
    echo.
    echo AUV Station failed to start. See the error above.
    pause
)

endlocal
