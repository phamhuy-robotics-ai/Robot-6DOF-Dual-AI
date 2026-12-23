@echo off
setlocal
cd /d "%~dp0"

echo ============================================================
echo   Robot 6-DOF Unity 6 Sim - Local Python AI Bridge
echo   Endpoint: http://127.0.0.1:8765
echo ============================================================

where python >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Khong tim thay Python trong PATH. Vui long cai Python 3.10+.
    pause
    exit /b 1
)

python unity_ai_bridge.py --host 127.0.0.1 --port 8765 %*
if errorlevel 1 (
    echo.
    echo [ERROR] Bridge dung voi ma loi %ERRORLEVEL%.
    pause
)
endlocal
