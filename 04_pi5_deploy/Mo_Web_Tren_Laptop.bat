@echo off
chcp 65001 >nul
cd /d D:\Robot_6DOF_AI\04_pi5_deploy

set "PY=C:\Users\Admin\Documents\ChatGPT\Project Robot & AI\RTMDet_Wrist_384_Windows_Code\.runtime\venv\Scripts\python.exe"

echo ============================================================
echo   ROBOT 6-DOF DUAL-AI WEB CONTROL STATION (CHAY TREN LAPTOP)
echo   Mo trinh duyet tai: http://127.0.0.1:8080
echo ============================================================
start "" "http://127.0.0.1:8080"
"%PY%" pi_web_app.py --demo --no-stm32 --no-voice --no-speaker --http-port 8080
pause
