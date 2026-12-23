@echo off
chcp 65001 >nul
cd /d D:\Robot_6DOF_AI\04_pi5_deploy

echo ============================================================
echo   DAY CODE DUAL-AI (VISION + VOICE + STM32) LEN RASPBERRY PI 5
echo ============================================================
set "PI_USER=huypham"
set "PI_HOST="

for %%H in (192.168.137.2 192.168.2.12 HuyPham.local) do (
    if not defined PI_HOST (
        ping -n 1 -w 600 %%H >nul 2>&1
        if not errorlevel 1 set "PI_HOST=%%H"
    )
)

if not defined PI_HOST (
    set /p PI_HOST="Khong tu tim thay Pi 5. Nhap IP cua Pi 5 (VD 192.168.137.2): "
)

echo.
echo [1/2] Dang chep goi Robot6DOF_Pi5_Deploy.zip len %PI_USER%@%PI_HOST% ...
echo       (Nhap mat khau Pi 5 lan 1/2)
scp Robot6DOF_Pi5_Deploy.zip %PI_USER%@%PI_HOST%:~/
if errorlevel 1 (
    echo [LOI] Khong chep duoc file len Pi 5!
    pause
    exit /b 1
)

echo.
echo [2/2] Giai nen + Kiem tra Mic USB + Camera + 2 Model AI tren Pi 5 ...
echo       (Nhap mat khau Pi 5 lan 2/2)
ssh %PI_USER%@%PI_HOST% "mkdir -p ~/robot_ai/robot_6dof && mv ~/Robot6DOF_Pi5_Deploy.zip ~/robot_ai/robot_6dof/ && cd ~/robot_ai/robot_6dof && unzip -o Robot6DOF_Pi5_Deploy.zip >/dev/null && echo '=== 1. MICRO USB ===' && arecord -l && echo '=== 2. CAMERA ===' && rpicam-hello --list-cameras && echo '=== 3. BENCHMARK 2 AI ===' && ~/robot_ai/wrist_seg_v2/.venv/bin/python3 pi_self_test.py"

echo.
echo ============================================================
echo   HOAN TAT! Mo Terminal tren Pi 5 va chay App dieu khien (PWA + QR):
echo.
echo     cd ~/robot_ai/robot_6dof
echo     bash Chay_Web_Robot.sh
echo.
echo   Nguoi khac quet ma QR tren man hinh Pi 5, hoac mo:
echo     App dieu khien:  http://%PI_HOST%:8080   (hoac http://HuyPham.local:8080)
echo     Trang in ma QR:  http://%PI_HOST%:8080/qr
echo     Ma PIN Quan tri: 1234 (mac dinh, doi duoc trong tab Quan tri)
echo ============================================================
pause
