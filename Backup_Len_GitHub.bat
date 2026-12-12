@echo off
chcp 65001 >nul
cd /d D:\Robot_6DOF_AI

echo ============================================================
echo   DONG BO & BACKUP FULL PROJECT LEN GITHUB
echo   Repo: https://github.com/phamhuy-robotics-ai/Robot-6DOF-Dual-AI
echo ============================================================

echo [1/4] Dong bo STM32 main.c, PCB Rev P2.1 va Unity 6 Digital Twin...
copy /Y "C:\Users\Admin\Desktop\PS2_Robot_F103\Core\Src\main.c" "D:\Robot_6DOF_AI\03_stm32_firmware\PS2_Robot_F103\Core\Src\main.c" >nul
for %%S in (01_specs 02_eda 03_manufacturing 04_verification huong_dan_cam_day_nhanh) do (
    if exist "C:\Users\Admin\Desktop\Robot_6DOF_RPi5_PCB_V2\%%S" (
        robocopy "C:\Users\Admin\Desktop\Robot_6DOF_RPi5_PCB_V2\%%S" "D:\Robot_6DOF_AI\07_pcb_kicad_v2\%%S" /E /XD __pycache__ .p2-kicad-57f0d_uf /XF *.pyc *.tmp /NFL /NDL /NJH /NJS >nul
    )
)
for %%S in (Assets Packages ProjectSettings bridge docs 04_verification) do (
    if exist "C:\Users\Admin\Desktop\Robot_6DOF_RPi5_Unity_Sim\%%S" (
        robocopy "C:\Users\Admin\Desktop\Robot_6DOF_RPi5_Unity_Sim\%%S" "D:\Robot_6DOF_AI\08_unity_digital_twin\%%S" /E /XD __pycache__ .venv /XF *.pyc *.tmp /NFL /NDL /NJH /NJS >nul
    )
)

echo [2/4] Kiem tra thay doi...
git add -A
git status -s

echo [3/4] Tao commit backup...
set "STAMP=%DATE% %TIME:~0,8%"
git commit -m "Backup project (%STAMP%)"
if errorlevel 1 (
    echo Khong co thay doi moi can commit.
)

echo [4/4] Day len GitHub (origin main)...
git push origin main
if errorlevel 1 (
    echo [LOI] Khong push duoc len GitHub! Kiem tra mang internet.
    pause
    exit /b 1
)

echo.
echo ============================================================
echo   HOAN TAT BACKUP LEN GITHUB THANH CONG!
echo ============================================================
pause
