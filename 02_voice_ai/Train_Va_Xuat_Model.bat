@echo off
chcp 65001 >nul
cd /d D:\Robot_6DOF_AI\02_voice_ai

set "PY=C:\Users\Admin\Documents\ChatGPT\Project Robot & AI\RTMDet_Wrist_384_Windows_Code\.runtime\venv\Scripts\python.exe"

echo ============================================================
echo   BUOC 1/2: TRAIN MODEL VOICECMDNET v1 (13 LENH - 1360 MAU)
echo ============================================================
"%PY%" train.py --data-dirs data --work-dir runs\v1 --epochs 80 --batch-size 32
if errorlevel 1 (
    echo.
    echo [LOI] Qua trinh train bi dung! Hay xem thong bao phia tren.
    pause
    exit /b 1
)

echo.
echo ============================================================
echo   BUOC 2/2: XUAT MODEL SANG ONNX CHO RASPBERRY PI 5
echo ============================================================
"%PY%" export_onnx.py --checkpoint runs\v1\best.pt --output runs\v1\voice_cmd_v1.onnx
if errorlevel 1 (
    echo.
    echo [LOI] Khong xuat duoc file ONNX!
    pause
    exit /b 1
)

echo.
echo ============================================================
echo   HOAN TAT! File model da luu tai:
echo     - D:\Robot_6DOF_AI\02_voice_ai\runs\v1\voice_cmd_v1.onnx
echo     - D:\Robot_6DOF_AI\02_voice_ai\runs\v1\voice_cmd_v1.json
echo     - D:\Robot_6DOF_AI\02_voice_ai\runs\v1\metrics.json
echo ============================================================
pause
