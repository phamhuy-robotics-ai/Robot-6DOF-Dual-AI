@echo off
REM ============================================================================
REM build_windows.bat — Bien dich Phien ban 2 (thuan C++17) tren Windows (MinGW)
REM ============================================================================
REM Yeu cau: May Windows da cai g++ (MinGW-w64). Neu chua cai, hay chep len Pi 5
REM          va chay `bash build_pi5.sh` (Pi 5 co san g++!).
REM
REM Giai thich cac co bien dich:
REM   -O3        : Toi uu toc do chay
REM   -std=c++17 : Dung chuan C++17
REM   -fopenmp   : Chay da luong tren nhieu nhan CPU
REM   -Iinclude  : Tim file micro_dl.hpp trong thu muc include\
REM ============================================================================

setlocal
cd /d "%~dp0"
if not exist build mkdir build

echo [1/2] Bien dich chuong trinh Train Thi giac (train_wrist_cpp.exe)...
g++ -O3 -std=c++17 -fopenmp -Iinclude src/wrist_seg_cpp.cpp -o build/train_wrist_cpp.exe
if errorlevel 1 exit /b 1

echo [2/2] Bien dich chuong trinh Train Giong noi (train_voice_cpp.exe)...
g++ -O3 -std=c++17 -fopenmp -Iinclude src/voice_cmd_cpp.cpp -o build/train_voice_cpp.exe
if errorlevel 1 exit /b 1

echo.
echo === Chay tu kiem tra (--selftest) de chung minh Forward + Backprop giam Loss ===
build\train_wrist_cpp.exe --selftest
build\train_voice_cpp.exe --selftest
del /q wrist_selftest.wbin voice_selftest.wbin 2>nul

echo.
echo HOAN TAT! Hai file train nam trong thu muc build\
