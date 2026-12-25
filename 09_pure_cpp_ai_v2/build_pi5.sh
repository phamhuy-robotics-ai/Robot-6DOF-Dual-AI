#!/usr/bin/env bash
# ==============================================================================
# build_pi5.sh — Script bien dich Phien ban 2 (thuan C++17) tren Raspberry Pi 5
# ==============================================================================
# Giai thich cac co bien dich g++ dung ben duoi:
#   -O3               : Toi uu toc do chay cao nhat
#   -std=c++17        : Dung chuan ngon ngu C++17
#   -fopenmp          : Chay da luong tren ca 4 nhan CPU cua Raspberry Pi 5
#   -march=native     : Tan dung tap lenh SIMD NEON cua chip ARM tren Pi 5
#   -ffast-math       : Tang toc phep tinh so thuc float32
#   -Iinclude         : Tim file thu vien micro_dl.hpp trong thu muc include/
#   -shared -fPIC     : Tao file thu vien dong (.so) de Python goi bang ctypes
#   -DBUILD_SHARED_LIB: Tat ham main() khi bien dich file thu vien .so
# ==============================================================================

set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build

FLAGS="-O3 -std=c++17 -fopenmp -march=native -ffast-math -Iinclude"

echo "[1/4] Bien dich thu vien Thi giac (libwrist_seg_cpp.so) cho Pi 5..."
g++ $FLAGS -shared -fPIC -DBUILD_SHARED_LIB src/wrist_seg_cpp.cpp -o build/libwrist_seg_cpp.so

echo "[2/4] Bien dich thu vien Giong noi (libvoice_cmd_cpp.so) cho Pi 5..."
g++ $FLAGS -shared -fPIC -DBUILD_SHARED_LIB src/voice_cmd_cpp.cpp -o build/libvoice_cmd_cpp.so

echo "[3/4] Bien dich chuong trinh Train Thi giac (train_wrist_cpp)..."
g++ $FLAGS src/wrist_seg_cpp.cpp -o build/train_wrist_cpp

echo "[4/4] Bien dich chuong trinh Train Giong noi (train_voice_cpp)..."
g++ $FLAGS src/voice_cmd_cpp.cpp -o build/train_voice_cpp

# Tu dong chep 2 file .so ra thu muc chay Web tren Pi 5
if [ -d "../04_pi5_deploy" ]; then
    cp -f build/libwrist_seg_cpp.so build/libvoice_cmd_cpp.so ../04_pi5_deploy/
    echo "[COPY] Da chep 2 file .so -> ../04_pi5_deploy/"
elif [ -f "../pi_web_app.py" ]; then
    cp -f build/libwrist_seg_cpp.so build/libvoice_cmd_cpp.so ../
    echo "[COPY] Da chep 2 file .so -> ../ (thu muc chay Robot Pi 5)"
fi

echo ""
echo "=== Chay tu kiem tra (--selftest) de chung minh Forward + Backprop + Adam giam Loss ==="
OMP_NUM_THREADS=4 ./build/train_wrist_cpp --selftest
OMP_NUM_THREADS=4 ./build/train_voice_cpp --selftest
rm -f wrist_selftest.wbin voice_selftest.wbin

echo ""
echo "HOAN TAT! Cac file da tao trong thu muc build/:"
ls -lh build/
