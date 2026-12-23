#!/usr/bin/env bash
# ==============================================================================
# Cài đặt & Kiểm tra Loa I2S MAX98357A (4 Ohm 3W) trên Raspberry Pi 5
# Đấu dây chuẩn MAX98357A <-> Raspberry Pi 5 (Header 40-pin):
#   VIN  -> Pin 2  (5V)
#   GND  -> Pin 6  (GND)
#   BCLK -> Pin 12 (GPIO 18)
#   LRC  -> Pin 35 (GPIO 19)
#   DIN  -> Pin 40 (GPIO 21)
#   SD   -> để trống (mặc định bật Mono Left+Right/2) hoặc nối 3.3V/5V
# ==============================================================================
set -euo pipefail

APP_DIR="$(cd "$(dirname "$0")" && pwd)"
CFG="/boot/firmware/config.txt"

echo "================================================================"
echo "  KIỂM TRA & CÀI ĐẶT LOA I2S MAX98357A TRÊN RASPBERRY PI 5"
echo "================================================================"

echo "[1/3] Danh sách card âm thanh hiện tại (aplay -l):"
aplay -l || true
echo ""

if ! grep -qiE "dtoverlay=(max98357a|hifiberry-dac)" "${CFG}"; then
  echo "[2/3] Chưa bật overlay I2S trong ${CFG} -> Đang thêm dtoverlay=max98357a..."
  sudo cp "${CFG}" "${CFG}.bak_speaker"
  {
    echo ""
    echo "# MAX98357A I2S DAC Speaker (Robot 6-DOF)"
    echo "dtparam=i2s=on"
    echo "dtoverlay=max98357a"
  } | sudo tee -a "${CFG}" >/dev/null
  echo "✅ Đã bật dtoverlay=max98357a trong ${CFG}!"
  echo "⚠️  BẮT BUỘC khởi động lại Pi 5 để nhận loa mới:  sudo reboot"
  echo "    Sau khi reboot, chạy lại lệnh:  bash Cai_Va_Test_Loa_MAX98357A.sh"
  exit 0
else
  echo "[2/3] Overlay I2S đã được bật sẵn trong ${CFG}:"
  grep -niE "i2s|max98357|hifiberry" "${CFG}" || true
fi

echo ""
echo "[3/3] Đang test phát câu 'Sẵn sàng' (voice_clips/ready.wav)..."
CLIP="${APP_DIR}/voice_clips/ready.wav"
if [ ! -f "${CLIP}" ]; then
  echo "❌ Không thấy ${CLIP}"
  exit 1
fi

DEV=""
if aplay -l 2>/dev/null | grep -qi "MAX98357"; then
  CARD_ID="$(aplay -l | awk -F'[: ]+' 'tolower($0) ~ /max98357/{print $2; exit}')"
  DEV="plughw:${CARD_ID},0"
elif aplay -l 2>/dev/null | grep -qiE "hifiberry|i2s|dac"; then
  CARD_ID="$(aplay -l | awk -F'[: ]+' 'tolower($0) ~ /hifiberry|i2s|dac/{print $2; exit}')"
  DEV="plughw:${CARD_ID},0"
else
  DEV="default"
fi

echo "-> Thử phát ra thiết bị: ${DEV}"
if aplay -D "${DEV}" "${CLIP}"; then
  echo "✅ LOA MAX98357A HOẠT ĐỘNG TỐT!"
else
  echo "⚠️  Thử dự phòng qua thiết bị 'default'..."
  aplay -D default "${CLIP}" && echo "✅ LOA PHÁT TỐT QUA DEFAULT!"
fi
