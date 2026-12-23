#!/usr/bin/env bash
# ==============================================================================
# Robot 6-DOF Dual-AI (Pi 5) — Turnkey Auto-Start & Safe Offline Hotspot Setup
#   1) systemd robot6dof.service: Cắm điện Pi 5 tự chạy Web Station sau ~12 giây
#   2) Safe Wi-Fi Hotspot Fallback: Chờ 25s lúc khởi động; NẾU không có Wi-Fi quen
#      (ví dụ mang lên phòng bảo vệ ĐATN) mới tự phát Wi-Fi "Robot_6DOF_AI"
#      (MK: 12345678, IP: http://10.42.0.1:8080). Ở nhà có Wi-Fi thì KHÔNG đụng!
# ==============================================================================
set -euo pipefail

APP_DIR="$(cd "$(dirname "$0")" && pwd)"
TARGET_USER="${SUDO_USER:-$USER}"
TARGET_HOME="$(eval echo "~${TARGET_USER}")"
PYTHON_BIN="${TARGET_HOME}/robot_ai/wrist_seg_v2/.venv/bin/python3"
SERVICE_FILE="/etc/systemd/system/robot6dof.service"
FALLBACK_SCRIPT="/usr/local/bin/robot6dof_wifi_fallback.sh"
FALLBACK_SERVICE="/etc/systemd/system/robot6dof-hotspot-fallback.service"
AP_CON_NAME="Robot6DOF-AP"
AP_SSID="Robot_6DOF_AI"
AP_PASS="12345678"

install_autostart() {
  echo "[1/2] Đang cài đặt systemd Auto-Start (${SERVICE_FILE})..."
  sudo tee "${SERVICE_FILE}" >/dev/null <<EOF
[Unit]
Description=Robot 6-DOF Dual-AI Web Control Station (Pi 5)
After=network-online.target sound.target
Wants=network-online.target

[Service]
Type=simple
User=${TARGET_USER}
WorkingDirectory=${APP_DIR}
SupplementaryGroups=video audio gpio dialout i2c plugdev
Environment=PYTHONUNBUFFERED=1
ExecStart=${PYTHON_BIN} ${APP_DIR}/pi_web_app.py --port /dev/ttyAMA0 --speed 3 --http-port 8080
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

  sudo systemctl daemon-reload
  sudo systemctl enable robot6dof.service
  sudo systemctl restart robot6dof.service
  echo "✅ Đã bật tự khởi động robot6dof.service! (Cắm điện Pi 5 là tự chạy cổng 8080)"
}

install_hotspot_fallback() {
  echo "[2/2] Đang cài đặt chế độ Hotspot dự phòng an toàn khi đi bảo vệ ĐATN..."
  sudo tee "${FALLBACK_SCRIPT}" >/dev/null <<EOF
#!/usr/bin/env bash
# Chờ 25 giây để Pi 5 ưu tiên kết nối Wi-Fi quen thuộc trước
sleep 25
if ! command -v nmcli >/dev/null 2>&1; then
  exit 0
fi

# Kiểm tra wlan0 đã có kết nối Wi-Fi hay chưa
WLAN_STATE="\$(nmcli -t -f DEVICE,STATE dev status | awk -F: '\$1=="wlan0"{print \$2}')"
if [ "\${WLAN_STATE}" = "connected" ]; then
  echo "[Robot6DOF] wlan0 đã kết nối Wi-Fi bình thường -> giữ nguyên, không bật Hotspot."
  exit 0
fi

echo "[Robot6DOF] Không tìm thấy Wi-Fi quen sau 25s -> Tự bật Hotspot '${AP_SSID}' (10.42.0.1:8080)..."
if ! nmcli -t -f NAME connection show | grep -Fxq "${AP_CON_NAME}"; then
  nmcli connection add type wifi ifname wlan0 con-name "${AP_CON_NAME}" autoconnect no ssid "${AP_SSID}"
  nmcli connection modify "${AP_CON_NAME}" 802-11-wireless.mode ap 802-11-wireless.band bg ipv4.method shared
  nmcli connection modify "${AP_CON_NAME}" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "${AP_PASS}"
fi
nmcli connection up "${AP_CON_NAME}" || true
EOF

  sudo chmod +x "${FALLBACK_SCRIPT}"

  sudo tee "${FALLBACK_SERVICE}" >/dev/null <<EOF
[Unit]
Description=Robot 6-DOF Safe Offline Wi-Fi Hotspot Fallback
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=${FALLBACK_SCRIPT}
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF

  sudo systemctl daemon-reload
  sudo systemctl enable robot6dof-hotspot-fallback.service
  echo "✅ Đã cài Hotspot dự phòng!"
  echo "   -> Ở nhà có Wi-Fi: Pi vẫn vào Wi-Fi nhà bình thường."
  echo "   -> Mang lên hội đồng ĐATN (không có Wi-Fi): Sau 25s tự phát Wi-Fi '${AP_SSID}' (MK: ${AP_PASS}) -> mở http://10.42.0.1:8080"
}

remove_all() {
  echo "Đang gỡ Auto-Start & Hotspot dự phòng (về lại chạy thủ công bash Chay_Web_Robot.sh)..."
  sudo systemctl disable --now robot6dof.service 2>/dev/null || true
  sudo systemctl disable --now robot6dof-hotspot-fallback.service 2>/dev/null || true
  sudo rm -f "${SERVICE_FILE}" "${FALLBACK_SERVICE}" "${FALLBACK_SCRIPT}"
  if command -v nmcli >/dev/null 2>&1; then
    sudo nmcli connection down "${AP_CON_NAME}" 2>/dev/null || true
  fi
  sudo systemctl daemon-reload
  echo "✅ Đã gỡ sạch dịch vụ chạy nền."
}

show_status() {
  echo "==================== TRẠNG THÁI ROBOT 6-DOF ===================="
  echo "1) Dịch vụ Web Robot (robot6dof.service):"
  systemctl is-active robot6dof.service || true
  echo "2) Hotspot dự phòng khi mất Wi-Fi (robot6dof-hotspot-fallback.service):"
  systemctl is-enabled robot6dof-hotspot-fallback.service 2>/dev/null || echo "chưa bật"
  echo "3) Địa chỉ IP hiện tại:"
  hostname -I || true
  echo "================================================================"
}

MODE="${1:-menu}"
case "${MODE}" in
  --install-autostart)
    install_autostart
    ;;
  --install-hotspot-fallback)
    install_hotspot_fallback
    ;;
  --install-all)
    install_autostart
    install_hotspot_fallback
    show_status
    ;;
  --remove)
    remove_all
    ;;
  --status)
    show_status
    ;;
  *)
    echo "================================================================"
    echo "  CÀI ĐẶT TỰ CHẠY & HOTSPOT DỰ PHÒNG CHO BẢO VỆ ĐATN (PI 5)"
    echo "================================================================"
    echo "  1) Bật Tự khởi động Web Robot khi cắm điện (khuyên dùng)"
    echo "  2) Bật thêm Hotspot dự phòng '${AP_SSID}' khi mang đi hội đồng"
    echo "  3) Cài trọn bộ cả (1) + (2) — Chuẩn đi bảo vệ ĐATN 100%"
    echo "  4) Xem trạng thái & địa chỉ IP hiện tại"
    echo "  5) Gỡ bỏ chạy nền (quay về chạy lệnh bash Chay_Web_Robot.sh)"
    echo "================================================================"
    read -rp "Chọn [1-5]: " ans
    case "${ans}" in
      1) install_autostart ;;
      2) install_hotspot_fallback ;;
      3) install_autostart; install_hotspot_fallback; show_status ;;
      4) show_status ;;
      5) remove_all ;;
      *) echo "Đã thoát." ;;
    esac
    ;;
esac
