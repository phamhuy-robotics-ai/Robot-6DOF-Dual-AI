# Kiểm chứng tự động · Rev P2.1

**REVIEW ONLY — chưa phát hành gia công.**

- KiCad CLI 10.0.8, xác minh bằng --version.
- ERC native **0 lỗi / 0 cảnh báo**, dùng --exit-code-violations.
- DRC native với --schematic-parity **0 violation / 0 unconnected / 0 parity**.
- Loại DRC {}. Báo cáo native giữ nguyên đầu ra.
- Độc lập: XML netlist native ↔ PCB lưu trên đĩa bằng pcbnew, kiểm tất cả chân và nhóm net cố định theo brief. Xem [tệp kiểm chứng độc lập](independent_parity.json).

## Các kiểm tra mặc định KiCad 10.0.8 không chạy

Các mức độ quy tắc của P2 được giữ nguyên. Các check ignore trùng với mặc định KiCad 10.0.8 quan sát được, không thêm exclusion hay tắt quy tắc.

- ERC: global label xuất hiện một lần và giao bốn nhánh không áp dụng cho schematic dùng local label/wire ngắn. Kiểm SPICE mặc định bỏ qua vì hồ sơ không dùng mô hình mô phỏng điện. Kiểm bộ lọc footprint mặc định bỏ qua vì symbol gán trực tiếp thư viện CarrierV2.
- DRC: thiếu courtyard mặc định bỏ qua, nhưng mọi footprint có courtyard và kiểm giao nhau vẫn chạy. Check track endpoint không ở tâm via mặc định bỏ qua, còn connectivity và clearance của via vẫn chạy. Không có tuning profile để kiểm. Footprint filter và loại linh kiện so với pad bỏ qua mặc định, board vẫn được đối soát theo ref, pad, net và mặt lắp.
- Mã check DRC: missing_courtyard, track_not_centered_on_via, tuning_profile_track_geometries, footprint_filters_mismatch, footprint_type_mismatch.

## Định lượng bộ xuất

- Đối chiếu 152 chân netlist với khai báo. Sai khác [].
- 48 footprint mặt Top, 797 segment, 26 via.
- Khoan NPTH theo đường kính mm {3.2: 4, 2.7: 1, 2.5: 4}.
- Via theo net nguồn/hồi, gồm cả nhánh probe và decoupling {'5V_MAIN_IN': 0, 'V_SERVO': 1, 'PGND': 0, '5V_AUX': 1, 'GND_LOGIC': 1, 'GND_AUDIO': 1, 'AMP_5V': 0, 'LED_5V': 0}. Hai bus chính có đường liên tục riêng, không đổi lớp qua via.
- Giao courtyard / envelope hình chữ nhật [].
- 48 lượt gắn model, 28 tệp khác nhau. Model thiếu [].
- BOM cộng Qty {'PCB feature': 5, 'Soldered': 36, 'Plug-in module': 3, 'Test pad': 4, 'Soldered socket': 8, 'Plug-in fuse': 1, 'Shunt': 2, 'Mechanical': 20, 'Off-board': 10, 'Module-side hardware': 9}.
- Render PNG thực xuất [('board_3d_top_iso.png', 1920, 1200, 'RGBA'), ('board_3d_top.png', 1920, 1200, 'RGBA'), ('board_3d_bottom_iso.png', 1920, 1200, 'RGBA')].
- Kích thước raytrace native trước cắt viền [('board_3d_top_iso.png', 1960, 1232), ('board_3d_top.png', 1960, 1232), ('board_3d_bottom_iso.png', 1960, 1232)]. Cắt giữa 1920 × 1200, không resample.
- Đối chiếu bản vẽ Eagle hãng 32 điểm. Sai khác [].
- Đối chiếu CAM của lần xuất này {'gerber_layers': 7, 'drills': {'PTH': 168, 'NPTH': 9}, 'zip_members': 9, 'drill_coordinates': 'matched'}.

Đọc kiểm tra hình ảnh ở MANUFACTURING_NOTES.md.
Đọc soát điện và điều kiện phát hành ở rev_p2_minimal_spec.md.
