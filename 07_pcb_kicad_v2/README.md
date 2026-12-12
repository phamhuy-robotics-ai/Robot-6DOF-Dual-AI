# Carrier robot servo 6DOF Raspberry Pi 5 · Rev P2.1

**Hồ sơ để Hòa review. Chưa phát hành gia công hoặc lắp dây nguồn.**

Rev P2.1 có một cọc xanh KF301 5,08 mm trên carrier, tại J_AUX_IN1. E-stop ngắt +5 V ngoài bo trước XT60-F, theo cấu hình DC và bảo vệ đầu nguồn Huy sẽ duyệt. Loa 4 Ω / 3 W nối trực tiếp VO+/VO− trên module MAX98357A. XH 2/3/4/6P dùng bước 2,50 mm. Header servo 2,54 mm vẫn có thể cắm sai kênh hoặc đảo cực. Thân linh kiện lắp Top, chân hàn THT nhô mặt đáy.

| Hồ sơ đang dùng | Tệp |
|---|---|
| Thiết kế và duyệt dây | [Đặc tả P2.1](01_specs/rev_p2_minimal_spec.md) · [Nguồn mua và hình học](01_specs/procurement_sources.md) |
| KiCad 10.0.8 | [Project](02_eda/Robot_6DOF_RPi5_V2.kicad_pro) · [Schematic](02_eda/Robot_6DOF_RPi5_V2.kicad_sch) · [PCB](02_eda/Robot_6DOF_RPi5_V2.kicad_pcb) |
| BOM và CAM | [BOM](03_manufacturing/BOM.csv) · [ZIP Gerber + drill](03_manufacturing/Robot_6DOF_RPi5_V2_gerbers.zip) · [Ghi chú chế tạo và kiểm ảnh](03_manufacturing/MANUFACTURING_NOTES.md) |
| Bố trí | [SVG](03_manufacturing/board_layout_preview.svg) · [Top isometric](03_manufacturing/board_3d_top_iso.png) · [Top](03_manufacturing/board_3d_top.png) · [Bottom isometric](03_manufacturing/board_3d_bottom_iso.png) |
| Kiểm chứng | [Báo cáo tự động](04_verification/automated_erc_drc_report.md) · [Kiểm parity độc lập](04_verification/independent_parity.json) · [Checklist đề xuất sau duyệt](04_verification/bringup_checklist_v2.md) |

Các hướng dẫn hình ảnh `board_v2_*`, `board_3d_interactive_guide.html`, `board_3d_jp_pwr_sel_guide.png` và `independent_qa_review_v2.md` có sẵn thuộc Rev P2 cũ. Khi soát P2.1 chỉ dùng tài liệu và ảnh được liên kết trong bảng trên. Sơ đồ E-stop và BTL trong hướng dẫn P2 cũ không áp dụng cho P2.1.
