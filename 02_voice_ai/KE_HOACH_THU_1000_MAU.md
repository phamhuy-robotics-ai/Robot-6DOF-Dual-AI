# Kế Hoạch Thu Đủ 1.360 Mẫu Âm Thanh Thật (`VoiceCmdNet` — 13 Nhãn Lệnh)

## Danh sách 27 câu đọc cố định (mỗi lượt đọc 1 vòng = 27 file, 5 lượt = 135 file)

### A. Lệnh hệ thống (3 câu)
1. `Robot phân loại tất cả` → `phan_loai`
2. `Robot dừng lại` → `dung_lai`
3. `Robot về vị trí gốc` → `ve_goc`

### B. Lệnh điều khiển chuyển động trực tiếp 6 khớp (8 câu)
4. `Quay sang trái` → `sang_trai` (Xoay đế J1 sang trái)
5. `Quay sang phải` → `sang_phai` (Xoay đế J1 sang phải)
6. `Nâng tay lên` → `nang_len` (Nâng vai/khuỷu lên)
7. `Hạ tay xuống` → `ha_xuong` (Hạ vai/khuỷu xuống)
8. `Vươn ra trước` → `vuon_ra` (Vươn tay tới trước)
9. `Thu tay lại` → `thu_lai` (Thu tay lùi về)
10. `Mở kẹp ra` → `mo_kep` (Mở ngàm kẹp J6)
11. `Đóng kẹp lại` → `dong_kep` (Đóng ngàm kẹp J6)

### C. Lệnh gắp đúng khối hình + màu (14 câu)
12. `Gắp khối vuông màu đỏ`
13. `Gắp khối vuông màu trắng`
14. `Gắp khối tam giác màu đỏ`
15. `Gắp khối tam giác màu trắng`
16. `Gắp trụ tròn xanh lá`
17. `Gắp trụ tròn màu trắng`
18. `Gắp chữ nhật màu đỏ`
19. `Gắp chữ nhật màu vàng`
20. `Gắp chữ nhật xanh lá`
21. `Gắp chữ nhật xanh dương`
22. `Lấy hình vuông đỏ`
23. `Lấy hình trụ xanh lá`
24. `Lấy khối chữ nhật xanh dương`
25. `Lấy tam giác trắng`

### D. Nói chuyện ngoài lề — mẫu âm tính (2 câu)
26. `Một hai ba bốn năm sáu` *(nhiễu nói chuyện)*
27. `Hôm nay thử nghiệm cánh tay máy` *(nhiễu nói chuyện)*

---

## Chi tiết 9 folder trong App Thu Âm (Tổng = 1.360 file `.wav`)

1. `data/luot_1_ban_gan/` (**160 file**): Bạn — Gần 30cm, phòng yên (`25` nhiễu + `135` lệnh)
2. `data/luot_2_ban_xa_on/` (**170 file**): Bạn — Xa 50–60cm, bật quạt/servo (`35` nhiễu + `135` lệnh)
3. `data/luot_3_ban_nhanh/` (**160 file**): Bạn — Nói nhanh, tự nhiên (`25` nhiễu + `135` lệnh)
4. `data/luot_4_nu_1/` (**155 file**): Bạn Nữ 1 (`20` nhiễu nói chuyện + `135` lệnh)
5. `data/luot_5_nu_2/` (**135 file**): Bạn Nữ 2 (`135` lệnh)
6. `data/luot_6_nu_3/` (**135 file**): Bạn Nữ 3 (`135` lệnh)
7. `data/luot_7_nam_1/` (**155 file**): Bạn Nam 1 (`20` nhiễu nói chuyện + `135` lệnh)
8. `data/luot_8_nam_2/` (**135 file**): Bạn Nam 2 (`135` lệnh)
9. `data/luot_9_nam_3/` (**155 file**): Bạn Nam 3 (`20` nhiễu phòng đông + `135` lệnh)

---

## Tổng kết
- **Số người:** 7 người (Bạn + 3 Nữ + 3 Nam)
- **File câu lệnh:** `9 folder × 135 = 1.215 file` (mỗi lệnh điều khiển có đúng **45 mẫu giọng thật** từ 7 người nói!)
- **File tiếng ồn / nói ngoài lề:** `145` file nền + `90` file nói chuyện = **235 mẫu âm tính**
- **Tổng cộng:** **`1.360 file .wav`** (~87 MB)
