# Novara Trần Tiên PRO v3.0 (ES3C28P — ESP32-S3 N16R8)

Firmware dẫn đường bản đồ xoay mượt, tìm đường offline **A\* Turn-by-Turn trực tiếp không cần điện thoại**, buồng lái HUD xe máy, loa chỉ đường `ES8311` và chống trộm Radar `LD2401C/2410C` cho bo mạch **ES3C28P 2.8" IPS (ESP32-S3 N16R8)**.

## Điểm vượt trội hoàn toàn so với `esp32_nav` (NavESP)

| Tính năng | NavESP gốc | **Novara Trần Tiên PRO v3.0** |
|---|---|---|
| **Hiển thị bản đồ không cần thẻ SD** | Màn trống (đen/xám) nếu chưa chép `/nav_map_*` | **Engine bản đồ 4 tầng tự động trên Core 1 (xoay mượt 30 FPS):**<br>1. Gói tile ảnh `/nav_map_<tỉnh>` trên thẻ SD (nếu có)<br>2. **Bản đồ Vector Offline Lâm Đồng 20 km nhúng sẵn trong Flash** (`192.465` đoạn sông hồ/công viên/quốc lộ/đường phố + `514` POI, đọc zero-copy `esp_partition_mmap` tốn `0 KB` PSRAM)<br>3. **Mạng lưới `1.085` đường phố nhúng sẵn `streets.bin`** (Buôn Ma Thuột / Đắk Lắk)<br>4. Lưới tọa độ kỹ thuật số + **Vệt hành trình GPS (160 điểm)** |
| **Tìm đường & Chỉ dẫn rẽ (Turn-by-Turn)** | Bắt buộc dùng app iPhone qua BLE | **Tìm đường xe máy A\* Offline trực tiếp trên màn hình cảm ứng (106.028 nút giao thông):**<br>- Bấm nút **`ĐÍCH`** chọn trong **514 địa điểm POI** (lọc 7 nhóm: Khu dân cư / Xăng dầu / Y tế / Ăn uống / Du lịch / Trường học / Khác, tự xếp từ gần → xa)<br>- Hoặc bật **`Chấm bản đồ`** kéo tâm ngắm `+` tới bất kỳ chỗ nào rồi bấm **`Chỉ đường`**<br>- **Tự động tính lại tuyến (Auto-Reroute)** khi đi lệch > 40 m!<br>- Nút **`Thử SIM`** chạy giả lập 10 Hz dọc CHÍNH tuyến vừa tìm<br>- **Vẫn tương thích 100% BLE `NavESP`** để nhận tuyến ở mọi tỉnh khác! |
| **Loa chỉ đường & Báo tốc độ (`ES8311`)** | Không có loa | Phát **Ting-Tong** trước chỗ rẽ (<120m), **Bíp đôi** rẽ ngay (<25m), báo **Lệch tuyến**, chúc mừng **Đến nơi**, và **Cảnh báo vượt tốc độ** (`Tắt / 40 / 50 / 60 / 70 / 80 km/h`). Tự ngắt amp `IO1` chống ù |
| **Buồng lái HUD & Trip Computer** | Không có | Chạm ô tốc độ (hoặc bấm nút `BOOT IO0`) mở **HUD tốc độ lớn 0–120 km/h đổi màu**, la bàn 8 hướng, giờ VN, độ cao, Trip / Max / TB / tổng ODO lưu NVS |
| **Chống trộm Radar (`IO3`) + 5 kiểu còi** | Không có | Cảm biến Radar `LD2401C/2410C` + khóa 1 chạm + **5 kiểu còi**, **3 mức âm lượng**, **4 thời lượng** (`5s / 15s / 30s / 60s`) lưu NVS |
| **Tự dò & Kiểm tra GPS 4 chân** | 1 cổng cố định | Tự dò `RX-only` an toàn 4 chân (`IO44/IO14/IO43/IO21`) × 5 baud (UBX + NMEA + BeiDou `$BD`), Tab kiểm tra GPS có **thanh cường độ sóng SNR (dB)** |
| **Ghim điểm & Ngoại vi ES3C28P** | Không có | Ghim 3 điểm (`Nhà`, `Bãi xe`, `Điểm 3`) lưu NVS (tự tính đường A\* nếu trong vùng), **Đèn `IO2`** (chạm hoặc giữ nút `BOOT` 1.5s), **LED RGB `IO42`**, **Tự động Đêm 18h–5h30** |

## Bảng phân vùng Flash 16 MB (`partitions.csv`)

| Phân vùng | Offset | Kích thước | Nội dung |
|---|---|---|---|
| `bootloader` | `0x0` | 32 KB | Bootloader ESP-IDF 5.5 (`DIO / 80 MHz / 16 MB`) |
| `partition-table` | `0x8000` | 4 KB | Bảng phân vùng |
| `nvs` / `phy_init` | `0x9000` | 28 KB | Cài đặt, ODO, 3 điểm ghim, cấu hình còi |
| `factory` | `0x10000` | 2 MB | Firmware **Novara Trần Tiên PRO v3.0** |
| `mapdata` | `0x210000` | 5 MB | Bản đồ Vector & Đồ thị A\* **Lâm Đồng 20 km (`lam-dong-20km.nvm`)** |

## Nạp file firmware hợp nhất (`merged`)

File hợp nhất **`releases/novara-tran-tien-es3c28p-merged.bin`** đã gộp đủ cả 4 phần (`bootloader` + `partitions` + `firmware` + **`bản đồ vector Lâm Đồng 20 km`**), chỉ cần nạp 1 lần tại địa chỉ **`0x0`**:

```bash
esptool.py --chip esp32s3 -p <COM_PORT> -b 921600 write_flash 0x0 releases/novara-tran-tien-es3c28p-merged.bin
```

*(Hoặc nạp qua trình duyệt bằng ESP Web Tool tại offset **`0x0`**, Flash Mode **`DIO`**, **`16 MB`**).*
*(Ngoài Lâm Đồng & Buôn Ma Thuột đã tích hợp sẵn, muốn hiển thị ảnh bản đồ tỉnh khác chỉ cần tải `/nav_map_<tỉnh>` từ https://esp32nav.thomas-vu.net/ban-do.html chép vào gốc thẻ nhớ microSD FAT32).*
