# Novara Trần Tiên PRO v3.1 — ES3C28P (ESP32-S3 N16R8)

Hệ thống dẫn đường xe máy màn hình IPS 2.8" (`ILI9341V` + cảm ứng `FT6336G` + loa `ES8311` + Radar chống trộm `IO3` + Đèn `IO2` + LED RGB `IO42`) được xây dựng trên **ESP-IDF 5.5 + LVGL 9**, vượt trội toàn diện so với `esp32_nav` gốc và hoạt động **độc lập không cần thẻ SD hay điện thoại**.

## Điểm nổi bật của bản v3.1.0
1. **Nhúng sẵn 2 bộ bản đồ trực tiếp vào bộ nhớ Flash 16 MB của ESP32-S3 (không cần thẻ nhớ SD, không bao giờ màn đen/trắng):**
   - **Tầng 1 (Thẻ SD):** Tự động ưu tiên gói ảnh tỉnh `/nav_map_<tỉnh>` nếu bạn có cắm thẻ SD.
   - **Tầng 2 (`flashpak` tại `0x710000`, `6.26 MiB` trong Flash nội):** **651 tile bản đồ ảnh HD NavESP** (`z14–z17`) phủ trung tâm **Buôn Ma Thuột / Đắk Lắk** (bao gồm trọn trục **Nguyễn Tất Thành** & Ngã 6, tự động chuyển màu Đêm mượt mà).
   - **Tầng 3 (`mapdata` tại `0x210000`, `4.34 MiB` trong Flash nội):** Bản đồ Vector **Lâm Đồng 20 km** (`192.465` đoạn đường/sông/công viên + `514` địa điểm POI + đồ thị tìm đường `106.028` nút, `Zero-Copy MMAP` + `Spatial Grid 32×32`).
   - **Tầng 4 (`streets.bin` nhúng sẵn):** `1.085` đường phố Đắk Lắk mở rộng + tên đường tiếng Việt đứng thẳng.
   - **Tầng 5 (Dự phòng):** Lưới tọa độ kỹ thuật số + vệt hành trình GPS 160 điểm.
2. **Tính năng Lưu Địa Điểm & Lịch Sử bền vững (16 mục lưu NVS Flash, mất điện không mất dữ liệu):**
   - Lưu ngay vị trí GPS hiện tại bằng nút **`Lưu đây`** (trong **`ĐÍCH`**) hoặc **`Lưu chỗ`** (trên **HUD**), tự động đặt tên theo đường/địa danh gần nhất.
   - Chấm bất kỳ vị trí nào trên bản đồ (**`ĐÍCH -> Chấm -> Lưu điểm`**) hoặc bấm **`Lưu`** trực tiếp từ 514 POI.
   - Tự động lưu lịch sử mọi chuyến đi (không ghi đè điểm người dùng chủ động lưu), tự sao lưu thêm `/sdcard/navora/saved_places.csv` khi có thẻ SD.
   - Đổi nhãn dễ nhớ (**`Nhà`**, **`Bãi xe`**, **`Cơ quan`**, **`Quán`**, **`Xăng`**, **`Lưu`**), xóa nhanh, và hiển thị trực tiếp chấm ghim vàng trên bản đồ.
3. **Chỉ đường Turn-by-Turn độc lập (A* + Auto-Reroute + SIM + Loa ES8311):**
   - Tìm đường xe máy A* trực tiếp trên bo trong vùng Lâm Đồng 20 km, tự tính lại tuyến khi lệch >40 m; dẫn hướng thẳng thông minh khi chấm đích ngoài vùng 20 km.
   - Chuyển nhanh giữa bản đồ **Buôn Ma Thuột HD** và **Lâm Đồng 20 km** trong `MENU -> Cài đặt -> Xem BMT / Xem LĐ`.
   - Tương thích 100% ứng dụng BLE **`NavESP`** & file tuyến `/sdcard/navora/active.csv`.
4. **Phần cứng ES3C28P tối ưu:** Khởi tạo `ILI9341V` chống màn trắng 100%, tự dò GPS 4 chân (`IO44/43/14/21`) có thanh sóng dB, Buồng lái HUD tốc độ + La bàn + Trip/MAX/AVG/ODO, Radar chống trộm `IO3` (5 kiểu còi), Đèn `IO2`, nút `BOOT IO0`, LED RGB `IO42`.

## Bảng phân vùng Flash 16 MB (`partitions.csv`)
| Phân vùng | Địa chỉ | Dung lượng | Nội dung |
|---|---|---|---|
| `nvs` | `0x9000` | `24 KB` | Cài đặt, ODO, **16 Địa điểm đã lưu & Lịch sử** |
| `phy_init` | `0xf000` | `4 KB` | Hiệu chuẩn RF BLE |
| `factory` | `0x10000` | `2 MB` | Firmware Novara Pro v3.1 + `streets.bin` + `route.bin` |
| `mapdata` | `0x210000` | `5 MB` | Bản đồ Vector + đồ thị A* **Lâm Đồng 20 km** (`NVM1`) |
| `flashpak` | `0x710000` | `7 MB` | Bản đồ ảnh HD **Buôn Ma Thuột** (`FPK1` — 9 gói / 651 tile) |

## Nạp firmware 1 file duy nhất (Offset `0x0`)
Tải file **`novara-tran-tien-es3c28p-merged.bin`** từ [Releases](https://github.com/thang96memeff/novara-tran-tien/releases/latest) (đã gộp sẵn cả bootloader, bảng phân vùng, firmware và **cả 2 bản đồ trong Flash nội**):

```bash
esptool --chip esp32s3 --baud 921600 write-flash 0x0 novara-tran-tien-es3c28p-merged.bin
```

- **Chế độ Flash:** `DIO`, **80 MHz**, **16 MB** (ESP32-S3 N16R8).
- Kiểm tra mã toàn vẹn trong `releases/SHA256SUMS.txt`.
