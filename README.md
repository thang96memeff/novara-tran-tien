# Novara Trần Tiên PRO v2.0 (ES3C28P — ESP32-S3 N16R8)

Firmware dẫn đường, đồng hồ tốc độ HUD và bảo vệ chống trộm xe máy chuyên nghiệp xây dựng trên nền **[quangvd917/esp32_nav](https://github.com/quangvd917/esp32_nav)** (ESP-IDF 5.5 + LVGL 9), được viết lại cẩn thận cho bo mạch **ES3C28P 2.8" IPS (ILI9341V + FT6336G + ES8311 + MicroSD SDIO + WS2812)** và nâng cấp vượt trội hơn NavESP ở mọi mặt.

## Điểm vượt trội so với `esp32_nav` (NavESP)

| Tính năng | NavESP gốc | **Novara Trần Tiên PRO v2.0** |
|---|---|---|
| Màn hình `ES3C28P` ILI9341V | Cần tự sửa driver | **Chuỗi khởi tạo ILI9341V chuẩn ES3C28P (SWRESET 150ms, Power/VCOM/Gamma/INVON trước SLPOUT, xóa GRAM tối trước khi bật đèn nền — tuyệt đối không màn trắng)** |
| Khi chưa cắm thẻ SD / ngoài vùng | Nền xám trống | **Vẽ lưới tọa độ kỹ thuật số (Tactical Grid) xoay mượt theo hướng xe + dùng đủ mọi tính năng HUD/GPS/Radar/Đèn/Ghim điểm** |
| Chế độ màn hình | 1 màn hình bản đồ | **3 chế độ chuyên nghiệp** chuyển nhanh bằng chạm hoặc bấm nút vật lý **`BOOT (IO0)`**: **Bản đồ Pro** ↔ **Buồng lái HUD tốc độ lớn** ↔ **Trung tâm Điều khiển 4 Tab** |
| Buồng lái HUD & Trip Computer | Không có | **Vòng cung tốc độ 0–120 km/h đổi màu, số lớn, la bàn 8 hướng, giờ VN, độ cao, Trip km / Max / AVG / Tổng ODO lưu NVS** |
| Loa chỉ đường & Báo tốc độ | Không có loa | **Tích hợp Codec ES8311 + I2S0 + FM8002E (tự ngắt chống ù):** phát tiếng **Ting-Tong** trước chỗ rẽ (<120m), bíp đôi rẽ ngay (<25m), báo **Lệch tuyến**, chúc mừng **Đến nơi**, và **Cảnh báo vượt tốc độ** (`Tắt / 40 / 50 / 60 / 70 / 80 km/h`) |
| Chống trộm Radar + 5 kiểu còi | Không có | **Radar LD2401C/LD2410C (`IO3`)** chống nhiễu + khóa chống trộm 1 chạm + **5 kiểu còi** (*Còi hú / Cảnh sát / Bíp nhanh / Chuông xe / Khẩn cấp*), **3 mức âm lượng**, **4 thời lượng** (`5s / 15s / 30s / 60s`) lưu NVS |
| Tự dò & Kiểm tra GPS | 1 cổng cố định | **Tự dò `RX-only` an toàn 4 chân (`IO44/IO14/IO43/IO21`) × 5 baud** (UBX + NMEA + BeiDou `$BD`), **Tab Kiểm tra GPS chuyên sâu** kèm **thanh sóng SNR (dB)**, số vệ tinh Dùng/Thấy, sai số, độ cao, nút **Dò lại** & **Chạy SIM** |
| Ghim điểm yêu thích | Không có | **Lưu 3 điểm (`Nhà`, `Bãi xe`, `Điểm 3`) vào NVS** & dẫn hướng chim bay trực tiếp (hướng + khoảng cách) không cần điện thoại |
| Ngoại vi ES3C28P | Không dùng | **Relay đèn ngoài `IO2`** (chạm hoặc giữ nút `BOOT` 1.5s), **LED RGB WS2812 `IO42`** báo trạng thái, **Tự động Đêm theo giờ VN (18h–5h30)**, đo pin `%` & điện áp `V` (`IO9`) |
| Tương thích hệ sinh thái NavESP | Chuẩn gốc | **100% tương thích** gói bản đồ tỉnh `/nav_map_<tỉnh>` (https://esp32nav.thomas-vu.net/ban-do.html), BLE **`NavESP`** và log `/logs/NAVxxxxx.CSV` |

## Sơ đồ chân phần cứng `ES3C28P`

| Khối | Chân GPIO ES3C28P | Ghi chú |
|---|---|---|
| Màn hình ILI9341V 2.8" IPS (SPI2) | SCK `12`, MOSI `11`, CS `10`, DC `46`, BL `45` (DC 100%, không PWM) | Ngang 320×240, 26 MHz siêu ổn định |
| Cảm ứng điện dung FT6336G (I2C0) | SDA `16`, SCL `15`, RST `18`, INT `17` (`0x38`) | Dùng chung bus I2C0 có mutex với ES8311 |
| Loa ES8311 + FM8002E (I2S0) | I2C `0x18`, MCLK `4`, BCLK `5`, LRC `7`, DOUT `8`, AMP_EN `1` | Tự ngắt `IO1=HIGH` khi im lặng chống ù |
| Thẻ nhớ MicroSD (SDIO 1-bit) | CLK `38`, CMD `40`, D0 `39` | Thẻ FAT32, chép thư mục `nav_map_<tỉnh>` |
| GPS UART (tự dò 4 chân an toàn) | Jack UART `IO44`/`IO43` hoặc Jack IO `IO14`/`IO21` | Cắm thuận hay đảo TX/RX đều tự nhận |
| Radar chống trộm LD2401C/2410C | `IO3` (INPUT_PULLDOWN) | Phát hiện người tiếp cận kích hoạt còi |
| Relay đèn ngoài | `IO2` (Active LOW) | Chạm màn hình hoặc nhấn giữ nút `BOOT` 1.5s |
| Nút bấm vật lý `BOOT` | `IO0` (Active LOW) | Bấm nhanh đổi Bản đồ/HUD/Menu; giữ 1.5s bật/tắt đèn |
| LED trạng thái RGB WS2812B | `IO42` (RMT) | Báo trạng thái GPS / Radar / Tốc độ |
| Đo pin ADC | `IO9` (cầu chia áp 1/2) | Hiển thị `%` và điện áp thực (`V`) |

## Nạp firmware hợp nhất (`merged`)

File firmware hợp nhất **v2.0.0** (gộp `bootloader.bin` tại `0x0` + `partition-table.bin` tại `0x8000` + `novara_tran_tien.bin` tại `0x10000`) nằm tại:

- **`releases/novara-tran-tien-es3c28p-merged.bin`** — nạp trực tiếp tại địa chỉ **`0x0`**:

```bash
esptool.py --chip esp32s3 -p <COM_PORT> -b 921600 write_flash 0x0 releases/novara-tran-tien-es3c28p-merged.bin
```

*(Hoặc nạp qua trình duyệt bằng ESP Web Tool tại offset **`0x0`**, Flash Mode **`DIO`**, **`16 MB`**).*

## Giấy phép & Ghi công
- Xây dựng dựa trên **[quangvd917/esp32_nav](https://github.com/quangvd917/esp32_nav)** (MIT, xem [LICENSE](LICENSE)).
- Font Be Vietnam Pro (SIL OFL) và dữ liệu bản đồ OpenStreetMap (ODbL).
