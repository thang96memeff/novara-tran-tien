/*
 * Phần cứng chuyên biệt cho bo mạch ES3C28P (ShenZhen QDtech / LCDWIKI 2.8" ESP32-S3 N16R8):
 *   - Màn hình ILI9341V IPS 320x240 (chuỗi khởi tạo chuẩn ES3C28P/Adafruit, chống màn trắng tuyệt đối)
 *   - Cảm ứng điện dung FT6336G (I2C0 @ 0x38, bảo vệ bằng mutex dùng chung bus với ES8311)
 *   - Loa ES8311 (I2C0 @ 0x18) + I2S0 + Khuếch đại FM8002E (IO1, tự tắt chống ù)
 *   - Radar chống trộm LD2401C/LD2410C (IO3) + 5 kiểu còi + âm thanh chỉ đường & cảnh báo tốc độ
 *   - Relay đèn ngoài IO2 (Active LOW), LED WS2812 RGB IO42 (RMT), Pin ADC IO9, Nút BOOT IO0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "lvgl.h"

// ===== Sơ đồ chân ES3C28P =====
#define LCD_HOST          SPI2_HOST
#define PIN_LCD_SCK       12
#define PIN_LCD_MOSI      11
#define PIN_LCD_MISO      13
#define PIN_LCD_CS        10
#define PIN_LCD_DC        46
#define PIN_LCD_RST       -1
#define PIN_LCD_BL        45
#define LCD_W             320
#define LCD_H             240
// 26.67 MHz (80 MHz / 3): chuẩn đồng hồ SPI2 ESP32-S3, ổn định tuyệt đối 100% trên mọi lô ILI9341V
#define LCD_PCLK_HZ       (26 * 1000 * 1000)

#define PIN_I2C_SDA       16
#define PIN_I2C_SCL       15
#define PIN_TOUCH_RST     18
#define PIN_TOUCH_INT     17
#define TOUCH_I2C_ADDR    0x38

#define PIN_SD_CLK        38
#define PIN_SD_CMD        40
#define PIN_SD_D0         39

#define PIN_AMP_EN        1      // FM8002E Enable (Active LOW -> HIGH = tắt tiếng)
#define PIN_LIGHT_RELAY   2      // Relay đèn ngoài (Active LOW -> HIGH = TẮT)
#define PIN_RADAR_IN      3      // Cảm biến Radar LD2401C / LD2410C OUT
#define PIN_AUDIO_MCLK    4      // ES8311 I2S MCLK
#define PIN_AUDIO_BCLK    5      // ES8311 I2S BCLK
#define PIN_AUDIO_LRC     7      // ES8311 I2S WS/LRC
#define PIN_AUDIO_DOUT    8      // ES8311 I2S DOUT
#define ES8311_I2C_ADDR   0x18

#define PIN_BAT_ADC       9      // ADC đo pin (cầu chia áp 1/2)
#define PIN_BOOT_BTN      0      // Nút BOOT vật lý (Active LOW)
#define PIN_RGB_LED       42     // LED WS2812B GRB trên bo ES3C28P

// ===== Kiểu còi chống trộm & âm thanh chỉ đường =====
typedef enum {
    ALARM_TONE_WAIL = 0,       // Còi hú 800-1800 Hz
    ALARM_TONE_POLICE = 1,     // Cảnh sát Hi-Lo
    ALARM_TONE_FAST_BEEP = 2,  // Bíp nhanh 3 nhịp
    ALARM_TONE_BIKE_BELL = 3,  // Chuông xe đạp kép
    ALARM_TONE_URGENT = 4,     // Khẩn cấp Yelp nhanh
    ALARM_TONE_COUNT = 5,
} alarm_tone_t;

typedef enum {
    ALARM_VOL_LOW = 0,         // Nhỏ
    ALARM_VOL_MED = 1,         // Vừa
    ALARM_VOL_HIGH = 2,        // To
    ALARM_VOL_COUNT = 3,
} alarm_vol_t;

typedef enum {
    CHIME_NONE = 0,
    CHIME_TURN_SOON = 1,       // Ting-tong êm ái báo trước chỗ rẽ (~120 m)
    CHIME_TURN_NOW = 2,        // Bíp đôi rõ nét báo rẽ ngay (<25 m)
    CHIME_OFF_ROUTE = 3,       // Âm trầm báo lệch tuyến
    CHIME_ARRIVED = 4,         // Giai điệu vui báo đã đến nơi
    CHIME_OVERSPEED = 5,       // Cảnh báo vượt tốc độ
    CHIME_BOOT_OK = 6,         // Âm khởi động nhẹ
    CHIME_ARMED = 7,           // Bíp xác nhận bật/tắt khóa chống trộm
} nav_chime_t;

typedef enum {
    BTN_EVT_NONE = 0,
    BTN_EVT_SHORT = 1,         // Bấm nhanh nút BOOT -> đổi chế độ Bản đồ / HUD / Menu
    BTN_EVT_LONG = 2,          // Giữ nút BOOT 1.5s -> bật/tắt nhanh Đèn IO2
} boot_btn_evt_t;

// Khởi tạo sớm: tắt amp chống ù, tắt relay đèn an toàn, ADC pin, nút BOOT, LED RGB
void hw_early_init(void);

// Khởi tạo màn hình ILI9341V ES3C28P đúng chuỗi lệnh (xóa GRAM trước khi bật đèn nền)
lv_display_t *hw_display_init(void);
void hw_backlight_set(bool on);

// I2C0 dùng chung (có mutex) + Cảm ứng điện dung FT6336G
void hw_i2c_touch_init(void);
bool hw_touch_is_ready(void);

// Audio ES8311 + I2S0 + Radar chống trộm LD2401C/LD2410C
void hw_audio_radar_init(void);
bool hw_audio_is_ready(void);
bool hw_radar_human_detected(void);
bool hw_radar_is_armed(void);
void hw_radar_set_armed(bool armed);
bool hw_radar_is_alarming(void);
void hw_radar_trigger_alarm(uint32_t duration_ms);
void hw_radar_silence(void);
void hw_radar_test_siren(uint32_t duration_ms);

alarm_tone_t hw_alarm_get_tone(void);
const char *hw_alarm_tone_label(void);
void hw_alarm_cycle_tone(void);

alarm_vol_t hw_alarm_get_vol(void);
const char *hw_alarm_vol_label(void);
void hw_alarm_cycle_vol(void);

uint16_t hw_alarm_get_duration_sec(void);
void hw_alarm_cycle_duration(void);

// Phát âm thanh chỉ đường / cảnh báo ngắn (không chặn LVGL)
void hw_play_chime(nav_chime_t chime);
bool hw_nav_sound_enabled(void);
void hw_nav_sound_set(bool en);

// Relay đèn IO2
bool hw_light_get(void);
void hw_light_set(bool on);

// Pin ADC IO9
void hw_battery_poll(int *out_percent, int *out_mv);
int hw_battery_percent(void);
int hw_battery_mv(void);

// Nút BOOT IO0 (gọi định kỳ 30-50 ms từ timer LVGL)
boot_btn_evt_t hw_boot_btn_poll(void);

// LED trạng thái WS2812B trên IO42
bool hw_led_enabled(void);
void hw_led_set_enabled(bool en);
void hw_led_set_rgb(uint8_t r, uint8_t g, uint8_t b);
