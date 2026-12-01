/*
 * Triển khai phần cứng ES3C28P (ILI9341V + FT6336G + ES8311/I2S0 + Radar IO3 + Relay IO2 + WS2812 IO42 + ADC IO9 + BOOT IO0)
 */
#include "es3c28p_hw.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_ili9341.h"
#include "esp_lvgl_port.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "hal/brownout_ll.h"
#include "nvs.h"

static const char *TAG = "es3c28p_hw";

// ===== Trạng thái chung phần cứng =====
static SemaphoreHandle_t i2c_mtx;
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t touch_dev;
static i2c_master_dev_handle_t es8311_dev;
static bool touch_ready;
static bool es8311_present;
static bool audio_ready;

static adc_oneshot_unit_handle_t bat_adc;
static adc_channel_t bat_adc_chan;
static bool bat_adc_ready;
static int bat_percent = 100;
static int bat_mv = 4100;

static bool light_on;
static bool led_enabled = true;
static uint8_t led_last_r = 255, led_last_g = 255, led_last_b = 255;
static rmt_channel_handle_t led_chan;
static rmt_encoder_handle_t led_enc;

// ===== Audio & Radar =====
static i2s_chan_handle_t i2s_tx;
static volatile bool radar_human;
static volatile bool radar_armed;
static volatile bool alarm_active;
static volatile int64_t alarm_stop_us;
static volatile nav_chime_t pending_chime = CHIME_NONE;
static bool speaker_on;
static bool nav_sound_on = true;

static alarm_tone_t alarm_tone = ALARM_TONE_WAIL;
static alarm_vol_t alarm_vol = ALARM_VOL_HIGH;
static uint16_t alarm_dur_sec = 15;
static const uint16_t ALARM_DUR_OPTS[] = { 5, 15, 30, 60 };

// ===== Lưu/đọc cài đặt phần cứng trong NVS =====
static void hw_prefs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("nv_hw", NVS_READONLY, &h) != ESP_OK) return;
    uint8_t v = 0;
    uint16_t d = 15;
    if (nvs_get_u8(h, "tone", &v) == ESP_OK && v < ALARM_TONE_COUNT) alarm_tone = (alarm_tone_t)v;
    if (nvs_get_u8(h, "vol", &v) == ESP_OK && v < ALARM_VOL_COUNT) alarm_vol = (alarm_vol_t)v;
    if (nvs_get_u16(h, "dur", &d) == ESP_OK) {
        for (size_t i = 0; i < sizeof(ALARM_DUR_OPTS) / sizeof(ALARM_DUR_OPTS[0]); i++) {
            if (ALARM_DUR_OPTS[i] == d) { alarm_dur_sec = d; break; }
        }
    }
    if (nvs_get_u8(h, "snd", &v) == ESP_OK) nav_sound_on = (v != 0);
    if (nvs_get_u8(h, "led", &v) == ESP_OK) led_enabled = (v != 0);
    nvs_close(h);
}

static void hw_prefs_save(void)
{
    nvs_handle_t h;
    if (nvs_open("nv_hw", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "tone", (uint8_t)alarm_tone);
    nvs_set_u8(h, "vol", (uint8_t)alarm_vol);
    nvs_set_u16(h, "dur", alarm_dur_sec);
    nvs_set_u8(h, "snd", nav_sound_on ? 1 : 0);
    nvs_set_u8(h, "led", led_enabled ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

// ===== LED WS2812B trên GPIO42 (dùng RMT TX ESP-IDF 5.5) =====
static void ws2812_init(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = PIN_RGB_LED,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,   // 0.1 us / tick
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
    };
    if (rmt_new_tx_channel(&tx_cfg, &led_chan) != ESP_OK) {
        led_chan = NULL;
        return;
    }
    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },   // 0.3us H / 0.9us L
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },   // 0.9us H / 0.3us L
        .flags.msb_first = 1,
    };
    if (rmt_new_bytes_encoder(&enc_cfg, &led_enc) != ESP_OK || rmt_enable(led_chan) != ESP_OK) {
        led_chan = NULL;
        return;
    }
    hw_led_set_rgb(0, 12, 24);
}

void hw_led_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!led_chan || !led_enc) return;
    if (!led_enabled) { r = g = b = 0; }
    if (r == led_last_r && g == led_last_g && b == led_last_b) return;
    led_last_r = r; led_last_g = g; led_last_b = b;
    uint8_t grb[3] = { g, r, b };
    rmt_transmit_config_t cfg = { .loop_count = 0, .flags.eot_level = 0 };
    if (rmt_transmit(led_chan, led_enc, grb, sizeof(grb), &cfg) == ESP_OK) {
        rmt_tx_wait_all_done(led_chan, 20);
    }
}

bool hw_led_enabled(void) { return led_enabled; }

void hw_led_set_enabled(bool en)
{
    led_enabled = en;
    hw_prefs_save();
    led_last_r = 255;
    if (!en) hw_led_set_rgb(0, 0, 0);
}

// ===== Khởi tạo sớm ngoại vi ES3C28P =====
void hw_early_init(void)
{
    // Xóa cờ analog BOD do bootloader bật để tránh sụt áp tức thời gây RTC_SW_SYS_RST trên nguồn USB
    brownout_ll_bod_enable(false);
    brownout_ll_ana_reset_enable(false);
    brownout_ll_intr_enable(false);
    brownout_ll_intr_clear();

    hw_prefs_load();

    // Tắt hoàn toàn Amp FM8002E (active LOW -> HIGH = tắt tiếng, chống ù ngay lúc bật nguồn)
    gpio_reset_pin(PIN_AMP_EN);
    gpio_set_level(PIN_AMP_EN, 1);
    gpio_config_t amp = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_AMP_EN };
    gpio_config(&amp);

    // Relay đèn IO2 ở trạng thái TẮT an toàn (active LOW -> HIGH = TẮT)
    gpio_reset_pin(PIN_LIGHT_RELAY);
    gpio_set_level(PIN_LIGHT_RELAY, 1);
    gpio_config_t relay = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << PIN_LIGHT_RELAY,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&relay);
    light_on = false;

    // Nút BOOT IO0 (Active LOW)
    gpio_config_t btn = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ULL << PIN_BOOT_BTN,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn);

    // Cảm biến Radar LD2401C/LD2410C trên IO3 (kéo xuống nội để tránh kích giả khi chưa gắn cảm biến)
    gpio_reset_pin(PIN_RADAR_IN);
    gpio_config_t rad = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ULL << PIN_RADAR_IN,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    gpio_config(&rad);

    // ADC đo pin trên IO9 (chia áp 1/2)
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(PIN_BAT_ADC, &unit, &bat_adc_chan) == ESP_OK) {
        adc_oneshot_unit_init_cfg_t init_cfg = { .unit_id = unit };
        if (adc_oneshot_new_unit(&init_cfg, &bat_adc) == ESP_OK) {
            adc_oneshot_chan_cfg_t ch_cfg = {
                .atten = ADC_ATTEN_DB_12,
                .bitwidth = ADC_BITWIDTH_DEFAULT,
            };
            if (adc_oneshot_config_channel(bat_adc, bat_adc_chan, &ch_cfg) == ESP_OK) {
                bat_adc_ready = true;
            }
        }
    }

    // LED WS2812B IO42
    ws2812_init();
}

// ===== Màn hình ILI9341V 2.8" IPS trên ES3C28P (chuỗi init chuẩn đã kiểm chứng, 0% màn trắng) =====
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t data[16];
    uint16_t delay_ms;
} lcd_cmd_t;

// Chuỗi khởi tạo chính xác của Adafruit_ILI9341 (đã xác nhận lên hình sắc nét trên ES3C28P):
//   - SWRESET (0x01) chờ đủ 150 ms (datasheet ILI9341V yêu cầu >=120 ms khi RST nối CHIP_PU!)
//   - Gửi toàn bộ thanh ghi Power / VCOM / Gamma / MADCTL / COLMOD TRƯỚC SLPOUT
//   - INVON (0x21) cho tấm nền IPS
//   - SLPOUT (0x11) chờ 150 ms -> DISPON (0x29) chờ 120 ms
static const lcd_cmd_t ES3C28P_ILI9341V_INIT[] = {
    { 0x01,  0, { 0 }, 150 },                                                          // SWRESET + 150ms
    { 0xEF,  3, { 0x03, 0x80, 0x02 }, 0 },
    { 0xCF,  3, { 0x00, 0xC1, 0x30 }, 0 },                                             // Power control B
    { 0xED,  4, { 0x64, 0x03, 0x12, 0x81 }, 0 },                                       // Power on seq
    { 0xE8,  3, { 0x85, 0x00, 0x78 }, 0 },                                             // Driver timing A
    { 0xCB,  5, { 0x39, 0x2C, 0x00, 0x34, 0x02 }, 0 },                                 // Power control A
    { 0xF7,  1, { 0x20 }, 0 },                                                         // Pump ratio
    { 0xEA,  2, { 0x00, 0x00 }, 0 },                                                   // Driver timing B
    { 0xC0,  1, { 0x23 }, 0 },                                                         // PWCTR1
    { 0xC1,  1, { 0x10 }, 0 },                                                         // PWCTR2
    { 0xC5,  2, { 0x3E, 0x28 }, 0 },                                                   // VMCTR1
    { 0xC7,  1, { 0x86 }, 0 },                                                         // VMCTR2
    { 0x36,  1, { 0x28 }, 0 },                                                         // MADCTL: MV | BGR (ngang 320x240)
    { 0x37,  2, { 0x00, 0x00 }, 0 },                                                   // Vertical scroll = 0
    { 0x3A,  1, { 0x55 }, 0 },                                                         // PIXFMT: 16-bit RGB565
    { 0xB1,  2, { 0x00, 0x18 }, 0 },                                                   // FRMCTR1: 79 Hz
    { 0xB6,  3, { 0x08, 0x82, 0x27 }, 0 },                                             // DFUNCTR
    { 0xF2,  1, { 0x00 }, 0 },                                                         // 3Gamma disable
    { 0x26,  1, { 0x01 }, 0 },                                                         // Gamma curve 1
    { 0xE0, 15, { 0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
                  0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00 }, 0 },                     // Positive gamma
    { 0xE1, 15, { 0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
                  0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F }, 0 },                     // Negative gamma
    { 0x21,  0, { 0 }, 0 },                                                            // INVON (IPS ES3C28P)
    { 0x11,  0, { 0 }, 150 },                                                          // SLPOUT + 150ms
    { 0x29,  0, { 0 }, 120 },                                                          // DISPON + 120ms
};

static void lcd_clear_gram_dark(esp_lcd_panel_handle_t panel, esp_lcd_panel_io_handle_t io, uint16_t rgb565_be)
{
    const int strip_h = 20;
    uint16_t *line = heap_caps_malloc(LCD_W * strip_h * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (!line) return;
    for (int i = 0; i < LCD_W * strip_h; i++) line[i] = rgb565_be;
    for (int y = 0; y < LCD_H; y += strip_h) {
        int y2 = (y + strip_h > LCD_H) ? LCD_H : (y + strip_h);
        esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_W, y2, line);
    }
    // 153.6 KB @ 26 MHz SPI mất ~48 ms; tx_param(NOP) đợi sạch hàng đợi DMA trước khi giải phóng buffer
    vTaskDelay(pdMS_TO_TICKS(60));
    esp_lcd_panel_io_tx_param(io, 0x00, NULL, 0);
    heap_caps_free(line);
}

void hw_backlight_set(bool on)
{
    // Bật đèn nền DC 100% không PWM để tuyệt đối không phát nhiễu RF lên ăng-ten GPS
    gpio_set_level(PIN_LCD_BL, on ? 1 : 0);
}

lv_display_t *hw_display_init(void)
{
    // 1. Giữ đèn nền TẮT tuyệt đối suốt quá trình khởi tạo LCD để không bao giờ chớp trắng
    gpio_reset_pin(PIN_LCD_BL);
    gpio_set_level(PIN_LCD_BL, 0);
    gpio_config_t bl = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_LCD_BL };
    ESP_ERROR_CHECK(gpio_config(&bl));

    // 2. Cấu hình sạch GPIO46 (strapping pin dùng làm DC) & CS trước khi gắn SPI panel IO
    gpio_reset_pin(PIN_LCD_DC);
    gpio_set_direction(PIN_LCD_DC, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_LCD_DC, 1);
    gpio_reset_pin(PIN_LCD_CS);
    gpio_set_direction(PIN_LCD_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_LCD_CS, 1);

    // 3. Khởi tạo SPI2 (write-only miso=-1 tránh xung đột half-duplex, max_transfer_sz dư cho buffer LVGL)
    spi_bus_config_t bus = {
        .sclk_io_num = PIN_LCD_SCK,
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * 60 * 4,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = PIN_LCD_DC,
        .cs_gpio_num = PIN_LCD_CS,
        .pclk_hz = LCD_PCLK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io));

    esp_lcd_panel_handle_t panel = NULL;
    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(io, &panel_cfg, &panel));

    // 4. Gửi trực tiếp chuỗi khởi tạo ILI9341V chuẩn ES3C28P (KHÔNG gọi esp_lcd_panel_init mặc định bị lỗi SWRESET 20ms!)
    for (size_t i = 0; i < sizeof(ES3C28P_ILI9341V_INIT) / sizeof(ES3C28P_ILI9341V_INIT[0]); i++) {
        const lcd_cmd_t *c = &ES3C28P_ILI9341V_INIT[i];
        ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(io, c->cmd, c->len ? c->data : NULL, c->len));
        if (c->delay_ms) vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
    }

    // Đồng bộ biến madctl_val nội bộ của esp_lcd_ili9341 (= 0x28: MV | BGR) và INVON
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel, false, false));

    // 5. Xóa toàn bộ GRAM 320x240 về nền xanh đen tối #0B1120 (RGB565 0x0884 -> byte-swapped 0x8408)
    lcd_clear_gram_dark(panel, io, 0x8408);

    // 6. Khởi tạo LVGL port với stack rộng 12 KB và buffer DMA an toàn (không bao giờ trả NULL)
    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.task_stack = 12288;
    lvgl_cfg.task_priority = 4;
    lvgl_cfg.task_affinity = 0;
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = LCD_W * 40,       // 2 x (320*40*3) = 76.8 KB DMA nội (cực an toàn)
        .double_buffer = true,
        .hres = LCD_W,
        .vres = LCD_H,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .rotation = { .swap_xy = true, .mirror_x = false, .mirror_y = false },
        .flags = { .buff_dma = true, .swap_bytes = true },
    };
    lv_display_t *disp = lvgl_port_add_disp(&disp_cfg);
    if (!disp) {
        ESP_LOGW(TAG, "DMA double buffer 40 hang that bai, ha xuong 20 hang single");
        disp_cfg.buffer_size = LCD_W * 20;
        disp_cfg.double_buffer = false;
        disp = lvgl_port_add_disp(&disp_cfg);
    }
    ESP_ERROR_CHECK(disp ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_LOGI(TAG, "ILI9341V ES3C28P khoi tao OK @ %d MHz (chua bat BL)", LCD_PCLK_HZ / 1000000);
    return disp;
}

// ===== I2C0 dùng chung + Cảm ứng điện dung FT6336G =====
static void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    static int last_x = -1, last_y = -1;
    data->state = LV_INDEV_STATE_RELEASED;
    if (!touch_ready || !i2c_mtx) return;
    if (xSemaphoreTake(i2c_mtx, pdMS_TO_TICKS(10)) != pdTRUE) return;

    uint8_t reg = 0x02;
    uint8_t buf[5] = { 0 };
    esp_err_t err = i2c_master_transmit_receive(touch_dev, &reg, 1, buf, sizeof(buf), 15);
    xSemaphoreGive(i2c_mtx);

    if (err != ESP_OK || (buf[0] & 0x0F) == 0 || (buf[0] & 0x0F) > 2) {
        last_x = last_y = -1;
        return;
    }
    int raw_x = ((buf[1] & 0x0F) << 8) | buf[2];
    int raw_y = ((buf[3] & 0x0F) << 8) | buf[4];
    int x = raw_y;
    int y = (LCD_H - 1) - raw_x;
    if (x < 0) x = 0; else if (x >= LCD_W) x = LCD_W - 1;
    if (y < 0) y = 0; else if (y >= LCD_H) y = LCD_H - 1;

    // Lọc làm mịn 80/20 cho cảm giác kéo bản đồ mượt
    if (last_x >= 0) {
        x = (x * 4 + last_x) / 5;
        y = (y * 4 + last_y) / 5;
    }
    last_x = x;
    last_y = y;
    data->point.x = x;
    data->point.y = y;
    data->state = LV_INDEV_STATE_PRESSED;
}

void hw_i2c_touch_init(void)
{
    if (!i2c_mtx) i2c_mtx = xSemaphoreCreateMutex();

    gpio_reset_pin(PIN_TOUCH_RST);
    gpio_config_t rst = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_TOUCH_RST };
    gpio_config(&rst);
    gpio_set_level(PIN_TOUCH_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(12));
    gpio_set_level(PIN_TOUCH_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(220));

    gpio_config_t irq = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ULL << PIN_TOUCH_INT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&irq);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = { .enable_internal_pullup = true },
    };
    if (i2c_new_master_bus(&bus_cfg, &i2c_bus) == ESP_OK) {
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = TOUCH_I2C_ADDR,
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(i2c_bus, &dev_cfg, &touch_dev) == ESP_OK &&
            i2c_master_probe(i2c_bus, TOUCH_I2C_ADDR, 50) == ESP_OK) {
            touch_ready = true;
            ESP_LOGI(TAG, "Cam ung FT6336G san sang @ 0x38");
        } else {
            ESP_LOGW(TAG, "Khong tim thay FT6336G @ 0x38");
        }

        i2c_device_config_t codec_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = ES8311_I2C_ADDR,
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(i2c_bus, &codec_cfg, &es8311_dev) == ESP_OK &&
            i2c_master_probe(i2c_bus, ES8311_I2C_ADDR, 50) == ESP_OK) {
            es8311_present = true;
            ESP_LOGI(TAG, "Audio Codec ES8311 san sang @ 0x18");
        } else {
            ESP_LOGW(TAG, "Khong thay ES8311 @ 0x18");
        }
    }

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touch_read_cb);
}

bool hw_touch_is_ready(void) { return touch_ready; }

// ===== Audio ES8311 + I2S0 + Radar chống trộm LD2401C/LD2410C =====
static void es8311_write_reg(uint8_t reg, uint8_t val)
{
    if (!es8311_present || !es8311_dev || !i2c_mtx) return;
    if (xSemaphoreTake(i2c_mtx, pdMS_TO_TICKS(50)) != pdTRUE) return;
    uint8_t buf[2] = { reg, val };
    i2c_master_transmit(es8311_dev, buf, 2, 20);
    xSemaphoreGive(i2c_mtx);
}

static uint8_t codec_vol_reg(alarm_vol_t vol)
{
    if (vol == ALARM_VOL_LOW) return 0xA0;
    if (vol == ALARM_VOL_MED) return 0xC8;
    return 0xE8;
}

static float pcm_amp_for_vol(alarm_vol_t vol)
{
    if (vol == ALARM_VOL_LOW) return 13000.0f;
    if (vol == ALARM_VOL_MED) return 20000.0f;
    return 27000.0f;
}

static void speaker_set(bool enable, uint8_t dac_vol)
{
    if (enable && speaker_on) {
        es8311_write_reg(0x32, dac_vol);
        return;
    }
    if (!enable && !speaker_on) return;
    speaker_on = enable;

    if (enable) {
        es8311_write_reg(0x00, 0x1F);
        vTaskDelay(pdMS_TO_TICKS(15));
        es8311_write_reg(0x00, 0x00);
        es8311_write_reg(0x00, 0x80);
        es8311_write_reg(0x01, 0x3F);
        es8311_write_reg(0x02, 0x00);
        es8311_write_reg(0x03, 0x10);
        es8311_write_reg(0x04, 0x10);
        es8311_write_reg(0x05, 0x00);
        es8311_write_reg(0x06, 0x03);
        es8311_write_reg(0x07, 0x00);
        es8311_write_reg(0x08, 0xFF);
        es8311_write_reg(0x09, 0x0C);
        es8311_write_reg(0x0A, 0x0C);
        es8311_write_reg(0x0D, 0x01);
        es8311_write_reg(0x0E, 0x02);
        es8311_write_reg(0x12, 0x00);
        es8311_write_reg(0x13, 0x10);
        es8311_write_reg(0x1C, 0x6A);
        es8311_write_reg(0x37, 0x08);
        es8311_write_reg(0x32, dac_vol);
        gpio_set_level(PIN_AMP_EN, 0);    // Bật khuếch đại FM8002E (Active LOW)
    } else {
        gpio_set_level(PIN_AMP_EN, 1);    // Tắt khuếch đại ngay để không bị tiếng tách / ù
        es8311_write_reg(0x0D, 0xFC);
        es8311_write_reg(0x00, 0x00);
    }
}

static void play_tone_ms(float freq_hz, int ms, float amp)
{
    if (!audio_ready || !i2s_tx || ms <= 0) return;
    int16_t buf[256];
    const float sr = 16000.0f;
    const float two_pi = 6.2831853f;
    int total = (int)(sr * ms / 1000.0f);
    float phase = 0.0f;
    float inc = (freq_hz > 1.0f) ? (two_pi * freq_hz / sr) : 0.0f;
    int done = 0;
    while (done < total) {
        int n = total - done;
        if (n > 256) n = 256;
        for (int i = 0; i < n; i++) {
            int idx = done + i;
            // Fade-in/out 4 ms cho âm êm tai, không bị bụp loa
            float env = 1.0f;
            if (idx < 64) env = idx / 64.0f;
            else if (total - idx < 64) env = (total - idx) / 64.0f;
            buf[i] = (freq_hz > 1.0f) ? (int16_t)(sinf(phase) * amp * env) : 0;
            phase += inc;
            if (phase >= two_pi) phase -= two_pi;
        }
        size_t wr = 0;
        i2s_channel_write(i2s_tx, buf, n * sizeof(int16_t), &wr, pdMS_TO_TICKS(50));
        done += n;
    }
}

static void play_chime_now(nav_chime_t ch)
{
    if (!audio_ready) return;
    speaker_set(true, 0xC8);
    const float amp = 15000.0f;
    switch (ch) {
    case CHIME_TURN_SOON:     // Ting-tong 2 nốt sáng
        play_tone_ms(1046.5f, 95, amp);
        play_tone_ms(0, 25, 0);
        play_tone_ms(1318.5f, 130, amp);
        break;
    case CHIME_TURN_NOW:      // Bíp đôi rõ nét rẽ ngay
        play_tone_ms(1568.0f, 80, amp * 1.15f);
        play_tone_ms(0, 45, 0);
        play_tone_ms(1975.5f, 110, amp * 1.15f);
        break;
    case CHIME_OFF_ROUTE:     // 2 nốt trầm cảnh báo lệch tuyến
        play_tone_ms(620.0f, 120, amp);
        play_tone_ms(0, 40, 0);
        play_tone_ms(440.0f, 180, amp);
        break;
    case CHIME_ARRIVED:       // 3 nốt hợp âm Đô trưởng chúc mừng
        play_tone_ms(1046.5f, 90, amp);
        play_tone_ms(1318.5f, 90, amp);
        play_tone_ms(1568.0f, 180, amp);
        break;
    case CHIME_OVERSPEED:     // Bíp ngắn báo vượt tốc độ
        play_tone_ms(2200.0f, 70, amp);
        play_tone_ms(0, 45, 0);
        play_tone_ms(2200.0f, 70, amp);
        break;
    case CHIME_BOOT_OK:       // Âm chào khởi động êm ái (giảm đỉnh dòng FM8002E)
        play_tone_ms(880.0f, 65, amp * 0.50f);
        play_tone_ms(1318.5f, 85, amp * 0.55f);
        break;
    case CHIME_ARMED:         // Bíp xác nhận khóa chống trộm
        play_tone_ms(1760.0f, 65, amp);
        break;
    default:
        break;
    }
    play_tone_ms(0, 30, 0);
    if (!alarm_active) speaker_set(false, 0);
}

static void play_siren_chunk(uint32_t *tick_ms, float *ph1, float *ph2)
{
    if (!audio_ready || !i2s_tx) return;
    int16_t buf[560];   // 35 ms @ 16 kHz mono
    const float sr = 16000.0f;
    const float two_pi = 6.2831853f;
    uint32_t t = *tick_ms;
    *tick_ms += 35;
    float amp = pcm_amp_for_vol(alarm_vol);

    switch (alarm_tone) {
    case ALARM_TONE_WAIL: {
        uint32_t cyc = t % 1000;
        float freq = (cyc < 500) ? (800.0f + 1000.0f * (cyc / 500.0f))
                                 : (1800.0f - 1000.0f * ((cyc - 500) / 500.0f));
        float inc = two_pi * freq / sr;
        for (int i = 0; i < 560; i++) {
            buf[i] = (int16_t)(sinf(*ph1) * amp);
            *ph1 += inc;
            if (*ph1 >= two_pi) *ph1 -= two_pi;
        }
        break;
    }
    case ALARM_TONE_POLICE: {
        float freq = ((t / 280) % 2 == 0) ? 960.0f : 1440.0f;
        float inc = two_pi * freq / sr;
        for (int i = 0; i < 560; i++) {
            float s = 0.85f * sinf(*ph1) + 0.15f * sinf(3.0f * (*ph1));
            buf[i] = (int16_t)(s * amp);
            *ph1 += inc;
            if (*ph1 >= two_pi) *ph1 -= two_pi;
        }
        break;
    }
    case ALARM_TONE_FAST_BEEP: {
        uint32_t cyc = t % 770;
        bool on = (cyc < 525) && ((cyc % 175) < 105);
        float inc = two_pi * 2200.0f / sr;
        for (int i = 0; i < 560; i++) {
            buf[i] = on ? (int16_t)(sinf(*ph1) * amp) : 0;
            *ph1 += inc;
            if (*ph1 >= two_pi) *ph1 -= two_pi;
        }
        break;
    }
    case ALARM_TONE_BIKE_BELL: {
        uint32_t cyc = t % 455;
        float decay = expf(-(float)cyc / 140.0f);
        float inc1 = two_pi * 1760.0f / sr;
        float inc2 = two_pi * 2637.0f / sr;
        for (int i = 0; i < 560; i++) {
            float s = (0.65f * sinf(*ph1) + 0.35f * sinf(*ph2)) * decay;
            buf[i] = (int16_t)(s * amp);
            *ph1 += inc1; *ph2 += inc2;
            if (*ph1 >= two_pi) *ph1 -= two_pi;
            if (*ph2 >= two_pi) *ph2 -= two_pi;
        }
        break;
    }
    default: {   // ALARM_TONE_URGENT
        uint32_t cyc = t % 280;
        float freq = 1100.0f + 1300.0f * (cyc / 280.0f);
        float inc = two_pi * freq / sr;
        for (int i = 0; i < 560; i++) {
            buf[i] = (int16_t)(sinf(*ph1) * amp);
            *ph1 += inc;
            if (*ph1 >= two_pi) *ph1 -= two_pi;
        }
        break;
    }
    }
    size_t wr = 0;
    i2s_channel_write(i2s_tx, buf, sizeof(buf), &wr, pdMS_TO_TICKS(45));
}

static void audio_radar_task(void *arg)
{
    int64_t det_start = 0, det_clear = 0;
    uint32_t siren_tick = 0;
    float ph1 = 0.0f, ph2 = 0.0f;
    bool prev_alarm = false;

    while (1) {
        int64_t now = esp_timer_get_time();

        // 1. Đọc Radar LD2401C/LD2410C trên IO3 có chống nhiễu debounce (75 ms bật / 700 ms tắt)
        bool high = (gpio_get_level(PIN_RADAR_IN) == 1);
        if (high) {
            det_clear = 0;
            if (!det_start) det_start = now;
            else if (now - det_start >= 75000 && !radar_human) {
                radar_human = true;
                ESP_LOGW(TAG, "RADAR: Phat hien nguoi tiep can xe!");
                if (radar_armed && !alarm_active) {
                    hw_radar_trigger_alarm(0);
                }
            }
        } else {
            det_start = 0;
            if (!det_clear) det_clear = now;
            else if (now - det_clear >= 700000 && radar_human) {
                radar_human = false;
            }
        }

        // 2. Xử lý còi chống trộm ưu tiên cao nhất
        if (alarm_active) {
            if (!prev_alarm) {
                siren_tick = 0;
                ph1 = ph2 = 0.0f;
                speaker_set(true, codec_vol_reg(alarm_vol));
                prev_alarm = true;
            }
            if (now >= alarm_stop_us) {
                alarm_active = false;
                prev_alarm = false;
                speaker_set(false, 0);
            } else {
                play_siren_chunk(&siren_tick, &ph1, &ph2);
                continue;
            }
        } else if (prev_alarm) {
            prev_alarm = false;
            speaker_set(false, 0);
        }

        // 3. Xử lý âm thanh chỉ đường / cảnh báo ngắn
        nav_chime_t ch = pending_chime;
        if (ch != CHIME_NONE) {
            pending_chime = CHIME_NONE;
            play_chime_now(ch);
        } else {
            vTaskDelay(pdMS_TO_TICKS(25));
        }
    }
}

void hw_audio_radar_init(void)
{
    if (es8311_present) {
        i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
        chan_cfg.auto_clear = true;
        if (i2s_new_channel(&chan_cfg, &i2s_tx, NULL) == ESP_OK) {
            i2s_std_config_t std_cfg = {
                .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
                .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
                .gpio_cfg = {
                    .mclk = PIN_AUDIO_MCLK,
                    .bclk = PIN_AUDIO_BCLK,
                    .ws = PIN_AUDIO_LRC,
                    .dout = PIN_AUDIO_DOUT,
                    .din = I2S_GPIO_UNUSED,
                },
            };
            if (i2s_channel_init_std_mode(i2s_tx, &std_cfg) == ESP_OK &&
                i2s_channel_enable(i2s_tx) == ESP_OK) {
                audio_ready = true;
                ESP_LOGI(TAG, "He thong am thanh I2S0 + ES8311 san sang");
            }
        }
    }
    xTaskCreatePinnedToCore(audio_radar_task, "audio_rad", 4096, NULL, 4, NULL, 1);
}

bool hw_audio_is_ready(void) { return audio_ready; }
bool hw_radar_human_detected(void) { return radar_human; }
bool hw_radar_is_armed(void) { return radar_armed; }
bool hw_radar_is_alarming(void) { return alarm_active; }

void hw_radar_set_armed(bool armed)
{
    radar_armed = armed;
    if (!armed && alarm_active) alarm_active = false;
    pending_chime = CHIME_ARMED;
}

void hw_radar_trigger_alarm(uint32_t duration_ms)
{
    uint32_t dur = duration_ms > 0 ? duration_ms : ((uint32_t)alarm_dur_sec * 1000U);
    alarm_stop_us = esp_timer_get_time() + (int64_t)dur * 1000LL;
    alarm_active = true;
}

void hw_radar_silence(void) { alarm_active = false; }
void hw_radar_test_siren(uint32_t duration_ms) { hw_radar_trigger_alarm(duration_ms); }

alarm_tone_t hw_alarm_get_tone(void) { return alarm_tone; }

const char *hw_alarm_tone_label(void)
{
    static const char *LABELS[ALARM_TONE_COUNT] = {
        "Còi hú", "Cảnh sát", "Bíp nhanh", "Chuông xe", "Khẩn cấp"
    };
    return LABELS[alarm_tone < ALARM_TONE_COUNT ? alarm_tone : 0];
}

void hw_alarm_cycle_tone(void)
{
    alarm_tone = (alarm_tone_t)((alarm_tone + 1) % ALARM_TONE_COUNT);
    hw_prefs_save();
    if (!alarm_active) hw_radar_test_siren(700);
}

alarm_vol_t hw_alarm_get_vol(void) { return alarm_vol; }

const char *hw_alarm_vol_label(void)
{
    static const char *LABELS[ALARM_VOL_COUNT] = { "Nhỏ", "Vừa", "To" };
    return LABELS[alarm_vol < ALARM_VOL_COUNT ? alarm_vol : 2];
}

void hw_alarm_cycle_vol(void)
{
    alarm_vol = (alarm_vol_t)((alarm_vol + 1) % ALARM_VOL_COUNT);
    hw_prefs_save();
    if (!alarm_active) hw_radar_test_siren(550);
}

uint16_t hw_alarm_get_duration_sec(void) { return alarm_dur_sec; }

void hw_alarm_cycle_duration(void)
{
    size_t idx = 0;
    const size_t n = sizeof(ALARM_DUR_OPTS) / sizeof(ALARM_DUR_OPTS[0]);
    for (size_t i = 0; i < n; i++) {
        if (ALARM_DUR_OPTS[i] == alarm_dur_sec) { idx = i; break; }
    }
    alarm_dur_sec = ALARM_DUR_OPTS[(idx + 1) % n];
    hw_prefs_save();
}

void hw_play_chime(nav_chime_t chime)
{
    if (!audio_ready || alarm_active) return;
    if (!nav_sound_on && chime != CHIME_ARMED) return;
    pending_chime = chime;
}

bool hw_nav_sound_enabled(void) { return nav_sound_on; }
void hw_nav_sound_set(bool en) { nav_sound_on = en; hw_prefs_save(); }

// ===== Relay đèn ngoài IO2 =====
bool hw_light_get(void) { return light_on; }

void hw_light_set(bool on)
{
    light_on = on;
    gpio_set_level(PIN_LIGHT_RELAY, on ? 0 : 1);   // Active LOW
    ESP_LOGI(TAG, "Den IO2: %s", on ? "BAT" : "TAT");
}

// ===== Pin ADC IO9 =====
void hw_battery_poll(int *out_percent, int *out_mv)
{
    static int64_t last_us;
    int64_t now = esp_timer_get_time();
    if (bat_adc_ready && (!last_us || now - last_us >= 2500000)) {
        last_us = now;
        int raw = 0;
        if (adc_oneshot_read(bat_adc, bat_adc_chan, &raw) == ESP_OK) {
            int mv = (raw * 3100 / 4095) * 2;
            int pct = (mv - 3300) * 100 / (4200 - 3300);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            bat_mv = (bat_mv * 3 + mv) / 4;
            bat_percent = (bat_percent * 3 + pct) / 4;
        }
    }
    if (out_percent) *out_percent = bat_percent;
    if (out_mv) *out_mv = bat_mv;
}

int hw_battery_percent(void) { return bat_percent; }
int hw_battery_mv(void) { return bat_mv; }

// ===== Nút BOOT IO0 (nhấn ngắn đổi màn hình, nhấn giữ 1.5s bật/tắt đèn) =====
boot_btn_evt_t hw_boot_btn_poll(void)
{
    static bool down;
    static bool long_fired;
    static int64_t down_us;

    bool pressed = (gpio_get_level(PIN_BOOT_BTN) == 0);
    int64_t now = esp_timer_get_time();

    if (pressed) {
        if (!down) {
            down = true;
            long_fired = false;
            down_us = now;
        } else if (!long_fired && (now - down_us >= 1500000)) {
            long_fired = true;
            return BTN_EVT_LONG;
        }
    } else if (down) {
        down = false;
        if (!long_fired && (now - down_us >= 45000)) {
            return BTN_EVT_SHORT;
        }
    }
    return BTN_EVT_NONE;
}
