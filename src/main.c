/*
 * NOVARA TRẦN TIÊN PRO v2.0 — Hệ thống dẫn đường & bảo vệ xe máy toàn diện cho ES3C28P (ESP32-S3 N16R8)
 *
 * Xây dựng trên lõi bản đồ xoay 3x3 tile LZ4 của esp32_nav (ESP-IDF 5.5 + LVGL 9) và nâng cấp vượt trội:
 *   1. Driver màn hình ILI9341V ES3C28P chuẩn tuyệt đối (xóa GRAM trước khi bật đèn nền, không bao giờ màn trắng).
 *   2. Splash Screen khởi động thương hiệu Trần Tiên với thanh tiến trình từng khối phần cứng.
 *   3. Nền bản đồ lưới tọa độ kỹ thuật số (Tactical Grid) khi chưa cắm thẻ SD / ngoài vùng bản đồ.
 *   4. 3 Chế độ hiển thị chuyển tức thì (chạm màn hình hoặc bấm nút vật lý BOOT IO0):
 *        - Bản đồ Dẫn đường Pro (xoay Heading-up/North-up, tên đường VN đứng thẳng, Auto-zoom, tuyến BLE/SIM)
 *        - Buồng lái HUD Xe Máy (vòng cung tốc độ đổi màu, số km/h cực lớn, la bàn 8 hướng, Trip/MAX/AVG/ODO)
 *        - Trung tâm Điều khiển & Chẩn đoán 4 Tab (Kiểm tra GPS + thanh dB | Radar chống trộm | Xe & Ghim điểm | Cài đặt)
 *   5. Tự dò GPS an toàn 4 chân RX-only (IO44, IO14, IO43 đảo, IO21 đảo) x 5 baud, hỗ trợ UBX + NMEA + BeiDou $BD.
 *   6. Âm thanh chỉ đường (Ting-tong rẽ, Bíp rẽ ngay, Lệch tuyến, Đến nơi) & Cảnh báo vượt tốc độ qua loa ES8311.
 *   7. Hệ thống chống trộm Radar LD2401C/LD2410C (IO3) + 5 kiểu còi + 3 mức âm lượng + 4 thời lượng (lưu NVS).
 *   8. Ghim 3 điểm yêu thích (Nhà / Bãi xe / Điểm 3) lưu NVS & dẫn hướng chim bay trực tiếp không cần điện thoại.
 *   9. Điều khiển Đèn IO2 (chạm hoặc giữ nút BOOT 1.5s), LED trạng thái RGB IO42, Tự động Đêm theo giờ GPS VN.
 *  10. Tương thích 100% gói bản đồ /nav_map_<tỉnh> (esp32nav.thomas-vu.net), BLE "NavESP" và log /logs/NAVxxxxx.CSV.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <sys/stat.h>
#include <strings.h>
#include <dirent.h>
#include <unistd.h>
#include <math.h>
#include <string.h>
#include <errno.h>

#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "libs/lz4/lz4.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/sdmmc_host.h"
#include "esp_lvgl_port.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "es3c28p_hw.h"
#include "ble_nav.h"

static const char *TAG = "novara_pro";

// ===== Thẻ nhớ MicroSD trên ES3C28P (SDMMC SDIO 1-bit) =====
#define SD_FREQ_KHZ       20000
#define MOUNT_POINT       "/sdcard"
#define TILE_DIR          "tiles_min_lz4"
#define TILE_DIR_NIGHT    "tiles_min_lz4_night"
#define TILE_DIR_FALLBACK "tiles_lz4"

// ===== GPS (UART1, tự dò an toàn 4 chân ES3C28P) =====
#define GPS_UART          UART_NUM_1

// ===== Bản đồ =====
#define TILE              256
#define ZOOM_MIN          14
#define ZOOM_MAX          17
#define START_LAT         12.4892447
#define START_LON         108.0607897
#define START_ZOOM        16
#define MARK_X            (LCD_W / 2)
#define MARK_Y            (LCD_H * 65 / 100)
#define COVER_R           224
#define GRID_W            3
#define GRID_H            3
#define HEAD_MIN_MPS      1.4f
#define ROT_STEP          25
#define MAP_ANTIALIAS     1
#define COMP_W            (GRID_W * TILE)
#define COMP_H            (GRID_H * TILE)
#define MAX_LABELS        12
#define STREET_MAX_M      30
#define NSLOT             (GRID_W * GRID_H)
#define TILE_BYTES        (TILE * TILE * 2)
#define CACHE_N           32         // 32 x 128 KB = 4 MB PSRAM
#define MAX_REQ           ((GRID_W + 2) * (GRID_H + 2))

// Màu nền lưới tọa độ khi chưa có tile SD (RGB565)
#define GRID_DAY_BG       0xDF5E     // Xanh xám sáng dịu (#DCEAF2)
#define GRID_DAY_MAJOR    0xB65B     // Lưới chính đậm nhẹ
#define GRID_DAY_MINOR    0xCEFA     // Lưới phụ mảnh
#define GRID_NIGHT_BG     0x10A3     // Xanh đen đêm (#10161D)
#define GRID_NIGHT_MAJOR  0x29A7     // Lưới chính xanh thẫm
#define GRID_NIGHT_MINOR  0x18E4     // Lưới phụ mờ

// ===== Font tiếng Việt nhúng sẵn (ASCII 0x20-0x7E + toàn bộ tiếng Việt có dấu) =====
LV_FONT_DECLARE(font_vn_16);
LV_FONT_DECLARE(font_vn_14);
LV_FONT_DECLARE(font_vn_12);

// ===== Trạng thái chế độ hiển thị & cài đặt người dùng =====
enum { VIEW_MAP = 0, VIEW_HUD = 1 };
static int cur_view = VIEW_MAP;
static int cur_menu_tab = 0;         // 0=GPS, 1=Radar, 2=Xe/Ghim, 3=Cài đặt
static bool auto_night = false;      // Tự động Đêm theo giờ GPS VN (18:00 - 05:30)
static uint8_t speed_limit_kmh = 60; // 0 = Tắt, hoặc 40/50/60/70/80 km/h
static const uint8_t SPEED_LIMIT_OPTS[] = { 0, 40, 50, 60, 70, 80 };

// ===== Đồng hồ hành trình (Trip Computer + ODO lưu NVS) =====
typedef struct {
    double trip_m;
    double odo_m;
    double odo_saved_m;
    float max_kmh;
    int64_t move_us;
    double last_lat, last_lon;
    bool has_last;
} trip_t;
static trip_t trip;

// ===== Điểm yêu thích đã ghim (lưu NVS, dẫn hướng chim bay trực tiếp) =====
#define MAX_WAYPOINTS 3
typedef struct {
    bool valid;
    double lat;
    double lon;
} waypoint_t;
static waypoint_t waypoints[MAX_WAYPOINTS];
static const char *WP_NAMES[MAX_WAYPOINTS] = { "Nhà", "Bãi xe", "Điểm 3" };
static int active_wp = -1;           // -1 = không dẫn về điểm ghim, 0..2 = đang dẫn về điểm ghim

// ===== Thành phần UI chính =====
static lv_obj_t *map_img;
static lv_image_dsc_t comp_dsc;
static uint16_t *comp_buf;
static int tile_key[NSLOT][4];
static lv_obj_t *lbl_status;
static lv_obj_t *st_gps, *st_sv, *st_sim, *st_ble, *st_rad, *st_log, *st_bat;
static lv_obj_t *btn_menu_quick, *btn_hud_quick;
static lv_obj_t *wp_banner, *wp_banner_lbl;
static lv_obj_t *sd_hint_bar;
static int zoom = START_ZOOM;
static double cx, cy;
static volatile bool theme_night;
static const bool use_lz4 = true;
static bool follow = true;
static bool heading_up = true;
static float disp_heading;
static int map_rot = -1;
static lv_obj_t *lbl_speed, *btn_follow, *lbl_mode, *arrow, *lbl_trip_mini;
static int fps_now, frame_avg_ms;
static int64_t refr_start;
static int last_frame_ms;
static bool tiles_changed;

// UI Splash khởi động
static lv_obj_t *splash_scr, *splash_bar, *splash_status;

// UI Buồng lái HUD Xe Máy
static lv_obj_t *hud_layer, *hud_arc, *hud_speed_lbl, *hud_limit_lbl;
static lv_obj_t *hud_dir_lbl, *hud_deg_lbl, *hud_time_lbl, *hud_meta_lbl;
static lv_obj_t *hud_nav_bar, *hud_nav_lbl;
static lv_obj_t *hud_trip_val, *hud_max_val, *hud_avg_val, *hud_odo_val;
static lv_obj_t *hud_light_btn_lbl, *hud_btn_light;

// UI Trung tâm Điều khiển & Chẩn đoán 4 Tab
static lv_obj_t *menu_panel;
static lv_obj_t *tab_btns[4], *tab_pages[4];
// Tab 0: GPS Check
static lv_obj_t *gps_badge, *gps_badge_lbl, *gps_info1, *gps_info2, *gps_info3;
static lv_obj_t *gps_snr_bar, *gps_snr_lbl, *gps_btn_sim_lbl;
// Tab 1: Radar & Chống trộm
static lv_obj_t *rad_badge, *rad_badge_lbl, *rad_arm_btn, *rad_arm_lbl;
static lv_obj_t *rad_siren_btn, *rad_siren_lbl;
static lv_obj_t *rad_tone_lbl, *rad_vol_lbl, *rad_dur_lbl;
// Tab 2: Xe & Điểm ghim
static lv_obj_t *veh_light_btn, *veh_light_lbl, *veh_trip_lbl;
static lv_obj_t *wp_row_lbl[MAX_WAYPOINTS], *wp_go_btn_lbl[MAX_WAYPOINTS];
// Tab 3: Cài đặt & Hệ thống
static lv_obj_t *cfg_theme_lbl, *cfg_autonight_lbl, *cfg_sound_lbl, *cfg_spd_lbl, *cfg_led_lbl;
static lv_obj_t *cfg_sys_lbl;

// Forward declarations
static void log_event(const char *fmt, ...);
static void update_status(void);
static void layout_tiles(void);
static void reload_all(void);
static void sim_set(bool on, const char *source);
static void theme_apply(void);
static void set_view_mode(int view);
static void menu_open_tab(int tab);
static void menu_close(void);

// ---------- Lưu & đọc cấu hình ứng dụng + ODO + Điểm ghim (NVS) ----------
static void app_prefs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("nav", NVS_READONLY, &h) != ESP_OK) return;
    uint8_t v = 0;
    if (nvs_get_u8(h, "night", &v) == ESP_OK) theme_night = (v != 0);
    if (nvs_get_u8(h, "anight", &v) == ESP_OK) auto_night = (v != 0);
    if (nvs_get_u8(h, "slim", &v) == ESP_OK) speed_limit_kmh = v;
    uint32_t odo_dm = 0;
    if (nvs_get_u32(h, "odo_dm", &odo_dm) == ESP_OK) {
        trip.odo_m = odo_dm * 10.0;
        trip.odo_saved_m = trip.odo_m;
    }
    for (int i = 0; i < MAX_WAYPOINTS; i++) {
        char klat[12], klon[12];
        snprintf(klat, sizeof(klat), "wp%d_la", i);
        snprintf(klon, sizeof(klon), "wp%d_lo", i);
        int32_t la = 0, lo = 0;
        if (nvs_get_i32(h, klat, &la) == ESP_OK && nvs_get_i32(h, klon, &lo) == ESP_OK && (la != 0 || lo != 0)) {
            waypoints[i].valid = true;
            waypoints[i].lat = la * 1e-7;
            waypoints[i].lon = lo * 1e-7;
        }
    }
    nvs_close(h);
}

static void app_prefs_save_cfg(void)
{
    nvs_handle_t h;
    if (nvs_open("nav", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "night", theme_night ? 1 : 0);
    nvs_set_u8(h, "anight", auto_night ? 1 : 0);
    nvs_set_u8(h, "slim", speed_limit_kmh);
    nvs_commit(h);
    nvs_close(h);
}

static void app_prefs_save_odo(void)
{
    nvs_handle_t h;
    if (nvs_open("nav", NVS_READWRITE, &h) != ESP_OK) return;
    uint32_t dm = (uint32_t)(trip.odo_m / 10.0);
    nvs_set_u32(h, "odo_dm", dm);
    nvs_commit(h);
    nvs_close(h);
    trip.odo_saved_m = trip.odo_m;
}

static void app_prefs_save_wp(int i)
{
    if (i < 0 || i >= MAX_WAYPOINTS) return;
    nvs_handle_t h;
    if (nvs_open("nav", NVS_READWRITE, &h) != ESP_OK) return;
    char klat[12], klon[12];
    snprintf(klat, sizeof(klat), "wp%d_la", i);
    snprintf(klon, sizeof(klon), "wp%d_lo", i);
    nvs_set_i32(h, klat, waypoints[i].valid ? (int32_t)lround(waypoints[i].lat * 1e7) : 0);
    nvs_set_i32(h, klon, waypoints[i].valid ? (int32_t)lround(waypoints[i].lon * 1e7) : 0);
    nvs_commit(h);
    nvs_close(h);
}

// ---------- Toán học & Toạ độ ----------
static void latlon_to_px(double lat, double lon, int z, double *x, double *y)
{
    double n = TILE * pow(2, z);
    double r = lat * M_PI / 180.0;
    *x = (lon + 180.0) / 360.0 * n;
    *y = (1.0 - log(tan(r) + 1.0 / cos(r)) / M_PI) / 2.0 * n;
}

static void px_to_latlon(double x, double y, int z, double *lat, double *lon)
{
    double n = TILE * pow(2, z);
    *lon = x / n * 360.0 - 180.0;
    double m = M_PI * (1.0 - 2.0 * y / n);
    *lat = atan(sinh(m)) * 180.0 / M_PI;
}

static float dist_m(float la1, float lo1, float la2, float lo2)
{
    float dy = (la2 - la1) * 111320.0f;
    float dx = (lo2 - lo1) * 111320.0f * cosf(la1 * (float)M_PI / 180.0f);
    return sqrtf(dx * dx + dy * dy);
}

static float bearing_deg(float la1, float lo1, float la2, float lo2)
{
    float dx = (lo2 - lo1) * cosf((la1 + la2) * 0.5f * (float)M_PI / 180.0f);
    float dy = la2 - la1;
    float b = atan2f(dx, dy) * 180.0f / (float)M_PI;
    return b < 0 ? b + 360.0f : b;
}

static const char *compass_dir_vn(float deg)
{
    static const char *DIRS[8] = { "B", "ĐB", "Đ", "ĐN", "N", "TN", "T", "TB" };
    int idx = ((int)lroundf(deg / 45.0f)) & 7;
    return DIRS[idx];
}

// ---------- GPS (UBX + NMEA + BeiDou + Tự dò 4 chân an toàn trên ES3C28P) ----------
enum {
    GPS_LINK_PROBING = 0,
    GPS_LINK_DISCONNECTED = 1,
    GPS_LINK_RAW_ONLY = 2,
    GPS_LINK_CONNECTED = 3,
    GPS_LINK_FIXED = 4,
};

typedef struct {
    int rx;
    int tx;
    const char *label;
    bool swapped;
} gps_port_t;

static const gps_port_t GPS_PORTS[] = {
    { 44, 43, "UART", false },
    { 14, 21, "IO",   false },
    { 43, 44, "UART", true  },
    { 21, 14, "IO",   true  },
};
static const int GPS_BAUDS[] = { 9600, 38400, 115200, 19200, 57600 };
#define GPS_PORT_COUNT (sizeof(GPS_PORTS) / sizeof(GPS_PORTS[0]))
#define GPS_BAUD_COUNT (sizeof(GPS_BAUDS) / sizeof(GPS_BAUDS[0]))

typedef struct {
    uint8_t link_state;
    int rx_pin;
    int tx_pin;
    const char *port_label;
    bool swapped;
    int baud;
    const char *proto;
    uint32_t raw_bytes;
    uint32_t valid_frames;
    char last_talker[8];
} gps_diag_t;

typedef struct {
    bool have_pos;
    double lat, lon;
    float speed_mps;
    float heading;
    float alt_m;
    uint8_t fix_type;
    bool fix_ok;
    uint8_t num_sv;
    int64_t t_us;
    float h_acc_m;
    float s_acc_mps;
    uint16_t year;
    uint8_t month, day, hour, min, sec;
    uint8_t sv_view;
    uint8_t cno_max;
    float cno_mean;
} gps_data_t;

static gps_data_t gps;
static gps_diag_t gps_diag = {
    .link_state = GPS_LINK_PROBING, .rx_pin = 44, .tx_pin = 43,
    .port_label = "UART", .baud = 9600, .proto = "--"
};
static portMUX_TYPE gps_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t hnr_count;
static volatile int64_t last_hnr_us;
static volatile bool gps_rescan_req;
static bool gps_uart_installed;
static float gps_interp_s = 0.2f;

static uint32_t u32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static int32_t i32(const uint8_t *p) { return (int32_t)u32(p); }

static void on_nav_pvt(const uint8_t *p, int len)
{
    if (len < 92) return;
    int64_t now = esp_timer_get_time();
    uint8_t ft = p[20];
    bool fok = (p[21] & 0x01) != 0;
    uint8_t sv = p[23];
    bool use_pos = (now - last_hnr_us > 1500000);
    taskENTER_CRITICAL(&gps_lock);
    gps.fix_ok = fok;
    gps.num_sv = sv;
    gps.alt_m = i32(p + 36) / 1000.0f;    // hMSL (mm -> m)
    if (use_pos) {
        hnr_count++;
        gps.fix_type = ft;
        gps.year = p[4] | (p[5] << 8);
        gps.month = p[6]; gps.day = p[7]; gps.hour = p[8]; gps.min = p[9]; gps.sec = p[10];
        gps.h_acc_m = u32(p + 40) / 1000.0f;
        gps.s_acc_mps = u32(p + 68) / 1000.0f;
        if (ft >= 2 && ft <= 4) {
            gps.have_pos = true;
            gps.lon = i32(p + 24) * 1e-7;
            gps.lat = i32(p + 28) * 1e-7;
            gps.speed_mps = i32(p + 60) / 1000.0f;
            gps.heading = i32(p + 64) * 1e-5f;
            gps.t_us = now;
        }
    }
    taskEXIT_CRITICAL(&gps_lock);
}

static void on_hnr_pvt(const uint8_t *p, int len)
{
    if (len < 72) return;
    int64_t now = esp_timer_get_time();
    last_hnr_us = now;
    taskENTER_CRITICAL(&gps_lock);
    hnr_count++;
    gps.fix_type = p[16];
    gps.year = p[4] | (p[5] << 8);
    gps.month = p[6]; gps.day = p[7]; gps.hour = p[8]; gps.min = p[9]; gps.sec = p[10];
    gps.alt_m = i32(p + 32) / 1000.0f;
    gps.h_acc_m = u32(p + 52) / 1000.0f;
    gps.s_acc_mps = u32(p + 60) / 1000.0f;
    if (gps.fix_type >= 2 && gps.fix_type <= 4) {
        gps.have_pos = true;
        gps.lon = i32(p + 20) * 1e-7;
        gps.lat = i32(p + 24) * 1e-7;
        gps.speed_mps = i32(p + 36) / 1000.0f;
        gps.heading = i32(p + 44) * 1e-5f;
        gps.t_us = now;
    }
    taskEXIT_CRITICAL(&gps_lock);
}

static uint8_t cfg_wait_cls, cfg_wait_id;
static volatile int cfg_result;
static uint8_t ubx[1024];
static volatile uint32_t gps_ubx_frames, gps_nmea_ok, gps_raw_bytes;
static volatile int64_t gps_last_frame_us;
static int ubx_len, ubx_need;
static char nmea_last_talker[8];

static void ubx_feed(uint8_t c)
{
    if (ubx_len == 0 && c != 0xB5) return;
    if (ubx_len == 1 && c != 0x62) { ubx_len = 0; return; }
    ubx[ubx_len++] = c;
    if (ubx_len == 6) {
        ubx_need = 8 + (ubx[4] | (ubx[5] << 8));
        if (ubx_need > (int)sizeof(ubx)) { ubx_len = 0; return; }
    }
    if (ubx_len >= 6 && ubx_len == ubx_need) {
        uint8_t a = 0, b = 0;
        for (int i = 2; i < ubx_need - 2; i++) { a += ubx[i]; b += a; }
        if (a == ubx[ubx_need - 2] && b == ubx[ubx_need - 1]) {
            const uint8_t *p = ubx + 6;
            int len = ubx_need - 8;
            gps_ubx_frames++;
            gps_last_frame_us = esp_timer_get_time();
            if (ubx[2] == 0x28 && ubx[3] == 0x00) on_hnr_pvt(p, len);
            if (ubx[2] == 0x01 && ubx[3] == 0x07) on_nav_pvt(p, len);
            if (ubx[2] == 0x05 && ubx[3] <= 0x01 && len >= 2 && p[0] == cfg_wait_cls && p[1] == cfg_wait_id) {
                cfg_result = ubx[3] == 0x01 ? 1 : -1;
            }
        }
        ubx_len = 0;
    }
}

static double nmea_coord(const char *f, const char *hemi)
{
    double v = strtod(f, NULL);
    int deg = (int)(v / 100);
    double d = deg + (v - deg * 100) / 60.0;
    return (hemi[0] == 'S' || hemi[0] == 'W') ? -d : d;
}

static void on_gga(char **f, int n)
{
    if (n < 9) return;
    int q = atoi(f[6]), sv = atoi(f[7]);
    bool has_ll = q > 0 && f[2][0] && f[4][0];
    double lat = has_ll ? nmea_coord(f[2], f[3]) : 0;
    double lon = has_ll ? nmea_coord(f[4], f[5]) : 0;
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&gps_lock);
    gps.fix_ok = q > 0;
    gps.fix_type = q > 0 ? (sv >= 4 ? 3 : 2) : 0;
    gps.num_sv = sv;
    gps.h_acc_m = f[8][0] ? strtof(f[8], NULL) * 2.5f : 0;
    if (n > 9 && f[9][0]) gps.alt_m = strtof(f[9], NULL);
    if (has_ll && (fabs(lat) > 0.0001 || fabs(lon) > 0.0001)) {
        if (!gps.have_pos || now - gps.t_us > 1500000) {
            gps.have_pos = true;
            gps.lat = lat;
            gps.lon = lon;
            gps.t_us = now;
        }
    }
    taskEXIT_CRITICAL(&gps_lock);
}

static void on_rmc(char **f, int n)
{
    if (n < 10) return;
    int64_t now = esp_timer_get_time();
    bool valid = f[2][0] == 'A' && f[3][0] && f[5][0];
    double lat = valid ? nmea_coord(f[3], f[4]) : 0, lon = valid ? nmea_coord(f[5], f[6]) : 0;
    if (valid && fabs(lat) < 0.0001 && fabs(lon) < 0.0001) valid = false;
    int t = atoi(f[1]), d = atoi(f[9]);
    taskENTER_CRITICAL(&gps_lock);
    hnr_count++;
    if (d > 0) {
        gps.year = 2000 + d % 100; gps.month = d / 100 % 100; gps.day = d / 10000;
        gps.hour = t / 10000; gps.min = t / 100 % 100; gps.sec = t % 100;
    }
    if (valid) {
        gps.have_pos = true;
        gps.lat = lat;
        gps.lon = lon;
        gps.speed_mps = strtof(f[7], NULL) * 0.514444f;
        if (f[8][0]) gps.heading = strtof(f[8], NULL);
        gps.t_us = now;
    }
    taskEXIT_CRITICAL(&gps_lock);
}

enum { GSV_TALKERS = 6 };
static struct { int view, sum, cnt, max, t_sum, t_cnt, t_max; } gsv[GSV_TALKERS];

static void on_gsv(const char *talker, char **f, int n)
{
    if (n < 4) return;
    static const char NAMES[GSV_TALKERS][3] = { "GP", "GL", "GA", "BD", "GB", "GN" };
    int k = 0;
    while (k < GSV_TALKERS && strncmp(NAMES[k], talker, 2) != 0) k++;
    if (k == GSV_TALKERS) return;
    int total = atoi(f[1]), num = atoi(f[2]);
    if (num == 1) gsv[k].t_sum = gsv[k].t_cnt = gsv[k].t_max = 0;
    int sat_groups = (n - 4) / 4;
    if (sat_groups > 4) sat_groups = 4;
    for (int g = 0; g < sat_groups; g++) {
        int i = 4 + g * 4 + 3;
        if (i >= n || !f[i][0]) continue;
        int c = atoi(f[i]);
        if (c <= 0 || c > 99) continue;
        gsv[k].t_sum += c;
        gsv[k].t_cnt++;
        if (c > gsv[k].t_max) gsv[k].t_max = c;
    }
    if (num != total) return;
    gsv[k].view = atoi(f[3]);
    gsv[k].sum = gsv[k].t_sum;
    gsv[k].cnt = gsv[k].t_cnt;
    gsv[k].max = gsv[k].t_max;
    int view = 0, sum = 0, cnt = 0, max = 0;
    for (int i = 0; i < GSV_TALKERS; i++) {
        view += gsv[i].view; sum += gsv[i].sum; cnt += gsv[i].cnt;
        if (gsv[i].max > max) max = gsv[i].max;
    }
    taskENTER_CRITICAL(&gps_lock);
    gps.sv_view = view > 64 ? 64 : view;
    gps.cno_max = max;
    gps.cno_mean = cnt ? (float)sum / cnt : 0;
    taskEXIT_CRITICAL(&gps_lock);
}

static void nmea_feed(uint8_t c)
{
    static char line[120];
    static int len = -1;
    if (c == '$') { len = 0; return; }
    if (len < 0) return;
    if (c != '\r' && c != '\n') {
        if (len < (int)sizeof(line) - 1) line[len++] = c;
        else len = -1;
        return;
    }
    line[len] = 0;
    len = -1;
    char *star = strrchr(line, '*');
    bool valid_talker = (line[0] == 'G') || (line[0] == 'B' && line[1] == 'D');
    if (!star || !valid_talker || (star - line) < 5) return;
    uint8_t sum = 0;
    for (char *p = line; p < star; p++) sum ^= *p;
    if (sum != (uint8_t)strtoul(star + 1, NULL, 16)) return;
    *star = 0;
    gps_nmea_ok++;
    gps_last_frame_us = esp_timer_get_time();
    char *f[24];
    int n = 0;
    for (char *p = line; p && n < 24; ) {
        f[n++] = p;
        p = strchr(p, ',');
        if (p) *p++ = 0;
    }
    if (n > 0 && strlen(f[0]) >= 5) {
        strncpy(nmea_last_talker, f[0], sizeof(nmea_last_talker) - 1);
        nmea_last_talker[sizeof(nmea_last_talker) - 1] = 0;
        const char *type = f[0] + 2;
        if (strcmp(type, "GGA") == 0) on_gga(f, n);
        else if (strcmp(type, "RMC") == 0) on_rmc(f, n);
        else if (strcmp(type, "GSV") == 0) on_gsv(f[0], f, n);
    }
}

static void gps_poll_uart(TickType_t timeout)
{
    uint8_t buf[512];
    int n = uart_read_bytes(GPS_UART, buf, sizeof(buf), timeout);
    if (n > 0) gps_raw_bytes += (uint32_t)n;
    for (int i = 0; i < n; i++) {
        ubx_feed(buf[i]);
        nmea_feed(buf[i]);
    }
}

static bool ubx_cfg(const char *name, uint8_t cls, uint8_t id, const uint8_t *payload, int len)
{
    uint8_t msg[48] = { 0xB5, 0x62, cls, id, len, 0 };
    memcpy(msg + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6 + len; i++) { a += msg[i]; b += a; }
    msg[6 + len] = a;
    msg[7 + len] = b;

    cfg_wait_cls = cls;
    cfg_wait_id = id;
    for (int attempt = 0; attempt < 2; attempt++) {
        cfg_result = 0;
        uart_write_bytes(GPS_UART, msg, 8 + len);
        TickType_t t0 = xTaskGetTickCount();
        while (cfg_result == 0 && xTaskGetTickCount() - t0 < pdMS_TO_TICKS(500)) gps_poll_uart(pdMS_TO_TICKS(20));
        if (cfg_result != 0) break;
    }
    ESP_LOGI(TAG, "CFG %s: %s", name, cfg_result > 0 ? "ACK" : cfg_result < 0 ? "NAK" : "khong tra loi");
    return cfg_result > 0;
}

static void gps_config_m8u(void)
{
    static const uint8_t RATE_2HZ[] = { 0xF4, 0x01, 0x01, 0x00, 0x01, 0x00 };
    static const uint8_t HNR_10HZ[] = { 10, 0, 0, 0 };
    static const uint8_t MSG_HNR[]  = { 0x28, 0x00, 1 };
    ubx_cfg("RATE 2 Hz", 0x06, 0x08, RATE_2HZ, sizeof(RATE_2HZ));
    ubx_cfg("HNR 10 Hz", 0x06, 0x5C, HNR_10HZ, sizeof(HNR_10HZ));
    ubx_cfg("MSG HNR-PVT", 0x06, 0x01, MSG_HNR, sizeof(MSG_HNR));
}

static void gps_config_nmea_safe(void)
{
    gps_interp_s = 0.4f;
    static const uint8_t NAV5[36] = { 0x01, 0x00, 4 };
    ubx_cfg("NAV5 automotive", 0x06, 0x24, NAV5, sizeof(NAV5));
}

static void gps_release_all_pins(void)
{
    static const int PINS[] = { 44, 43, 14, 21 };
    for (int i = 0; i < 4; i++) {
        gpio_reset_pin(PINS[i]);
        gpio_set_direction(PINS[i], GPIO_MODE_INPUT);
        gpio_set_pull_mode(PINS[i], GPIO_PULLUP_ONLY);
    }
}

static void gps_open_rx_only(int rx_pin, int baud)
{
    if (gps_uart_installed) {
        uart_driver_delete(GPS_UART);
        gps_uart_installed = false;
    }
    gps_release_all_pins();
    uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(GPS_UART, 8192, 0, 0, NULL, 0) != ESP_OK) return;
    uart_param_config(GPS_UART, &cfg);
    uart_set_pin(GPS_UART, UART_PIN_NO_CHANGE, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    gps_uart_installed = true;
    uart_flush_input(GPS_UART);
}

static void gps_diag_update(uint8_t state, const gps_port_t *port, int baud, const char *proto)
{
    taskENTER_CRITICAL(&gps_lock);
    gps_diag.link_state = state;
    gps_diag.rx_pin = port->rx;
    gps_diag.tx_pin = port->tx;
    gps_diag.port_label = port->label;
    gps_diag.swapped = port->swapped;
    gps_diag.baud = baud;
    gps_diag.proto = proto;
    gps_diag.raw_bytes = gps_raw_bytes;
    gps_diag.valid_frames = gps_nmea_ok + gps_ubx_frames;
    strncpy(gps_diag.last_talker, nmea_last_talker, sizeof(gps_diag.last_talker) - 1);
    taskEXIT_CRITICAL(&gps_lock);
}

static void gps_request_rescan(void) { gps_rescan_req = true; }

static void gps_task(void *arg)
{
    while (1) {
        gps_rescan_req = false;
        memset(gsv, 0, sizeof(gsv));
        nmea_last_talker[0] = 0;
        taskENTER_CRITICAL(&gps_lock);
        gps.have_pos = false;
        gps.fix_ok = false;
        gps.fix_type = 0;
        gps.num_sv = 0;
        gps.sv_view = 0;
        gps.cno_max = 0;
        gps.cno_mean = 0;
        taskEXIT_CRITICAL(&gps_lock);

        bool found = false;
        bool first_pass_done = false;
        int found_port = 0, found_baud = 9600;
        bool found_ubx = false;
        static const int STAGE_BAUDS[] = { 0, 2, 1 };
        int stage = 0;

        while (!found && !gps_rescan_req) {
            int base_b = STAGE_BAUDS[stage % 3];
            for (size_t p = 0; p < GPS_PORT_COUNT && !found && !gps_rescan_req; p++) {
                const gps_port_t *port = &GPS_PORTS[p];
                bool sweep_pin = false;
                size_t sweep_done = 0;
                int b_idx = base_b;

                while (!found && !gps_rescan_req) {
                    int baud = GPS_BAUDS[b_idx];
                    gps_ubx_frames = gps_nmea_ok = gps_raw_bytes = 0;
                    ubx_len = 0;
                    gps_open_rx_only(port->rx, baud);
                    uint8_t cur_state = first_pass_done ? GPS_LINK_DISCONNECTED : GPS_LINK_PROBING;
                    if (sweep_pin) cur_state = GPS_LINK_RAW_ONLY;
                    gps_diag_update(cur_state, port, baud, "--");

                    TickType_t t0 = xTaskGetTickCount();
                    while (!found && !gps_rescan_req) {
                        gps_poll_uart(pdMS_TO_TICKS(50));
                        uint32_t elapsed = (xTaskGetTickCount() - t0) * portTICK_PERIOD_MS;
                        if (gps_nmea_ok >= 2 || gps_ubx_frames >= 2) {
                            found = true;
                            found_port = (int)p;
                            found_baud = baud;
                            found_ubx = (gps_ubx_frames >= 2 && gps_nmea_ok < 2);
                            break;
                        }
                        if (gps_raw_bytes >= 6) {
                            gps_diag_update(GPS_LINK_RAW_ONLY, port, baud, "--");
                            if (elapsed >= 2200) break;
                        } else {
                            if (elapsed >= 1350) break;
                        }
                    }

                    if (found || gps_rescan_req) break;
                    if (gps_raw_bytes >= 6) {
                        sweep_pin = true;
                        sweep_done++;
                        if (sweep_done >= GPS_BAUD_COUNT) break;
                        b_idx = (b_idx + 1) % GPS_BAUD_COUNT;
                    } else {
                        break;
                    }
                }
            }
            if (!found && !gps_rescan_req) {
                first_pass_done = true;
                if (gps_diag.link_state != GPS_LINK_RAW_ONLY) {
                    gps_diag_update(GPS_LINK_DISCONNECTED, &GPS_PORTS[0], 9600, "--");
                }
                stage++;
            }
        }

        if (gps_rescan_req || !found) continue;

        const gps_port_t *port = &GPS_PORTS[found_port];
        const char *proto = found_ubx ? "UBX" : "NMEA";
        ESP_LOGI(TAG, "DA NOI GPS! %s tren %s IO%d%s @ %d baud",
                 proto, port->label, port->rx, port->swapped ? " (dao day)" : "", found_baud);
        log_event("DA NOI GPS %s %s IO%d%s %d baud",
                  proto, port->label, port->rx, port->swapped ? " dao" : "", found_baud);
        gps_diag_update(GPS_LINK_CONNECTED, port, found_baud, proto);

        uart_set_pin(GPS_UART, port->tx, port->rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (found_ubx) gps_config_m8u();
        else gps_config_nmea_safe();

        gps_last_frame_us = esp_timer_get_time();
        while (!gps_rescan_req) {
            gps_poll_uart(pdMS_TO_TICKS(50));
            int64_t now = esp_timer_get_time();
            if (now - gps_last_frame_us > 6000000) {
                ESP_LOGW(TAG, "Mat tin hieu GPS tren IO%d -> quet lai", port->rx);
                log_event("mat tin hieu GPS tren IO%d", port->rx);
                break;
            }
            taskENTER_CRITICAL(&gps_lock);
            bool fixed = gps.have_pos && gps.fix_ok && (now - gps.t_us < 5000000);
            gps_diag.link_state = fixed ? GPS_LINK_FIXED : GPS_LINK_CONNECTED;
            gps_diag.raw_bytes = gps_raw_bytes;
            gps_diag.valid_frames = gps_nmea_ok + gps_ubx_frames;
            strncpy(gps_diag.last_talker, nmea_last_talker, sizeof(gps_diag.last_talker) - 1);
            taskEXIT_CRITICAL(&gps_lock);
        }
    }
}

static void gps_init(void)
{
    gps_release_all_pins();
    xTaskCreate(gps_task, "gps", 6144, NULL, 5, NULL);
}

// ---------- Chuyến đi giả lập (SIM) ----------
static bool sim;
static int64_t sim_t0;
static bool sim_restart;

typedef struct { float lat, lon, speed, heading; } simpt_t;
static simpt_t *sim_trk;
static int sim_trk_n;

static void sim_fill(gps_data_t *g, int64_t now)
{
    if (sim_trk && sim_trk_n > 0) {
        int64_t step = (now - sim_t0) / 100000;
        if (step % sim_trk_n == 0) sim_restart = true;
        const simpt_t *p = &sim_trk[step % sim_trk_n];
        g->have_pos = true;
        g->lat = p->lat;
        g->lon = p->lon;
        g->speed_mps = p->speed;
        g->heading = p->heading;
        g->fix_type = 3;
        g->fix_ok = true;
        g->t_us = sim_t0 + step * 100000;
    }
}

// ---------- Ghi log chuyến đi ra thẻ SD ----------
#define LOG_LINE_MAX  224
#define LOG_SYNC_MS   2000
static QueueHandle_t log_q;
static volatile bool log_active;
static volatile uint32_t log_drops;
static volatile bool sd_ok;

static void log_put(const char *line)
{
    if (log_q && xQueueSend(log_q, line, 0) != pdTRUE) log_drops++;
}

static void log_event(const char *fmt, ...)
{
    char msg[160], line[LOG_LINE_MAX];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    for (char *c = msg; *c; c++) if (*c == ',' || *c == '"') *c = ';';
    snprintf(line, sizeof(line), "E,%lld,,,,,,,,,,,,,,,,,,,,,,,,,,%s\n", esp_timer_get_time() / 1000, msg);
    log_put(line);
}

void nav_log_event(const char *msg) { log_event("%s", msg); }

static FILE *log_open(void)
{
    mkdir("/sdcard/logs", 0775);
    char path[48];
    struct stat st;
    for (int i = 1; i < 100000; i++) {
        snprintf(path, sizeof(path), "/sdcard/logs/NAV%05d.CSV", i);
        if (stat(path, &st) != 0) {
            FILE *f = fopen(path, "w");
            if (!f) return NULL;
            setvbuf(f, NULL, _IOFBF, 8192);
            fputs("type,ms,utc,fix,sv,hacc_m,lat,lon,kmh,heading,sim,ble,route,route_crc,state,seg,dist_route_m,"
                  "next_step,dist_next_m,remain_m,fps,heap_kb,psram_kb,sv_view,cno_max,cno_mean,street,event\n", f);
            ESP_LOGI(TAG, "Ghi log vao %s", path);
            return f;
        }
    }
    return NULL;
}

static void logger_task(void *arg)
{
    static char line[LOG_LINE_MAX];
    static const char *RESET[] = { "UNKNOWN", "POWERON", "EXT", "SW", "PANIC", "INT_WDT", "TASK_WDT", "WDT",
                                   "DEEPSLEEP", "BROWNOUT", "SDIO", "USB", "JTAG", "EFUSE", "PWR_GLITCH", "CPU_LOCKUP" };
    FILE *f = NULL;
    bool boot_logged = false;
    TickType_t last_sync = xTaskGetTickCount();
    while (1) {
        bool got = xQueueReceive(log_q, line, pdMS_TO_TICKS(500)) == pdTRUE;
        if (!f && sd_ok) {
            f = log_open();
            if (f && !boot_logged) {
                esp_reset_reason_t r = esp_reset_reason();
                fprintf(f, "E,%lld,,,,,,,,,,,,,,,,,,,,,,,khoi dong Novara Pro v2; reset %s\n", esp_timer_get_time() / 1000,
                        r < sizeof(RESET) / sizeof(RESET[0]) ? RESET[r] : "?");
                boot_logged = true;
            }
        }
        if (got && f && fputs(line, f) < 0) {
            fclose(f);
            f = NULL;
        }
        if (f && xTaskGetTickCount() - last_sync > pdMS_TO_TICKS(LOG_SYNC_MS)) {
            if (fflush(f) != 0 || fsync(fileno(f)) != 0) {
                fclose(f);
                f = NULL;
            }
            last_sync = xTaskGetTickCount();
        }
        log_active = f != NULL;
    }
}

static void log_init(void)
{
    log_q = xQueueCreate(48, LOG_LINE_MAX);
    xTaskCreatePinnedToCore(logger_task, "logger", 6144, NULL, 2, NULL, 1);
}

// ---------- Thẻ nhớ MicroSD (SDMMC SDIO 1-bit) ----------
static sdmmc_card_t *sd_card;

static bool sd_try_mount(void)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SD_FREQ_KHZ;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.clk = PIN_SD_CLK;
    slot.cmd = PIN_SD_CMD;
    slot.d0  = PIN_SD_D0;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 8,
        .allocation_unit_size = 16 * 1024,
    };
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot, &mount_cfg, &sd_card);
    if (ret != ESP_OK) {
        sd_card = NULL;
        return false;
    }
    ESP_LOGI(TAG, "Mount SD SDIO 1-bit OK (CLK=%d CMD=%d D0=%d)", PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0);
    return true;
}

static void sd_unmount(void)
{
    if (!sd_card) return;
    esp_vfs_fat_sdcard_unmount(MOUNT_POINT, sd_card);
    sd_card = NULL;
}

// ---------- Cache tile trong PSRAM ----------
enum { T_FREE, T_LOADING, T_READY, T_EMPTY };

typedef struct {
    int key[4];
    int state;
    uint32_t last_use;
    lv_image_dsc_t dsc;
    uint8_t *buf;
} tile_t;

static tile_t cache[CACHE_N];
static SemaphoreHandle_t cache_mtx;
static uint32_t use_tick;
static int req[MAX_REQ][4], req_n;
static int vis[NSLOT][4], vis_n;
static TaskHandle_t loader_handle;
static volatile bool tiles_ready;
static volatile bool any_sd_tile_loaded;
static volatile int last_load_ms;
static bool sd_ok_shown = true;

static bool key_eq(const int *a, const int *b) { return a[0] == b[0] && a[1] == b[1] && a[2] == b[2] && a[3] == b[3]; }

static tile_t *cache_find(const int *key)
{
    for (int i = 0; i < CACHE_N; i++) {
        if (cache[i].state != T_FREE && key_eq(cache[i].key, key)) return &cache[i];
    }
    return NULL;
}

static tile_t *cache_victim(void)
{
    tile_t *best = NULL;
    for (int i = 0; i < CACHE_N; i++) {
        tile_t *t = &cache[i];
        if (t->state == T_FREE) return t;
        if (t->state == T_LOADING) continue;
        bool visible = false;
        for (int v = 0; v < vis_n && !visible; v++) visible = key_eq(vis[v], t->key);
        if (!visible && (!best || t->last_use < best->last_use)) best = t;
    }
    return best;
}

enum { LOAD_OK, LOAD_MISSING, LOAD_ERROR };

#define NAVMAP_MAX_ROOTS 8
#define PACK_SLOTS       5
typedef struct {
    int set, x, y;
    bool missing;
    FILE *f;
    uint16_t n;
    uint32_t str_off, str_len;
    uint8_t *idx;
    uint32_t last;
} pack_t;
static pack_t packs[PACK_SLOTS] = { [0 ... PACK_SLOTS - 1] = { .set = -1 } };
static uint32_t pack_tick;
static int navmap_state = -1;
static char navmap_roots[NAVMAP_MAX_ROOTS][32];
static volatile int navmap_n;

static bool navmap_present(void)
{
    if (navmap_state < 0) {
        int found = 0;
        DIR *d = opendir(MOUNT_POINT);
        struct dirent *e;
        char list[160] = "";
        while (d && (e = readdir(d)) && found < NAVMAP_MAX_ROOTS) {
            if (e->d_type != DT_DIR) continue;
            if (strcasecmp(e->d_name, "navmap") != 0 && strncasecmp(e->d_name, "nav_map_", 8) != 0) continue;
            if (strlen(e->d_name) >= sizeof(navmap_roots[0])) continue;
            strcpy(navmap_roots[found++], e->d_name);
            if (strlen(list) + strlen(e->d_name) + 2 < sizeof(list)) { strcat(list, " "); strcat(list, e->d_name); }
        }
        if (d) closedir(d);
        navmap_n = found;
        navmap_state = found > 0;
        ESP_LOGI(TAG, "Thu muc ban do:%s", found ? list : " khong co");
        log_event("thu muc ban do:%s", found ? list : " khong co");
    }
    return navmap_state == 1;
}

static void pack_close_all(void)
{
    for (int i = 0; i < PACK_SLOTS; i++) {
        if (packs[i].f) fclose(packs[i].f);
        heap_caps_free(packs[i].idx);
        packs[i] = (pack_t){ .set = -1 };
    }
    navmap_state = -1;
    navmap_n = 0;
}

static pack_t *pack_get(int set, int x14, int y14)
{
    pack_t *v = &packs[0];
    for (int i = 0; i < PACK_SLOTS; i++) {
        pack_t *p = &packs[i];
        if (p->set == set && p->x == x14 && p->y == y14) {
            p->last = ++pack_tick;
            return p->missing ? NULL : p;
        }
        if (p->last < v->last) v = p;
    }
    if (v->f) fclose(v->f);
    heap_caps_free(v->idx);
    *v = (pack_t){ .set = set, .x = x14, .y = y14, .last = ++pack_tick };
    char path[320];
    FILE *f = NULL;
    for (int r = 0; r < navmap_n && !f; r++) {
        snprintf(path, sizeof(path), MOUNT_POINT "/%s/%s/%d/%d.pak", navmap_roots[r], set ? "night" : "day", x14, y14);
        f = fopen(path, "rb");
    }
    uint8_t h[16];
    if (!f || fread(h, 1, 16, f) != 16 || memcmp(h, "NPK1", 4) != 0) {
        if (f) fclose(f);
        v->missing = true;
        return NULL;
    }
    v->n = h[4] | (h[5] << 8);
    v->str_off = u32(h + 8);
    v->str_len = u32(h + 12);
    v->idx = heap_caps_malloc(v->n * 12 + 1, MALLOC_CAP_SPIRAM);
    if (!v->idx || fread(v->idx, 12, v->n, f) != v->n) {
        fclose(f);
        heap_caps_free(v->idx);
        v->idx = NULL;
        v->missing = true;
        return NULL;
    }
    v->f = f;
    return v;
}

static FILE *pack_tile(int set, int z, int x, int y)
{
    if (z < 14) return NULL;
    int sh = z - 14;
    pack_t *p = pack_get(set, x >> sh, y >> sh);
    if (!p) return NULL;
    int rx = x - ((x >> sh) << sh), ry = y - ((y >> sh) << sh);
    for (int i = 0; i < p->n; i++) {
        const uint8_t *e = p->idx + 12 * i;
        if (e[0] == z && e[1] == rx && e[2] == ry) {
            return fseek(p->f, u32(e + 4), SEEK_SET) == 0 ? p->f : NULL;
        }
    }
    return NULL;
}

static int load_tile(const int *key, uint8_t *dst, uint8_t *tmp)
{
    char path[64];
    int64_t t0 = esp_timer_get_time();
    const bool lz = key[0] & 1, night = key[0] & 2;
    FILE *f = NULL;
    bool own = true;
    bool packs_on = lz && navmap_present();
    if (packs_on && night && (f = pack_tile(1, key[1], key[2], key[3]))) own = false;
    if (!f && night) {
        snprintf(path, sizeof(path), MOUNT_POINT "/%s/%d/%d/%d.bin", lz ? TILE_DIR_NIGHT : "tiles", key[1], key[2], key[3]);
        f = fopen(path, "rb");
    }
    if (!f && packs_on && (f = pack_tile(0, key[1], key[2], key[3]))) own = false;
    if (!f) {
        snprintf(path, sizeof(path), MOUNT_POINT "/%s/%d/%d/%d.bin", lz ? TILE_DIR : "tiles", key[1], key[2], key[3]);
        f = fopen(path, "rb");
    }
    if (!f && errno == ENOENT && lz) {
        snprintf(path, sizeof(path), MOUNT_POINT "/%s/%d/%d/%d.bin", TILE_DIR_FALLBACK, key[1], key[2], key[3]);
        f = fopen(path, "rb");
    }
    if (!f) {
        if (errno == ENOENT) return LOAD_MISSING;
        return LOAD_ERROR;
    }

    int res = LOAD_OK;
    uint8_t hdr[12];
    if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr)) {
        res = LOAD_ERROR;
    } else if (hdr[0] != LV_IMAGE_HEADER_MAGIC || hdr[1] != LV_COLOR_FORMAT_RGB565) {
        res = LOAD_MISSING;
    } else if (lz) {
        uint32_t ch[3];
        if (fread(ch, 1, sizeof(ch), f) != sizeof(ch)) res = LOAD_ERROR;
        else if (ch[0] != 2 || ch[1] > TILE_BYTES + 1024 || ch[2] != TILE_BYTES) res = LOAD_MISSING;
        else if (fread(tmp, 1, ch[1], f) != ch[1]) res = LOAD_ERROR;
        if (res == LOAD_OK && LZ4_decompress_safe((const char *)tmp, (char *)dst, ch[1], TILE_BYTES) != TILE_BYTES) {
            res = LOAD_MISSING;
        }
    } else {
        if (fread(dst, 1, TILE_BYTES, f) != TILE_BYTES) res = LOAD_ERROR;
    }
    if (own) fclose(f);
    if (res == LOAD_OK) any_sd_tile_loaded = true;
    last_load_ms = (int)((esp_timer_get_time() - t0) / 1000);
    return res;
}

static void sd_recover(void)
{
    sd_ok = false;
    tiles_ready = true;
    pack_close_all();
    sd_unmount();
    do {
        vTaskDelay(pdMS_TO_TICKS(3000));   // Thử lại mỗi 3 giây (không spam CPU khi chạy không thẻ SD)
    } while (!sd_try_mount());
    ESP_LOGI(TAG, "SD mount lai OK");
    log_event("SD mount lai OK");
    sd_ok = true;
    tiles_ready = true;
}

static volatile int st_want_x = -1, st_want_y = -1;
static int st_have_x = -1, st_have_y = -1;
static void streets_window_load(int x14, int y14);

static void loader_task(void *arg)
{
    uint8_t *tmp = heap_caps_malloc(TILE_BYTES + 1024, MALLOC_CAP_SPIRAM);
    while (1) {
        if (!sd_ok) sd_recover();
        int wx = st_want_x, wy = st_want_y;
        if (wx >= 0 && (wx != st_have_x || wy != st_have_y) && navmap_present()) {
            st_have_x = wx;
            st_have_y = wy;
            streets_window_load(wx, wy);
        }
        int key[4];
        tile_t *t = NULL;
        xSemaphoreTake(cache_mtx, portMAX_DELAY);
        while (req_n > 0 && !t) {
            memcpy(key, req[0], sizeof(key));
            memmove(req[0], req[1], (--req_n) * sizeof(req[0]));
            if (cache_find(key)) continue;
            t = cache_victim();
            if (!t) break;
            memcpy(t->key, key, sizeof(key));
            t->state = T_LOADING;
        }
        xSemaphoreGive(cache_mtx);

        if (!t) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
            continue;
        }
        int res = load_tile(key, t->buf, tmp);
        xSemaphoreTake(cache_mtx, portMAX_DELAY);
        t->state = res == LOAD_OK ? T_READY : res == LOAD_MISSING ? T_EMPTY : T_FREE;
        t->last_use = ++use_tick;
        xSemaphoreGive(cache_mtx);
        tiles_ready = true;
        if (res == LOAD_ERROR) sd_ok = false;
    }
}

static void cache_init(void)
{
    cache_mtx = xSemaphoreCreateMutex();
    for (int i = 0; i < CACHE_N; i++) {
        tile_t *t = &cache[i];
        t->buf = heap_caps_malloc(TILE_BYTES, MALLOC_CAP_SPIRAM);
        ESP_ERROR_CHECK(t->buf ? ESP_OK : ESP_ERR_NO_MEM);
        t->dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
        t->dsc.header.cf = LV_COLOR_FORMAT_RGB565;
        t->dsc.header.w = TILE;
        t->dsc.header.h = TILE;
        t->dsc.header.stride = TILE * 2;
        t->dsc.data = t->buf;
        t->dsc.data_size = TILE_BYTES;
    }
    xTaskCreatePinnedToCore(loader_task, "tiles", 8192, NULL, 3, &loader_handle, 1);
}

// ---------- Tên đường (streets.bin + gói bản đồ tỉnh) ----------
extern const uint8_t streets_bin_start[] asm("_binary_streets_bin_start");

typedef struct {
    double mx, my;
    uint16_t name;
    uint8_t prio;
} label_t;

typedef struct {
    uint16_t name;
    uint8_t prio;
    uint16_t n;
    float *pts;
    float lat0, lat1, lon0, lon1;
} road_t;

static char **st_names;
static uint16_t *st_name_w;
static int n_names, cap_names;
static int *name_hash;
static int hash_cap;
static label_t *st_labels;
static int n_labels;
static road_t *st_roads;
static int n_roads;
static lv_obj_t *lbl_pool[MAX_LABELS];
static int lbl_pool_name[MAX_LABELS];
static lv_obj_t *lbl_street;
static bool labels_on = true;
static bool route_on;

static int32_t rd_i32(const uint8_t *p) { int32_t v; memcpy(&v, p, 4); return v; }
static uint16_t rd_u16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }

static uint32_t name_hash_of(const uint8_t *p, int len)
{
    uint32_t h = 2166136261u;
    for (int i = 0; i < len; i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

static int name_intern(const uint8_t *p, int len)
{
    if (2 * (n_names + 1) > hash_cap) {
        int nc = hash_cap ? hash_cap * 2 : 1024;
        int *nh = heap_caps_calloc(nc, sizeof(int), MALLOC_CAP_SPIRAM);
        if (!nh) return -1;
        for (int i = 0; i < n_names; i++) {
            uint32_t k = name_hash_of((const uint8_t *)st_names[i], strlen(st_names[i])) & (nc - 1);
            while (nh[k]) k = (k + 1) & (nc - 1);
            nh[k] = i + 1;
        }
        heap_caps_free(name_hash);
        name_hash = nh;
        hash_cap = nc;
    }
    uint32_t k = name_hash_of(p, len) & (hash_cap - 1);
    while (name_hash[k]) {
        const char *n = st_names[name_hash[k] - 1];
        if ((int)strlen(n) == len && memcmp(n, p, len) == 0) return name_hash[k] - 1;
        k = (k + 1) & (hash_cap - 1);
    }
    if (n_names == cap_names) {
        int nc = cap_names ? cap_names * 2 : 512;
        char **nn = heap_caps_realloc(st_names, nc * sizeof(char *), MALLOC_CAP_SPIRAM);
        if (!nn) return -1;
        st_names = nn;
        uint16_t *nw = heap_caps_realloc(st_name_w, nc * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
        if (!nw) return -1;
        st_name_w = nw;
        cap_names = nc;
    }
    char *c = heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM);
    if (!c) return -1;
    memcpy(c, p, len);
    c[len] = 0;
    st_names[n_names] = c;
    st_name_w[n_names] = 0;
    name_hash[k] = n_names + 1;
    return n_names++;
}

static int label_cmp(const void *a, const void *b)
{
    return (int)((const label_t *)a)->prio - (int)((const label_t *)b)->prio;
}

static void streets_merge(const uint8_t *const *chunks, int n_chunks)
{
    int tot_l = 0, tot_r = 0;
    for (int c = 0; c < n_chunks; c++) {
        const uint8_t *p = chunks[c];
        if (memcmp(p, "STR1", 4) != 0) continue;
        p += 4;
        int nn = rd_u16(p); p += 2;
        for (int i = 0; i < nn; i++) p += 1 + *p;
        int nl = (int)rd_i32(p); p += 4 + nl * 12;
        tot_l += nl;
        tot_r += (int)rd_i32(p);
    }
    label_t *labels = heap_caps_malloc((tot_l + 1) * sizeof(label_t), MALLOC_CAP_SPIRAM);
    road_t *roads = heap_caps_malloc((tot_r + 1) * sizeof(road_t), MALLOC_CAP_SPIRAM);
    if (!labels || !roads) {
        heap_caps_free(labels);
        heap_caps_free(roads);
        return;
    }
    int nl_out = 0, nr_out = 0;
    for (int c = 0; c < n_chunks; c++) {
        const uint8_t *p = chunks[c];
        if (memcmp(p, "STR1", 4) != 0) continue;
        p += 4;
        int nn = rd_u16(p); p += 2;
        int *gid = heap_caps_malloc((nn + 1) * sizeof(int), MALLOC_CAP_SPIRAM);
        if (!gid) break;
        for (int i = 0; i < nn; i++) {
            int len = *p++;
            gid[i] = name_intern(p, len);
            p += len;
        }
        int nl = (int)rd_i32(p); p += 4;
        for (int i = 0; i < nl; i++, p += 12) {
            int id = rd_u16(p + 8);
            if (id >= nn || gid[id] < 0 || gid[id] > 0xFFFF) continue;
            double lat = rd_i32(p) * 1e-7, lon = rd_i32(p + 4) * 1e-7;
            label_t *l = &labels[nl_out++];
            l->mx = (lon + 180.0) / 360.0;
            l->my = (1.0 - log(tan(lat * M_PI / 180.0) + 1.0 / cos(lat * M_PI / 180.0)) / M_PI) / 2.0;
            l->name = gid[id];
            l->prio = p[11];
        }
        int nr = (int)rd_i32(p); p += 4;
        for (int i = 0; i < nr; i++) {
            int id = rd_u16(p), npts = rd_u16(p + 4);
            uint8_t prio = p[2];
            p += 6;
            const uint8_t *pts = p;
            p += npts * 8;
            if (id >= nn || gid[id] < 0 || gid[id] > 0xFFFF || npts < 2) continue;
            road_t *r = &roads[nr_out];
            r->pts = heap_caps_malloc(npts * 2 * sizeof(float), MALLOC_CAP_SPIRAM);
            if (!r->pts) continue;
            r->name = gid[id];
            r->prio = prio;
            r->n = npts;
            r->lat0 = r->lon0 = 1e9f;
            r->lat1 = r->lon1 = -1e9f;
            for (int k = 0; k < npts; k++) {
                float la = rd_i32(pts + 8 * k) * 1e-7f, lo = rd_i32(pts + 8 * k + 4) * 1e-7f;
                r->pts[2 * k] = la;
                r->pts[2 * k + 1] = lo;
                r->lat0 = fminf(r->lat0, la); r->lat1 = fmaxf(r->lat1, la);
                r->lon0 = fminf(r->lon0, lo); r->lon1 = fmaxf(r->lon1, lo);
            }
            nr_out++;
        }
        heap_caps_free(gid);
    }
    qsort(labels, nl_out, sizeof(label_t), label_cmp);
    for (int i = 0; i < n_roads; i++) heap_caps_free(st_roads[i].pts);
    heap_caps_free(st_roads);
    heap_caps_free(st_labels);
    st_labels = labels;
    n_labels = nl_out;
    st_roads = roads;
    n_roads = nr_out;
}

static void streets_init(void)
{
    const uint8_t *c = streets_bin_start;
    streets_merge(&c, 1);
}

static void streets_window_load(int x14, int y14)
{
    uint8_t *bufs[9];
    int n = 0;
    for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
            pack_t *p = pack_get(0, x14 + dx, y14 + dy);
            if (!p || p->str_len < 10 || p->str_len > 2 * 1024 * 1024) continue;
            uint8_t *b = heap_caps_malloc(p->str_len, MALLOC_CAP_SPIRAM);
            if (!b) continue;
            if (fseek(p->f, p->str_off, SEEK_SET) != 0 || fread(b, 1, p->str_len, p->f) != p->str_len) {
                heap_caps_free(b);
                continue;
            }
            bufs[n++] = b;
        }
    }
    lvgl_port_lock(0);
    streets_merge((const uint8_t *const *)bufs, n);
    lvgl_port_unlock();
    for (int i = 0; i < n; i++) heap_caps_free(bufs[i]);
}

static void update_labels(void)
{
    int used = 0;
    if (cur_view == VIEW_MAP && labels_on && st_labels) {
        int max_prio = zoom >= 17 ? 6 : zoom == 16 ? 5 : zoom == 15 ? 4 : 2;
        double scale = TILE * pow(2, zoom);
        float a = map_rot * (float)M_PI / 1800.0f, ca = cosf(a), sa = sinf(a);
        lv_area_t boxes[MAX_LABELS];
        int names[MAX_LABELS];
        for (int i = 0; i < n_labels && used < MAX_LABELS; i++) {
            const label_t *l = &st_labels[i];
            if (l->prio > max_prio) break;
            float dx = (float)(l->mx * scale - cx), dy = (float)(l->my * scale - cy);
            if (fabsf(dx) > 300 || fabsf(dy) > 300) continue;
            int sx = MARK_X + (int)(dx * ca - dy * sa), sy = MARK_Y + (int)(dx * sa + dy * ca);
            bool dup = false;
            for (int k = 0; k < used && !dup; k++) dup = names[k] == l->name;
            if (dup) continue;
            if (!st_name_w[l->name]) {
                lv_point_t sz;
                lv_text_get_size(&sz, st_names[l->name], &font_vn_14, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
                st_name_w[l->name] = sz.x + 8;
            }
            int w = st_name_w[l->name], h = 24;
            lv_area_t b = { sx - w / 2, sy - h / 2, sx + w / 2, sy + h / 2 };
            if (b.x1 < 2 || b.y1 < (route_on ? 74 : 26) || b.x2 > 266 || b.y2 > 184) continue;
            if (b.x1 < 135 && b.y2 > 152) continue;
            if (b.x1 < MARK_X + 18 && b.x2 > MARK_X - 18 && b.y1 < MARK_Y + 18 && b.y2 > MARK_Y - 18) continue;
            bool hit = false;
            for (int k = 0; k < used && !hit; k++) {
                hit = b.x1 < boxes[k].x2 + 4 && b.x2 > boxes[k].x1 - 4 && b.y1 < boxes[k].y2 + 2 && b.y2 > boxes[k].y1 - 2;
            }
            if (hit) continue;
            boxes[used] = b;
            names[used] = l->name;
            lv_obj_t *o = lbl_pool[used];
            if (lbl_pool_name[used] != l->name) {
                lv_label_set_text_static(o, st_names[l->name]);
                lbl_pool_name[used] = l->name;
            }
            lv_obj_set_pos(o, b.x1, b.y1);
            lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
            used++;
        }
    }
    for (int k = used; k < MAX_LABELS; k++) {
        if (lbl_pool_name[k] != -1) {
            lv_obj_add_flag(lbl_pool[k], LV_OBJ_FLAG_HIDDEN);
            lbl_pool_name[k] = -1;
        }
    }
}

static const char *current_street(double lat, double lon, float heading, bool moving)
{
    if (!st_roads) return NULL;
    float m_lat = 111320.0f, m_lon = 111320.0f * cosf(lat * M_PI / 180.0);
    float marg = STREET_MAX_M / 111320.0f * 1.5f;
    float best = STREET_MAX_M;
    int best_name = -1;
    for (int i = 0; i < n_roads; i++) {
        const road_t *r = &st_roads[i];
        if (lat < r->lat0 - marg || lat > r->lat1 + marg || lon < r->lon0 - marg || lon > r->lon1 + marg) continue;
        for (int k = 0; k + 1 < r->n; k++) {
            float ax = (r->pts[2 * k + 1] - lon) * m_lon, ay = (r->pts[2 * k] - lat) * m_lat;
            float bx = (r->pts[2 * k + 3] - lon) * m_lon, by = (r->pts[2 * k + 2] - lat) * m_lat;
            float ex = bx - ax, ey = by - ay, len2 = ex * ex + ey * ey;
            float t = len2 > 0 ? -(ax * ex + ay * ey) / len2 : 0;
            t = t < 0 ? 0 : t > 1 ? 1 : t;
            float d = hypotf(ax + t * ex, ay + t * ey);
            if (moving && len2 > 1) {
                float seg = atan2f(ex, ey) * 180.0f / (float)M_PI;
                float diff = fabsf(fmodf(seg - heading + 540.0f, 360.0f) - 180.0f);
                if (diff > 90) diff = 180 - diff;
                if (diff > 45) d += 20;
            }
            if (d < best) { best = d; best_name = r->name; }
        }
    }
    return best_name >= 0 ? st_names[best_name] : NULL;
}

// ---------- Chỉ đường (route.bin + BLE + Âm thanh chỉ đường thông minh) ----------
extern const uint8_t route_bin_start[] asm("_binary_route_bin_start");
extern const uint8_t route_bin_end[] asm("_binary_route_bin_end");
enum { K_STRAIGHT, K_SLIGHT_RIGHT, K_RIGHT, K_SHARP_RIGHT, K_UTURN, K_SHARP_LEFT, K_LEFT, K_SLIGHT_LEFT,
       K_ROUNDABOUT, K_ARRIVE, K_DEPART };
#define OFF_ROUTE_M     40
#define OFF_ROUTE_US    3000000
#define ARRIVE_M        30
#define ARRIVE_MIN_US   20000000
#define ARRIVE_HOLD_US  10000000
#define ROUTE_565       0x1B7F
#define ROUTE_EDGE_565  0x09F3

typedef struct {
    double mx, my;
    float lat, lon;
    float cum;
} rpt_t;

typedef struct {
    int idx;
    uint8_t kind, exit;
    char name[96];
} rstep_t;

static rpt_t *rt_pts;
static int rt_n;
static rstep_t *rt_steps;
static int rt_nsteps;
static int rt_seg;
static uint32_t rt_crc;
static bool rt_is_demo;
static nav_status_t nav_st;
static float nav_route_dist = -1;
static portMUX_TYPE nav_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t rt_t0;
static int64_t arrive_t;
static bool rt_finished;
static int comp_tx0, comp_ty0;
static lv_obj_t *turn_panel, *turn_icon, *lbl_turn_dist, *lbl_turn_name, *lbl_remain;
static uint8_t __attribute__((aligned(4))) turn_icon_buf[LV_CANVAS_BUF_SIZE(48, 48, 32, LV_DRAW_BUF_STRIDE_ALIGN)];
static char hud_nav_summary[128];
static const rstep_t *chime_soon_step, *chime_now_step;
static bool chime_off_played;

static void route_ui_refresh(void);
static void sim_stop_keep_route(void);

static void guidance_reset(void)
{
    rt_t0 = esp_timer_get_time();
    arrive_t = 0;
    rt_finished = false;
    chime_soon_step = chime_now_step = NULL;
    chime_off_played = false;
    hud_nav_summary[0] = 0;
    taskENTER_CRITICAL(&nav_lock);
    nav_st.state = NAV_IDLE;
    taskEXIT_CRITICAL(&nav_lock);
}

static bool route_parse(const uint8_t *p, size_t len, rpt_t **out_pts, int *out_n, rstep_t **out_steps, int *out_ns)
{
    const uint8_t *end = p + len;
    if (len < 10 || memcmp(p, "RTE1", 4) != 0) return false;
    uint32_t n = (uint32_t)rd_i32(p + 4);
    p += 8;
    if (n < 2 || n > 100000 || (size_t)(end - p) < n * 8 + 2) return false;
    rpt_t *pts = heap_caps_malloc(n * sizeof(rpt_t), MALLOC_CAP_SPIRAM);
    if (!pts) return false;
    for (uint32_t i = 0; i < n; i++, p += 8) {
        rpt_t *r = &pts[i];
        double lat = rd_i32(p) * 1e-7, lon = rd_i32(p + 4) * 1e-7;
        r->lat = lat;
        r->lon = lon;
        r->mx = (lon + 180.0) / 360.0;
        r->my = (1.0 - log(tan(lat * M_PI / 180.0) + 1.0 / cos(lat * M_PI / 180.0)) / M_PI) / 2.0;
        r->cum = i ? pts[i - 1].cum + dist_m(pts[i - 1].lat, pts[i - 1].lon, r->lat, r->lon) : 0;
    }
    int ns = rd_u16(p);
    p += 2;
    rstep_t *steps = heap_caps_calloc(ns ? ns : 1, sizeof(rstep_t), MALLOC_CAP_SPIRAM);
    if (!steps) { heap_caps_free(pts); return false; }
    for (int i = 0; i < ns; i++) {
        if (end - p < 7 || end - p < 7 + p[6] || (uint32_t)rd_i32(p) >= n || p[4] > K_DEPART) {
            heap_caps_free(pts);
            heap_caps_free(steps);
            return false;
        }
        rstep_t *st = &steps[i];
        st->idx = (int)rd_i32(p);
        st->kind = p[4];
        st->exit = p[5];
        int l = p[6];
        memcpy(st->name, p + 7, l < (int)sizeof(st->name) - 1 ? l : (int)sizeof(st->name) - 1);
        p += 7 + l;
    }
    *out_pts = pts;
    *out_n = (int)n;
    *out_steps = steps;
    *out_ns = ns;
    return true;
}

static void route_unload(void)
{
    route_on = false;
    guidance_reset();
    rt_is_demo = false;
    heap_caps_free(rt_pts);
    heap_caps_free(rt_steps);
    rt_pts = NULL;
    rt_steps = NULL;
    rt_n = rt_nsteps = 0;
    rt_crc = 0;
}

static void route_load_demo(void)
{
    size_t len = route_bin_end - route_bin_start;
    route_unload();
    if (!route_parse(route_bin_start, len, &rt_pts, &rt_n, &rt_steps, &rt_nsteps)) return;
    rt_crc = esp_rom_crc32_le(0, route_bin_start, len);
    rt_is_demo = true;
    route_on = true;
    rt_seg = 0;
}

static void comp_disc(int x, int y, int r, uint16_t c)
{
    for (int dy = -r; dy <= r; dy++) {
        int row = y + dy;
        if (row < 0 || row >= COMP_H) continue;
        int half = (int)sqrtf((float)(r * r - dy * dy));
        int x0 = x - half < 0 ? 0 : x - half, x1 = x + half >= COMP_W ? COMP_W - 1 : x + half;
        uint16_t *d = comp_buf + row * COMP_W;
        for (int k = x0; k <= x1; k++) d[k] = c;
    }
}

static void comp_line(float x0, float y0, float x1, float y1, int r, uint16_t c)
{
    float len = hypotf(x1 - x0, y1 - y0);
    int n = (int)(len / (r > 2 ? r / 2.0f : 1.0f)) + 1;
    for (int i = 0; i <= n; i++) {
        float t = (float)i / n;
        comp_disc((int)lroundf(x0 + (x1 - x0) * t), (int)lroundf(y0 + (y1 - y0) * t), r, c);
    }
}

// Vẽ lưới tọa độ kỹ thuật số vào ô tile chưa có ảnh SD (không bao giờ trống trơn trắng xóa!)
static void comp_fill_grid_tile(uint16_t *dst, bool night)
{
    uint16_t bg = night ? GRID_NIGHT_BG : GRID_DAY_BG;
    uint16_t maj = night ? GRID_NIGHT_MAJOR : GRID_DAY_MAJOR;
    uint16_t min = night ? GRID_NIGHT_MINOR : GRID_DAY_MINOR;
    for (int row = 0; row < TILE; row++) {
        uint16_t *line = dst + row * COMP_W;
        bool row_maj = (row == 0);
        bool row_min = ((row & 63) == 0);
        if (row_maj) {
            for (int c = 0; c < TILE; c++) line[c] = maj;
        } else if (row_min) {
            for (int c = 0; c < TILE; c++) line[c] = (c == 0) ? maj : min;
        } else {
            for (int c = 0; c < TILE; c++) line[c] = bg;
            line[0] = maj;
            line[64] = min;
            line[128] = min;
            line[192] = min;
        }
    }
}

static void draw_route(void)
{
    if (route_on) {
        static const int CORE_R[] = { 2, 2, 3, 4 };
        int r = CORE_R[zoom - ZOOM_MIN];
        double scale = TILE * pow(2, zoom), ox = comp_tx0 * TILE, oy = comp_ty0 * TILE;
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i + 1 < rt_n; i++) {
                float x0 = (float)(rt_pts[i].mx * scale - ox), y0 = (float)(rt_pts[i].my * scale - oy);
                float x1 = (float)(rt_pts[i + 1].mx * scale - ox), y1 = (float)(rt_pts[i + 1].my * scale - oy);
                if ((x0 < -8 && x1 < -8) || (y0 < -8 && y1 < -8) || (x0 > COMP_W + 8 && x1 > COMP_W + 8) ||
                    (y0 > COMP_H + 8 && y1 > COMP_H + 8)) continue;
                if (pass == 0) comp_line(x0, y0, x1, y1, r + 2, ROUTE_EDGE_565);
                else comp_line(x0, y0, x1, y1, r, ROUTE_565);
            }
        }
    }
    // Vẽ ghim điểm yêu thích nếu đang hiển thị trong vùng 3x3 tile
    double ox = comp_tx0 * TILE, oy = comp_ty0 * TILE;
    for (int i = 0; i < MAX_WAYPOINTS; i++) {
        if (!waypoints[i].valid) continue;
        double wx, wy;
        latlon_to_px(waypoints[i].lat, waypoints[i].lon, zoom, &wx, &wy);
        int lx = (int)lround(wx - ox), ly = (int)lround(wy - oy);
        if (lx >= -10 && lx < COMP_W + 10 && ly >= -10 && ly < COMP_H + 10) {
            comp_disc(lx, ly, 7, 0xFFFF);
            comp_disc(lx, ly, 5, (i == active_wp) ? 0xF800 : 0xFD20);
        }
    }
}

static void draw_turn_icon(int kind)
{
    lv_canvas_fill_bg(turn_icon, lv_color_black(), LV_OPA_TRANSP);
    lv_layer_t layer;
    lv_canvas_init_layer(turn_icon, &layer);
    lv_draw_line_dsc_t ln;
    lv_draw_line_dsc_init(&ln);
    ln.color = lv_color_white();
    ln.width = 7;
    ln.round_start = ln.round_end = 1;
    lv_draw_triangle_dsc_t tri;
    lv_draw_triangle_dsc_init(&tri);
    tri.bg_color = lv_color_white();
    tri.bg_opa = LV_OPA_COVER;

    float tipx, tipy, ang;
    if (kind == K_ARRIVE) {
        lv_draw_arc_dsc_t arc;
        lv_draw_arc_dsc_init(&arc);
        arc.color = lv_color_white();
        arc.center.x = 24; arc.center.y = 20;
        arc.radius = 13; arc.width = 13;
        arc.start_angle = 0; arc.end_angle = 360;
        lv_draw_arc(&layer, &arc);
        tri.p[0].x = 13; tri.p[0].y = 26; tri.p[1].x = 35; tri.p[1].y = 26; tri.p[2].x = 24; tri.p[2].y = 46;
        lv_draw_triangle(&layer, &tri);
        lv_canvas_finish_layer(turn_icon, &layer);
        return;
    }
    if (kind == K_UTURN) {
        ln.p1.x = 32; ln.p1.y = 44; ln.p2.x = 32; ln.p2.y = 18; lv_draw_line(&layer, &ln);
        lv_draw_arc_dsc_t arc;
        lv_draw_arc_dsc_init(&arc);
        arc.color = lv_color_white();
        arc.center.x = 23; arc.center.y = 18; arc.radius = 12; arc.width = 7;
        arc.start_angle = 180; arc.end_angle = 360;
        lv_draw_arc(&layer, &arc);
        ln.p1.x = 14; ln.p1.y = 18; ln.p2.x = 14; ln.p2.y = 28; lv_draw_line(&layer, &ln);
        tipx = 14; tipy = 40; ang = 180;
    } else if (kind == K_ROUNDABOUT) {
        lv_draw_arc_dsc_t arc;
        lv_draw_arc_dsc_init(&arc);
        arc.color = lv_color_white();
        arc.center.x = 24; arc.center.y = 22; arc.radius = 10; arc.width = 5;
        arc.start_angle = 0; arc.end_angle = 360;
        lv_draw_arc(&layer, &arc);
        ln.p1.x = 24; ln.p1.y = 46; ln.p2.x = 24; ln.p2.y = 33; lv_draw_line(&layer, &ln);
        ln.p1.x = 31; ln.p1.y = 15; ln.p2.x = 36; ln.p2.y = 10; lv_draw_line(&layer, &ln);
        tipx = 44; tipy = 2; ang = 45;
    } else {
        static const int ANG[] = { 0, 45, 90, 135, 0, -135, -90, -45 };
        ang = kind <= K_SLIGHT_LEFT ? ANG[kind] : 0;
        float a = ang * (float)M_PI / 180.0f;
        ln.p1.x = 24; ln.p1.y = 46; ln.p2.x = 24; ln.p2.y = 26; lv_draw_line(&layer, &ln);
        float ex = 24 + 12 * sinf(a), ey = 26 - 12 * cosf(a);
        ln.p1.x = 24; ln.p1.y = 26; ln.p2.x = ex; ln.p2.y = ey; lv_draw_line(&layer, &ln);
        tipx = ex + 13 * sinf(a); tipy = ey - 13 * cosf(a);
    }
    float a = ang * (float)M_PI / 180.0f, bx = tipx - 13 * sinf(a), by = tipy + 13 * cosf(a);
    tri.p[0].x = tipx; tri.p[0].y = tipy;
    tri.p[1].x = bx + 10 * cosf(a); tri.p[1].y = by + 10 * sinf(a);
    tri.p[2].x = bx - 10 * cosf(a); tri.p[2].y = by - 10 * sinf(a);
    lv_draw_triangle(&layer, &tri);
    lv_canvas_finish_layer(turn_icon, &layer);
}

static void fmt_dist(char *buf, int n, float m)
{
    if (m < 1000) snprintf(buf, n, "%d m", (int)(m / 10 + 0.5f) * 10);
    else snprintf(buf, n, "%.1f km", m / 1000.0f);
}

static const char *turn_kind_vn(int kind)
{
    static const char *T[] = {
        "Đi thẳng", "Chếch phải", "Rẽ phải", "Quặt phải", "Quay đầu",
        "Quặt trái", "Rẽ trái", "Chếch trái", "Vòng xuyến", "Đến nơi", "Xuất phát"
    };
    return (kind >= 0 && kind <= K_DEPART) ? T[kind] : "Đi thẳng";
}

static void update_guidance(const gps_data_t *g, int64_t now)
{
    static int64_t off_since;
    static int shown_kind = -1;
    if (arrive_t) {
        if (now - arrive_t <= ARRIVE_HOLD_US) return;
        route_unload();
        rt_finished = true;
        off_since = 0;
        taskENTER_CRITICAL(&nav_lock);
        nav_st.state = NAV_ARRIVED;
        nav_st.next_step = 0xFFFF;
        nav_st.dist_next_m = nav_st.remain_m = 0;
        taskEXIT_CRITICAL(&nav_lock);
        route_ui_refresh();
        return;
    }
    if (!route_on || !g->have_pos) {
        lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
        nav_route_dist = -1;
        hud_nav_summary[0] = 0;
        taskENTER_CRITICAL(&nav_lock);
        nav_st.state = rt_finished ? NAV_ARRIVED : NAV_IDLE;
        nav_st.next_step = 0xFFFF;
        nav_st.dist_next_m = nav_st.remain_m = 0;
        nav_st.lat_e7 = g->have_pos ? (int32_t)lround(g->lat * 1e7) : 0;
        nav_st.lon_e7 = g->have_pos ? (int32_t)lround(g->lon * 1e7) : 0;
        nav_st.speed_cms = g->have_pos ? (uint16_t)(g->speed_mps * 100) : 0;
        taskEXIT_CRITICAL(&nav_lock);
        return;
    }
    if (sim_restart) { rt_seg = 0; sim_restart = false; chime_soon_step = chime_now_step = NULL; }

    float best = 1e9f, best_t = 0;
    int best_i = rt_seg;
    for (int pass = 0; pass < 2 && best > OFF_ROUTE_M; pass++) {
        int from = pass ? 0 : (rt_seg > 0 ? rt_seg - 1 : 0);
        int to = pass ? rt_n - 1 : (rt_seg + 30 < rt_n - 1 ? rt_seg + 30 : rt_n - 1);
        float m_lon = 111320.0f * cosf(g->lat * (float)M_PI / 180.0f);
        for (int i = from; i < to; i++) {
            float ax = (rt_pts[i].lon - g->lon) * m_lon, ay = (rt_pts[i].lat - g->lat) * 111320.0f;
            float bx = (rt_pts[i + 1].lon - g->lon) * m_lon, by = (rt_pts[i + 1].lat - g->lat) * 111320.0f;
            float ex = bx - ax, ey = by - ay, len2 = ex * ex + ey * ey;
            float t = len2 > 0 ? -(ax * ex + ay * ey) / len2 : 0;
            t = t < 0 ? 0 : t > 1 ? 1 : t;
            float d = hypotf(ax + t * ex, ay + t * ey);
            if (d < best) { best = d; best_i = i; best_t = t; }
        }
    }
    rt_seg = best_i;
    nav_route_dist = best;
    float prog = rt_pts[best_i].cum + best_t * (rt_pts[best_i + 1].cum - rt_pts[best_i].cum);
    float remain = rt_pts[rt_n - 1].cum - prog;

    if (best > OFF_ROUTE_M) {
        if (!off_since) off_since = now;
    } else {
        off_since = 0;
        chime_off_played = false;
    }
    bool off = off_since && now - off_since > OFF_ROUTE_US;

    const rstep_t *next = NULL;
    for (int i = 0; i < rt_nsteps; i++) {
        if (rt_steps[i].kind == K_DEPART) continue;
        if (rt_pts[rt_steps[i].idx].cum > prog + 3) { next = &rt_steps[i]; break; }
    }
    bool arrived = false;
    if (!off && remain < ARRIVE_M && (sim || now - rt_t0 > ARRIVE_MIN_US)) {
        arrived = true;
        arrive_t = now;
        off_since = 0;
        hw_play_chime(CHIME_ARRIVED);
        log_event("chot den noi: con %.0f m", remain);
        if (sim) sim_stop_keep_route();
    }

    taskENTER_CRITICAL(&nav_lock);
    uint8_t new_state = off ? NAV_OFF_ROUTE : arrived ? NAV_ARRIVED : NAV_NAVIGATING;
    nav_st.state = new_state;
    nav_st.next_step = next ? (uint16_t)(next - rt_steps) : 0xFFFF;
    nav_st.dist_next_m = next ? (uint32_t)fmaxf(rt_pts[next->idx].cum - prog, 0) : 0;
    nav_st.remain_m = (uint32_t)fmaxf(remain, 0);
    nav_st.lat_e7 = (int32_t)lround(g->lat * 1e7);
    nav_st.lon_e7 = (int32_t)lround(g->lon * 1e7);
    nav_st.speed_cms = (uint16_t)(g->speed_mps * 100);
    taskEXIT_CRITICAL(&nav_lock);

    if (cur_view == VIEW_MAP) lv_obj_remove_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);

    bool special = off || arrived || !next;
    lv_obj_set_width(lbl_turn_dist, special ? 186 : 80);
    if (special) lv_obj_add_flag(lbl_remain, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_remove_flag(lbl_remain, LV_OBJ_FLAG_HIDDEN);

    char buf[48], rb[16];
    if (off) {
        if (!chime_off_played) { chime_off_played = true; hw_play_chime(CHIME_OFF_ROUTE); }
        lv_obj_set_style_bg_color(turn_panel, lv_color_hex(theme_night ? 0x7A1A1A : 0xC62828), 0);
        lv_obj_set_style_text_font(lbl_turn_dist, &font_vn_16, 0);
        lv_label_set_text(lbl_turn_dist, "Lệch tuyến");
        fmt_dist(buf, sizeof(buf), best);
        lv_label_set_text_fmt(lbl_turn_name, "cách tuyến %s", buf);
        snprintf(hud_nav_summary, sizeof(hud_nav_summary), "LỆCH TUYẾN (%s) - Quay lại tuyến", buf);
        if (shown_kind != K_UTURN) { draw_turn_icon(K_UTURN); shown_kind = K_UTURN; }
    } else if (arrived || !next) {
        lv_obj_set_style_bg_color(turn_panel, lv_color_hex(theme_night ? 0x1B4D1F : 0x2E7D32), 0);
        lv_obj_set_style_text_font(lbl_turn_dist, &font_vn_16, 0);
        lv_label_set_text(lbl_turn_dist, "Đã đến nơi");
        lv_label_set_text(lbl_turn_name, rt_nsteps ? rt_steps[rt_nsteps - 1].name : "");
        snprintf(hud_nav_summary, sizeof(hud_nav_summary), "ĐÃ ĐẾN NƠI - %s", rt_nsteps ? rt_steps[rt_nsteps - 1].name : "");
        if (shown_kind != K_ARRIVE) { draw_turn_icon(K_ARRIVE); shown_kind = K_ARRIVE; }
    } else {
        float d = rt_pts[next->idx].cum - prog;
        // Phát âm thanh chỉ đường thông minh qua loa ES8311
        if (d < 25.0f && chime_now_step != next) {
            chime_now_step = next;
            hw_play_chime(CHIME_TURN_NOW);
        } else if (d < 120.0f && d >= 35.0f && chime_soon_step != next) {
            chime_soon_step = next;
            hw_play_chime(CHIME_TURN_SOON);
        }
        lv_obj_set_style_bg_color(turn_panel, lv_color_hex(theme_night ? 0x12284F : 0x1E4FB0), 0);
        fmt_dist(buf, sizeof(buf), d);
        if (d < 20) {
            lv_obj_set_style_text_font(lbl_turn_dist, &font_vn_16, 0);
            lv_label_set_text(lbl_turn_dist, next->kind == K_ARRIVE ? "Tới nơi" : "Rẽ ngay");
        } else {
            lv_obj_set_style_text_font(lbl_turn_dist, &lv_font_montserrat_20, 0);
            lv_label_set_text(lbl_turn_dist, buf);
        }
        if (next->kind == K_ROUNDABOUT && next->exit)
            lv_label_set_text_fmt(lbl_turn_name, "Lối ra %d - %s", next->exit, next->name);
        else
            lv_label_set_text(lbl_turn_name, next->name[0] ? next->name : "");
        snprintf(hud_nav_summary, sizeof(hud_nav_summary), "%s (%s) -> %s",
                 turn_kind_vn(next->kind), buf, next->name[0] ? next->name : "phía trước");
        if (shown_kind != next->kind) { draw_turn_icon(next->kind); shown_kind = next->kind; }
    }
    float v = g->speed_mps > 5.5f ? g->speed_mps : 5.5f;
    fmt_dist(rb, sizeof(rb), remain > 0 ? remain : 0);
    lv_label_set_text_fmt(lbl_remain, "%s - %d phút", rb, (int)(remain / v / 60.0f + 0.99f));
}

// ---------- Hành trình giả lập (SIM) ----------
#define SIM_CRUISE   (35 / 3.6f)
#define SIM_TURN     (15 / 3.6f)
#define SIM_ACCEL    1.5f
#define SIM_WAIT     30

static int sim_walk(simpt_t *out, const float *vmax)
{
    int k = 0;
    for (int w = 0; w < SIM_WAIT; w++, k++) {
        if (out) out[k] = (simpt_t){ rt_pts[0].lat, rt_pts[0].lon, 0, bearing_deg(rt_pts[0].lat, rt_pts[0].lon, rt_pts[1].lat, rt_pts[1].lon) };
    }
    int i = 0;
    float s = 0, v = 0, head = 0;
    while (i < rt_n - 1) {
        float seg = rt_pts[i + 1].cum - rt_pts[i].cum;
        float target = fminf(SIM_CRUISE, fminf(sqrtf(vmax[i] * vmax[i] + 2 * SIM_ACCEL * s),
                                               sqrtf(vmax[i + 1] * vmax[i + 1] + 2 * SIM_ACCEL * fmaxf(seg - s, 0))));
        v = v < target ? fminf(target, v + SIM_ACCEL / 10) : target;
        v = fmaxf(v, 0.5f);
        s += v / 10;
        while (i < rt_n - 1 && s >= rt_pts[i + 1].cum - rt_pts[i].cum) {
            s -= rt_pts[i + 1].cum - rt_pts[i].cum;
            i++;
        }
        if (i >= rt_n - 1) break;
        const rpt_t *a = &rt_pts[i], *b = &rt_pts[i + 1];
        float f = b->cum > a->cum ? s / (b->cum - a->cum) : 0;
        head = bearing_deg(a->lat, a->lon, b->lat, b->lon);
        if (out) out[k] = (simpt_t){ a->lat + (b->lat - a->lat) * f, a->lon + (b->lon - a->lon) * f, v, head };
        k++;
    }
    for (int w = 0; w < SIM_WAIT; w++, k++) {
        if (out) out[k] = (simpt_t){ rt_pts[rt_n - 1].lat, rt_pts[rt_n - 1].lon, 0, head };
    }
    return k;
}

static void sim_build_from_route(void)
{
    heap_caps_free(sim_trk);
    sim_trk = NULL;
    sim_trk_n = 0;
    if (rt_n < 2) return;
    float *vmax = heap_caps_malloc(rt_n * sizeof(float), MALLOC_CAP_SPIRAM);
    if (!vmax) return;
    for (int i = 0; i < rt_n; i++) {
        if (i == 0 || i == rt_n - 1) { vmax[i] = 0; continue; }
        int a = i, b = i;
        while (a > 0 && rt_pts[i].cum - rt_pts[a].cum < 15) a--;
        while (b < rt_n - 1 && rt_pts[b].cum - rt_pts[i].cum < 15) b++;
        float turn = fabsf(fmodf(bearing_deg(rt_pts[i].lat, rt_pts[i].lon, rt_pts[b].lat, rt_pts[b].lon) -
                                 bearing_deg(rt_pts[a].lat, rt_pts[a].lon, rt_pts[i].lat, rt_pts[i].lon) + 540.0f, 360.0f) - 180.0f);
        vmax[i] = turn < 20 ? SIM_CRUISE : fmaxf(SIM_TURN, SIM_CRUISE * (1 - (turn - 20) / 70));
    }
    for (int i = 1; i < rt_n; i++) vmax[i] = fminf(vmax[i], sqrtf(vmax[i - 1] * vmax[i - 1] + 2 * SIM_ACCEL * (rt_pts[i].cum - rt_pts[i - 1].cum)));
    for (int i = rt_n - 2; i >= 0; i--) vmax[i] = fminf(vmax[i], sqrtf(vmax[i + 1] * vmax[i + 1] + 2 * SIM_ACCEL * (rt_pts[i + 1].cum - rt_pts[i].cum)));
    int n = sim_walk(NULL, vmax);
    sim_trk = heap_caps_malloc(n * sizeof(simpt_t), MALLOC_CAP_SPIRAM);
    if (sim_trk) sim_trk_n = sim_walk(sim_trk, vmax);
    heap_caps_free(vmax);
    sim_t0 = esp_timer_get_time();
    sim_restart = true;
    guidance_reset();
}

static void sim_go_off_route(void)
{
    if (!sim || !sim_trk || sim_trk_n == 0) return;
    simpt_t cur = sim_trk[((esp_timer_get_time() - sim_t0) / 100000) % sim_trk_n];
    const float v = 30 / 3.6f, len = 400;
    int moving = (int)(len / v * 10), n = moving + 10 * 60;
    simpt_t *trk = heap_caps_malloc(n * sizeof(simpt_t), MALLOC_CAP_SPIRAM);
    if (!trk) return;
    float h = cur.heading * (float)M_PI / 180.0f, m_lon = 111320.0f * cosf(cur.lat * (float)M_PI / 180.0f);
    for (int k = 0; k < n; k++) {
        float d = (k < moving ? k : moving) * v / 10;
        trk[k] = (simpt_t){ cur.lat + d * cosf(h) / 111320.0f, cur.lon + d * sinf(h) / m_lon, k < moving ? v : 0, cur.heading };
    }
    heap_caps_free(sim_trk);
    sim_trk = trk;
    sim_trk_n = n;
    sim_t0 = esp_timer_get_time();
}

static void route_ui_refresh(void)
{
    lv_obj_align(lbl_status, LV_ALIGN_TOP_LEFT, 4, route_on ? 54 : 4);
    if (!route_on) lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
    reload_all();
}

static void sim_stop_keep_route(void)
{
    sim = false;
    heap_caps_free(sim_trk);
    sim_trk = NULL;
    sim_trk_n = 0;
}

static void sim_set(bool on, const char *source)
{
    log_event("SIM %s tu %s", on ? "bat" : "tat", source);
    guidance_reset();
    if (on) {
        if (rt_n < 2) route_load_demo();
        if (rt_n < 2) return;
        route_on = true;
        rt_seg = 0;
        sim = true;
        follow = true;
        lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);
        sim_build_from_route();
    } else {
        sim = false;
        heap_caps_free(sim_trk);
        sim_trk = NULL;
        sim_trk_n = 0;
        if (rt_is_demo) route_unload();
        rt_seg = 0;
    }
    route_ui_refresh();
}

bool nav_route_received(const uint8_t *data, size_t len, uint32_t crc)
{
    if (!map_img) return false;
    rpt_t *pts;
    rstep_t *steps;
    int n, ns;
    if (!route_parse(data, len, &pts, &n, &steps, &ns)) return false;
    lvgl_port_lock(0);
    rpt_t *old_pts = rt_pts;
    rstep_t *old_steps = rt_steps;
    rt_pts = pts; rt_n = n;
    rt_steps = steps; rt_nsteps = ns;
    rt_seg = 0; rt_crc = crc;
    rt_is_demo = false;
    route_on = true;
    guidance_reset();
    if (sim) sim_build_from_route();
    route_ui_refresh();
    lvgl_port_unlock();
    heap_caps_free(old_pts);
    heap_caps_free(old_steps);
    hw_play_chime(CHIME_TURN_SOON);
    log_event("nhan tuyen BLE: %u B; %d diem; %.0f m", (unsigned)len, n, pts[n - 1].cum);
    return true;
}

void nav_control(uint8_t cmd)
{
    if (!map_img) return;
    log_event("lenh BLE %d", cmd);
    lvgl_port_lock(0);
    switch (cmd) {
    case CMD_START: route_on = rt_n >= 2; rt_seg = 0; guidance_reset(); break;
    case CMD_STOP:  route_on = false; guidance_reset(); break;
    case CMD_CLEAR:
        if (sim) sim_set(false, "BLE lenh 03");
        route_unload();
        break;
    case CMD_SIM_ON:  sim_set(true, "BLE lenh 04"); break;
    case CMD_SIM_OFF: sim_set(false, "BLE lenh 05"); break;
    case CMD_SIM_OFF_ROUTE: sim_go_off_route(); break;
    default: break;
    }
    route_ui_refresh();
    lvgl_port_unlock();
}

void nav_get_status(nav_status_t *st)
{
    taskENTER_CRITICAL(&nav_lock);
    *st = nav_st;
    taskEXIT_CRITICAL(&nav_lock);
    st->version = 1;
    st->flags = (gps.fix_ok && gps.fix_type >= 2 ? NAV_FLAG_GPS_FIX : 0) | (sim ? NAV_FLAG_SIM : 0) |
                (rt_n >= 2 ? NAV_FLAG_ROUTE_LOADED : 0) | (route_on ? NAV_FLAG_ROUTE_ACTIVE : 0);
    st->route_crc = rt_crc;
    if (theme_night) st->flags |= NAV_FLAG_NIGHT;
    st->reserved = (uint8_t)hw_battery_percent();
}

// ---------- Ghép 3x3 tile bản đồ ----------
static void layout_tiles(void)
{
    double left = cx - MARK_X, top = cy - MARK_Y;
    int tx0 = (int)floor((cx - COVER_R) / TILE), ty0 = (int)floor((cy - COVER_R) / TILE);
    int max_t = 1 << zoom;
    int lz = (use_lz4 ? 1 : 0) | (theme_night ? 2 : 0);

    double z14 = pow(2, zoom - 14) * TILE;
    int wx = (int)floor(cx / z14), wy = (int)floor(cy / z14);
    if (wx != st_want_x || wy != st_want_y) {
        st_want_x = wx;
        st_want_y = wy;
        if (loader_handle) xTaskNotifyGive(loader_handle);
    }

    comp_tx0 = tx0;
    comp_ty0 = ty0;
    int px = (int)lround(tx0 * TILE - left), py = (int)lround(ty0 * TILE - top);
    lv_obj_set_pos(map_img, px, py);
    lv_image_set_pivot(map_img, MARK_X - px, MARK_Y - py);
    lv_image_set_rotation(map_img, map_rot);

    bool changed = false;
    xSemaphoreTake(cache_mtx, portMAX_DELAY);
    req_n = 0;
    vis_n = 0;
    for (int j = 0; j < GRID_H; j++) {
        for (int i = 0; i < GRID_W; i++) {
            int k = j * GRID_W + i;
            int key[4] = { lz, zoom, tx0 + i, ty0 + j };
            uint16_t *dst = comp_buf + j * TILE * COMP_W + i * TILE;
            bool inside = key[2] >= 0 && key[3] >= 0 && key[2] < max_t && key[3] < max_t;
            tile_t *t = inside ? cache_find(key) : NULL;
            if (inside) memcpy(vis[vis_n++], key, sizeof(key));

            if (t && t->state == T_READY) {
                t->last_use = ++use_tick;
                if (!key_eq(tile_key[k], key)) {
                    const uint16_t *src = (const uint16_t *)t->buf;
                    for (int row = 0; row < TILE; row++) memcpy(dst + row * COMP_W, src + row * TILE, TILE * 2);
                    memcpy(tile_key[k], key, sizeof(key));
                    changed = true;
                }
                continue;
            }
            if (tile_key[k][0] != -1) {
                comp_fill_grid_tile(dst, theme_night);
                tile_key[k][0] = -1;
                changed = true;
            }
            if (inside && !t) memcpy(req[req_n++], key, sizeof(key));
        }
    }
    for (int y = ty0 - 1; y <= ty0 + GRID_H; y++) {
        for (int x = tx0 - 1; x <= tx0 + GRID_W; x++) {
            if (x >= tx0 && x < tx0 + GRID_W && y >= ty0 && y < ty0 + GRID_H) continue;
            if (x < 0 || y < 0 || x >= max_t || y >= max_t) continue;
            int key[4] = { lz, zoom, x, y };
            if (!cache_find(key) && req_n < MAX_REQ) memcpy(req[req_n++], key, sizeof(key));
        }
    }
    int n = req_n;
    xSemaphoreGive(cache_mtx);
    if (n > 0 && loader_handle) xTaskNotifyGive(loader_handle);
    if (changed) {
        draw_route();
        lv_obj_invalidate(map_img);
        tiles_changed = true;
    }
    update_labels();
}

static void on_tiles_timer(lv_timer_t *t)
{
    if (!tiles_ready) return;
    tiles_ready = false;
    if (sd_ok != sd_ok_shown) update_status();
    layout_tiles();
}

static void reload_all(void)
{
    for (int k = 0; k < NSLOT; k++) tile_key[k][0] = -2;
    layout_tiles();
    update_status();
}

// ---------- Zoom tự động & Tương tác bản đồ ----------
static void on_drag(lv_event_t *e)
{
    if (cur_view != VIEW_MAP) return;
    lv_point_t v;
    lv_indev_get_vect(lv_indev_active(), &v);
    if (v.x == 0 && v.y == 0) return;
    if (follow) {
        follow = false;
        lv_obj_remove_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);
    }
    float a = -map_rot * (float)M_PI / 1800.0f;
    cx -= v.x * cosf(a) - v.y * sinf(a);
    cy -= v.x * sinf(a) + v.y * cosf(a);
    layout_tiles();
}

static void set_zoom(int z)
{
    if (z < ZOOM_MIN || z > ZOOM_MAX || z == zoom) return;
    double f = pow(2, z - zoom);
    cx *= f; cy *= f;
    zoom = z;
    reload_all();
}

#define AUTOZOOM_HYST_KMH   3.0f
#define AUTOZOOM_HOLD_US    5000000
#define AUTOZOOM_MANUAL_US  30000000
static const int AUTOZOOM_Z[3] = { 15, 16, 17 };
static const float AUTOZOOM_BOUND_KMH[2] = { 45, 20 };
static int64_t zoom_manual_t;

static int autozoom_target(float kmh)
{
    int t = -1;
    for (int i = 0; i < 3; i++) if (AUTOZOOM_Z[i] == zoom) t = i;
    if (t < 0) return AUTOZOOM_Z[kmh > AUTOZOOM_BOUND_KMH[0] ? 0 : kmh > AUTOZOOM_BOUND_KMH[1] ? 1 : 2];
    while (t < 2 && kmh < AUTOZOOM_BOUND_KMH[t] - AUTOZOOM_HYST_KMH) t++;
    while (t > 0 && kmh > AUTOZOOM_BOUND_KMH[t - 1]) t--;
    return AUTOZOOM_Z[t];
}

static bool zoom_speed_trusted(const gps_data_t *g)
{
    if (sim) return true;
    if (!g->fix_ok || (g->fix_type != 2 && g->fix_type != 3)) return false;
    if (g->h_acc_m > 30.0f || g->s_acc_mps > 2.0f) return false;
    return true;
}

static void auto_zoom(float kmh, bool trusted, int64_t now)
{
    static int pending = -1;
    static int64_t pending_t;
    if (!trusted || (zoom_manual_t && now - zoom_manual_t < AUTOZOOM_MANUAL_US)) { pending = -1; return; }
    int want = autozoom_target(kmh);
    if (want == zoom) { pending = -1; return; }
    if (want != pending) { pending = want; pending_t = now; return; }
    if (now - pending_t < AUTOZOOM_HOLD_US) return;
    set_zoom(want);
    pending = -1;
}

static void on_zoom_in(lv_event_t *e)  { zoom_manual_t = esp_timer_get_time(); set_zoom(zoom + 1); }
static void on_zoom_out(lv_event_t *e) { zoom_manual_t = esp_timer_get_time(); set_zoom(zoom - 1); }
static void on_follow(lv_event_t *e)   { follow = true; lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN); }
static void on_toggle_mode(lv_event_t *e) { heading_up = !heading_up; lv_label_set_text(lbl_mode, heading_up ? "H" : "N"); }

// ---------- Thanh tên đường ----------
#define STREET_W  (LCD_W - 8)
#define STREET_H  27
static void set_street_text(const char *st)
{
    lv_point_t sz;
    const lv_font_t *f = &font_vn_16;
    lv_text_get_size(&sz, st, f, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    if (sz.x > STREET_W) {
        f = &font_vn_14;
        lv_text_get_size(&sz, st, f, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    }
    lv_obj_set_style_text_font(lbl_street, f, 0);
    lv_label_set_long_mode(lbl_street, sz.x > STREET_W ? LV_LABEL_LONG_SCROLL_CIRCULAR : LV_LABEL_LONG_CLIP);
    lv_label_set_text_static(lbl_street, st);
}

static void smooth_heading(float target)
{
    float d = fmodf(target - disp_heading + 540.0f, 360.0f) - 180.0f;
    disp_heading = fmodf(disp_heading + d * 0.25f + 360.0f, 360.0f);
}

static bool apply_rotation(void)
{
    int rot = heading_up ? ((3600 - (int)lroundf(disp_heading * 10)) % 3600) : 0;
    int arrow_rot = heading_up ? 0 : (int)lroundf(disp_heading * 10);
    if (lv_obj_get_style_transform_rotation(arrow, 0) != arrow_rot) {
        lv_obj_set_style_transform_rotation(arrow, arrow_rot, 0);
    }
    if (map_rot >= 0) {
        int d = abs(rot - map_rot);
        if (d > 1800) d = 3600 - d;
        if (d < ROT_STEP) return false;
    }
    map_rot = rot;
    return true;
}

// ---------- Cập nhật Trip Computer & ODO ----------
static void trip_update(const gps_data_t *g, int64_t now)
{
    static int64_t last_t;
    if (!g->have_pos) { last_t = now; return; }
    float kmh = g->speed_mps * 3.6f;
    if (kmh < 2.0f) kmh = 0.0f;
    if (kmh > trip.max_kmh && kmh < 220.0f) trip.max_kmh = kmh;

    if (last_t && kmh >= 3.0f) {
        int64_t dt = now - last_t;
        if (dt > 0 && dt < 3000000) trip.move_us += dt;
    }
    last_t = now;

    if (trip.has_last) {
        float d = dist_m((float)trip.last_lat, (float)trip.last_lon, (float)g->lat, (float)g->lon);
        // Lọc nhiễu đứng yên (<2 m) và bước nhảy bất thường (>300 m)
        if (d >= 2.0f && d < 300.0f && kmh >= 2.0f) {
            trip.trip_m += d;
            if (!sim) {
                trip.odo_m += d;
                if (trip.odo_m - trip.odo_saved_m >= 500.0) app_prefs_save_odo();
            }
            trip.last_lat = g->lat;
            trip.last_lon = g->lon;
        } else if (d >= 300.0f) {
            trip.last_lat = g->lat;
            trip.last_lon = g->lon;
        }
    } else {
        trip.last_lat = g->lat;
        trip.last_lon = g->lon;
        trip.has_last = true;
    }
}

// ---------- Cập nhật giao diện Trung tâm Điều khiển & HUD & Thanh trạng thái ----------
static lv_obj_t *theme_btns[8];
static int theme_btn_n;
static lv_obj_t *theme_box, *theme_unit, *theme_attr;

static void update_menu_content(const gps_data_t *g, const gps_diag_t *d)
{
    if (!menu_panel || lv_obj_has_flag(menu_panel, LV_OBJ_FLAG_HIDDEN)) return;

    // Tab 0: Kiểm tra kết nối GPS chuyên sâu
    if (cur_menu_tab == 0) {
        uint32_t col = 0x0284C7;
        const char *badge = "ĐANG DÒ 4 CHÂN GPS...";
        switch (d->link_state) {
        case GPS_LINK_FIXED:
            col = 0x16A34A;
            badge = (g->fix_type >= 3) ? "ĐÃ NỐI GPS - FIX 3D OK" : "ĐÃ NỐI GPS - FIX 2D OK";
            break;
        case GPS_LINK_CONNECTED:
            col = 0x0284C7;
            badge = "ĐÃ NỐI GPS - CHỜ KHÓA VỆ TINH";
            break;
        case GPS_LINK_RAW_ONLY:
            col = 0xD97706;
            badge = "CÓ TÍN HIỆU - ĐANG KHỚP BAUD";
            break;
        case GPS_LINK_PROBING:
            col = 0x0284C7;
            badge = "ĐANG DÒ 4 CHÂN GPS...";
            break;
        case GPS_LINK_DISCONNECTED:
            col = 0xDC2626;
            badge = "CHƯA NỐI GPS (0 BYTE)";
            break;
        }
        lv_obj_set_style_bg_color(gps_badge, lv_color_hex(col), 0);
        lv_label_set_text(gps_badge_lbl, badge);

        int snr = g->cno_max > 50 ? 50 : g->cno_max;
        lv_bar_set_value(gps_snr_bar, snr, LV_ANIM_OFF);
        uint32_t bar_col = snr >= 32 ? 0x22C55E : snr >= 18 ? 0xF59E0B : 0xEF4444;
        lv_obj_set_style_bg_color(gps_snr_bar, lv_color_hex(bar_col), LV_PART_INDICATOR);
        lv_label_set_text_fmt(gps_snr_lbl, "Sóng %d dB", g->cno_max);

        if (d->link_state == GPS_LINK_FIXED || d->link_state == GPS_LINK_CONNECTED) {
            lv_label_set_text_fmt(gps_info1, "Cổng: %s IO%d%s - %d - %s (%lu câu)",
                                  d->port_label, d->rx_pin, d->swapped ? " đảo" : "",
                                  d->baud, d->proto, (unsigned long)d->valid_frames);
            lv_label_set_text_fmt(gps_info2, "VT: Dùng %d / Thấy %d | Sai số %.0fm | Cao %.0fm",
                                  g->num_sv, g->sv_view, g->h_acc_m, g->alt_m);
            if (d->link_state == GPS_LINK_FIXED && g->have_pos) {
                lv_label_set_text_fmt(gps_info3, "%.5f, %.5f | Giờ VN %02d:%02d",
                                      g->lat, g->lon, (g->hour + 7) % 24, g->min);
            } else if (g->sv_view == 0) {
                lv_label_set_text(gps_info3, "Dây GPS tốt! Mang ăng-ten ra ngoài trời thoáng");
            } else {
                lv_label_set_text_fmt(gps_info3, "Đã thấy %d vệ tinh - giữ yên chờ khóa tọa độ", g->sv_view);
            }
        } else if (d->link_state == GPS_LINK_RAW_ONLY) {
            lv_label_set_text_fmt(gps_info1, "IO%d có %lu B thô - đang thử %d baud",
                                  d->rx_pin, (unsigned long)d->raw_bytes, d->baud);
            lv_label_set_text(gps_info2, "Phát hiện tín hiệu UART, chưa khớp gói NMEA/UBX");
            lv_label_set_text(gps_info3, "Kiểm tra dây GND chung hoặc bấm Dò lại");
        } else if (d->link_state == GPS_LINK_PROBING) {
            lv_label_set_text_fmt(gps_info1, "Đang dò %s IO%d%s @ %d baud (%lu B)",
                                  d->port_label, d->rx_pin, d->swapped ? " đảo" : "",
                                  d->baud, (unsigned long)d->raw_bytes);
            lv_label_set_text(gps_info2, "Tự động kiểm tra 4 chân IO44, IO14, IO43, IO21");
            lv_label_set_text(gps_info3, "Chế độ chỉ đọc RX an toàn kể cả cắm ngược dây");
        } else {
            lv_label_set_text(gps_info1, "0 byte trên cả 4 chân IO44, IO14, IO43, IO21");
            lv_label_set_text(gps_info2, "Đấu dây: GPS TX -> IO44 (hoặc IO14) + GND chung");
            lv_label_set_text(gps_info3, "Kiểm tra nguồn 5V/3.3V cấp cho module GPS");
        }
        lv_label_set_text(gps_btn_sim_lbl, sim ? "Tắt SIM" : "Chạy SIM");
    }

    // Tab 1: Radar & Chống trộm
    if (cur_menu_tab == 1) {
        bool det = hw_radar_human_detected();
        bool armed = hw_radar_is_armed();
        bool alrm = hw_radar_is_alarming();
        if (alrm) {
            lv_obj_set_style_bg_color(rad_badge, lv_color_hex(0xDC2626), 0);
            lv_label_set_text(rad_badge_lbl, "CẢNH BÁO! ĐANG HÚ CÒI CHỐNG TRỘM");
        } else if (det) {
            lv_obj_set_style_bg_color(rad_badge, lv_color_hex(0xEA580C), 0);
            lv_label_set_text(rad_badge_lbl, armed ? "PHÁT HIỆN NGƯỜI - ĐÃ KHÓA" : "RADAR IO3: PHÁT HIỆN NGƯỜI");
        } else {
            lv_obj_set_style_bg_color(rad_badge, lv_color_hex(armed ? 0x16A34A : 0x334155), 0);
            lv_label_set_text(rad_badge_lbl, armed ? "ĐÃ KHÓA CHỐNG TRỘM - AN TOÀN" : "RADAR IO3: VẮNG NGƯỜI (ĐANG MỞ)");
        }
        lv_obj_set_style_bg_color(rad_arm_btn, lv_color_hex(armed ? 0xDC2626 : 0x16A34A), 0);
        lv_label_set_text(rad_arm_lbl, armed ? "Tắt khóa trộm" : "Bật khóa trộm");
        lv_obj_set_style_bg_color(rad_siren_btn, lv_color_hex(alrm ? 0xEF4444 : 0x0284C7), 0);
        lv_label_set_text(rad_siren_lbl, alrm ? "TẮT CÒI NGAY" : "Thử còi (2.5s)");
        lv_label_set_text_fmt(rad_tone_lbl, "Còi: %s", hw_alarm_tone_label());
        lv_label_set_text_fmt(rad_vol_lbl, "Âm: %s", hw_alarm_vol_label());
        lv_label_set_text_fmt(rad_dur_lbl, "Hú: %us", (unsigned)hw_alarm_get_duration_sec());
    }

    // Tab 2: Xe & Điểm ghim
    if (cur_menu_tab == 2) {
        bool lon = hw_light_get();
        lv_obj_set_style_bg_color(veh_light_btn, lv_color_hex(lon ? 0xF59E0B : 0x334155), 0);
        lv_label_set_text(veh_light_lbl, lon ? "Đèn IO2: ĐANG BẬT" : "Đèn IO2: ĐANG TẮT");
        lv_label_set_text_fmt(veh_trip_lbl, "Chuyến: %.2f km | Max: %.0f | ODO: %.1f km",
                              trip.trip_m / 1000.0, trip.max_kmh, trip.odo_m / 1000.0);
        for (int i = 0; i < MAX_WAYPOINTS; i++) {
            if (waypoints[i].valid) {
                char dstr[24] = "--";
                if (g->have_pos) fmt_dist(dstr, sizeof(dstr), dist_m((float)g->lat, (float)g->lon,
                                                                     (float)waypoints[i].lat, (float)waypoints[i].lon));
                lv_label_set_text_fmt(wp_row_lbl[i], "%s (%s)", WP_NAMES[i], dstr);
            } else {
                lv_label_set_text_fmt(wp_row_lbl[i], "%s (chưa ghim)", WP_NAMES[i]);
            }
            lv_label_set_text(wp_go_btn_lbl[i], active_wp == i ? "Hủy" : "Về");
        }
    }

    // Tab 3: Cài đặt & Hệ thống
    if (cur_menu_tab == 3) {
        lv_label_set_text(cfg_theme_lbl, theme_night ? "Nền: Đêm" : "Nền: Ngày");
        lv_label_set_text(cfg_autonight_lbl, auto_night ? "Tự đêm: BẬT" : "Tự đêm: TẮT");
        lv_label_set_text(cfg_sound_lbl, hw_nav_sound_enabled() ? "Loa rẽ: BẬT" : "Loa rẽ: TẮT");
        if (speed_limit_kmh) lv_label_set_text_fmt(cfg_spd_lbl, "Báo >%d", speed_limit_kmh);
        else lv_label_set_text(cfg_spd_lbl, "Báo tốc: Tắt");
        lv_label_set_text(cfg_led_lbl, hw_led_enabled() ? "LED: BẬT" : "LED: TẮT");

        int mv = hw_battery_mv(), pct = hw_battery_percent();
        lv_label_set_text_fmt(cfg_sys_lbl,
                              "Novara Pro v2.0 | Pin %d%% (%d.%02dV)\n"
                              "SD: %s (%d gói tỉnh) | Loa: %s | Cảm ứng: %s\n"
                              "RAM: %u KB | PSRAM: %u KB | BLE: %s",
                              pct, mv / 1000, (mv % 1000) / 10,
                              sd_ok ? "OK" : "Không có", navmap_n,
                              hw_audio_is_ready() ? "ES8311" : "Lỗi",
                              hw_touch_is_ready() ? "OK" : "Lỗi",
                              (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                              (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
                              ble_nav_connected() ? "Đã nối" : "Chờ");
    }
}

static void update_hud(const gps_data_t *g, const gps_diag_t *d)
{
    if (cur_view != VIEW_HUD || !hud_layer) return;

    float kmh = g->have_pos ? g->speed_mps * 3.6f : 0.0f;
    if (kmh < 1.5f) kmh = 0.0f;
    int spd = (int)lroundf(kmh);
    bool over = (speed_limit_kmh > 0 && spd > speed_limit_kmh);

    lv_arc_set_value(hud_arc, spd > 120 ? 120 : spd);
    uint32_t arc_col = over ? 0xEF4444 : (spd >= 60 ? 0xF59E0B : (spd >= 30 ? 0x22C55E : 0x38BDF8));
    lv_obj_set_style_arc_color(hud_arc, lv_color_hex(arc_col), LV_PART_INDICATOR);
    lv_obj_set_style_text_color(hud_speed_lbl, lv_color_hex(over ? 0xFF4444 : 0xFFFFFF), 0);

    if (g->have_pos) lv_label_set_text_fmt(hud_speed_lbl, "%d", spd);
    else lv_label_set_text(hud_speed_lbl, "--");

    if (speed_limit_kmh) lv_label_set_text_fmt(hud_limit_lbl, over ? "QUÁ %d!" : "GH %d", speed_limit_kmh);
    else lv_label_set_text(hud_limit_lbl, "km/h");

    lv_label_set_text(hud_dir_lbl, compass_dir_vn(disp_heading));
    lv_label_set_text_fmt(hud_deg_lbl, "%d deg", ((int)lroundf(disp_heading) % 360 + 360) % 360);

    if (g->year >= 2020) {
        lv_label_set_text_fmt(hud_time_lbl, "%02d:%02d VN", (g->hour + 7) % 24, g->min);
    } else {
        lv_label_set_text(hud_time_lbl, sim ? "CHẠY SIM" : "--:-- VN");
    }

    const char *gst = (d->link_state == GPS_LINK_FIXED) ? "GPS OK" :
                      (d->link_state == GPS_LINK_CONNECTED) ? "Chờ VT" :
                      (d->link_state == GPS_LINK_DISCONNECTED) ? "NO GPS" : "Dò GPS";
    lv_label_set_text_fmt(hud_meta_lbl, "%s (%d/%d) | Cao %.0fm | Pin %d%%",
                          gst, g->num_sv, g->sv_view, g->alt_m, hw_battery_percent());

    float avg_kmh = (trip.move_us > 3000000) ? (float)(trip.trip_m / (trip.move_us / 1e6) * 3.6) : 0.0f;
    lv_label_set_text_fmt(hud_trip_val, "%.2f", trip.trip_m / 1000.0);
    lv_label_set_text_fmt(hud_max_val, "%.0f", trip.max_kmh);
    lv_label_set_text_fmt(hud_avg_val, "%.0f", avg_kmh);
    lv_label_set_text_fmt(hud_odo_val, "%.1f", trip.odo_m / 1000.0);

    // Thanh dẫn đường trên HUD (ưu tiên tuyến BLE/SIM -> rồi tới Điểm ghim)
    if (route_on && hud_nav_summary[0]) {
        lv_obj_remove_flag(hud_nav_bar, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(hud_nav_bar, lv_color_hex(0x1D4ED8), 0);
        lv_label_set_text(hud_nav_lbl, hud_nav_summary);
    } else if (active_wp >= 0 && active_wp < MAX_WAYPOINTS && waypoints[active_wp].valid && g->have_pos) {
        char dbuf[24];
        float dm = dist_m((float)g->lat, (float)g->lon, (float)waypoints[active_wp].lat, (float)waypoints[active_wp].lon);
        float brg = bearing_deg((float)g->lat, (float)g->lon, (float)waypoints[active_wp].lat, (float)waypoints[active_wp].lon);
        fmt_dist(dbuf, sizeof(dbuf), dm);
        lv_obj_remove_flag(hud_nav_bar, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(hud_nav_bar, lv_color_hex(0xB45309), 0);
        lv_label_set_text_fmt(hud_nav_lbl, "Về %s: %s - Hướng %s (%d)", WP_NAMES[active_wp], dbuf,
                              compass_dir_vn(brg), (int)lroundf(brg));
    } else {
        lv_obj_add_flag(hud_nav_bar, LV_OBJ_FLAG_HIDDEN);
    }

    if (hud_light_btn_lbl) {
        bool lon = hw_light_get();
        lv_label_set_text(hud_light_btn_lbl, lon ? "Đèn BẬT" : "Đèn");
        lv_obj_set_style_bg_color(hud_btn_light, lv_color_hex(lon ? 0xD97706 : 0x1E293B), 0);
    }
}

static void update_status(void)
{
    sd_ok_shown = sd_ok;
    hw_battery_poll(NULL, NULL);

    taskENTER_CRITICAL(&gps_lock);
    gps_data_t g = gps;
    gps_diag_t d = gps_diag;
    taskEXIT_CRITICAL(&gps_lock);

    bool fix3d = g.fix_ok && (g.fix_type == 3 || g.fix_type == 4);
    bool fix2d = g.fix_ok && g.fix_type == 2;
    uint32_t gps_col = 0x909090;
    if (fix3d) {
        gps_col = 0x40E060;
        lv_label_set_text_fmt(st_sv, "%d", g.num_sv);
    } else if (fix2d) {
        gps_col = 0xFFA030;
        lv_label_set_text_fmt(st_sv, "%d", g.num_sv);
    } else if (d.link_state == GPS_LINK_CONNECTED) {
        gps_col = 0x38BDF8;
        lv_label_set_text_fmt(st_sv, "0/%d", g.sv_view);
    } else if (d.link_state == GPS_LINK_RAW_ONLY) {
        gps_col = 0xFFA030;
        lv_label_set_text(st_sv, "BAUD");
    } else if (d.link_state == GPS_LINK_PROBING) {
        gps_col = 0x38BDF8;
        lv_label_set_text(st_sv, "DO");
    } else {
        gps_col = 0xFF4848;
        lv_label_set_text(st_sv, "NO GPS");
    }

    lv_obj_set_style_text_color(st_gps, lv_color_hex(gps_col), 0);
    lv_obj_set_style_text_color(st_sv, lv_color_hex(d.link_state == GPS_LINK_DISCONNECTED ? 0xFF6060 : 0xFFFFFF), 0);
    if (btn_menu_quick) {
        lv_obj_set_style_border_width(btn_menu_quick, 2, 0);
        lv_obj_set_style_border_color(btn_menu_quick, lv_color_hex(gps_col), 0);
    }

    if (sim) lv_obj_remove_flag(st_sim, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(st_sim, LV_OBJ_FLAG_HIDDEN);

    lv_obj_set_style_text_color(st_ble, lv_color_hex(ble_nav_connected() ? 0x40A0FF : 0x606060), 0);

    // Huy hiệu Radar chống trộm trên thanh trạng thái
    if (hw_radar_is_alarming() || hw_radar_human_detected()) {
        lv_obj_remove_flag(st_rad, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(st_rad, lv_color_hex(0xDC2626), 0);
        lv_label_set_text(st_rad, "RAD!");
    } else if (hw_radar_is_armed()) {
        lv_obj_remove_flag(st_rad, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(st_rad, lv_color_hex(0x16A34A), 0);
        lv_label_set_text(st_rad, "LOCK");
    } else {
        lv_obj_add_flag(st_rad, LV_OBJ_FLAG_HIDDEN);
    }

    if (log_active) lv_obj_remove_flag(st_log, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(st_log, LV_OBJ_FLAG_HIDDEN);

    int pct = hw_battery_percent();
    lv_label_set_text_fmt(st_bat, "%d%%", pct);
    lv_obj_set_style_text_color(st_bat, lv_color_hex(pct < 20 ? 0xFF5050 : 0xB0E0B0), 0);

    // Thanh nhắc gọn khi chưa có gói bản đồ SD (chỉ hiện ở chế độ bản đồ khi chưa nạp được tile nào)
    if (sd_hint_bar) {
        if (cur_view == VIEW_MAP && (!sd_ok || (navmap_n == 0 && !any_sd_tile_loaded)) && !route_on) {
            lv_obj_remove_flag(sd_hint_bar, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(lv_obj_get_child(sd_hint_bar, 0),
                              !sd_ok ? "Chưa có thẻ SD - Bấm MENU -> Chạy SIM / HUD"
                                     : "Chép /nav_map_<tỉnh> vào thẻ SD để hiện bản đồ");
        } else {
            lv_obj_add_flag(sd_hint_bar, LV_OBJ_FLAG_HIDDEN);
        }
    }

    // Dải chỉ hướng tới Điểm ghim trên màn hình Bản đồ (khi không có tuyến BLE)
    if (wp_banner) {
        if (cur_view == VIEW_MAP && !route_on && active_wp >= 0 && active_wp < MAX_WAYPOINTS &&
            waypoints[active_wp].valid && (g.have_pos || sim)) {
            double lat = g.have_pos ? g.lat : START_LAT;
            double lon = g.have_pos ? g.lon : START_LON;
            float dm = dist_m((float)lat, (float)lon, (float)waypoints[active_wp].lat, (float)waypoints[active_wp].lon);
            float brg = bearing_deg((float)lat, (float)lon, (float)waypoints[active_wp].lat, (float)waypoints[active_wp].lon);
            char dbuf[24];
            fmt_dist(dbuf, sizeof(dbuf), dm);
            lv_label_set_text_fmt(wp_banner_lbl, "Về %s: %s - %s (%d)", WP_NAMES[active_wp], dbuf,
                                  compass_dir_vn(brg), (int)lroundf(brg));
            lv_obj_remove_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);
        }
    }

    // Điều khiển LED trạng thái RGB WS2812 trên GPIO42
    static int led_phase;
    led_phase++;
    if (hw_radar_is_alarming()) {
        hw_led_set_rgb((led_phase & 1) ? 40 : 15, (led_phase & 1) ? 0 : 15, (led_phase & 1) ? 0 : 25);
    } else if (fix3d || sim) {
        hw_led_set_rgb(0, 14, 4);
    } else if (d.link_state == GPS_LINK_CONNECTED || d.link_state == GPS_LINK_RAW_ONLY) {
        hw_led_set_rgb(20, 10, 0);
    } else if (d.link_state == GPS_LINK_DISCONNECTED) {
        hw_led_set_rgb((led_phase & 1) ? 24 : 0, 0, 0);
    } else {
        hw_led_set_rgb(0, 10, 22);
    }

    update_hud(&g, &d);
    update_menu_content(&g, &d);
}

// ---------- Vòng lặp 30 Hz theo dõi GPS + Nút BOOT + Quá tốc độ + Tự động đêm ----------
static void on_follow_timer(lv_timer_t *t)
{
    static uint32_t last_cnt;
    static int64_t last_status, last_street, last_log, last_over_chime;
    static const char *shown_street;
    int64_t now = esp_timer_get_time();

    // 1. Xử lý nút BOOT vật lý (GPIO0) tiện dụng khi đeo găng tay
    boot_btn_evt_t bevt = hw_boot_btn_poll();
    if (bevt == BTN_EVT_SHORT) {
        if (menu_panel && !lv_obj_has_flag(menu_panel, LV_OBJ_FLAG_HIDDEN)) {
            menu_close();
            set_view_mode(VIEW_MAP);
        } else if (cur_view == VIEW_MAP) {
            set_view_mode(VIEW_HUD);
        } else {
            menu_open_tab(0);
        }
    } else if (bevt == BTN_EVT_LONG) {
        hw_light_set(!hw_light_get());
        hw_play_chime(CHIME_ARMED);
        update_status();
    }

    // 2. Lấy dữ liệu GPS (hoặc SIM)
    taskENTER_CRITICAL(&gps_lock);
    gps_data_t g = gps;
    taskEXIT_CRITICAL(&gps_lock);
    if (sim) sim_fill(&g, now);

    // 3. Tự động chuyển Đêm/Ngày theo giờ GPS Việt Nam (18:00 - 05:30)
    if (auto_night && !sim && g.year >= 2020) {
        int vn_min = ((g.hour + 7) % 24) * 60 + g.min;
        bool want_night = (vn_min >= 18 * 60 || vn_min < 5 * 60 + 30);
        if (want_night != theme_night) {
            theme_night = want_night;
            xSemaphoreTake(cache_mtx, portMAX_DELAY);
            for (int i = 0; i < CACHE_N; i++) if (cache[i].state != T_LOADING) cache[i].state = T_FREE;
            req_n = 0;
            xSemaphoreGive(cache_mtx);
            theme_apply();
            reload_all();
        }
    }

    // 4. Cập nhật trạng thái mỗi 500 ms
    if (now - last_status > 500000) {
        last_status = now;
        trip_update(&g, now);
        update_status();
        update_guidance(&g, now);
    }

    // 5. Cập nhật tên đường đang đi mỗi 500 ms
    if (now - last_street > 500000) {
        last_street = now;
        const char *st = g.have_pos ? current_street(g.lat, g.lon, g.heading, g.speed_mps >= HEAD_MIN_MPS) : NULL;
        if (st != shown_street) {
            shown_street = st;
            if (st) {
                set_street_text(st);
                if (cur_view == VIEW_MAP) lv_obj_remove_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    // 6. Ghi log chuyến đi 2 lần/giây
    if (now - last_log > 500000) {
        last_log = now;
        char line[LOG_LINE_MAX], utc[24] = "", stname[40] = "";
        if (g.year >= 2020) snprintf(utc, sizeof(utc), "%04u-%02u-%02uT%02u:%02u:%02uZ", g.year, g.month, g.day, g.hour, g.min, g.sec);
        if (shown_street) {
            strncpy(stname, shown_street, sizeof(stname) - 1);
            for (char *c = stname; *c; c++) if (*c == ',' || *c == '"') *c = ';';
        }
        taskENTER_CRITICAL(&nav_lock);
        nav_status_t ns = nav_st;
        taskEXIT_CRITICAL(&nav_lock);
        snprintf(line, sizeof(line), "P,%lld,%s,%u,%u,%.1f,%.7f,%.7f,%.1f,%.1f,%d,%d,%d,%08lx,%u,%d,%.1f,%d,%lu,%lu,%d,%u,%u,%u,%u,%.1f,%s,\n",
                 now / 1000, utc, g.fix_type, g.num_sv, g.h_acc_m, g.have_pos ? g.lat : 0, g.have_pos ? g.lon : 0,
                 g.have_pos ? g.speed_mps * 3.6f : 0, g.have_pos ? g.heading : 0, sim, ble_nav_connected(), route_on,
                 (unsigned long)rt_crc, ns.state, route_on ? rt_seg : -1, nav_route_dist,
                 ns.next_step == 0xFFFF ? -1 : ns.next_step, (unsigned long)ns.dist_next_m, (unsigned long)ns.remain_m,
                 fps_now, (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
                 g.sv_view, g.cno_max, g.cno_mean, stname);
        log_put(line);
    }

    if (!g.have_pos) return;

    // 7. Hiển thị tốc độ + Cảnh báo vượt tốc độ
    uint32_t cnt = sim ? (uint32_t)((now - sim_t0) / 100000) : hnr_count;
    if (cnt != last_cnt) {
        last_cnt = cnt;
        float kmh = g.speed_mps * 3.6f;
        if (kmh < 1.5f) kmh = 0;
        int spd = (int)lroundf(kmh);
        lv_label_set_text_fmt(lbl_speed, "%d", spd);
        if (lbl_trip_mini) lv_label_set_text_fmt(lbl_trip_mini, "%.1fkm", trip.trip_m / 1000.0);

        bool over = (speed_limit_kmh > 0 && spd > speed_limit_kmh);
        lv_obj_set_style_bg_color(theme_box, over ? lv_color_hex(0xDC2626) : lv_color_black(), 0);
        if (over && now - last_over_chime > 12000000) {
            last_over_chime = now;
            hw_play_chime(CHIME_OVERSPEED);
        }
        if (follow) auto_zoom(kmh, zoom_speed_trusted(&g), now);
    }

    if (cur_view != VIEW_MAP) return;

    if (g.speed_mps >= HEAD_MIN_MPS) smooth_heading(g.heading);
    bool rot_changed = apply_rotation();
    if (!follow) {
        if (rot_changed) layout_tiles();
        return;
    }

    // 8. Nội suy mượt vị trí xe ở 30 Hz
    float dt = (now - g.t_us) / 1e6f;
    if (dt < 0) dt = 0;
    if (dt > gps_interp_s) dt = gps_interp_s;
    double lat = g.lat, lon = g.lon;
    if (g.speed_mps >= HEAD_MIN_MPS && dt > 0) {
        double d = g.speed_mps * dt, hr = g.heading * M_PI / 180.0;
        lat += d * cos(hr) / 111320.0;
        lon += d * sin(hr) / (111320.0 * cos(g.lat * M_PI / 180.0));
    }
    double nx, ny;
    latlon_to_px(lat, lon, zoom, &nx, &ny);
    if (!rot_changed && fabs(nx - cx) < 0.5 && fabs(ny - cy) < 0.5) return;
    cx = nx; cy = ny;
    layout_tiles();
}

static void on_refr_start(lv_event_t *e) { refr_start = esp_timer_get_time(); }

static void on_refr_ready(lv_event_t *e)
{
    static int sec_frames, sec_sum_ms;
    static int64_t sec_start;
    int64_t now = esp_timer_get_time();
    int ms = (int)((now - refr_start) / 1000);
    if (sec_frames++ == 0) sec_start = refr_start;
    sec_sum_ms += ms;
    if (now - sec_start > 1000000) {
        fps_now = (int)(sec_frames * 1e6f / (now - sec_start) + 0.5f);
        frame_avg_ms = sec_sum_ms / sec_frames;
        sec_frames = sec_sum_ms = 0;
    }
    if (!tiles_changed) return;
    last_frame_ms = ms;
    tiles_changed = false;
}

// ---------- Chuyển chế độ & Sự kiện Menu 4 Tab ----------
static void set_view_mode(int view)
{
    cur_view = view;
    if (view == VIEW_HUD) {
        lv_obj_remove_flag(hud_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);
        if (sd_hint_bar) lv_obj_add_flag(sd_hint_bar, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(hud_layer, LV_OBJ_FLAG_HIDDEN);
        reload_all();
    }
    update_status();
}

static void menu_select_tab(int tab)
{
    if (tab < 0 || tab > 3) tab = 0;
    cur_menu_tab = tab;
    for (int i = 0; i < 4; i++) {
        if (i == tab) {
            lv_obj_remove_flag(tab_pages[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(tab_btns[i], lv_color_hex(0x0284C7), 0);
        } else {
            lv_obj_add_flag(tab_pages[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(tab_btns[i], lv_color_hex(0x1E293B), 0);
        }
    }
    update_status();
}

static void menu_open_tab(int tab)
{
    if (!menu_panel) return;
    lv_obj_remove_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(menu_panel);
    menu_select_tab(tab);
}

static void menu_close(void)
{
    if (menu_panel) lv_obj_add_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);
}

static void on_open_gps_tab(lv_event_t *e)  { menu_open_tab(0); }
static void on_open_menu_btn(lv_event_t *e)
{
    if (menu_panel && !lv_obj_has_flag(menu_panel, LV_OBJ_FLAG_HIDDEN)) menu_close();
    else menu_open_tab(cur_menu_tab);
}
static void on_close_menu_btn(lv_event_t *e) { menu_close(); }
static void on_tab_click(lv_event_t *e) { menu_select_tab((int)(intptr_t)lv_event_get_user_data(e)); }
static void on_switch_hud(lv_event_t *e) { menu_close(); set_view_mode(VIEW_HUD); }
static void on_switch_map(lv_event_t *e) { menu_close(); set_view_mode(VIEW_MAP); }

static void on_gps_rescan(lv_event_t *e) { gps_request_rescan(); update_status(); }
static void on_toggle_sim(lv_event_t *e) { sim_set(!sim, "nut SIM"); update_status(); }
static void on_toggle_light(lv_event_t *e) { hw_light_set(!hw_light_get()); update_status(); }
static void on_radar_arm(lv_event_t *e) { hw_radar_set_armed(!hw_radar_is_armed()); update_status(); }
static void on_radar_siren(lv_event_t *e)
{
    if (hw_radar_is_alarming()) hw_radar_silence();
    else hw_radar_test_siren(2500);
    update_status();
}
static void on_rad_tone(lv_event_t *e) { hw_alarm_cycle_tone(); update_status(); }
static void on_rad_vol(lv_event_t *e)  { hw_alarm_cycle_vol(); update_status(); }
static void on_rad_dur(lv_event_t *e)  { hw_alarm_cycle_duration(); update_status(); }

static void on_reset_trip(lv_event_t *e)
{
    trip.trip_m = 0;
    trip.max_kmh = 0;
    trip.move_us = 0;
    hw_play_chime(CHIME_ARMED);
    update_status();
}

static void on_reset_odo(lv_event_t *e)
{
    trip.odo_m = 0;
    app_prefs_save_odo();
    update_status();
}

static void save_current_waypoint(int idx)
{
    if (idx < 0 || idx >= MAX_WAYPOINTS) return;
    taskENTER_CRITICAL(&gps_lock);
    gps_data_t g = gps;
    taskEXIT_CRITICAL(&gps_lock);
    double lat, lon;
    if (g.have_pos) { lat = g.lat; lon = g.lon; }
    else px_to_latlon(cx, cy, zoom, &lat, &lon);
    waypoints[idx].valid = true;
    waypoints[idx].lat = lat;
    waypoints[idx].lon = lon;
    app_prefs_save_wp(idx);
    hw_play_chime(CHIME_TURN_SOON);
    reload_all();
}

static void on_wp_save(lv_event_t *e) { save_current_waypoint((int)(intptr_t)lv_event_get_user_data(e)); }
static void on_wp_quick_pin(lv_event_t *e) { save_current_waypoint(1); /* Ghim nhanh Bãi xe */ }

static void on_wp_go(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= MAX_WAYPOINTS || !waypoints[idx].valid) return;
    active_wp = (active_wp == idx) ? -1 : idx;
    reload_all();
}

static void on_cfg_theme(lv_event_t *e)
{
    theme_night = !theme_night;
    xSemaphoreTake(cache_mtx, portMAX_DELAY);
    for (int i = 0; i < CACHE_N; i++) if (cache[i].state != T_LOADING) cache[i].state = T_FREE;
    req_n = 0;
    xSemaphoreGive(cache_mtx);
    theme_apply();
    reload_all();
    app_prefs_save_cfg();
}

static void on_cfg_autonight(lv_event_t *e) { auto_night = !auto_night; app_prefs_save_cfg(); update_status(); }
static void on_cfg_sound(lv_event_t *e)     { hw_nav_sound_set(!hw_nav_sound_enabled()); update_status(); }
static void on_cfg_led(lv_event_t *e)       { hw_led_set_enabled(!hw_led_enabled()); update_status(); }

static void on_cfg_speed_limit(lv_event_t *e)
{
    const size_t n = sizeof(SPEED_LIMIT_OPTS) / sizeof(SPEED_LIMIT_OPTS[0]);
    size_t idx = 0;
    for (size_t i = 0; i < n; i++) if (SPEED_LIMIT_OPTS[i] == speed_limit_kmh) { idx = i; break; }
    speed_limit_kmh = SPEED_LIMIT_OPTS[(idx + 1) % n];
    app_prefs_save_cfg();
    update_status();
}

// ---------- Trợ giúp tạo nút LVGL gọn ----------
static lv_obj_t *make_map_btn(lv_obj_t *parent, const char *text, int x, int y, lv_event_cb_t cb)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, 42, 34);
    lv_obj_align(b, LV_ALIGN_TOP_RIGHT, x, y);
    lv_obj_set_style_radius(b, 7, 0);
    lv_obj_set_style_pad_all(b, 0, 0);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_center(l);
    if (theme_btn_n < (int)(sizeof(theme_btns) / sizeof(theme_btns[0]))) theme_btns[theme_btn_n++] = b;
    return b;
}

static lv_obj_t *make_action_btn(lv_obj_t *parent, const char *text, int w, int h, uint32_t bg,
                                 lv_event_cb_t cb, void *ud, lv_obj_t **out_lbl)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_set_style_bg_color(b, lv_color_hex(bg), 0);
    lv_obj_set_style_radius(b, 7, 0);
    lv_obj_set_style_pad_all(b, 2, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
    lv_obj_t *l = lv_label_create(b);
    lv_obj_set_style_text_font(l, &font_vn_12, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_label_set_text(l, text);
    lv_obj_center(l);
    if (out_lbl) *out_lbl = l;
    return b;
}

static lv_obj_t *make_hud_stat_card(lv_obj_t *parent, const char *title, lv_obj_t **out_val)
{
    lv_obj_t *c = lv_obj_create(parent);
    lv_obj_set_size(c, 74, 42);
    lv_obj_set_style_bg_color(c, lv_color_hex(0x111C2D), 0);
    lv_obj_set_style_border_color(c, lv_color_hex(0x1E3A5F), 0);
    lv_obj_set_style_border_width(c, 1, 0);
    lv_obj_set_style_radius(c, 7, 0);
    lv_obj_set_style_pad_all(c, 2, 0);
    lv_obj_remove_flag(c, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *tl = lv_label_create(c);
    lv_obj_set_style_text_font(tl, &font_vn_12, 0);
    lv_obj_set_style_text_color(tl, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(tl, title);
    lv_obj_align(tl, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_t *vl = lv_label_create(c);
    lv_obj_set_style_text_font(vl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vl, lv_color_hex(0x38BDF8), 0);
    lv_label_set_text(vl, "0");
    lv_obj_align(vl, LV_ALIGN_BOTTOM_MID, 0, 0);
    if (out_val) *out_val = vl;
    return c;
}

// ---------- Màn hình Splash khởi động thương hiệu Trần Tiên ----------
static void splash_create(lv_display_t *disp)
{
    splash_scr = lv_obj_create(lv_screen_active());
    lv_obj_set_size(splash_scr, LCD_W, LCD_H);
    lv_obj_set_pos(splash_scr, 0, 0);
    lv_obj_set_style_bg_color(splash_scr, lv_color_hex(0x0B1120), 0);
    lv_obj_set_style_border_width(splash_scr, 0, 0);
    lv_obj_set_style_radius(splash_scr, 0, 0);
    lv_obj_remove_flag(splash_scr, LV_OBJ_FLAG_SCROLLABLE);

    // Khung viền ánh sáng xanh công nghệ
    lv_obj_t *card = lv_obj_create(splash_scr);
    lv_obj_set_size(card, 290, 148);
    lv_obj_align(card, LV_ALIGN_TOP_MID, 0, 18);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x111C2D), 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_width(card, 2, 0);
    lv_obj_set_style_radius(card, 14, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *badge = lv_label_create(card);
    lv_obj_set_style_text_font(badge, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(badge, lv_color_hex(0x38BDF8), 0);
    lv_label_set_text(badge, "ES3C28P  |  ESP32-S3 N16R8");
    lv_obj_align(badge, LV_ALIGN_TOP_MID, 0, 8);

    lv_obj_t *brand = lv_label_create(card);
    lv_obj_set_style_text_font(brand, &font_vn_16, 0);
    lv_obj_set_style_text_color(brand, lv_color_white(), 0);
    lv_label_set_text(brand, "NOVARA TRẦN TIÊN PRO");
    lv_obj_align(brand, LV_ALIGN_CENTER, 0, -4);

    lv_obj_t *sub = lv_label_create(card);
    lv_obj_set_width(sub, 272);
    lv_label_set_long_mode(sub, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(sub, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(sub, &font_vn_12, 0);
    lv_obj_set_style_text_color(sub, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(sub, "Bản đồ xoay - HUD tốc độ - Loa chỉ đường - Radar");
    lv_obj_align(sub, LV_ALIGN_BOTTOM_MID, 0, -10);

    splash_bar = lv_bar_create(splash_scr);
    lv_obj_set_size(splash_bar, 270, 10);
    lv_obj_align(splash_bar, LV_ALIGN_BOTTOM_MID, 0, -44);
    lv_bar_set_range(splash_bar, 0, 100);
    lv_bar_set_value(splash_bar, 15, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(splash_bar, lv_color_hex(0x1E293B), LV_PART_MAIN);
    lv_obj_set_style_bg_color(splash_bar, lv_color_hex(0x22C55E), LV_PART_INDICATOR);

    splash_status = lv_label_create(splash_scr);
    lv_obj_set_style_text_font(splash_status, &font_vn_12, 0);
    lv_obj_set_style_text_color(splash_status, lv_color_hex(0xCBD5E1), 0);
    lv_label_set_text(splash_status, "Màn hình ILI9341V OK - Đang khởi động...");
    lv_obj_align(splash_status, LV_ALIGN_BOTTOM_MID, 0, -14);

    lv_refr_now(disp);
}

static void splash_step(lv_display_t *disp, int pct, const char *msg)
{
    lvgl_port_lock(0);
    if (splash_bar) lv_bar_set_value(splash_bar, pct, LV_ANIM_OFF);
    if (splash_status) lv_label_set_text(splash_status, msg);
    lv_refr_now(disp);
    lvgl_port_unlock();
}

// ---------- Xây dựng toàn bộ UI Novara Trần Tiên PRO ----------
static void ui_create(lv_display_t *disp)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x10161D), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(scr, on_drag, LV_EVENT_PRESSING, NULL);

    // 1. Ảnh ghép bản đồ 3x3 tile trong PSRAM
    comp_buf = heap_caps_malloc(COMP_W * COMP_H * 2, MALLOC_CAP_SPIRAM);
    ESP_ERROR_CHECK(comp_buf ? ESP_OK : ESP_ERR_NO_MEM);
    comp_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    comp_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    comp_dsc.header.w = COMP_W;
    comp_dsc.header.h = COMP_H;
    comp_dsc.header.stride = COMP_W * 2;
    comp_dsc.data = (const uint8_t *)comp_buf;
    comp_dsc.data_size = COMP_W * COMP_H * 2;
    map_img = lv_image_create(scr);
    lv_image_set_src(map_img, &comp_dsc);
    lv_image_set_antialias(map_img, MAP_ANTIALIAS);
    lv_obj_remove_flag(map_img, LV_OBJ_FLAG_CLICKABLE);
    for (int k = 0; k < NSLOT; k++) tile_key[k][0] = -2;

    // 2. Hồ nhãn tên đường đứng thẳng
    for (int k = 0; k < MAX_LABELS; k++) {
        lv_obj_t *o = lv_label_create(scr);
        lv_obj_set_style_text_font(o, &font_vn_14, 0);
        lv_obj_set_style_text_color(o, lv_color_hex(0x202020), 0);
        lv_obj_set_style_bg_color(o, lv_color_white(), 0);
        lv_obj_set_style_bg_opa(o, LV_OPA_70, 0);
        lv_obj_set_style_radius(o, 3, 0);
        lv_obj_set_style_pad_hor(o, 4, 0);
        lv_obj_set_style_pad_ver(o, 1, 0);
        lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
        lbl_pool[k] = o;
        lbl_pool_name[k] = -1;
    }
    lv_timer_create(on_tiles_timer, 20, NULL);

    // 3. Mũi tên vị trí xe (aligned 4 byte)
    static uint8_t __attribute__((aligned(4))) arrow_buf[LV_CANVAS_BUF_SIZE(28, 28, 32, LV_DRAW_BUF_STRIDE_ALIGN)];
    arrow = lv_canvas_create(scr);
    lv_canvas_set_buffer(arrow, arrow_buf, 28, 28, LV_COLOR_FORMAT_ARGB8888);
    lv_canvas_fill_bg(arrow, lv_color_black(), LV_OPA_TRANSP);
    lv_layer_t layer;
    lv_canvas_init_layer(arrow, &layer);
    static const int ARROW[2][4][2] = {
        { {14, 0}, {27, 27}, {14, 20}, {1, 27} },
        { {14, 4}, {24, 24}, {14, 18}, {4, 24} },
    };
    for (int a = 0; a < 2; a++) {
        lv_draw_triangle_dsc_t tri;
        lv_draw_triangle_dsc_init(&tri);
        tri.bg_color = a ? lv_color_hex(0x1DB954) : lv_color_white();
        tri.bg_opa = LV_OPA_COVER;
        for (int h = 0; h < 2; h++) {
            int q = h ? 3 : 1;
            tri.p[0].x = ARROW[a][0][0]; tri.p[0].y = ARROW[a][0][1];
            tri.p[1].x = ARROW[a][q][0]; tri.p[1].y = ARROW[a][q][1];
            tri.p[2].x = ARROW[a][2][0]; tri.p[2].y = ARROW[a][2][1];
            lv_draw_triangle(&layer, &tri);
        }
    }
    lv_canvas_finish_layer(arrow, &layer);
    lv_obj_remove_flag(arrow, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_pos(arrow, MARK_X - 14, MARK_Y - 14);
    lv_obj_set_style_transform_pivot_x(arrow, 14, 0);
    lv_obj_set_style_transform_pivot_y(arrow, 14, 0);

    // 4. Hàng nút bên phải gọn đẹp (dễ chạm 42x34)
    make_map_btn(scr, "+", -4, 4, on_zoom_in);
    make_map_btn(scr, "-", -4, 42, on_zoom_out);
    lv_obj_t *bm = make_map_btn(scr, "H", -4, 80, on_toggle_mode);
    lbl_mode = lv_obj_get_child(bm, 0);
    btn_hud_quick = make_map_btn(scr, "HUD", -4, 118, on_switch_hud);
    lv_obj_set_style_text_font(lv_obj_get_child(btn_hud_quick, 0), &lv_font_montserrat_12, 0);
    btn_menu_quick = make_map_btn(scr, "MENU", -4, 156, on_open_menu_btn);
    lv_obj_set_style_text_font(lv_obj_get_child(btn_menu_quick, 0), &lv_font_montserrat_12, 0);
    btn_follow = make_map_btn(scr, LV_SYMBOL_GPS, -50, 4, on_follow);
    lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);

    // 5. Ô tốc độ lớn + quãng đường chuyến mini góc dưới trái (chạm vào để mở HUD)
    lv_obj_t *box = lv_obj_create(scr);
    theme_box = box;
    lv_obj_set_size(box, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(box, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(box, LV_OPA_70, 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_set_style_radius(box, 8, 0);
    lv_obj_set_style_pad_ver(box, 2, 0);
    lv_obj_set_style_pad_hor(box, 6, 0);
    lv_obj_add_flag(box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(box, on_switch_hud, LV_EVENT_CLICKED, NULL);
    lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(box, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_align(box, LV_ALIGN_BOTTOM_LEFT, 4, -(STREET_H + 4));

    lbl_speed = lv_label_create(box);
    lv_obj_set_style_text_font(lbl_speed, &lv_font_montserrat_38, 0);
    lv_obj_set_style_text_color(lbl_speed, lv_color_white(), 0);
    lv_label_set_text(lbl_speed, "--");

    lv_obj_t *s_col = lv_obj_create(box);
    lv_obj_set_size(s_col, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(s_col, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_col, 0, 0);
    lv_obj_set_style_pad_all(s_col, 0, 0);
    lv_obj_set_style_pad_left(s_col, 3, 0);
    lv_obj_set_flex_flow(s_col, LV_FLEX_FLOW_COLUMN);
    lv_obj_remove_flag(s_col, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(s_col, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *unit = lv_label_create(s_col);
    lv_obj_set_style_text_font(unit, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(unit, lv_color_hex(0xA0A0A0), 0);
    theme_unit = unit;
    lv_label_set_text(unit, "km/h");

    lbl_trip_mini = lv_label_create(s_col);
    lv_obj_set_style_text_font(lbl_trip_mini, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_trip_mini, lv_color_hex(0x38BDF8), 0);
    lv_label_set_text(lbl_trip_mini, "0.0km");

    // 6. Thanh trạng thái gọn góc trên trái (bấm mở ngay Kiểm tra GPS)
    lbl_status = lv_obj_create(scr);
    lv_obj_set_size(lbl_status, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(lbl_status, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(lbl_status, LV_OPA_70, 0);
    lv_obj_set_style_border_width(lbl_status, 0, 0);
    lv_obj_set_style_radius(lbl_status, 5, 0);
    lv_obj_set_style_pad_hor(lbl_status, 5, 0);
    lv_obj_set_style_pad_ver(lbl_status, 2, 0);
    lv_obj_set_style_pad_column(lbl_status, 4, 0);
    lv_obj_set_style_text_color(lbl_status, lv_color_white(), 0);
    lv_obj_set_flex_flow(lbl_status, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(lbl_status, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_flag(lbl_status, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(lbl_status, on_open_gps_tab, LV_EVENT_CLICKED, NULL);
    lv_obj_remove_flag(lbl_status, LV_OBJ_FLAG_SCROLLABLE);

    st_gps = lv_label_create(lbl_status);
    lv_label_set_text(st_gps, LV_SYMBOL_GPS);
    st_sv = lv_label_create(lbl_status);
    lv_obj_set_style_text_font(st_sv, &lv_font_montserrat_12, 0);
    lv_label_set_text(st_sv, "DO");

    st_sim = lv_label_create(lbl_status);
    lv_label_set_text(st_sim, "SIM");
    lv_obj_set_style_text_font(st_sim, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(st_sim, lv_color_white(), 0);
    lv_obj_set_style_bg_color(st_sim, lv_color_hex(0xD32020), 0);
    lv_obj_set_style_bg_opa(st_sim, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(st_sim, 3, 0);
    lv_obj_set_style_pad_hor(st_sim, 3, 0);
    lv_obj_add_flag(st_sim, LV_OBJ_FLAG_HIDDEN);

    st_rad = lv_label_create(lbl_status);
    lv_label_set_text(st_rad, "LOCK");
    lv_obj_set_style_text_font(st_rad, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(st_rad, lv_color_white(), 0);
    lv_obj_set_style_bg_color(st_rad, lv_color_hex(0x16A34A), 0);
    lv_obj_set_style_bg_opa(st_rad, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(st_rad, 3, 0);
    lv_obj_set_style_pad_hor(st_rad, 3, 0);
    lv_obj_add_flag(st_rad, LV_OBJ_FLAG_HIDDEN);

    st_ble = lv_label_create(lbl_status);
    lv_label_set_text(st_ble, LV_SYMBOL_BLUETOOTH);
    st_log = lv_label_create(lbl_status);
    lv_label_set_text(st_log, LV_SYMBOL_SD_CARD);
    lv_obj_set_style_text_color(st_log, lv_color_hex(0x40E060), 0);
    lv_obj_add_flag(st_log, LV_OBJ_FLAG_HIDDEN);
    st_bat = lv_label_create(lbl_status);
    lv_obj_set_style_text_font(st_bat, &lv_font_montserrat_12, 0);
    lv_label_set_text(st_bat, "100%");
    lv_obj_align(lbl_status, LV_ALIGN_TOP_LEFT, 4, 4);

    // Dải nhắc SD nhẹ (chỉ hiện khi chưa có gói bản đồ)
    sd_hint_bar = lv_obj_create(scr);
    lv_obj_set_size(sd_hint_bar, 258, 22);
    lv_obj_align(sd_hint_bar, LV_ALIGN_TOP_LEFT, 4, 28);
    lv_obj_set_style_bg_color(sd_hint_bar, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_bg_opa(sd_hint_bar, LV_OPA_80, 0);
    lv_obj_set_style_border_width(sd_hint_bar, 0, 0);
    lv_obj_set_style_radius(sd_hint_bar, 5, 0);
    lv_obj_set_style_pad_all(sd_hint_bar, 0, 0);
    lv_obj_remove_flag(sd_hint_bar, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(sd_hint_bar, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(sd_hint_bar, on_open_gps_tab, LV_EVENT_CLICKED, NULL);
    lv_obj_t *sdhl = lv_label_create(sd_hint_bar);
    lv_obj_set_style_text_font(sdhl, &font_vn_12, 0);
    lv_obj_set_style_text_color(sdhl, lv_color_hex(0xFBBF24), 0);
    lv_label_set_text(sdhl, "");
    lv_obj_center(sdhl);
    lv_obj_add_flag(sd_hint_bar, LV_OBJ_FLAG_HIDDEN);

    // Dải dẫn về Điểm ghim (khi đang bật dẫn về điểm ghim và không có tuyến BLE)
    wp_banner = lv_obj_create(scr);
    lv_obj_set_size(wp_banner, 240, 24);
    lv_obj_align(wp_banner, LV_ALIGN_TOP_LEFT, 4, 28);
    lv_obj_set_style_bg_color(wp_banner, lv_color_hex(0xB45309), 0);
    lv_obj_set_style_bg_opa(wp_banner, LV_OPA_90, 0);
    lv_obj_set_style_border_width(wp_banner, 0, 0);
    lv_obj_set_style_radius(wp_banner, 6, 0);
    lv_obj_set_style_pad_all(wp_banner, 0, 0);
    lv_obj_remove_flag(wp_banner, LV_OBJ_FLAG_SCROLLABLE);
    wp_banner_lbl = lv_label_create(wp_banner);
    lv_obj_set_style_text_font(wp_banner_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(wp_banner_lbl, lv_color_white(), 0);
    lv_label_set_text(wp_banner_lbl, "");
    lv_obj_center(wp_banner_lbl);
    lv_obj_add_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);

    // 7. Ô chỉ dẫn rẽ 240x46
    turn_panel = lv_obj_create(scr);
    lv_obj_set_size(turn_panel, 240, 46);
    lv_obj_align(turn_panel, LV_ALIGN_TOP_LEFT, 4, 4);
    lv_obj_set_style_bg_color(turn_panel, lv_color_hex(0x1E4FB0), 0);
    lv_obj_set_style_bg_opa(turn_panel, LV_OPA_90, 0);
    lv_obj_set_style_border_width(turn_panel, 0, 0);
    lv_obj_set_style_radius(turn_panel, 6, 0);
    lv_obj_set_style_pad_all(turn_panel, 3, 0);
    lv_obj_remove_flag(turn_panel, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(turn_panel, LV_OBJ_FLAG_SCROLLABLE);
    turn_icon = lv_canvas_create(turn_panel);
    lv_canvas_set_buffer(turn_icon, turn_icon_buf, 48, 48, LV_COLOR_FORMAT_ARGB8888);
    lv_obj_set_style_transform_scale(turn_icon, 256 * 40 / 48, 0);
    lv_obj_set_style_transform_pivot_x(turn_icon, 0, 0);
    lv_obj_set_style_transform_pivot_y(turn_icon, 24, 0);
    lv_obj_align(turn_icon, LV_ALIGN_LEFT_MID, 0, 0);
    lbl_turn_dist = lv_label_create(turn_panel);
    lv_obj_set_style_text_color(lbl_turn_dist, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_turn_dist, &lv_font_montserrat_20, 0);
    lv_label_set_long_mode(lbl_turn_dist, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(lbl_turn_dist, 80);
    lv_obj_align(lbl_turn_dist, LV_ALIGN_TOP_LEFT, 44, -3);
    lbl_turn_name = lv_label_create(turn_panel);
    lv_obj_set_style_text_color(lbl_turn_name, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_turn_name, &font_vn_14, 0);
    lv_label_set_long_mode(lbl_turn_name, LV_LABEL_LONG_DOT);
    lv_obj_set_width(lbl_turn_name, 186);
    lv_obj_align(lbl_turn_name, LV_ALIGN_BOTTOM_LEFT, 44, 3);
    lbl_remain = lv_label_create(turn_panel);
    lv_obj_set_style_text_color(lbl_remain, lv_color_hex(0xC8D8FF), 0);
    lv_obj_set_style_text_font(lbl_remain, &font_vn_12, 0);
    lv_obj_set_style_text_align(lbl_remain, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(lbl_remain, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(lbl_remain, 110);
    lv_obj_align(lbl_remain, LV_ALIGN_TOP_RIGHT, 0, 0);
    lv_label_set_text(lbl_remain, "");
    lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);

    // 8. Thanh tên đường đang đi dưới đáy + bản quyền
    lbl_street = lv_label_create(scr);
    lv_obj_set_style_text_font(lbl_street, &font_vn_16, 0);
    lv_obj_set_style_text_color(lbl_street, lv_color_white(), 0);
    lv_obj_set_style_bg_color(lbl_street, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(lbl_street, LV_OPA_70, 0);
    lv_obj_set_style_pad_hor(lbl_street, 4, 0);
    lv_obj_set_style_pad_top(lbl_street, -1, 0);
    lv_obj_set_style_pad_bottom(lbl_street, 3, 0);
    lv_obj_set_style_text_align(lbl_street, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_size(lbl_street, LCD_W, STREET_H);
    lv_label_set_long_mode(lbl_street, LV_LABEL_LONG_CLIP);
    lv_obj_align(lbl_street, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_add_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *attr = lv_label_create(scr);
    theme_attr = attr;
    lv_label_set_text(attr, "Tran Tien Pro");
    lv_obj_set_style_text_font(attr, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(attr, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_color(attr, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(attr, LV_OPA_70, 0);
    lv_obj_align(attr, LV_ALIGN_BOTTOM_RIGHT, -2, -(STREET_H + 4));

    // =========================================================================
    // 9. BUỒNG LÁI HUD XE MÁY (VIEW_HUD — Đồng hồ tốc độ lớn + La bàn + Trip/ODO)
    // =========================================================================
    hud_layer = lv_obj_create(scr);
    lv_obj_set_size(hud_layer, LCD_W, LCD_H);
    lv_obj_set_pos(hud_layer, 0, 0);
    lv_obj_set_style_bg_color(hud_layer, lv_color_hex(0x090F1A), 0);
    lv_obj_set_style_border_width(hud_layer, 0, 0);
    lv_obj_set_style_radius(hud_layer, 0, 0);
    lv_obj_set_style_pad_all(hud_layer, 0, 0);
    lv_obj_remove_flag(hud_layer, LV_OBJ_FLAG_SCROLLABLE);

    // Thanh đầu HUD (hiển thị GPS/Cao/Pin hoặc Thanh chỉ dẫn rẽ)
    hud_meta_lbl = lv_label_create(hud_layer);
    lv_obj_set_style_text_font(hud_meta_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(hud_meta_lbl, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(hud_meta_lbl, "Novara Trần Tiên PRO");
    lv_obj_align(hud_meta_lbl, LV_ALIGN_TOP_MID, 0, 4);

    hud_nav_bar = lv_obj_create(hud_layer);
    lv_obj_set_size(hud_nav_bar, 312, 24);
    lv_obj_align(hud_nav_bar, LV_ALIGN_TOP_MID, 0, 2);
    lv_obj_set_style_bg_color(hud_nav_bar, lv_color_hex(0x1D4ED8), 0);
    lv_obj_set_style_border_width(hud_nav_bar, 0, 0);
    lv_obj_set_style_radius(hud_nav_bar, 6, 0);
    lv_obj_set_style_pad_hor(hud_nav_bar, 6, 0);
    lv_obj_remove_flag(hud_nav_bar, LV_OBJ_FLAG_SCROLLABLE);
    hud_nav_lbl = lv_label_create(hud_nav_bar);
    lv_obj_set_style_text_font(hud_nav_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(hud_nav_lbl, lv_color_white(), 0);
    lv_label_set_long_mode(hud_nav_lbl, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(hud_nav_lbl, 298);
    lv_obj_center(hud_nav_lbl);
    lv_obj_add_flag(hud_nav_bar, LV_OBJ_FLAG_HIDDEN);

    // Vòng cung tốc độ bên trái (148x148)
    hud_arc = lv_arc_create(hud_layer);
    lv_obj_set_size(hud_arc, 146, 146);
    lv_obj_set_pos(hud_arc, 8, 34);
    lv_arc_set_rotation(hud_arc, 135);
    lv_arc_set_bg_angles(hud_arc, 0, 270);
    lv_arc_set_range(hud_arc, 0, 120);
    lv_arc_set_value(hud_arc, 0);
    lv_obj_remove_style(hud_arc, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(hud_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(hud_arc, 12, LV_PART_MAIN);
    lv_obj_set_style_arc_width(hud_arc, 12, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(hud_arc, lv_color_hex(0x1E293B), LV_PART_MAIN);
    lv_obj_set_style_arc_color(hud_arc, lv_color_hex(0x38BDF8), LV_PART_INDICATOR);

    hud_speed_lbl = lv_label_create(hud_arc);
    lv_obj_set_style_text_font(hud_speed_lbl, &lv_font_montserrat_38, 0);
    lv_obj_set_style_text_color(hud_speed_lbl, lv_color_white(), 0);
    lv_label_set_text(hud_speed_lbl, "--");
    lv_obj_align(hud_speed_lbl, LV_ALIGN_CENTER, 0, -4);

    hud_limit_lbl = lv_label_create(hud_arc);
    lv_obj_set_style_text_font(hud_limit_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(hud_limit_lbl, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(hud_limit_lbl, "km/h");
    lv_obj_align(hud_limit_lbl, LV_ALIGN_BOTTOM_MID, 0, -14);

    // Khối La bàn + Giờ VN góc trên phải
    lv_obj_t *comp_box = lv_obj_create(hud_layer);
    lv_obj_set_size(comp_box, 154, 48);
    lv_obj_set_pos(comp_box, 160, 32);
    lv_obj_set_style_bg_color(comp_box, lv_color_hex(0x111C2D), 0);
    lv_obj_set_style_border_color(comp_box, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_width(comp_box, 1, 0);
    lv_obj_set_style_radius(comp_box, 8, 0);
    lv_obj_set_style_pad_hor(comp_box, 8, 0);
    lv_obj_set_style_pad_ver(comp_box, 4, 0);
    lv_obj_remove_flag(comp_box, LV_OBJ_FLAG_SCROLLABLE);

    hud_dir_lbl = lv_label_create(comp_box);
    lv_obj_set_style_text_font(hud_dir_lbl, &font_vn_16, 0);
    lv_obj_set_style_text_color(hud_dir_lbl, lv_color_hex(0x22C55E), 0);
    lv_label_set_text(hud_dir_lbl, "B");
    lv_obj_align(hud_dir_lbl, LV_ALIGN_TOP_LEFT, 0, 0);

    hud_deg_lbl = lv_label_create(comp_box);
    lv_obj_set_style_text_font(hud_deg_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(hud_deg_lbl, lv_color_hex(0xCBD5E1), 0);
    lv_label_set_text(hud_deg_lbl, "0 deg");
    lv_obj_align(hud_deg_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    hud_time_lbl = lv_label_create(comp_box);
    lv_obj_set_style_text_font(hud_time_lbl, &font_vn_14, 0);
    lv_obj_set_style_text_color(hud_time_lbl, lv_color_white(), 0);
    lv_label_set_text(hud_time_lbl, "--:-- VN");
    lv_obj_align(hud_time_lbl, LV_ALIGN_RIGHT_MID, 0, 0);

    // 4 thẻ Trip Computer (2x2) góc giữa phải
    lv_obj_t *c1 = make_hud_stat_card(hud_layer, "Chuyến km", &hud_trip_val);
    lv_obj_set_pos(c1, 160, 86);
    lv_obj_t *c2 = make_hud_stat_card(hud_layer, "Max km/h", &hud_max_val);
    lv_obj_set_pos(c2, 240, 86);
    lv_obj_t *c3 = make_hud_stat_card(hud_layer, "TB km/h", &hud_avg_val);
    lv_obj_set_pos(c3, 160, 134);
    lv_obj_t *c4 = make_hud_stat_card(hud_layer, "ODO km", &hud_odo_val);
    lv_obj_set_pos(c4, 240, 134);

    // Hàng 5 nút nhanh dưới đáy HUD
    lv_obj_t *hrow = lv_obj_create(hud_layer);
    lv_obj_set_size(hrow, 314, 38);
    lv_obj_align(hrow, LV_ALIGN_BOTTOM_MID, 0, -4);
    lv_obj_set_style_bg_opa(hrow, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(hrow, 0, 0);
    lv_obj_set_style_pad_all(hrow, 0, 0);
    lv_obj_set_style_pad_column(hrow, 4, 0);
    lv_obj_set_flex_flow(hrow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(hrow, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(hrow, LV_OBJ_FLAG_SCROLLABLE);

    make_action_btn(hrow, "Bản đồ", 59, 32, 0x0284C7, on_switch_map, NULL, NULL);
    make_action_btn(hrow, "Ghim xe", 59, 32, 0x7C3AED, on_wp_quick_pin, NULL, NULL);
    hud_btn_light = make_action_btn(hrow, "Đèn", 59, 32, 0x1E293B, on_toggle_light, NULL, &hud_light_btn_lbl);
    make_action_btn(hrow, "Reset", 59, 32, 0x475569, on_reset_trip, NULL, NULL);
    make_action_btn(hrow, "Menu", 59, 32, 0x16A34A, on_open_menu_btn, NULL, NULL);

    lv_obj_add_flag(hud_layer, LV_OBJ_FLAG_HIDDEN);

    // =========================================================================
    // 10. TRUNG TÂM ĐIỀU KHIỂN & CHẨN ĐOÁN 4 TAB (Overlay 312x232)
    // =========================================================================
    menu_panel = lv_obj_create(scr);
    lv_obj_set_size(menu_panel, 312, 232);
    lv_obj_center(menu_panel);
    lv_obj_set_style_bg_color(menu_panel, lv_color_hex(0x0B1120), 0);
    lv_obj_set_style_bg_opa(menu_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(menu_panel, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_width(menu_panel, 2, 0);
    lv_obj_set_style_radius(menu_panel, 10, 0);
    lv_obj_set_style_pad_all(menu_panel, 6, 0);
    lv_obj_remove_flag(menu_panel, LV_OBJ_FLAG_SCROLLABLE);

    // Thanh 4 Tab trên cùng + nút X đóng
    lv_obj_t *tbar = lv_obj_create(menu_panel);
    lv_obj_set_size(tbar, 296, 30);
    lv_obj_align(tbar, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_opa(tbar, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(tbar, 0, 0);
    lv_obj_set_style_pad_all(tbar, 0, 0);
    lv_obj_set_style_pad_column(tbar, 3, 0);
    lv_obj_set_flex_flow(tbar, LV_FLEX_FLOW_ROW);
    lv_obj_remove_flag(tbar, LV_OBJ_FLAG_SCROLLABLE);

    static const char *TAB_NAMES[4] = { "GPS", "Radar", "Xe/Ghim", "Cài đặt" };
    for (int i = 0; i < 4; i++) {
        tab_btns[i] = make_action_btn(tbar, TAB_NAMES[i], 62, 28, i == 0 ? 0x0284C7 : 0x1E293B,
                                      on_tab_click, (void *)(intptr_t)i, NULL);
    }
    make_action_btn(tbar, "X", 34, 28, 0xDC2626, on_close_menu_btn, NULL, NULL);

    for (int i = 0; i < 4; i++) {
        tab_pages[i] = lv_obj_create(menu_panel);
        lv_obj_set_size(tab_pages[i], 296, 184);
        lv_obj_align(tab_pages[i], LV_ALIGN_BOTTOM_MID, 0, 0);
        lv_obj_set_style_bg_opa(tab_pages[i], LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(tab_pages[i], 0, 0);
        lv_obj_set_style_pad_all(tab_pages[i], 2, 0);
        lv_obj_remove_flag(tab_pages[i], LV_OBJ_FLAG_SCROLLABLE);
        if (i != 0) lv_obj_add_flag(tab_pages[i], LV_OBJ_FLAG_HIDDEN);
    }

    // --- TAB 0: KIỂM TRA KẾT NỐI GPS CHUYÊN SÂU ---
    gps_badge = lv_obj_create(tab_pages[0]);
    lv_obj_set_size(gps_badge, 290, 28);
    lv_obj_align(gps_badge, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(gps_badge, lv_color_hex(0x0284C7), 0);
    lv_obj_set_style_border_width(gps_badge, 0, 0);
    lv_obj_set_style_radius(gps_badge, 6, 0);
    lv_obj_set_style_pad_all(gps_badge, 0, 0);
    lv_obj_remove_flag(gps_badge, LV_OBJ_FLAG_SCROLLABLE);
    gps_badge_lbl = lv_label_create(gps_badge);
    lv_obj_set_style_text_font(gps_badge_lbl, &font_vn_14, 0);
    lv_obj_set_style_text_color(gps_badge_lbl, lv_color_white(), 0);
    lv_label_set_text(gps_badge_lbl, "ĐANG DÒ 4 CHÂN GPS...");
    lv_obj_center(gps_badge_lbl);

    gps_info1 = lv_label_create(tab_pages[0]);
    lv_obj_set_width(gps_info1, 290);
    lv_label_set_long_mode(gps_info1, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_font(gps_info1, &font_vn_12, 0);
    lv_obj_set_style_text_color(gps_info1, lv_color_hex(0x93C5FD), 0);
    lv_obj_set_pos(gps_info1, 2, 34);

    gps_info2 = lv_label_create(tab_pages[0]);
    lv_obj_set_width(gps_info2, 290);
    lv_label_set_long_mode(gps_info2, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_font(gps_info2, &font_vn_12, 0);
    lv_obj_set_style_text_color(gps_info2, lv_color_white(), 0);
    lv_obj_set_pos(gps_info2, 2, 56);

    // Thanh cường độ sóng SNR dB trực quan
    gps_snr_lbl = lv_label_create(tab_pages[0]);
    lv_obj_set_style_text_font(gps_snr_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(gps_snr_lbl, lv_color_hex(0xFDE047), 0);
    lv_label_set_text(gps_snr_lbl, "Sóng 0 dB");
    lv_obj_set_pos(gps_snr_lbl, 2, 80);

    gps_snr_bar = lv_bar_create(tab_pages[0]);
    lv_obj_set_size(gps_snr_bar, 206, 12);
    lv_obj_set_pos(gps_snr_bar, 84, 83);
    lv_bar_set_range(gps_snr_bar, 0, 50);
    lv_obj_set_style_bg_color(gps_snr_bar, lv_color_hex(0x1E293B), LV_PART_MAIN);
    lv_obj_set_style_bg_color(gps_snr_bar, lv_color_hex(0x22C55E), LV_PART_INDICATOR);

    gps_info3 = lv_label_create(tab_pages[0]);
    lv_obj_set_width(gps_info3, 290);
    lv_label_set_long_mode(gps_info3, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_font(gps_info3, &font_vn_12, 0);
    lv_obj_set_style_text_color(gps_info3, lv_color_hex(0xCBD5E1), 0);
    lv_obj_set_pos(gps_info3, 2, 104);

    lv_obj_t *grow = lv_obj_create(tab_pages[0]);
    lv_obj_set_size(grow, 292, 36);
    lv_obj_align(grow, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_obj_set_style_bg_opa(grow, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(grow, 0, 0);
    lv_obj_set_style_pad_all(grow, 0, 0);
    lv_obj_set_style_pad_column(grow, 5, 0);
    lv_obj_set_flex_flow(grow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(grow, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(grow, LV_OBJ_FLAG_SCROLLABLE);

    make_action_btn(grow, "Dò lại GPS", 92, 32, 0x0284C7, on_gps_rescan, NULL, NULL);
    make_action_btn(grow, "Chạy SIM", 92, 32, 0xD97706, on_toggle_sim, NULL, &gps_btn_sim_lbl);
    make_action_btn(grow, "Mở HUD", 92, 32, 0x16A34A, on_switch_hud, NULL, NULL);

    // --- TAB 1: RADAR CHỐNG TRỘM (IO3) & CÒI LOA ES8311 ---
    rad_badge = lv_obj_create(tab_pages[1]);
    lv_obj_set_size(rad_badge, 290, 30);
    lv_obj_align(rad_badge, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(rad_badge, lv_color_hex(0x334155), 0);
    lv_obj_set_style_border_width(rad_badge, 0, 0);
    lv_obj_set_style_radius(rad_badge, 6, 0);
    lv_obj_set_style_pad_all(rad_badge, 0, 0);
    lv_obj_remove_flag(rad_badge, LV_OBJ_FLAG_SCROLLABLE);
    rad_badge_lbl = lv_label_create(rad_badge);
    lv_obj_set_style_text_font(rad_badge_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(rad_badge_lbl, lv_color_white(), 0);
    lv_label_set_text(rad_badge_lbl, "RADAR IO3: VẮNG NGƯỜI");
    lv_obj_center(rad_badge_lbl);

    rad_arm_btn = make_action_btn(tab_pages[1], "Bật khóa trộm", 140, 44, 0x16A34A, on_radar_arm, NULL, &rad_arm_lbl);
    lv_obj_set_pos(rad_arm_btn, 2, 42);
    rad_siren_btn = make_action_btn(tab_pages[1], "Thử còi (2.5s)", 140, 44, 0x0284C7, on_radar_siren, NULL, &rad_siren_lbl);
    lv_obj_set_pos(rad_siren_btn, 150, 42);

    lv_obj_t *rt1 = make_action_btn(tab_pages[1], "Còi: Còi hú", 112, 44, 0x1E293B, on_rad_tone, NULL, &rad_tone_lbl);
    lv_obj_set_pos(rt1, 2, 98);
    lv_obj_t *rt2 = make_action_btn(tab_pages[1], "Âm: To", 84, 44, 0x1E293B, on_rad_vol, NULL, &rad_vol_lbl);
    lv_obj_set_pos(rt2, 120, 98);
    lv_obj_t *rt3 = make_action_btn(tab_pages[1], "Hú: 15s", 80, 44, 0x1E293B, on_rad_dur, NULL, &rad_dur_lbl);
    lv_obj_set_pos(rt3, 210, 98);

    lv_obj_t *rhint = lv_label_create(tab_pages[1]);
    lv_obj_set_style_text_font(rhint, &font_vn_12, 0);
    lv_obj_set_style_text_color(rhint, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(rhint, "Radar IO3 | Loa ES8311 tự ngắt chống ù");
    lv_obj_align(rhint, LV_ALIGN_BOTTOM_MID, 0, -4);

    // --- TAB 2: XE, ĐÈN IO2 & GHIM ĐIỂM YÊU THÍCH ---
    veh_light_btn = make_action_btn(tab_pages[2], "Đèn IO2: TẮT", 142, 32, 0x334155, on_toggle_light, NULL, &veh_light_lbl);
    lv_obj_set_pos(veh_light_btn, 2, 0);
    lv_obj_t *rtrip = make_action_btn(tab_pages[2], "Reset Trip", 72, 32, 0x475569, on_reset_trip, NULL, NULL);
    lv_obj_set_pos(rtrip, 148, 0);
    lv_obj_t *rodo = make_action_btn(tab_pages[2], "Xóa ODO", 66, 32, 0x7F1D1D, on_reset_odo, NULL, NULL);
    lv_obj_set_pos(rodo, 224, 0);

    veh_trip_lbl = lv_label_create(tab_pages[2]);
    lv_obj_set_style_text_font(veh_trip_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(veh_trip_lbl, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_pos(veh_trip_lbl, 2, 38);

    for (int i = 0; i < MAX_WAYPOINTS; i++) {
        int y = 64 + i * 38;
        wp_row_lbl[i] = lv_label_create(tab_pages[2]);
        lv_obj_set_style_text_font(wp_row_lbl[i], &font_vn_12, 0);
        lv_obj_set_style_text_color(wp_row_lbl[i], lv_color_white(), 0);
        lv_obj_set_width(wp_row_lbl[i], 156);
        lv_label_set_long_mode(wp_row_lbl[i], LV_LABEL_LONG_CLIP);
        lv_obj_set_pos(wp_row_lbl[i], 2, y + 7);

        lv_obj_t *bs = make_action_btn(tab_pages[2], "Ghim", 60, 30, 0x7C3AED, on_wp_save, (void *)(intptr_t)i, NULL);
        lv_obj_set_pos(bs, 162, y);
        lv_obj_t *bg = make_action_btn(tab_pages[2], "Về", 62, 30, 0x0284C7, on_wp_go, (void *)(intptr_t)i, &wp_go_btn_lbl[i]);
        lv_obj_set_pos(bg, 228, y);
    }

    // --- TAB 3: CÀI ĐẶT & CHẨN ĐOÁN HỆ THỐNG ---
    lv_obj_t *cb1 = make_action_btn(tab_pages[3], "Nền: Ngày", 92, 34, 0x1E293B, on_cfg_theme, NULL, &cfg_theme_lbl);
    lv_obj_set_pos(cb1, 2, 0);
    lv_obj_t *cb2 = make_action_btn(tab_pages[3], "Tự đêm: TẮT", 96, 34, 0x1E293B, on_cfg_autonight, NULL, &cfg_autonight_lbl);
    lv_obj_set_pos(cb2, 98, 0);
    lv_obj_t *cb3 = make_action_btn(tab_pages[3], "Loa rẽ: BẬT", 92, 34, 0x1E293B, on_cfg_sound, NULL, &cfg_sound_lbl);
    lv_obj_set_pos(cb3, 198, 0);

    lv_obj_t *cb4 = make_action_btn(tab_pages[3], "Báo >60", 142, 34, 0x1E293B, on_cfg_speed_limit, NULL, &cfg_spd_lbl);
    lv_obj_set_pos(cb4, 2, 42);
    lv_obj_t *cb5 = make_action_btn(tab_pages[3], "LED: BẬT", 142, 34, 0x1E293B, on_cfg_led, NULL, &cfg_led_lbl);
    lv_obj_set_pos(cb5, 148, 42);

    lv_obj_t *sbox = lv_obj_create(tab_pages[3]);
    lv_obj_set_size(sbox, 288, 92);
    lv_obj_align(sbox, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_obj_set_style_bg_color(sbox, lv_color_hex(0x111C2D), 0);
    lv_obj_set_style_border_color(sbox, lv_color_hex(0x1E3A5F), 0);
    lv_obj_set_style_border_width(sbox, 1, 0);
    lv_obj_set_style_radius(sbox, 6, 0);
    lv_obj_set_style_pad_all(sbox, 6, 0);
    lv_obj_remove_flag(sbox, LV_OBJ_FLAG_SCROLLABLE);

    cfg_sys_lbl = lv_label_create(sbox);
    lv_obj_set_width(cfg_sys_lbl, 274);
    lv_obj_set_style_text_font(cfg_sys_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(cfg_sys_lbl, lv_color_hex(0xCBD5E1), 0);
    lv_label_set_text(cfg_sys_lbl, "Novara Pro v2.0");

    lv_obj_add_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);

    // Đăng ký timer & sự kiện màn hình
    lv_display_add_event_cb(disp, on_refr_start, LV_EVENT_REFR_START, NULL);
    lv_display_add_event_cb(disp, on_refr_ready, LV_EVENT_REFR_READY, NULL);
    lv_timer_create(on_follow_timer, 33, NULL);

    latlon_to_px(START_LAT, START_LON, zoom, &cx, &cy);
    reload_all();
}

// ---------- Giao diện Ngày/Đêm ----------
static void theme_apply(void)
{
    const bool n = theme_night;
    lv_obj_set_style_bg_color(lv_screen_active(), lv_color_hex(n ? 0x10161D : 0xDCEAF2), 0);
    for (int i = 0; i < theme_btn_n; i++) {
        lv_obj_set_style_bg_color(theme_btns[i], n ? lv_color_hex(0x1E293B) : lv_color_hex(0x0284C7), 0);
        lv_obj_set_style_text_color(theme_btns[i], n ? lv_color_hex(0xE2E8F0) : lv_color_white(), 0);
    }
    for (int k = 0; k < MAX_LABELS; k++) {
        lv_obj_set_style_text_color(lbl_pool[k], lv_color_hex(n ? 0xE6E6E6 : 0x202020), 0);
        lv_obj_set_style_bg_color(lbl_pool[k], n ? lv_color_black() : lv_color_white(), 0);
    }
    lv_obj_set_style_text_color(theme_attr, lv_color_hex(n ? 0xB0B0B0 : 0x303030), 0);
    lv_obj_set_style_bg_color(theme_attr, n ? lv_color_black() : lv_color_white(), 0);
    lv_opa_t dark = n ? LV_OPA_80 : LV_OPA_70;
    lv_obj_set_style_bg_opa(theme_box, dark, 0);
    lv_obj_set_style_bg_opa(lbl_status, dark, 0);
    lv_obj_set_style_bg_opa(lbl_street, dark, 0);
    lv_obj_set_style_text_color(lbl_speed, lv_color_white(), 0);
    lv_obj_set_style_text_color(lbl_street, lv_color_white(), 0);
    lv_obj_set_style_text_color(theme_unit, lv_color_hex(n ? 0x94A3B8 : 0xCBD5E1), 0);
    lv_obj_set_style_bg_color(turn_panel, lv_color_hex(n ? 0x12284F : 0x1E4FB0), 0);
}

void nav_set_theme(bool night)
{
    if (!map_img || night == theme_night) return;
    lvgl_port_lock(0);
    theme_night = night;
    xSemaphoreTake(cache_mtx, portMAX_DELAY);
    for (int i = 0; i < CACHE_N; i++) if (cache[i].state != T_LOADING) cache[i].state = T_FREE;
    req_n = 0;
    xSemaphoreGive(cache_mtx);
    theme_apply();
    reload_all();
    lvgl_port_unlock();
    app_prefs_save_cfg();
}

// ---------- Khởi động an toàn 100% (LCD -> Splash -> Bật BL -> Cảm ứng -> Loa/Radar -> SD -> GPS -> BLE) ----------
void app_main(void)
{
    // 1. NVS an toàn ngay đầu (tự xử lý nếu nạp đè từ firmware Arduino cũ)
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);
    app_prefs_load();

    // 2. Phần cứng phụ trợ (tắt amp IO1 chống ù, tắt relay IO2, ADC pin, nút BOOT, LED RGB)
    hw_early_init();

    // 3. Khởi tạo màn hình ILI9341V ES3C28P TRƯỚC SD/BLE (DMA sạch, chuỗi lệnh chuẩn, xóa GRAM nền tối)
    lv_display_t *disp = hw_display_init();

    // 4. Vẽ Splash Screen thương hiệu "NOVARA TRẦN TIÊN PRO" xuống GRAM rồi MỚI bật đèn nền -> 0% màn trắng!
    lvgl_port_lock(0);
    splash_create(disp);
    lvgl_port_unlock();
    vTaskDelay(pdMS_TO_TICKS(50));
    hw_backlight_set(true);

    // 5. Khởi tạo Cảm ứng điện dung FT6336G & I2C0 dùng chung
    splash_step(disp, 30, "Khởi tạo cảm ứng FT6336G & I2C0...");
    lvgl_port_lock(0);
    hw_i2c_touch_init();
    lvgl_port_unlock();

    // 6. Khởi tạo Loa ES8311 + I2S0 + Radar chống trộm LD2401C (IO3)
    splash_step(disp, 50, "Khởi tạo loa ES8311 & Radar chống trộm...");
    hw_audio_radar_init();
    hw_play_chime(CHIME_BOOT_OK);

    // 7. Khởi tạo thẻ MicroSD (SDIO 1-bit) + Cache PSRAM 32 tile + Dữ liệu tên đường
    splash_step(disp, 70, "Kiểm tra thẻ MicroSD & bản đồ...");
    sd_ok = sd_try_mount();
    if (sd_ok) navmap_present();
    cache_init();
    streets_init();

    // 8. Khởi tạo Logger CSV & Tự dò GPS 4 chân
    splash_step(disp, 88, "Bật tự dò GPS 4 chân an toàn...");
    log_init();
    gps_init();

    splash_step(disp, 100, sd_ok ? "Sẵn sàng! Đang mở bản đồ Trần Tiên..." : "Sẵn sàng (chưa gắn thẻ SD)...");
    vTaskDelay(pdMS_TO_TICKS(600));

    // 9. Xóa Splash và dựng toàn bộ giao diện chính Novara Trần Tiên PRO trước khi mở BLE
    lvgl_port_lock(0);
    if (splash_scr) {
        lv_obj_del(splash_scr);
        splash_scr = NULL;
        splash_bar = NULL;
        splash_status = NULL;
    }
    ui_create(disp);
    theme_apply();
    lv_refr_now(disp);
    lvgl_port_unlock();

    // 10. Khởi tạo BLE "NavESP" sau khi toàn bộ UI đã sẵn sàng (tránh race condition khi điện thoại tự nối lại)
    ble_nav_init();

    ESP_LOGI(TAG, "Novara Tran Tien PRO v2.0 san sang - RAM noi %u KB, PSRAM %u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}
