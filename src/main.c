/*
 * NOVARA TRẦN TIÊN PRO v3.0 — Bản đồ Vector Offline + Tìm đường A* Turn-by-Turn + HUD + Loa ES8311 + Radar (ES3C28P)
 *
 * Vượt trội toàn diện so với esp32_nav (NavESP):
 *   1. Bản đồ hiển thị 4 tầng tự động trên Core 1 (xoay mượt 30 FPS, KHÔNG BAO GIỜ màn đen/trắng trống):
 *        - Tầng 1: Gói tile ảnh LZ4 trên thẻ SD (/nav_map_<tỉnh>, tương thích 100% esp32nav.thomas-vu.net)
 *        - Tầng 2: Bản đồ Vector Offline nhúng sẵn trong Flash (Lâm Đồng 20km: 192.465 đoạn + 514 POI, zero-copy mmap)
 *        - Tầng 3: Mạng lưới 1.085 đường phố nhúng sẵn từ streets.bin (Buôn Ma Thuột / Đắk Lắk)
 *        - Tầng 4: Lưới tọa độ kỹ thuật số (Tactical Grid) + Vệt hành trình GPS vừa đi qua (160 điểm)
 *   2. Chỉ đường Turn-by-Turn hoàn hảo HOẠT ĐỘNG ĐỘC LẬP KHÔNG CẦN ĐIỆN THOẠI:
 *        - Nút ĐÍCH mở 514 Địa điểm POI (lọc theo loại, xếp gần->xa) hoặc chế độ Chấm đích trực tiếp trên bản đồ.
 *        - Tìm đường xe máy A* trên 106.028 nút giao thông -> vẽ tuyến xanh, mũi tên rẽ từng bước, khoảng cách, ETA.
 *        - Tự động tính lại tuyến (Auto-Reroute) khi đi lệch tuyến > 40m, hỗ trợ chạy thử SIM ngay trên tuyến vừa tìm.
 *        - Phát âm thanh chỉ đường qua loa ES8311 (Ting-tong <120m, Bíp đôi <25m, Lệch tuyến, Đến nơi, Quá tốc độ).
 *        - Vẫn tương thích 100% BLE "NavESP" & file tuyến /sdcard/navora/active.csv.
 *   3. Buồng lái HUD tốc độ lớn + La bàn 8 hướng + Trip/MAX/AVG/ODO + Chống trộm Radar IO3 (5 kiểu còi)
 *      + Ghim 3 điểm yêu thích + Đèn IO2 + LED RGB IO42 + Nút BOOT IO0 + Tự dò GPS 4 chân có thanh sóng dB.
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
#include "offline_nvm.h"
#include "flash_pak.h"
#include "ble_nav.h"

static const char *TAG = "novara_v31";

// ===== Thẻ nhớ MicroSD (SDMMC SDIO 1-bit) =====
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
#define FALLBACK_LAT      12.6845000
#define FALLBACK_LON      108.0505000
#define BMT_CENTER_LAT    12.6845000
#define BMT_CENTER_LON    108.0505000
#define START_ZOOM        15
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
#define STREET_MAX_M      35
#define NSLOT             (GRID_W * GRID_H)
#define TILE_BYTES        (TILE * TILE * 2)
#define CACHE_N           20         // 20 x 128 KB = 2.5 MB PSRAM (dư >3 MB PSRAM cho A* routing & Spatial Grid)
#define MAX_REQ           ((GRID_W + 2) * (GRID_H + 2))

// Màu lưới tọa độ dự phòng (chỉ dùng khi ngoài mọi vùng bản đồ SD/NVM/streets)
#define GRID_DAY_BG       0xDF5E
#define GRID_DAY_MAJOR    0xB65B
#define GRID_DAY_MINOR    0xCEFA
#define GRID_NIGHT_BG     0x10A3
#define GRID_NIGHT_MAJOR  0x29A7
#define GRID_NIGHT_MINOR  0x18E4

LV_FONT_DECLARE(font_vn_16);
LV_FONT_DECLARE(font_vn_14);
LV_FONT_DECLARE(font_vn_12);

// ===== Trạng thái hiển thị & cài đặt =====
enum { VIEW_MAP = 0, VIEW_HUD = 1 };
static int cur_view = VIEW_MAP;
static int cur_menu_tab = 0;
static bool auto_night = false;
static uint8_t speed_limit_kmh = 60;
static const uint8_t SPEED_LIMIT_OPTS[] = { 0, 40, 50, 60, 70, 80 };

// ===== Đồng hồ hành trình (Trip + ODO lưu NVS) & Vệt hành trình GPS =====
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

#define BREADCRUMB_MAX 160
typedef struct { double mx, my; } bc_pt_t;
static bc_pt_t breadcrumbs[BREADCRUMB_MAX];
static int bc_count, bc_head;
static double bc_last_lat, bc_last_lon;
static bool bc_has_last;

// ===== 3 Điểm ghim nhanh (Tab Xe/Ghim) + 16 Địa điểm đã lưu & Lịch sử (lưu bền vững NVS Flash) =====
#define MAX_WAYPOINTS     3
#define MAX_SAVED_PLACES  16
#define DEST_CAT_SAVED    8
typedef struct {
    bool valid;
    double lat;
    double lon;
} waypoint_t;
static waypoint_t waypoints[MAX_WAYPOINTS];
static const char *WP_NAMES[MAX_WAYPOINTS] = { "Nhà", "Bãi xe", "Điểm 3" };
static int active_wp = -1;

typedef struct {
    uint8_t valid;
    uint8_t tag;      // 0=Nhà, 1=Bãi xe, 2=Cơ quan, 3=Quán, 4=Xăng, 5=Yêu thích, 6=Lịch sử
    uint8_t pinned;   // 1 = người dùng chủ động lưu, 0 = tự động lưu lịch sử đi đường
    uint8_t _pad;
    double lat;
    double lon;
    char name[48];
} saved_place_t;
static saved_place_t saved_places[MAX_SAVED_PLACES];
static const char *SAVED_TAGS[7] = { "Nhà", "Bãi xe", "Cơ quan", "Quán", "Xăng", "Lưu", "Lịch sử" };

// ===== Thành phần UI chính =====
static lv_obj_t *map_img;
static lv_image_dsc_t comp_dsc;
static uint16_t *comp_buf;
static int tile_key[NSLOT][4];
static lv_obj_t *lbl_status;
static lv_obj_t *st_gps, *st_sv, *st_sim, *st_ble, *st_rad, *st_log, *st_bat;
static lv_obj_t *btn_menu_quick, *btn_dest_quick;
static lv_obj_t *wp_banner, *wp_banner_lbl;
static lv_obj_t *toast_box, *toast_lbl;
static int64_t toast_until_us;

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

// UI Splash
static lv_obj_t *splash_scr, *splash_bar, *splash_status;

// UI Buồng lái HUD
static lv_obj_t *hud_layer, *hud_arc, *hud_speed_lbl, *hud_limit_lbl;
static lv_obj_t *hud_dir_lbl, *hud_deg_lbl, *hud_time_lbl, *hud_meta_lbl;
static lv_obj_t *hud_nav_bar, *hud_nav_lbl;
static lv_obj_t *hud_trip_val, *hud_max_val, *hud_avg_val, *hud_odo_val;
static lv_obj_t *hud_light_btn_lbl, *hud_btn_light;

// UI Trình chọn Điểm đến, Lưu địa điểm & Chỉ đường Offline (Đã lưu + 514 POI + Chấm bản đồ)
#define DEST_ROWS 5
static lv_obj_t *dest_panel, *dest_cat_lbl, *dest_saved_btn_lbl, *dest_page_lbl, *dest_cancel_btn;
static lv_obj_t *dest_row_btns[DEST_ROWS], *dest_row_lbls[DEST_ROWS];
static lv_obj_t *dest_confirm_box, *dest_confirm_title, *dest_confirm_info;
static lv_obj_t *dest_cfm_btn3, *dest_cfm_btn3_lbl, *dest_cfm_btn4, *dest_cfm_btn4_lbl;
static lv_obj_t *pick_cross_h, *pick_cross_v, *pick_bar;
static bool pick_mode;
static int dest_cat = 7;             // 0..6=POI, 7=Tất cả POI, 8=Đã lưu
static int dest_page = 0;
static uint16_t *dest_ids;
static int dest_total;
static double picked_lat, picked_lon;
static char picked_name[72];
static int picked_saved_idx = -1;    // >= 0 nếu đang xem 1 mục trong danh sách Đã lưu
static uint8_t picked_poi_tag = 5;

// UI Trung tâm Điều khiển 4 Tab
static lv_obj_t *menu_panel;
static lv_obj_t *tab_btns[4], *tab_pages[4];
static lv_obj_t *gps_badge, *gps_badge_lbl, *gps_info1, *gps_info2, *gps_info3;
static lv_obj_t *gps_snr_bar, *gps_snr_lbl, *gps_btn_sim_lbl;
static lv_obj_t *rad_badge, *rad_badge_lbl, *rad_arm_btn, *rad_arm_lbl;
static lv_obj_t *rad_siren_btn, *rad_siren_lbl;
static lv_obj_t *rad_tone_lbl, *rad_vol_lbl, *rad_dur_lbl;
static lv_obj_t *veh_light_btn, *veh_light_lbl, *veh_trip_lbl;
static lv_obj_t *wp_row_lbl[MAX_WAYPOINTS], *wp_go_btn_lbl[MAX_WAYPOINTS];
static lv_obj_t *cfg_theme_lbl, *cfg_autonight_lbl, *cfg_sound_lbl, *cfg_spd_lbl, *cfg_led_lbl, *cfg_region_lbl;
static lv_obj_t *cfg_sys_lbl;

// Forward declarations
static volatile bool sd_ok;
static void log_event(const char *fmt, ...);
static void update_status(void);
static void layout_tiles(void);
static void reload_all(void);
static void sim_set(bool on, const char *source);
static void theme_apply(void);
static void set_view_mode(int view);
static void menu_open_tab(int tab);
static void menu_close(void);
static void dest_open(void);
static void dest_close(void);
static void dest_refresh_list(void);
static void pick_mode_set(bool on);
static void show_toast(const char *msg, uint32_t col_hex, int ms);
static bool start_offline_route(double to_lat, double to_lon, const char *dest_name, bool start_sim, bool is_reroute);
static bool streets_render_tile(int z, int tx, int ty, bool night, uint16_t *dst);
static const char *current_street(double lat, double lon, float heading, bool moving);
static float dist_m(float la1, float lo1, float la2, float lo2);
static void saved_add(double lat, double lon, const char *name, uint8_t tag, bool pinned);
static int saved_count(void);

// ---------- Lưu/đọc cấu hình NVS ----------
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
    size_t blob_sz = sizeof(saved_places);
    if (nvs_get_blob(h, "saved_v1", saved_places, &blob_sz) != ESP_OK || blob_sz != sizeof(saved_places)) {
        memset(saved_places, 0, sizeof(saved_places));
    }
    nvs_close(h);
}

static void saved_save_nvs_and_sd(void)
{
    nvs_handle_t h;
    if (nvs_open("nav", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "saved_v1", saved_places, sizeof(saved_places));
        nvs_commit(h);
        nvs_close(h);
    }
    if (sd_ok) {
        mkdir(MOUNT_POINT "/navora", 0775);
        FILE *f = fopen(MOUNT_POINT "/navora/saved_places.csv", "w");
        if (f) {
            fputs("tag,pinned,lat,lon,name\n", f);
            for (int i = 0; i < MAX_SAVED_PLACES; i++) {
                if (!saved_places[i].valid) continue;
                fprintf(f, "%u,%u,%.7f,%.7f,%s\n",
                        saved_places[i].tag, saved_places[i].pinned,
                        saved_places[i].lat, saved_places[i].lon, saved_places[i].name);
            }
            fclose(f);
        }
    }
}

static int saved_count(void)
{
    int c = 0;
    for (int i = 0; i < MAX_SAVED_PLACES; i++) if (saved_places[i].valid) c++;
    return c;
}

static void saved_auto_name(double lat, double lon, char *out, size_t sz)
{
    const char *st = current_street(lat, lon, 0, false);
    if (st && st[0]) {
        strncpy(out, st, sz - 1);
        out[sz - 1] = 0;
        return;
    }
    if (nvm_is_ready() && nvm_contains_latlon(lat, lon)) {
        uint16_t id = 0;
        if (nvm_query_places(lat, lon, 7, &id, 1) > 0) {
            double pla, plo; const char *nm;
            if (nvm_get_place(id, &pla, &plo, NULL, &nm) && nm && nm[0] &&
                dist_m((float)lat, (float)lon, (float)pla, (float)plo) < 350.0f) {
                strncpy(out, nm, sz - 1);
                out[sz - 1] = 0;
                return;
            }
        }
    }
    snprintf(out, sz, "Điểm lưu #%d", saved_count() + 1);
}

static void saved_add(double lat, double lon, const char *name, uint8_t tag, bool pinned)
{
    char clean[48];
    if (name && name[0]) { strncpy(clean, name, sizeof(clean) - 1); clean[sizeof(clean) - 1] = 0; }
    else saved_auto_name(lat, lon, clean, sizeof(clean));
    if (tag > 6) tag = 5;

    // Kiểm tra trùng (cùng tên hoặc cách nhau < 25m) để cập nhật thay vì nhân bản
    int exist = -1;
    for (int i = 0; i < MAX_SAVED_PLACES; i++) {
        if (!saved_places[i].valid) continue;
        if (strcmp(saved_places[i].name, clean) == 0 ||
            dist_m((float)lat, (float)lon, (float)saved_places[i].lat, (float)saved_places[i].lon) < 25.0f) {
            exist = i;
            break;
        }
    }
    saved_place_t item = {
        .valid = 1,
        .tag = tag,
        .pinned = pinned ? 1 : 0,
        ._pad = 0,
        .lat = lat,
        .lon = lon,
    };
    strncpy(item.name, clean, sizeof(item.name) - 1);
    if (exist >= 0) {
        if (saved_places[exist].pinned && !pinned) {
            // Không ghi đè mục người dùng đã ghim bằng bản ghi lịch sử
            item.pinned = 1;
            item.tag = saved_places[exist].tag;
        }
        for (int i = exist; i + 1 < MAX_SAVED_PLACES; i++) saved_places[i] = saved_places[i + 1];
        saved_places[MAX_SAVED_PLACES - 1].valid = 0;
    }

    // Chèn mục chủ động lưu (pinned) lên đầu; mục lịch sử chèn ngay sau nhóm pinned
    int pos = 0;
    if (!item.pinned) {
        while (pos < MAX_SAVED_PLACES && saved_places[pos].valid && saved_places[pos].pinned) pos++;
    }
    if (pos >= MAX_SAVED_PLACES) pos = MAX_SAVED_PLACES - 1;
    for (int i = MAX_SAVED_PLACES - 1; i > pos; i--) saved_places[i] = saved_places[i - 1];
    saved_places[pos] = item;
    saved_save_nvs_and_sd();
}

static void saved_delete(int idx)
{
    if (idx < 0 || idx >= MAX_SAVED_PLACES || !saved_places[idx].valid) return;
    for (int i = idx; i + 1 < MAX_SAVED_PLACES; i++) saved_places[i] = saved_places[i + 1];
    saved_places[MAX_SAVED_PLACES - 1].valid = 0;
    saved_save_nvs_and_sd();
}

static void saved_cycle_tag(int idx)
{
    if (idx < 0 || idx >= MAX_SAVED_PLACES || !saved_places[idx].valid) return;
    saved_places[idx].tag = (saved_places[idx].tag + 1) % 6;   // Nhà -> Bãi xe -> Cơ quan -> Quán -> Xăng -> Lưu
    saved_places[idx].pinned = 1;
    saved_save_nvs_and_sd();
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
    nvs_set_u32(h, "odo_dm", (uint32_t)(trip.odo_m / 10.0));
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

// ---------- Toán học & Tọa độ ----------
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
    return DIRS[((int)lroundf(deg / 45.0f)) & 7];
}

// ---------- GPS (UBX + NMEA + BeiDou + Tự dò 4 chân an toàn trên ES3C28P) ----------
enum {
    GPS_LINK_PROBING = 0,
    GPS_LINK_DISCONNECTED = 1,
    GPS_LINK_RAW_ONLY = 2,
    GPS_LINK_CONNECTED = 3,
    GPS_LINK_FIXED = 4,
};

typedef struct { int rx, tx; const char *label; bool swapped; } gps_port_t;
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
    int rx_pin, tx_pin;
    const char *port_label;
    bool swapped;
    int baud;
    const char *proto;
    uint32_t raw_bytes, valid_frames;
    char last_talker[8];
} gps_diag_t;

typedef struct {
    bool have_pos;
    double lat, lon;
    float speed_mps, heading, alt_m;
    uint8_t fix_type;
    bool fix_ok;
    uint8_t num_sv;
    int64_t t_us;
    float h_acc_m, s_acc_mps;
    uint16_t year;
    uint8_t month, day, hour, min, sec;
    uint8_t sv_view, cno_max;
    float cno_mean;
} gps_data_t;

static gps_data_t gps;
static gps_diag_t gps_diag = { .link_state = GPS_LINK_PROBING, .rx_pin = 44, .tx_pin = 43, .port_label = "UART", .baud = 9600, .proto = "--" };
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
    gps.alt_m = i32(p + 36) / 1000.0f;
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
            gps.have_pos = true; gps.lat = lat; gps.lon = lon; gps.t_us = now;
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
        gps.have_pos = true; gps.lat = lat; gps.lon = lon;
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
        gsv[k].t_sum += c; gsv[k].t_cnt++;
        if (c > gsv[k].t_max) gsv[k].t_max = c;
    }
    if (num != total) return;
    gsv[k].view = atoi(f[3]); gsv[k].sum = gsv[k].t_sum; gsv[k].cnt = gsv[k].t_cnt; gsv[k].max = gsv[k].t_max;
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
    line[len] = 0; len = -1;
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
    for (int i = 0; i < n; i++) { ubx_feed(buf[i]); nmea_feed(buf[i]); }
}

static bool ubx_cfg(const char *name, uint8_t cls, uint8_t id, const uint8_t *payload, int len)
{
    uint8_t msg[48] = { 0xB5, 0x62, cls, id, len, 0 };
    memcpy(msg + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6 + len; i++) { a += msg[i]; b += a; }
    msg[6 + len] = a; msg[7 + len] = b;
    cfg_wait_cls = cls; cfg_wait_id = id;
    for (int attempt = 0; attempt < 2; attempt++) {
        cfg_result = 0;
        uart_write_bytes(GPS_UART, msg, 8 + len);
        TickType_t t0 = xTaskGetTickCount();
        while (cfg_result == 0 && xTaskGetTickCount() - t0 < pdMS_TO_TICKS(500)) gps_poll_uart(pdMS_TO_TICKS(20));
        if (cfg_result != 0) break;
    }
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
    if (gps_uart_installed) { uart_driver_delete(GPS_UART); gps_uart_installed = false; }
    gps_release_all_pins();
    uart_config_t cfg = {
        .baud_rate = baud, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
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
    gps_diag.link_state = state; gps_diag.rx_pin = port->rx; gps_diag.tx_pin = port->tx;
    gps_diag.port_label = port->label; gps_diag.swapped = port->swapped;
    gps_diag.baud = baud; gps_diag.proto = proto;
    gps_diag.raw_bytes = gps_raw_bytes; gps_diag.valid_frames = gps_nmea_ok + gps_ubx_frames;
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
        gps.have_pos = false; gps.fix_ok = false; gps.fix_type = 0;
        gps.num_sv = 0; gps.sv_view = 0; gps.cno_max = 0; gps.cno_mean = 0;
        taskEXIT_CRITICAL(&gps_lock);

        bool found = false, first_pass_done = false, found_ubx = false;
        int found_port = 0, found_baud = 9600, stage = 0;
        static const int STAGE_BAUDS[] = { 0, 2, 1 };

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
                            found = true; found_port = (int)p; found_baud = baud;
                            found_ubx = (gps_ubx_frames >= 2 && gps_nmea_ok < 2);
                            break;
                        }
                        if (gps_raw_bytes >= 6) {
                            gps_diag_update(GPS_LINK_RAW_ONLY, port, baud, "--");
                            if (elapsed >= 2200) break;
                        } else if (elapsed >= 1350) break;
                    }
                    if (found || gps_rescan_req) break;
                    if (gps_raw_bytes >= 6) {
                        sweep_pin = true; sweep_done++;
                        if (sweep_done >= GPS_BAUD_COUNT) break;
                        b_idx = (b_idx + 1) % GPS_BAUD_COUNT;
                    } else break;
                }
            }
            if (!found && !gps_rescan_req) {
                first_pass_done = true;
                if (gps_diag.link_state != GPS_LINK_RAW_ONLY)
                    gps_diag_update(GPS_LINK_DISCONNECTED, &GPS_PORTS[0], 9600, "--");
                stage++;
            }
        }
        if (gps_rescan_req || !found) continue;

        const gps_port_t *port = &GPS_PORTS[found_port];
        const char *proto = found_ubx ? "UBX" : "NMEA";
        ESP_LOGI(TAG, "DA NOI GPS! %s %s IO%d%s @ %d", proto, port->label, port->rx, port->swapped ? " dao" : "", found_baud);
        log_event("DA NOI GPS %s %s IO%d %d", proto, port->label, port->rx, found_baud);
        gps_diag_update(GPS_LINK_CONNECTED, port, found_baud, proto);

        uart_set_pin(GPS_UART, port->tx, port->rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (found_ubx) gps_config_m8u();
        else gps_config_nmea_safe();

        gps_last_frame_us = esp_timer_get_time();
        while (!gps_rescan_req) {
            gps_poll_uart(pdMS_TO_TICKS(50));
            int64_t now = esp_timer_get_time();
            if (now - gps_last_frame_us > 6000000) break;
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
        g->have_pos = true; g->lat = p->lat; g->lon = p->lon;
        g->speed_mps = p->speed; g->heading = p->heading;
        g->fix_type = 3; g->fix_ok = true;
        g->t_us = sim_t0 + step * 100000;
    }
}

// ---------- Ghi log CSV ra thẻ SD ----------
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
            return f;
        }
    }
    return NULL;
}

static void logger_task(void *arg)
{
    static char line[LOG_LINE_MAX];
    FILE *f = NULL;
    TickType_t last_sync = xTaskGetTickCount();
    while (1) {
        bool got = xQueueReceive(log_q, line, pdMS_TO_TICKS(500)) == pdTRUE;
        if (!f && sd_ok) f = log_open();
        if (got && f && fputs(line, f) < 0) { fclose(f); f = NULL; }
        if (f && xTaskGetTickCount() - last_sync > pdMS_TO_TICKS(LOG_SYNC_MS)) {
            if (fflush(f) != 0 || fsync(fileno(f)) != 0) { fclose(f); f = NULL; }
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
    slot.clk = PIN_SD_CLK; slot.cmd = PIN_SD_CMD; slot.d0 = PIN_SD_D0;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false, .max_files = 8, .allocation_unit_size = 16 * 1024,
    };
    if (esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot, &mount_cfg, &sd_card) != ESP_OK) {
        sd_card = NULL;
        return false;
    }
    return true;
}

static void sd_unmount(void)
{
    if (!sd_card) return;
    esp_vfs_fat_sdcard_unmount(MOUNT_POINT, sd_card);
    sd_card = NULL;
}

// ---------- Cache tile 4 tầng trong PSRAM ----------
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
    for (int i = 0; i < CACHE_N; i++) if (cache[i].state != T_FREE && key_eq(cache[i].key, key)) return &cache[i];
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
    if (!sd_ok) return false;
    if (navmap_state < 0) {
        int found = 0;
        DIR *d = opendir(MOUNT_POINT);
        struct dirent *e;
        while (d && (e = readdir(d)) && found < NAVMAP_MAX_ROOTS) {
            if (e->d_type != DT_DIR) continue;
            if (strcasecmp(e->d_name, "navmap") != 0 && strncasecmp(e->d_name, "nav_map_", 8) != 0) continue;
            if (strlen(e->d_name) >= sizeof(navmap_roots[0])) continue;
            strcpy(navmap_roots[found++], e->d_name);
        }
        if (d) closedir(d);
        navmap_n = found;
        navmap_state = found > 0;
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
        if (p->set == set && p->x == x14 && p->y == y14) { p->last = ++pack_tick; return p->missing ? NULL : p; }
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
        v->missing = true; return NULL;
    }
    v->n = h[4] | (h[5] << 8);
    v->str_off = u32(h + 8); v->str_len = u32(h + 12);
    v->idx = heap_caps_malloc(v->n * 12 + 1, MALLOC_CAP_SPIRAM);
    if (!v->idx || fread(v->idx, 12, v->n, f) != v->n) {
        fclose(f); heap_caps_free(v->idx); v->idx = NULL; v->missing = true; return NULL;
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
        if (e[0] == z && e[1] == rx && e[2] == ry) return fseek(p->f, u32(e + 4), SEEK_SET) == 0 ? p->f : NULL;
    }
    return NULL;
}

// Engine nạp tile 4 tầng: (1) SD /nav_map_* -> (2) Vector Flash .nvm (Lâm Đồng) -> (3) Vector streets.bin (Đắk Lắk) -> (4) Grid
static int load_tile(const int *key, uint8_t *dst, uint8_t *tmp)
{
    int64_t t0 = esp_timer_get_time();
    const bool lz = key[0] & 1, night = key[0] & 2;
    int res = LOAD_MISSING;

    // Tầng 1: Thử đọc tile ảnh từ thẻ SD (nếu thẻ đang gắn)
    if (sd_ok) {
        char path[64];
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
        if (f) {
            uint8_t hdr[12];
            res = LOAD_OK;
            if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr)) res = LOAD_ERROR;
            else if (hdr[0] != LV_IMAGE_HEADER_MAGIC || hdr[1] != LV_COLOR_FORMAT_RGB565) res = LOAD_MISSING;
            else if (lz) {
                uint32_t ch[3];
                if (fread(ch, 1, sizeof(ch), f) != sizeof(ch)) res = LOAD_ERROR;
                else if (ch[0] != 2 || ch[1] > TILE_BYTES + 1024 || ch[2] != TILE_BYTES) res = LOAD_MISSING;
                else if (fread(tmp, 1, ch[1], f) != ch[1]) res = LOAD_ERROR;
                if (res == LOAD_OK && LZ4_decompress_safe((const char *)tmp, (char *)dst, ch[1], TILE_BYTES) != TILE_BYTES) res = LOAD_MISSING;
            } else {
                if (fread(dst, 1, TILE_BYTES, f) != TILE_BYTES) res = LOAD_ERROR;
            }
            if (own) fclose(f);
            if (res == LOAD_OK) {
                any_sd_tile_loaded = true;
                last_load_ms = (int)((esp_timer_get_time() - t0) / 1000);
                return LOAD_OK;
            }
        }
    }

    // Tầng 2: Bản đồ ảnh HD NavESP nhúng trực tiếp trong Flash nội (Buôn Ma Thuột / Nguyễn Tất Thành - 651 tile!)
    if (flash_pak_load_tile(key[1], key[2], key[3], night, dst, tmp)) {
        last_load_ms = (int)((esp_timer_get_time() - t0) / 1000);
        return LOAD_OK;
    }

    // Tầng 3: Bản đồ Vector Offline nhúng trong Flash (Lâm Đồng 20 km - 192.465 đoạn, 2-5 ms/tile!)
    if (nvm_render_tile(key[1], key[2], key[3], night, (uint16_t *)dst)) {
        last_load_ms = (int)((esp_timer_get_time() - t0) / 1000);
        return LOAD_OK;
    }

    // Tầng 4: Vẽ mạng lưới đường phố từ streets.bin (Đắk Lắk mở rộng - 1.085 đường!)
    if (streets_render_tile(key[1], key[2], key[3], night, (uint16_t *)dst)) {
        last_load_ms = (int)((esp_timer_get_time() - t0) / 1000);
        return LOAD_OK;
    }

    last_load_ms = (int)((esp_timer_get_time() - t0) / 1000);
    return res == LOAD_ERROR ? LOAD_ERROR : LOAD_MISSING;
}

static volatile int st_want_x = -1, st_want_y = -1;
static int st_have_x = -1, st_have_y = -1;
static void streets_window_load(int x14, int y14);

// Task nền trên Core 1: KHÔNG BAO GIỜ chặn render vector khi không có thẻ SD!
static void loader_task(void *arg)
{
    uint8_t *tmp = heap_caps_malloc(TILE_BYTES + 1024, MALLOC_CAP_SPIRAM);
    int64_t last_sd_retry = 0;

    while (1) {
        // Thử mount lại thẻ SD không chặn mỗi 5 giây khi không có thẻ
        if (!sd_ok) {
            int64_t now = esp_timer_get_time();
            if (now - last_sd_retry > 5000000) {
                last_sd_retry = now;
                pack_close_all();
                sd_unmount();
                if (sd_try_mount()) {
                    sd_ok = true;
                    if (navmap_present()) {
                        // Có gói ảnh mới trên SD -> xóa cache để nạp ảnh SD ưu tiên
                        xSemaphoreTake(cache_mtx, portMAX_DELAY);
                        for (int i = 0; i < CACHE_N; i++) if (cache[i].state != T_LOADING) cache[i].state = T_FREE;
                        xSemaphoreGive(cache_mtx);
                    }
                    tiles_ready = true;
                }
            }
        }

        int wx = st_want_x, wy = st_want_y;
        if (sd_ok && wx >= 0 && (wx != st_have_x || wy != st_have_y) && navmap_present()) {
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
        if (res == LOAD_ERROR) { sd_ok = false; last_sd_retry = esp_timer_get_time(); }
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
        t->dsc.header.w = TILE; t->dsc.header.h = TILE; t->dsc.header.stride = TILE * 2;
        t->dsc.data = t->buf; t->dsc.data_size = TILE_BYTES;
    }
    xTaskCreatePinnedToCore(loader_task, "tiles", 8192, NULL, 3, &loader_handle, 1);
}

// ---------- Tên đường & Địa danh đứng thẳng (streets.bin + 514 POI từ .nvm) ----------
extern const uint8_t streets_bin_start[] asm("_binary_streets_bin_start");

typedef struct { double mx, my; uint16_t name; uint8_t prio; } label_t;
typedef struct { uint16_t name; uint8_t prio; uint16_t n; float *pts; float lat0, lat1, lon0, lon1; } road_t;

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
        heap_caps_free(name_hash); name_hash = nh; hash_cap = nc;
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
        st_name_w = nw; cap_names = nc;
    }
    char *c = heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM);
    if (!c) return -1;
    memcpy(c, p, len); c[len] = 0;
    st_names[n_names] = c; st_name_w[n_names] = 0;
    name_hash[k] = n_names + 1;
    return n_names++;
}

static int label_cmp(const void *a, const void *b)
{
    return (int)((const label_t *)a)->prio - (int)((const label_t *)b)->prio;
}

static void streets_merge(const uint8_t *const *chunks, int n_chunks, bool include_nvm_places)
{
    int tot_l = include_nvm_places ? nvm_place_count() : 0, tot_r = 0;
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
    if (!labels || !roads) { heap_caps_free(labels); heap_caps_free(roads); return; }

    int nl_out = 0, nr_out = 0;
    // Bổ sung 514 nhãn địa danh & POI từ bản đồ vector .nvm (Lâm Đồng) để luôn hiện tên đứng thẳng!
    if (include_nvm_places && nvm_is_ready()) {
        int np = nvm_place_count();
        for (int i = 0; i < np; i++) {
            double la, lo; uint8_t tp; const char *nm;
            if (!nvm_get_place(i, &la, &lo, &tp, &nm) || !nm || !nm[0]) continue;
            int id = name_intern((const uint8_t *)nm, (int)strlen(nm));
            if (id < 0 || id > 0xFFFF) continue;
            label_t *l = &labels[nl_out++];
            l->mx = (lo + 180.0) / 360.0;
            l->my = (1.0 - log(tan(la * M_PI / 180.0) + 1.0 / cos(la * M_PI / 180.0)) / M_PI) / 2.0;
            l->name = (uint16_t)id;
            l->prio = (tp == 0) ? 2 : (tp <= 2 ? 4 : 5);
        }
    }

    for (int c = 0; c < n_chunks; c++) {
        const uint8_t *p = chunks[c];
        if (memcmp(p, "STR1", 4) != 0) continue;
        p += 4;
        int nn = rd_u16(p); p += 2;
        int *gid = heap_caps_malloc((nn + 1) * sizeof(int), MALLOC_CAP_SPIRAM);
        if (!gid) break;
        for (int i = 0; i < nn; i++) { int len = *p++; gid[i] = name_intern(p, len); p += len; }
        int nl = (int)rd_i32(p); p += 4;
        for (int i = 0; i < nl; i++, p += 12) {
            int id = rd_u16(p + 8);
            if (id >= nn || gid[id] < 0 || gid[id] > 0xFFFF) continue;
            double lat = rd_i32(p) * 1e-7, lon = rd_i32(p + 4) * 1e-7;
            label_t *l = &labels[nl_out++];
            l->mx = (lon + 180.0) / 360.0;
            l->my = (1.0 - log(tan(lat * M_PI / 180.0) + 1.0 / cos(lat * M_PI / 180.0)) / M_PI) / 2.0;
            l->name = gid[id]; l->prio = p[11];
        }
        int nr = (int)rd_i32(p); p += 4;
        for (int i = 0; i < nr; i++) {
            int id = rd_u16(p), npts = rd_u16(p + 4);
            uint8_t prio = p[2]; p += 6;
            const uint8_t *pts = p; p += npts * 8;
            if (id >= nn || gid[id] < 0 || gid[id] > 0xFFFF || npts < 2) continue;
            road_t *r = &roads[nr_out];
            r->pts = heap_caps_malloc(npts * 2 * sizeof(float), MALLOC_CAP_SPIRAM);
            if (!r->pts) continue;
            r->name = gid[id]; r->prio = prio; r->n = npts;
            r->lat0 = r->lon0 = 1e9f; r->lat1 = r->lon1 = -1e9f;
            for (int k = 0; k < npts; k++) {
                float la = rd_i32(pts + 8 * k) * 1e-7f, lo = rd_i32(pts + 8 * k + 4) * 1e-7f;
                r->pts[2 * k] = la; r->pts[2 * k + 1] = lo;
                r->lat0 = fminf(r->lat0, la); r->lat1 = fmaxf(r->lat1, la);
                r->lon0 = fminf(r->lon0, lo); r->lon1 = fmaxf(r->lon1, lo);
            }
            nr_out++;
        }
        heap_caps_free(gid);
    }
    qsort(labels, nl_out, sizeof(label_t), label_cmp);
    for (int i = 0; i < n_roads; i++) heap_caps_free(st_roads[i].pts);
    heap_caps_free(st_roads); heap_caps_free(st_labels);
    st_labels = labels; n_labels = nl_out;
    st_roads = roads; n_roads = nr_out;
}

static void streets_init(void)
{
    const uint8_t *c = streets_bin_start;
    streets_merge(&c, 1, true);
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
                heap_caps_free(b); continue;
            }
            bufs[n++] = b;
        }
    }
    if (n == 0) return;
    lvgl_port_lock(0);
    streets_merge((const uint8_t *const *)bufs, n, true);
    lvgl_port_unlock();
    for (int i = 0; i < n; i++) heap_caps_free(bufs[i]);
}

// Tầng 3: Vẽ trực tiếp 1.085 đường phố từ streets.bin (Buôn Ma Thuột) khi không có ảnh SD & ngoài .nvm
static void st_draw_seg(uint16_t *dst, float x0, float y0, float x1, float y1, int rad, uint16_t col)
{
    const float lo = -6.0f, hi = 262.0f;
    float dx = x1 - x0, dy = y1 - y0, t0 = 0.0f, t1 = 1.0f;
    float p[4] = { -dx, dx, -dy, dy }, q[4] = { x0 - lo, hi - x0, y0 - lo, hi - y0 };
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0.0f) { if (q[i] < 0.0f) return; }
        else {
            float t = q[i] / p[i];
            if (p[i] < 0.0f) { if (t > t0) t0 = t; } else { if (t < t1) t1 = t; }
            if (t0 > t1) return;
        }
    }
    int ix0 = (int)lroundf(x0 + dx * t0), iy0 = (int)lroundf(y0 + dy * t0);
    int ix1 = (int)lroundf(x0 + dx * t1), iy1 = (int)lroundf(y0 + dy * t1);
    int adx = abs(ix1 - ix0), ady = abs(iy1 - iy0);
    int sx = ix0 < ix1 ? 1 : -1, sy = iy0 < iy1 ? 1 : -1, err = adx - ady;
    while (1) {
        int y_a = iy0 - rad < 0 ? 0 : iy0 - rad, y_b = iy0 + rad > 255 ? 255 : iy0 + rad;
        int x_a = ix0 - rad < 0 ? 0 : ix0 - rad, x_b = ix0 + rad > 255 ? 255 : ix0 + rad;
        for (int yy = y_a; yy <= y_b; yy++) {
            uint16_t *row = dst + yy * 256;
            for (int xx = x_a; xx <= x_b; xx++) row[xx] = col;
        }
        if (ix0 == ix1 && iy0 == iy1) break;
        int e2 = err * 2;
        if (e2 > -ady) { err -= ady; ix0 += sx; }
        if (e2 < adx)  { err += adx; iy0 += sy; }
    }
}

static bool streets_render_tile(int z, int tx, int ty, bool night, uint16_t *dst)
{
    if (!st_roads || n_roads == 0) return false;
    double n = (double)(1 << z);
    double lon_w = (double)tx / n * 360.0 - 180.0;
    double lon_e = (double)(tx + 1) / n * 360.0 - 180.0;
    double lat_n = atan(sinh(M_PI * (1.0 - 2.0 * (double)ty / n))) * 180.0 / M_PI;
    double lat_s = atan(sinh(M_PI * (1.0 - 2.0 * (double)(ty + 1) / n))) * 180.0 / M_PI;
    float pad_lat = (float)(lat_n - lat_s) * 0.05f;
    float pad_lon = (float)(lon_e - lon_w) * 0.05f;

    bool any = false;
    for (int i = 0; i < n_roads; i++) {
        const road_t *r = &st_roads[i];
        if (r->lat1 >= lat_s - pad_lat && r->lat0 <= lat_n + pad_lat &&
            r->lon1 >= lon_w - pad_lon && r->lon0 <= lon_e + pad_lon) { any = true; break; }
    }
    if (!any) return false;

    uint16_t bg = night ? 0x10A3 : 0xEF5C;
    for (int i = 0; i < 256 * 256; i++) dst[i] = bg;

    double ox = (double)tx * TILE, oy = (double)ty * TILE;
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < n_roads; i++) {
            const road_t *r = &st_roads[i];
            if (r->lat1 < lat_s - pad_lat || r->lat0 > lat_n + pad_lat ||
                r->lon1 < lon_w - pad_lon || r->lon0 > lon_e + pad_lon) continue;
            uint16_t col;
            int rad;
            if (pass == 0) {
                col = night ? (r->prio <= 1 ? 0x8241 : 0x2966) : (r->prio <= 1 ? 0xB2A1 : 0xBDD7);
                rad = (r->prio <= 1) ? 4 : (r->prio <= 3 ? 3 : 2);
            } else {
                col = night ? (r->prio <= 1 ? 0xF542 : (r->prio <= 3 ? 0xAD94 : 0x52AA))
                            : (r->prio <= 1 ? 0xFDA5 : (r->prio <= 3 ? 0xFECE : 0xFFFF));
                rad = (r->prio <= 1) ? 3 : (r->prio <= 3 ? 2 : 1);
            }
            for (int k = 0; k + 1 < r->n; k++) {
                double x0, y0, x1, y1;
                latlon_to_px(r->pts[2 * k], r->pts[2 * k + 1], z, &x0, &y0);
                latlon_to_px(r->pts[2 * k + 2], r->pts[2 * k + 3], z, &x1, &y1);
                st_draw_seg(dst, (float)(x0 - ox), (float)(y0 - oy), (float)(x1 - ox), (float)(y1 - oy), rad, col);
            }
        }
    }
    return true;
}

static void update_labels(void)
{
    int used = 0;
    if (cur_view == VIEW_MAP && labels_on && st_labels) {
        int max_prio = zoom >= 17 ? 6 : zoom == 16 ? 5 : zoom == 15 ? 4 : 2;
        double scale = TILE * pow(2, zoom);
        float a = map_rot * (float)M_PI / 1800.0f, ca = cosf(a), sa = sinf(a);
        lv_area_t boxes[MAX_LABELS];
        int names_u[MAX_LABELS];
        for (int i = 0; i < n_labels && used < MAX_LABELS; i++) {
            const label_t *l = &st_labels[i];
            if (l->prio > max_prio) break;
            float dx = (float)(l->mx * scale - cx), dy = (float)(l->my * scale - cy);
            if (fabsf(dx) > 300 || fabsf(dy) > 300) continue;
            int sx = MARK_X + (int)(dx * ca - dy * sa), sy = MARK_Y + (int)(dx * sa + dy * ca);
            bool dup = false;
            for (int k = 0; k < used && !dup; k++) dup = names_u[k] == l->name;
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
            for (int k = 0; k < used && !hit; k++)
                hit = b.x1 < boxes[k].x2 + 4 && b.x2 > boxes[k].x1 - 4 && b.y1 < boxes[k].y2 + 2 && b.y2 > boxes[k].y1 - 2;
            if (hit) continue;
            boxes[used] = b; names_u[used] = l->name;
            lv_obj_t *o = lbl_pool[used];
            if (lbl_pool_name[used] != l->name) { lv_label_set_text_static(o, st_names[l->name]); lbl_pool_name[used] = l->name; }
            lv_obj_set_pos(o, b.x1, b.y1);
            lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
            used++;
        }
    }
    for (int k = used; k < MAX_LABELS; k++) {
        if (lbl_pool_name[k] != -1) { lv_obj_add_flag(lbl_pool[k], LV_OBJ_FLAG_HIDDEN); lbl_pool_name[k] = -1; }
    }
}

static const char *current_street(double lat, double lon, float heading, bool moving)
{
    if (st_roads && n_roads > 0) {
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
        if (best_name >= 0) return st_names[best_name];
    }
    return nvm_nearest_street(lat, lon);
}

// ---------- Chỉ đường Turn-by-Turn (Offline A* + Auto-Reroute + BLE + active.csv + SIM) ----------
extern const uint8_t route_bin_start[] asm("_binary_route_bin_start");
extern const uint8_t route_bin_end[] asm("_binary_route_bin_end");
enum { K_STRAIGHT, K_SLIGHT_RIGHT, K_RIGHT, K_SHARP_RIGHT, K_UTURN, K_SHARP_LEFT, K_LEFT, K_SLIGHT_LEFT,
       K_ROUNDABOUT, K_ARRIVE, K_DEPART };
#define OFF_ROUTE_M      40
#define OFF_ROUTE_US     3000000
#define REROUTE_US       4500000
#define ARRIVE_M         30
#define ARRIVE_MIN_US    15000000
#define ARRIVE_HOLD_US   10000000
#define ROUTE_565        0x1B7F
#define ROUTE_EDGE_565   0x09F3
#define TRACK_565        0x07F8

typedef struct { double mx, my; float lat, lon, cum; } rpt_t;
typedef struct { int idx; uint8_t kind, exit; char name[96]; } rstep_t;

static rpt_t *rt_pts;
static int rt_n;
static rstep_t *rt_steps;
static int rt_nsteps;
static int rt_seg;
static uint32_t rt_crc;
static bool rt_is_demo;
static bool rt_is_offline;
static bool rt_preview;
static double rt_dest_lat, rt_dest_lon;
static char rt_dest_name[72];
static int64_t last_reroute_us;

static nav_status_t nav_st;
static float nav_route_dist = -1;
static portMUX_TYPE nav_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t rt_t0, arrive_t;
static bool rt_finished;
static int comp_tx0, comp_ty0;
static lv_obj_t *turn_panel, *turn_icon, *lbl_turn_dist, *lbl_turn_name, *lbl_remain;
static uint8_t __attribute__((aligned(4))) turn_icon_buf[LV_CANVAS_BUF_SIZE(48, 48, 32, LV_DRAW_BUF_STRIDE_ALIGN)];
static char hud_nav_summary[128];
static const rstep_t *chime_soon_step, *chime_now_step;
static bool chime_off_played;

static void route_ui_refresh(void);
static void sim_stop_keep_route(void);
static void sim_build_from_route(void);

static void guidance_reset(void)
{
    rt_t0 = esp_timer_get_time();
    arrive_t = 0; rt_finished = false;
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
    uint32_t n = (uint32_t)rd_i32(p + 4); p += 8;
    if (n < 2 || n > 100000 || (size_t)(end - p) < n * 8 + 2) return false;
    rpt_t *pts = heap_caps_malloc(n * sizeof(rpt_t), MALLOC_CAP_SPIRAM);
    if (!pts) return false;
    for (uint32_t i = 0; i < n; i++, p += 8) {
        rpt_t *r = &pts[i];
        double lat = rd_i32(p) * 1e-7, lon = rd_i32(p + 4) * 1e-7;
        r->lat = lat; r->lon = lon;
        r->mx = (lon + 180.0) / 360.0;
        r->my = (1.0 - log(tan(lat * M_PI / 180.0) + 1.0 / cos(lat * M_PI / 180.0)) / M_PI) / 2.0;
        r->cum = i ? pts[i - 1].cum + dist_m(pts[i - 1].lat, pts[i - 1].lon, r->lat, r->lon) : 0;
    }
    int ns = rd_u16(p); p += 2;
    rstep_t *steps = heap_caps_calloc(ns ? ns : 1, sizeof(rstep_t), MALLOC_CAP_SPIRAM);
    if (!steps) { heap_caps_free(pts); return false; }
    for (int i = 0; i < ns; i++) {
        if (end - p < 7 || end - p < 7 + p[6] || (uint32_t)rd_i32(p) >= n || p[4] > K_DEPART) {
            heap_caps_free(pts); heap_caps_free(steps); return false;
        }
        rstep_t *st = &steps[i];
        st->idx = (int)rd_i32(p); st->kind = p[4]; st->exit = p[5];
        int l = p[6];
        memcpy(st->name, p + 7, l < (int)sizeof(st->name) - 1 ? l : (int)sizeof(st->name) - 1);
        p += 7 + l;
    }
    *out_pts = pts; *out_n = (int)n; *out_steps = steps; *out_ns = ns;
    return true;
}

static void route_unload(void)
{
    route_on = false;
    guidance_reset();
    rt_is_demo = false;
    rt_is_offline = false;
    rt_preview = false;
    heap_caps_free(rt_pts); heap_caps_free(rt_steps);
    rt_pts = NULL; rt_steps = NULL;
    rt_n = rt_nsteps = 0; rt_crc = 0;
}

static void route_load_demo(void)
{
    // Nếu đang ở vùng Lâm Đồng (.nvm) -> tự tính tuyến A* thật trong Lâm Đồng;
    // Nếu đang xem Buôn Ma Thuột (flashpak HD) -> chạy tuyến mẫu route.bin ngay trên nền bản đồ HD Buôn Ma Thuột!
    double mla, mlo;
    px_to_latlon(cx, cy, zoom, &mla, &mlo);
    taskENTER_CRITICAL(&gps_lock);
    bool hp = gps.have_pos; double gla = gps.lat, glo = gps.lon;
    taskEXIT_CRITICAL(&gps_lock);
    bool in_nvm = nvm_is_ready() && ((hp && nvm_contains_latlon(gla, glo)) || (!hp && nvm_contains_latlon(mla, mlo)));
    if (in_nvm) {
        double fla = (hp && nvm_contains_latlon(gla, glo)) ? gla : mla;
        double flo = (hp && nvm_contains_latlon(gla, glo)) ? glo : mlo;
        double tla, tlo;
        const char *dname = NULL;
        if (nvm_pick_demo_dest(fla, flo, &tla, &tlo, &dname)) {
            nvm_route_result_t res;
            if (nvm_find_route(fla, flo, tla, tlo, dname, &res, NULL, 0)) {
                route_unload();
                rt_pts = heap_caps_malloc(res.n_pts * sizeof(rpt_t), MALLOC_CAP_SPIRAM);
                rt_steps = heap_caps_calloc(res.n_steps, sizeof(rstep_t), MALLOC_CAP_SPIRAM);
                if (rt_pts && rt_steps) {
                    for (int i = 0; i < res.n_pts; i++) {
                        rpt_t *r = &rt_pts[i];
                        r->lat = res.pts[i].lat; r->lon = res.pts[i].lon;
                        r->mx = (r->lon + 180.0) / 360.0;
                        r->my = (1.0 - log(tan(r->lat * M_PI / 180.0) + 1.0 / cos(r->lat * M_PI / 180.0)) / M_PI) / 2.0;
                        r->cum = i ? rt_pts[i - 1].cum + dist_m(rt_pts[i - 1].lat, rt_pts[i - 1].lon, r->lat, r->lon) : 0;
                    }
                    for (int i = 0; i < res.n_steps; i++) {
                        rt_steps[i].idx = res.steps[i].idx;
                        rt_steps[i].kind = res.steps[i].kind;
                        rt_steps[i].exit = res.steps[i].exit;
                        strncpy(rt_steps[i].name, res.steps[i].name, sizeof(rt_steps[i].name) - 1);
                    }
                    rt_n = res.n_pts; rt_nsteps = res.n_steps;
                    rt_is_demo = true; route_on = true; rt_seg = 0;
                    nvm_free_route(&res);
                    return;
                }
                nvm_free_route(&res);
                route_unload();
            }
        }
    }
    // Tuyến mẫu Buôn Ma Thuột / Nguyễn Tất Thành (chạy mượt ngay trên nền bản đồ HD Flash!)
    size_t len = route_bin_end - route_bin_start;
    route_unload();
    if (!route_parse(route_bin_start, len, &rt_pts, &rt_n, &rt_steps, &rt_nsteps)) return;
    rt_crc = esp_rom_crc32_le(0, route_bin_start, len);
    rt_is_demo = true; route_on = true; rt_seg = 0;
}

// Tương thích file tuyến /sdcard/navora/active.csv (mỗi dòng: lat,lon[,tên bước rẽ])
static bool route_try_load_sd_csv(void)
{
    if (!sd_ok) return false;
    FILE *f = fopen(MOUNT_POINT "/navora/active.csv", "r");
    if (!f) return false;
    const int MAX_CSV = 2000;
    rpt_t *pts = heap_caps_malloc(MAX_CSV * sizeof(rpt_t), MALLOC_CAP_SPIRAM);
    rstep_t *steps = heap_caps_calloc(64, sizeof(rstep_t), MALLOC_CAP_SPIRAM);
    if (!pts || !steps) { fclose(f); heap_caps_free(pts); heap_caps_free(steps); return false; }
    int n = 0, ns = 0;
    char line[160];
    while (n < MAX_CSV && fgets(line, sizeof(line), f)) {
        char *c1 = strchr(line, ',');
        if (!c1) continue;
        double la = strtod(line, NULL), lo = strtod(c1 + 1, NULL);
        if (fabs(la) < 1.0 || fabs(lo) < 1.0) continue;
        pts[n].lat = (float)la; pts[n].lon = (float)lo;
        pts[n].mx = (lo + 180.0) / 360.0;
        pts[n].my = (1.0 - log(tan(la * M_PI / 180.0) + 1.0 / cos(la * M_PI / 180.0)) / M_PI) / 2.0;
        pts[n].cum = n ? pts[n - 1].cum + dist_m(pts[n - 1].lat, pts[n - 1].lon, pts[n].lat, pts[n].lon) : 0;
        char *c2 = strchr(c1 + 1, ',');
        if (c2 && ns < 62) {
            c2++;
            size_t l = strcspn(c2, "\r\n");
            if (l > 0) {
                steps[ns].idx = n; steps[ns].kind = (n == 0) ? K_DEPART : K_STRAIGHT;
                if (l >= sizeof(steps[ns].name)) l = sizeof(steps[ns].name) - 1;
                memcpy(steps[ns].name, c2, l); steps[ns].name[l] = 0;
                ns++;
            }
        }
        n++;
    }
    fclose(f);
    if (n < 2) { heap_caps_free(pts); heap_caps_free(steps); return false; }
    if (ns == 0 || steps[ns - 1].idx != n - 1) {
        steps[ns].idx = n - 1; steps[ns].kind = K_ARRIVE;
        strncpy(steps[ns].name, "Đích (active.csv)", sizeof(steps[ns].name) - 1);
        ns++;
    } else steps[ns - 1].kind = K_ARRIVE;
    route_unload();
    rt_pts = pts; rt_n = n; rt_steps = steps; rt_nsteps = ns;
    rt_seg = 0; route_on = true;
    guidance_reset();
    route_ui_refresh();
    return true;
}

// ---------- Vẽ tuyến đường & vệt hành trình & điểm ghim lên ảnh ghép 768x768 ----------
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

static void comp_fill_grid_tile(uint16_t *dst, bool night)
{
    uint16_t bg = night ? GRID_NIGHT_BG : GRID_DAY_BG;
    uint16_t maj = night ? GRID_NIGHT_MAJOR : GRID_DAY_MAJOR;
    uint16_t min = night ? GRID_NIGHT_MINOR : GRID_DAY_MINOR;
    for (int row = 0; row < TILE; row++) {
        uint16_t *line = dst + row * COMP_W;
        if (row == 0) { for (int c = 0; c < TILE; c++) line[c] = maj; }
        else if ((row & 63) == 0) { for (int c = 0; c < TILE; c++) line[c] = (c == 0) ? maj : min; }
        else {
            for (int c = 0; c < TILE; c++) line[c] = bg;
            line[0] = maj; line[64] = min; line[128] = min; line[192] = min;
        }
    }
}

static void draw_route(void)
{
    double scale = TILE * pow(2, zoom), ox = comp_tx0 * TILE, oy = comp_ty0 * TILE;

    // 1. Vẽ vệt hành trình vừa đi qua (Breadcrumb Track màu xanh ngọc mảnh)
    if (bc_count >= 2) {
        int start = (bc_count < BREADCRUMB_MAX) ? 0 : bc_head;
        for (int i = 0; i + 1 < bc_count; i++) {
            const bc_pt_t *a = &breadcrumbs[(start + i) % BREADCRUMB_MAX];
            const bc_pt_t *b = &breadcrumbs[(start + i + 1) % BREADCRUMB_MAX];
            float x0 = (float)(a->mx * scale - ox), y0 = (float)(a->my * scale - oy);
            float x1 = (float)(b->mx * scale - ox), y1 = (float)(b->my * scale - oy);
            if ((x0 < -4 && x1 < -4) || (y0 < -4 && y1 < -4) || (x0 > COMP_W + 4 && x1 > COMP_W + 4) ||
                (y0 > COMP_H + 4 && y1 > COMP_H + 4)) continue;
            comp_line(x0, y0, x1, y1, 1, TRACK_565);
        }
    }

    // 2. Vẽ tuyến chỉ đường (viền xanh đậm + lõi xanh sáng)
    if (route_on && rt_pts && rt_n >= 2) {
        static const int CORE_R[] = { 2, 2, 3, 4 };
        int r = CORE_R[zoom - ZOOM_MIN];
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
        // Chấm đích đỏ viền trắng tại cuối tuyến
        float dx = (float)(rt_pts[rt_n - 1].mx * scale - ox), dy = (float)(rt_pts[rt_n - 1].my * scale - oy);
        if (dx >= -10 && dx < COMP_W + 10 && dy >= -10 && dy < COMP_H + 10) {
            comp_disc((int)lroundf(dx), (int)lroundf(dy), 8, 0xFFFF);
            comp_disc((int)lroundf(dx), (int)lroundf(dy), 5, 0xF800);
        }
    }

    // 3. Vẽ các Điểm yêu thích đã ghim & 16 Địa điểm đã lưu (NVS Flash)
    for (int i = 0; i < MAX_SAVED_PLACES; i++) {
        if (!saved_places[i].valid) continue;
        double wx, wy;
        latlon_to_px(saved_places[i].lat, saved_places[i].lon, zoom, &wx, &wy);
        int lx = (int)lround(wx - ox), ly = (int)lround(wy - oy);
        if (lx >= -10 && lx < COMP_W + 10 && ly >= -10 && ly < COMP_H + 10) {
            comp_disc(lx, ly, 7, 0xFFFF);
            comp_disc(lx, ly, 5, saved_places[i].pinned ? 0xFFE0 : 0xB81F);
        }
    }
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
    ln.color = lv_color_white(); ln.width = 7; ln.round_start = ln.round_end = 1;
    lv_draw_triangle_dsc_t tri;
    lv_draw_triangle_dsc_init(&tri);
    tri.bg_color = lv_color_white(); tri.bg_opa = LV_OPA_COVER;

    float tipx, tipy, ang;
    if (kind == K_ARRIVE) {
        lv_draw_arc_dsc_t arc;
        lv_draw_arc_dsc_init(&arc);
        arc.color = lv_color_white(); arc.center.x = 24; arc.center.y = 20;
        arc.radius = 13; arc.width = 13; arc.start_angle = 0; arc.end_angle = 360;
        lv_draw_arc(&layer, &arc);
        tri.p[0].x = 13; tri.p[0].y = 26; tri.p[1].x = 35; tri.p[1].y = 26; tri.p[2].x = 24; tri.p[2].y = 46;
        lv_draw_triangle(&layer, &tri);
        lv_canvas_finish_layer(turn_icon, &layer);
        return;
    }
    if (kind == K_UTURN) {
        ln.p1.x = 32; ln.p1.y = 44; ln.p2.x = 32; ln.p2.y = 18; lv_draw_line(&layer, &ln);
        lv_draw_arc_dsc_t arc; lv_draw_arc_dsc_init(&arc);
        arc.color = lv_color_white(); arc.center.x = 23; arc.center.y = 18; arc.radius = 12; arc.width = 7;
        arc.start_angle = 180; arc.end_angle = 360; lv_draw_arc(&layer, &arc);
        ln.p1.x = 14; ln.p1.y = 18; ln.p2.x = 14; ln.p2.y = 28; lv_draw_line(&layer, &ln);
        tipx = 14; tipy = 40; ang = 180;
    } else if (kind == K_ROUNDABOUT) {
        lv_draw_arc_dsc_t arc; lv_draw_arc_dsc_init(&arc);
        arc.color = lv_color_white(); arc.center.x = 24; arc.center.y = 22; arc.radius = 10; arc.width = 5;
        arc.start_angle = 0; arc.end_angle = 360; lv_draw_arc(&layer, &arc);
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

// Cập nhật dẫn đường + Auto-Reroute cho tuyến Offline A*
static void update_guidance(const gps_data_t *g, int64_t now)
{
    static int64_t off_since;
    static int shown_kind = -1;
    if (arrive_t) {
        if (now - arrive_t <= ARRIVE_HOLD_US) return;
        route_unload();
        rt_finished = true; off_since = 0;
        taskENTER_CRITICAL(&nav_lock);
        nav_st.state = NAV_ARRIVED; nav_st.next_step = 0xFFFF; nav_st.dist_next_m = nav_st.remain_m = 0;
        taskEXIT_CRITICAL(&nav_lock);
        route_ui_refresh();
        return;
    }
    if (!route_on || !rt_pts || rt_n < 2) {
        lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
        nav_route_dist = -1; hud_nav_summary[0] = 0;
        taskENTER_CRITICAL(&nav_lock);
        nav_st.state = rt_finished ? NAV_ARRIVED : NAV_IDLE;
        nav_st.next_step = 0xFFFF; nav_st.dist_next_m = nav_st.remain_m = 0;
        nav_st.lat_e7 = g->have_pos ? (int32_t)lround(g->lat * 1e7) : 0;
        nav_st.lon_e7 = g->have_pos ? (int32_t)lround(g->lon * 1e7) : 0;
        nav_st.speed_cms = g->have_pos ? (uint16_t)(g->speed_mps * 100) : 0;
        taskEXIT_CRITICAL(&nav_lock);
        return;
    }
    // Nếu tuyến đang ở chế độ xem trước (chưa có GPS hoặc GPS ở tỉnh khác), thoát preview khi GPS tới gần tuyến hoặc bật SIM
    if (rt_preview && (sim || (g->have_pos && dist_m((float)g->lat, (float)g->lon, rt_pts[0].lat, rt_pts[0].lon) < 150.0f))) {
        rt_preview = false;
    }
    bool live_pos = g->have_pos && !rt_preview;
    double cur_lat = live_pos ? g->lat : rt_pts[0].lat;
    double cur_lon = live_pos ? g->lon : rt_pts[0].lon;
    float cur_spd  = live_pos ? g->speed_mps : 0.0f;

    if (sim_restart) { rt_seg = 0; sim_restart = false; chime_soon_step = chime_now_step = NULL; }

    float best = 1e9f, best_t = 0;
    int best_i = rt_seg;
    for (int pass = 0; pass < 2 && best > OFF_ROUTE_M; pass++) {
        int from = pass ? 0 : (rt_seg > 0 ? rt_seg - 1 : 0);
        int to = pass ? rt_n - 1 : (rt_seg + 30 < rt_n - 1 ? rt_seg + 30 : rt_n - 1);
        float m_lon = 111320.0f * cosf((float)cur_lat * (float)M_PI / 180.0f);
        for (int i = from; i < to; i++) {
            float ax = (rt_pts[i].lon - (float)cur_lon) * m_lon, ay = (rt_pts[i].lat - (float)cur_lat) * 111320.0f;
            float bx = (rt_pts[i + 1].lon - (float)cur_lon) * m_lon, by = (rt_pts[i + 1].lat - (float)cur_lat) * 111320.0f;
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

    if (live_pos && best > OFF_ROUTE_M) {
        if (!off_since) off_since = now;
    } else {
        off_since = 0;
        chime_off_played = false;
    }
    bool off = off_since && now - off_since > OFF_ROUTE_US;

    // Tự động tính lại tuyến (Auto-Reroute) cho tuyến Offline A* khi lệch đường > 4.5s!
    if (off && rt_is_offline && !sim && live_pos && (now - off_since > REROUTE_US) &&
        (now - last_reroute_us > 12000000) && nvm_contains_latlon(g->lat, g->lon)) {
        last_reroute_us = now;
        off_since = 0;
        if (start_offline_route(rt_dest_lat, rt_dest_lon, rt_dest_name, false, true)) {
            show_toast("Đã tự tính lại tuyến mới!", 0x0284C7, 2200);
            hw_play_chime(CHIME_TURN_SOON);
            return;
        }
    }

    const rstep_t *next = NULL;
    for (int i = 0; i < rt_nsteps; i++) {
        if (rt_steps[i].kind == K_DEPART) continue;
        if (rt_pts[rt_steps[i].idx].cum > prog + 3) { next = &rt_steps[i]; break; }
    }
    bool arrived = false;
    if (live_pos && !off && remain < ARRIVE_M && (sim || now - rt_t0 > ARRIVE_MIN_US)) {
        arrived = true; arrive_t = now; off_since = 0;
        hw_play_chime(CHIME_ARRIVED);
        if (sim) sim_stop_keep_route();
    }

    taskENTER_CRITICAL(&nav_lock);
    nav_st.state = off ? NAV_OFF_ROUTE : arrived ? NAV_ARRIVED : NAV_NAVIGATING;
    nav_st.next_step = next ? (uint16_t)(next - rt_steps) : 0xFFFF;
    nav_st.dist_next_m = next ? (uint32_t)fmaxf(rt_pts[next->idx].cum - prog, 0) : 0;
    nav_st.remain_m = (uint32_t)fmaxf(remain, 0);
    nav_st.lat_e7 = (int32_t)lround(cur_lat * 1e7);
    nav_st.lon_e7 = (int32_t)lround(cur_lon * 1e7);
    nav_st.speed_cms = (uint16_t)(cur_spd * 100);
    taskEXIT_CRITICAL(&nav_lock);

    if (cur_view == VIEW_MAP && !pick_mode) lv_obj_remove_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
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
        snprintf(hud_nav_summary, sizeof(hud_nav_summary), "LỆCH TUYẾN (%s)", buf);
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
        if (g->have_pos) {
            if (d < 25.0f && chime_now_step != next) { chime_now_step = next; hw_play_chime(CHIME_TURN_NOW); }
            else if (d < 120.0f && d >= 35.0f && chime_soon_step != next) { chime_soon_step = next; hw_play_chime(CHIME_TURN_SOON); }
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
    float v = cur_spd > 5.5f ? cur_spd : 7.5f;   // 27 km/h ước tính ETA xe máy
    fmt_dist(rb, sizeof(rb), remain > 0 ? remain : 0);
    lv_label_set_text_fmt(lbl_remain, "%s - %d phút", rb, (int)(remain / v / 60.0f + 0.99f));
}

// Tính tuyến Offline A* (trong vùng Lâm Đồng 20km) hoặc Tuyến hướng thẳng thông minh (mọi tỉnh khác)
static bool apply_offline_route_impl(double to_lat, double to_lon, const char *dest_name, bool start_sim, bool is_reroute)
{
    taskENTER_CRITICAL(&gps_lock);
    bool hp = gps.have_pos; double gla = gps.lat, glo = gps.lon;
    taskEXIT_CRITICAL(&gps_lock);

    const char *safe_name = (dest_name && dest_name[0]) ? dest_name : "Điểm đến";
    bool dest_in_nvm = nvm_is_ready() && nvm_contains_latlon(to_lat, to_lon);

    if (dest_in_nvm) {
        double from_lat, from_lon;
        bool preview_mode = false;
        if (hp && nvm_contains_latlon(gla, glo)) {
            from_lat = gla; from_lon = glo;
        } else if (!is_reroute) {
            double mla, mlo;
            px_to_latlon(cx, cy, zoom, &mla, &mlo);
            if (nvm_contains_latlon(mla, mlo) && dist_m((float)mla, (float)mlo, (float)to_lat, (float)to_lon) > 120.0f) {
                from_lat = mla; from_lon = mlo;
            } else {
                nvm_get_center(&from_lat, &from_lon, NULL);
            }
            preview_mode = true;
        } else {
            return false;
        }

        char err[64] = "";
        nvm_route_result_t res;
        if (!nvm_find_route(from_lat, from_lon, to_lat, to_lon, safe_name, &res, err, sizeof(err))) {
            if (!is_reroute) show_toast(err[0] ? err : "Không tìm được đường!", 0xDC2626, 2800);
            return false;
        }

        int np = res.n_pts, ns = res.n_steps;
        float total_m = res.total_m;
        rpt_t *pts = heap_caps_malloc(np * sizeof(rpt_t), MALLOC_CAP_SPIRAM);
        rstep_t *steps = heap_caps_calloc(ns ? ns : 1, sizeof(rstep_t), MALLOC_CAP_SPIRAM);
        if (!pts || !steps) {
            heap_caps_free(pts); heap_caps_free(steps); nvm_free_route(&res);
            if (!is_reroute) show_toast("Thiếu PSRAM tạo tuyến!", 0xDC2626, 2500);
            return false;
        }
        for (int i = 0; i < np; i++) {
            pts[i].lat = res.pts[i].lat; pts[i].lon = res.pts[i].lon;
            pts[i].mx = (pts[i].lon + 180.0) / 360.0;
            pts[i].my = (1.0 - log(tan(pts[i].lat * M_PI / 180.0) + 1.0 / cos(pts[i].lat * M_PI / 180.0)) / M_PI) / 2.0;
            pts[i].cum = i ? pts[i - 1].cum + dist_m(pts[i - 1].lat, pts[i - 1].lon, pts[i].lat, pts[i].lon) : 0;
        }
        for (int i = 0; i < ns; i++) {
            steps[i].idx = res.steps[i].idx;
            steps[i].kind = res.steps[i].kind;
            steps[i].exit = res.steps[i].exit;
            strncpy(steps[i].name, res.steps[i].name, sizeof(steps[i].name) - 1);
        }
        nvm_free_route(&res);

        route_unload();
        rt_pts = pts; rt_n = np;
        rt_steps = steps; rt_nsteps = ns;
        rt_seg = 0;
        rt_is_demo = false;
        rt_is_offline = true;
        rt_preview = preview_mode && !start_sim;
        rt_dest_lat = to_lat; rt_dest_lon = to_lon;
        strncpy(rt_dest_name, safe_name, sizeof(rt_dest_name) - 1);
        route_on = true;
        guidance_reset();

        if (start_sim) {
            sim = true; follow = true;
            lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);
            sim_build_from_route();
        } else if (preview_mode) {
            follow = false;
            lv_obj_remove_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);
            latlon_to_px(rt_pts[0].lat, rt_pts[0].lon, zoom, &cx, &cy);
        }

        route_ui_refresh();
        if (!is_reroute) {
            saved_add(to_lat, to_lon, safe_name, 6, false);   // Tự động lưu vào Lịch sử
            char dbuf[24], msg[88];
            fmt_dist(dbuf, sizeof(dbuf), total_m);
            snprintf(msg, sizeof(msg), start_sim ? "Đang chạy thử SIM (%s)!" :
                     (preview_mode ? "Đã tính tuyến A* %s (xem trước)" : "Bắt đầu chỉ đường A* (%s)!"), dbuf);
            show_toast(msg, 0x16A34A, 2800);
            hw_play_chime(CHIME_TURN_SOON);
        }
        return true;
    }

    // Ngoài vùng A* Lâm Đồng (VD: Buôn Ma Thuột hoặc tỉnh khác): tạo tuyến dẫn hướng thẳng thông minh
    if (is_reroute) return false;
    double from_lat, from_lon;
    if (hp) { from_lat = gla; from_lon = glo; }
    else { from_lat = FALLBACK_LAT; from_lon = FALLBACK_LON; }
    float total_m = dist_m((float)from_lat, (float)from_lon, (float)to_lat, (float)to_lon);
    if (total_m < 35.0f) {
        show_toast("Bạn đang ở ngay điểm chọn!", 0xD97706, 2200);
        return false;
    }
    int np = (int)(total_m / 60.0f) + 2;
    if (np < 6) np = 6;
    if (np > 80) np = 80;
    rpt_t *pts = heap_caps_malloc(np * sizeof(rpt_t), MALLOC_CAP_SPIRAM);
    rstep_t *steps = heap_caps_calloc(2, sizeof(rstep_t), MALLOC_CAP_SPIRAM);
    if (!pts || !steps) { heap_caps_free(pts); heap_caps_free(steps); return false; }
    for (int i = 0; i < np; i++) {
        double f = (double)i / (double)(np - 1);
        double la = from_lat + (to_lat - from_lat) * f;
        double lo = from_lon + (to_lon - from_lon) * f;
        pts[i].lat = (float)la; pts[i].lon = (float)lo;
        pts[i].mx = (lo + 180.0) / 360.0;
        pts[i].my = (1.0 - log(tan(la * M_PI / 180.0) + 1.0 / cos(la * M_PI / 180.0)) / M_PI) / 2.0;
        pts[i].cum = i ? pts[i - 1].cum + dist_m(pts[i - 1].lat, pts[i - 1].lon, pts[i].lat, pts[i].lon) : 0;
    }
    float brg = bearing_deg((float)from_lat, (float)from_lon, (float)to_lat, (float)to_lon);
    steps[0].idx = 0; steps[0].kind = K_DEPART;
    snprintf(steps[0].name, sizeof(steps[0].name), "Hướng %s", compass_dir_vn(brg));
    steps[1].idx = np - 1; steps[1].kind = K_ARRIVE;
    snprintf(steps[1].name, sizeof(steps[1].name), "%s (hướng %s)", safe_name, compass_dir_vn(brg));

    route_unload();
    rt_pts = pts; rt_n = np;
    rt_steps = steps; rt_nsteps = 2;
    rt_seg = 0; rt_is_demo = false; rt_is_offline = false; rt_preview = !hp && !start_sim;
    rt_dest_lat = to_lat; rt_dest_lon = to_lon;
    strncpy(rt_dest_name, safe_name, sizeof(rt_dest_name) - 1);
    route_on = true;
    guidance_reset();
    if (start_sim) {
        sim = true; follow = true;
        lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);
        sim_build_from_route();
    }
    route_ui_refresh();
    saved_add(to_lat, to_lon, safe_name, 6, false);   // Tự động lưu vào Lịch sử
    char dbuf[24], msg[88];
    fmt_dist(dbuf, sizeof(dbuf), total_m);
    snprintf(msg, sizeof(msg), "Dẫn hướng thẳng %s (%s)", compass_dir_vn(brg), dbuf);
    show_toast(msg, 0x0284C7, 2600);
    hw_play_chime(CHIME_TURN_SOON);
    return true;
}

static bool start_offline_route(double to_lat, double to_lon, const char *dest_name, bool start_sim, bool is_reroute)
{
    return apply_offline_route_impl(to_lat, to_lon, dest_name, start_sim, is_reroute);
}

// ---------- Hành trình giả lập (SIM) ----------
#define SIM_CRUISE   (35 / 3.6f)
#define SIM_TURN     (15 / 3.6f)
#define SIM_ACCEL    1.5f
#define SIM_WAIT     25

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
        while (i < rt_n - 1 && s >= rt_pts[i + 1].cum - rt_pts[i].cum) { s -= rt_pts[i + 1].cum - rt_pts[i].cum; i++; }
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
    heap_caps_free(sim_trk); sim_trk = NULL; sim_trk_n = 0;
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
    sim_t0 = esp_timer_get_time(); sim_restart = true;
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
    heap_caps_free(sim_trk); sim_trk = trk; sim_trk_n = n; sim_t0 = esp_timer_get_time();
}

static void route_ui_refresh(void)
{
    lv_obj_align(lbl_status, LV_ALIGN_TOP_LEFT, 4, route_on ? 54 : 4);
    if (!route_on) lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
    reload_all();
}

static void sim_stop_keep_route(void)
{
    sim = false; heap_caps_free(sim_trk); sim_trk = NULL; sim_trk_n = 0;
}

static void sim_set(bool on, const char *source)
{
    log_event("SIM %s tu %s", on ? "bat" : "tat", source);
    guidance_reset();
    if (on) {
        if (rt_n < 2) route_load_demo();
        if (rt_n < 2) return;
        route_on = true; rt_seg = 0; sim = true; follow = true;
        lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);
        sim_build_from_route();
    } else {
        sim = false; heap_caps_free(sim_trk); sim_trk = NULL; sim_trk_n = 0;
        if (rt_is_demo) route_unload();
        rt_seg = 0;
    }
    route_ui_refresh();
}

bool nav_route_received(const uint8_t *data, size_t len, uint32_t crc)
{
    if (!map_img) return false;
    rpt_t *pts; rstep_t *steps; int n, ns;
    if (!route_parse(data, len, &pts, &n, &steps, &ns)) return false;
    lvgl_port_lock(0);
    rpt_t *old_pts = rt_pts; rstep_t *old_steps = rt_steps;
    rt_pts = pts; rt_n = n; rt_steps = steps; rt_nsteps = ns;
    rt_seg = 0; rt_crc = crc; rt_is_demo = false; rt_is_offline = false;
    route_on = true; guidance_reset();
    if (sim) sim_build_from_route();
    route_ui_refresh();
    lvgl_port_unlock();
    heap_caps_free(old_pts); heap_caps_free(old_steps);
    hw_play_chime(CHIME_TURN_SOON);
    return true;
}

void nav_control(uint8_t cmd)
{
    if (!map_img) return;
    lvgl_port_lock(0);
    switch (cmd) {
    case CMD_START: route_on = rt_n >= 2; rt_seg = 0; guidance_reset(); break;
    case CMD_STOP:  route_on = false; guidance_reset(); break;
    case CMD_CLEAR: if (sim) sim_set(false, "BLE"); route_unload(); break;
    case CMD_SIM_ON:  sim_set(true, "BLE"); break;
    case CMD_SIM_OFF: sim_set(false, "BLE"); break;
    case CMD_SIM_OFF_ROUTE: sim_go_off_route(); break;
    default: break;
    }
    route_ui_refresh();
    lvgl_port_unlock();
}

void nav_get_status(nav_status_t *st)
{
    taskENTER_CRITICAL(&nav_lock); *st = nav_st; taskEXIT_CRITICAL(&nav_lock);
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
        st_want_x = wx; st_want_y = wy;
        if (loader_handle) xTaskNotifyGive(loader_handle);
    }

    comp_tx0 = tx0; comp_ty0 = ty0;
    int px = (int)lround(tx0 * TILE - left), py = (int)lround(ty0 * TILE - top);
    lv_obj_set_pos(map_img, px, py);
    lv_image_set_pivot(map_img, MARK_X - px, MARK_Y - py);
    lv_image_set_rotation(map_img, map_rot);

    bool changed = false;
    xSemaphoreTake(cache_mtx, portMAX_DELAY);
    req_n = 0; vis_n = 0;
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

// ---------- Zoom, Kéo thả & Toast thông báo ----------
static void show_toast(const char *msg, uint32_t col_hex, int ms)
{
    if (!toast_box || !toast_lbl) return;
    lv_obj_set_style_bg_color(toast_box, lv_color_hex(col_hex), 0);
    lv_label_set_text(toast_lbl, msg);
    lv_obj_remove_flag(toast_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(toast_box);
    toast_until_us = esp_timer_get_time() + (int64_t)ms * 1000LL;
}

static void on_drag(lv_event_t *e)
{
    if (cur_view != VIEW_MAP) return;
    lv_point_t v;
    lv_indev_get_vect(lv_indev_active(), &v);
    if (v.x == 0 && v.y == 0) return;
    if (follow) { follow = false; lv_obj_remove_flag(btn_follow, LV_OBJ_FLAG_HIDDEN); }
    float a = -map_rot * (float)M_PI / 1800.0f;
    cx -= v.x * cosf(a) - v.y * sinf(a);
    cy -= v.x * sinf(a) + v.y * cosf(a);
    layout_tiles();
}

static void set_zoom(int z)
{
    if (z < ZOOM_MIN || z > ZOOM_MAX || z == zoom) return;
    double f = pow(2, z - zoom);
    cx *= f; cy *= f; zoom = z;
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
    return g->h_acc_m <= 30.0f && g->s_acc_mps <= 2.0f;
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
    set_zoom(want); pending = -1;
}

static void on_zoom_in(lv_event_t *e)  { zoom_manual_t = esp_timer_get_time(); set_zoom(zoom + 1); }
static void on_zoom_out(lv_event_t *e) { zoom_manual_t = esp_timer_get_time(); set_zoom(zoom - 1); }
static void on_follow(lv_event_t *e)   { follow = true; lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN); }
static void on_toggle_mode(lv_event_t *e) { heading_up = !heading_up; lv_label_set_text(lbl_mode, heading_up ? "H" : "N"); }

#define STREET_W  (LCD_W - 8)
#define STREET_H  27
static void set_street_text(const char *st)
{
    lv_point_t sz;
    const lv_font_t *f = &font_vn_16;
    lv_text_get_size(&sz, st, f, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    if (sz.x > STREET_W) { f = &font_vn_14; lv_text_get_size(&sz, st, f, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE); }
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
    if (lv_obj_get_style_transform_rotation(arrow, 0) != arrow_rot)
        lv_obj_set_style_transform_rotation(arrow, arrow_rot, 0);
    if (map_rot >= 0) {
        int d = abs(rot - map_rot);
        if (d > 1800) d = 3600 - d;
        if (d < ROT_STEP) return false;
    }
    map_rot = rot;
    return true;
}

// ---------- Cập nhật Trip, ODO & Vệt hành trình GPS ----------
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
        if (d >= 2.0f && d < 300.0f && kmh >= 2.0f) {
            trip.trip_m += d;
            if (!sim) {
                trip.odo_m += d;
                if (trip.odo_m - trip.odo_saved_m >= 500.0) app_prefs_save_odo();
            }
            trip.last_lat = g->lat; trip.last_lon = g->lon;
        } else if (d >= 300.0f) {
            trip.last_lat = g->lat; trip.last_lon = g->lon;
        }
    } else {
        trip.last_lat = g->lat; trip.last_lon = g->lon; trip.has_last = true;
    }

    // Lưu vệt hành trình mỗi 15m di chuyển
    if (!bc_has_last || dist_m((float)bc_last_lat, (float)bc_last_lon, (float)g->lat, (float)g->lon) >= 15.0f) {
        bc_last_lat = g->lat; bc_last_lon = g->lon; bc_has_last = true;
        double mx = (g->lon + 180.0) / 360.0;
        double my = (1.0 - log(tan(g->lat * M_PI / 180.0) + 1.0 / cos(g->lat * M_PI / 180.0)) / M_PI) / 2.0;
        breadcrumbs[bc_head] = (bc_pt_t){ mx, my };
        bc_head = (bc_head + 1) % BREADCRUMB_MAX;
        if (bc_count < BREADCRUMB_MAX) bc_count++;
    }
}

// ---------- Trình chọn Điểm đến, Lưu địa điểm (16 mục NVS) & 514 POI ----------
static void dest_refresh_list(void)
{
    if (!dest_panel) return;
    if (dest_cat == DEST_CAT_SAVED) {
        lv_label_set_text_fmt(dest_cat_lbl, "Đã lưu (%d)", saved_count());
        if (dest_saved_btn_lbl) lv_label_set_text(dest_saved_btn_lbl, "Xem POI");
    } else {
        lv_label_set_text_fmt(dest_cat_lbl, "%s", nvm_category_name(dest_cat));
        if (dest_saved_btn_lbl) lv_label_set_text_fmt(dest_saved_btn_lbl, "Lưu(%d)", saved_count());
    }
    if (route_on) lv_obj_remove_flag(dest_cancel_btn, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(dest_cancel_btn, LV_OBJ_FLAG_HIDDEN);

    double rla, rlo;
    taskENTER_CRITICAL(&gps_lock);
    bool hp = gps.have_pos; double gla = gps.lat, glo = gps.lon;
    taskEXIT_CRITICAL(&gps_lock);
    if (hp) { rla = gla; rlo = glo; }
    else px_to_latlon(cx, cy, zoom, &rla, &rlo);

    if (dest_cat == DEST_CAT_SAVED) {
        dest_total = saved_count();
    } else {
        double qla = (hp && nvm_contains_latlon(gla, glo)) ? gla : rla;
        double qlo = (hp && nvm_contains_latlon(gla, glo)) ? glo : rlo;
        if (!dest_ids && nvm_place_count() > 0) {
            dest_ids = heap_caps_malloc(nvm_place_count() * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
        }
        dest_total = dest_ids ? nvm_query_places(qla, qlo, dest_cat, dest_ids, nvm_place_count()) : 0;
    }

    int pages = (dest_total + DEST_ROWS - 1) / DEST_ROWS;
    if (pages < 1) pages = 1;
    if (dest_page >= pages) dest_page = pages - 1;
    if (dest_page < 0) dest_page = 0;
    lv_label_set_text_fmt(dest_page_lbl, "%d/%d", dest_page + 1, pages);

    for (int i = 0; i < DEST_ROWS; i++) {
        int idx = dest_page * DEST_ROWS + i;
        if (idx < dest_total) {
            char dbuf[20];
            if (dest_cat == DEST_CAT_SAVED) {
                const saved_place_t *sp = &saved_places[idx];
                fmt_dist(dbuf, sizeof(dbuf), dist_m((float)rla, (float)rlo, (float)sp->lat, (float)sp->lon));
                lv_label_set_text_fmt(dest_row_lbls[i], "[%s] %s (%s)", SAVED_TAGS[sp->tag < 7 ? sp->tag : 5], sp->name, dbuf);
                lv_obj_set_style_bg_color(dest_row_btns[i], lv_color_hex(sp->pinned ? 0x2E1065 : 0x1E293B), 0);
            } else {
                double pla, plo; uint8_t tp; const char *nm;
                nvm_get_place(dest_ids[idx], &pla, &plo, &tp, &nm);
                fmt_dist(dbuf, sizeof(dbuf), dist_m((float)rla, (float)rlo, (float)pla, (float)plo));
                lv_label_set_text_fmt(dest_row_lbls[i], "%s (%s)", nm, dbuf);
                lv_obj_set_style_bg_color(dest_row_btns[i], lv_color_hex(0x1E293B), 0);
            }
            lv_obj_remove_flag(dest_row_btns[i], LV_OBJ_FLAG_HIDDEN);
        } else if (dest_total == 0 && i == 0) {
            lv_label_set_text(dest_row_lbls[0], dest_cat == DEST_CAT_SAVED
                              ? "Chưa lưu điểm nào - bấm Lưu đây hoặc Chấm"
                              : "Không có địa điểm mục này - bấm Chấm");
            lv_obj_set_style_bg_color(dest_row_btns[0], lv_color_hex(0x1E293B), 0);
            lv_obj_remove_flag(dest_row_btns[0], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(dest_row_btns[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void dest_open(void)
{
    if (!dest_panel) return;
    menu_close();
    pick_mode_set(false);
    lv_obj_add_flag(dest_confirm_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(dest_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(dest_panel);
    dest_page = 0;
    dest_refresh_list();
}

static void dest_close(void)
{
    if (dest_panel) lv_obj_add_flag(dest_panel, LV_OBJ_FLAG_HIDDEN);
}

static void pick_mode_set(bool on)
{
    pick_mode = on;
    if (on) {
        dest_close(); menu_close();
        set_view_mode(VIEW_MAP);
        follow = false;
        lv_obj_remove_flag(pick_cross_h, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(pick_cross_v, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(pick_bar, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(pick_cross_h);
        lv_obj_move_foreground(pick_cross_v);
        lv_obj_move_foreground(pick_bar);
        lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);
    } else {
        if (pick_cross_h) lv_obj_add_flag(pick_cross_h, LV_OBJ_FLAG_HIDDEN);
        if (pick_cross_v) lv_obj_add_flag(pick_cross_v, LV_OBJ_FLAG_HIDDEN);
        if (pick_bar) lv_obj_add_flag(pick_bar, LV_OBJ_FLAG_HIDDEN);
        if (route_on && cur_view == VIEW_MAP && turn_panel) lv_obj_remove_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
    }
}

// ---------- Cập nhật giao diện Menu, HUD & Thanh trạng thái ----------
static lv_obj_t *theme_btns[8];
static int theme_btn_n;
static lv_obj_t *theme_box, *theme_unit, *theme_attr;

static void update_menu_content(const gps_data_t *g, const gps_diag_t *d)
{
    if (!menu_panel || lv_obj_has_flag(menu_panel, LV_OBJ_FLAG_HIDDEN)) return;

    if (cur_menu_tab == 0) {
        uint32_t col = 0x0284C7;
        const char *badge = "ĐANG DÒ 4 CHÂN GPS...";
        switch (d->link_state) {
        case GPS_LINK_FIXED:        col = 0x16A34A; badge = (g->fix_type >= 3) ? "ĐÃ NỐI GPS - FIX 3D OK" : "ĐÃ NỐI GPS - FIX 2D OK"; break;
        case GPS_LINK_CONNECTED:    col = 0x0284C7; badge = "ĐÃ NỐI GPS - CHỜ KHÓA VỆ TINH"; break;
        case GPS_LINK_RAW_ONLY:     col = 0xD97706; badge = "CÓ TÍN HIỆU - ĐANG KHỚP BAUD"; break;
        case GPS_LINK_PROBING:      col = 0x0284C7; badge = "ĐANG DÒ 4 CHÂN GPS..."; break;
        case GPS_LINK_DISCONNECTED: col = 0xDC2626; badge = "CHƯA NỐI GPS (0 BYTE)"; break;
        }
        lv_obj_set_style_bg_color(gps_badge, lv_color_hex(col), 0);
        lv_label_set_text(gps_badge_lbl, badge);

        int snr = g->cno_max > 50 ? 50 : g->cno_max;
        lv_bar_set_value(gps_snr_bar, snr, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(gps_snr_bar, lv_color_hex(snr >= 32 ? 0x22C55E : snr >= 18 ? 0xF59E0B : 0xEF4444), LV_PART_INDICATOR);
        lv_label_set_text_fmt(gps_snr_lbl, "Sóng %d dB", g->cno_max);

        if (d->link_state == GPS_LINK_FIXED || d->link_state == GPS_LINK_CONNECTED) {
            lv_label_set_text_fmt(gps_info1, "Cổng: %s IO%d%s - %d - %s (%lu câu)",
                                  d->port_label, d->rx_pin, d->swapped ? " đảo" : "", d->baud, d->proto, (unsigned long)d->valid_frames);
            lv_label_set_text_fmt(gps_info2, "VT: Dùng %d / Thấy %d | Sai số %.0fm | Cao %.0fm",
                                  g->num_sv, g->sv_view, g->h_acc_m, g->alt_m);
            if (d->link_state == GPS_LINK_FIXED && g->have_pos)
                lv_label_set_text_fmt(gps_info3, "%.5f, %.5f | Giờ VN %02d:%02d", g->lat, g->lon, (g->hour + 7) % 24, g->min);
            else if (g->sv_view == 0) lv_label_set_text(gps_info3, "Dây GPS tốt! Mang ăng-ten ra ngoài trời thoáng");
            else lv_label_set_text_fmt(gps_info3, "Đã thấy %d vệ tinh - giữ yên chờ khóa tọa độ", g->sv_view);
        } else if (d->link_state == GPS_LINK_RAW_ONLY) {
            lv_label_set_text_fmt(gps_info1, "IO%d có %lu B thô - đang thử %d baud", d->rx_pin, (unsigned long)d->raw_bytes, d->baud);
            lv_label_set_text(gps_info2, "Phát hiện tín hiệu UART, chưa khớp gói NMEA/UBX");
            lv_label_set_text(gps_info3, "Kiểm tra dây GND chung hoặc bấm Dò lại");
        } else if (d->link_state == GPS_LINK_PROBING) {
            lv_label_set_text_fmt(gps_info1, "Đang dò %s IO%d%s @ %d baud (%lu B)", d->port_label, d->rx_pin, d->swapped ? " đảo" : "", d->baud, (unsigned long)d->raw_bytes);
            lv_label_set_text(gps_info2, "Tự động kiểm tra 4 chân IO44, IO14, IO43, IO21");
            lv_label_set_text(gps_info3, "Chế độ chỉ đọc RX an toàn kể cả cắm ngược dây");
        } else {
            lv_label_set_text(gps_info1, "0 byte trên cả 4 chân IO44, IO14, IO43, IO21");
            lv_label_set_text(gps_info2, "Đấu dây: GPS TX -> IO44 (hoặc IO14) + GND chung");
            lv_label_set_text(gps_info3, "Kiểm tra nguồn 5V/3.3V cấp cho module GPS");
        }
        lv_label_set_text(gps_btn_sim_lbl, sim ? "Tắt SIM" : "Chạy SIM");
    }

    if (cur_menu_tab == 1) {
        bool det = hw_radar_human_detected(), armed = hw_radar_is_armed(), alrm = hw_radar_is_alarming();
        if (alrm) { lv_obj_set_style_bg_color(rad_badge, lv_color_hex(0xDC2626), 0); lv_label_set_text(rad_badge_lbl, "CẢNH BÁO! ĐANG HÚ CÒI CHỐNG TRỘM"); }
        else if (det) { lv_obj_set_style_bg_color(rad_badge, lv_color_hex(0xEA580C), 0); lv_label_set_text(rad_badge_lbl, armed ? "PHÁT HIỆN NGƯỜI - ĐÃ KHÓA" : "RADAR IO3: PHÁT HIỆN NGƯỜI"); }
        else { lv_obj_set_style_bg_color(rad_badge, lv_color_hex(armed ? 0x16A34A : 0x334155), 0); lv_label_set_text(rad_badge_lbl, armed ? "ĐÃ KHÓA CHỐNG TRỘM - AN TOÀN" : "RADAR IO3: VẮNG NGƯỜI (ĐANG MỞ)"); }
        lv_obj_set_style_bg_color(rad_arm_btn, lv_color_hex(armed ? 0xDC2626 : 0x16A34A), 0);
        lv_label_set_text(rad_arm_lbl, armed ? "Tắt khóa trộm" : "Bật khóa trộm");
        lv_obj_set_style_bg_color(rad_siren_btn, lv_color_hex(alrm ? 0xEF4444 : 0x0284C7), 0);
        lv_label_set_text(rad_siren_lbl, alrm ? "TẮT CÒI NGAY" : "Thử còi (2.5s)");
        lv_label_set_text_fmt(rad_tone_lbl, "Còi: %s", hw_alarm_tone_label());
        lv_label_set_text_fmt(rad_vol_lbl, "Âm: %s", hw_alarm_vol_label());
        lv_label_set_text_fmt(rad_dur_lbl, "Hú: %us", (unsigned)hw_alarm_get_duration_sec());
    }

    if (cur_menu_tab == 2) {
        bool lon = hw_light_get();
        lv_obj_set_style_bg_color(veh_light_btn, lv_color_hex(lon ? 0xF59E0B : 0x334155), 0);
        lv_label_set_text(veh_light_lbl, lon ? "Đèn IO2: ĐANG BẬT" : "Đèn IO2: ĐANG TẮT");
        lv_label_set_text_fmt(veh_trip_lbl, "Chuyến: %.2f km | Max: %.0f | ODO: %.1f km",
                              trip.trip_m / 1000.0, trip.max_kmh, trip.odo_m / 1000.0);
        for (int i = 0; i < MAX_WAYPOINTS; i++) {
            if (waypoints[i].valid) {
                char dstr[24] = "--";
                if (g->have_pos) fmt_dist(dstr, sizeof(dstr), dist_m((float)g->lat, (float)g->lon, (float)waypoints[i].lat, (float)waypoints[i].lon));
                lv_label_set_text_fmt(wp_row_lbl[i], "%s (%s)", WP_NAMES[i], dstr);
            } else lv_label_set_text_fmt(wp_row_lbl[i], "%s (chưa ghim)", WP_NAMES[i]);
            lv_label_set_text(wp_go_btn_lbl[i], active_wp == i ? "Hủy" : "Dẫn");
        }
    }

    if (cur_menu_tab == 3) {
        lv_label_set_text(cfg_theme_lbl, theme_night ? "Nền: Đêm" : "Nền: Ngày");
        lv_label_set_text(cfg_autonight_lbl, auto_night ? "Tự đêm: BẬT" : "Tự đêm: TẮT");
        lv_label_set_text(cfg_sound_lbl, hw_nav_sound_enabled() ? "Loa rẽ: BẬT" : "Loa rẽ: TẮT");
        if (speed_limit_kmh) lv_label_set_text_fmt(cfg_spd_lbl, "Báo >%d", speed_limit_kmh);
        else lv_label_set_text(cfg_spd_lbl, "Báo tốc: Tắt");
        lv_label_set_text(cfg_led_lbl, hw_led_enabled() ? "LED: BẬT" : "LED: TẮT");
        if (cfg_region_lbl) {
            double mla, mlo;
            px_to_latlon(cx, cy, zoom, &mla, &mlo);
            lv_label_set_text(cfg_region_lbl, nvm_contains_latlon(mla, mlo) ? "Xem BMT" : "Xem LĐ");
        }

        int mv = hw_battery_mv(), pct = hw_battery_percent();
        lv_label_set_text_fmt(cfg_sys_lbl,
                              "Novara Pro v3.1.1 | Pin %d%% (%d.%02dV) | Lưu %d/%d\n"
                              "Flash: BMT(%d tile) + LĐ(%d POI) | SD: %s\n"
                              "RAM: %u KB | PSRAM: %u KB | Loa: %s",
                              pct, mv / 1000, (mv % 1000) / 10, saved_count(), MAX_SAVED_PLACES,
                              flash_pak_total_tiles(), nvm_place_count(), sd_ok ? "OK" : "Không",
                              (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                              (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
                              hw_audio_is_ready() ? "ES8311" : "--");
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
    if (g->year >= 2020) lv_label_set_text_fmt(hud_time_lbl, "%02d:%02d VN", (g->hour + 7) % 24, g->min);
    else lv_label_set_text(hud_time_lbl, sim ? "CHẠY SIM" : "--:-- VN");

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
    } else lv_obj_add_flag(hud_nav_bar, LV_OBJ_FLAG_HIDDEN);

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
    gps_data_t g = gps; gps_diag_t d = gps_diag;
    taskEXIT_CRITICAL(&gps_lock);

    bool fix3d = g.fix_ok && (g.fix_type == 3 || g.fix_type == 4);
    bool fix2d = g.fix_ok && g.fix_type == 2;
    uint32_t gps_col = 0x909090;
    if (fix3d) { gps_col = 0x40E060; lv_label_set_text_fmt(st_sv, "%d", g.num_sv); }
    else if (fix2d) { gps_col = 0xFFA030; lv_label_set_text_fmt(st_sv, "%d", g.num_sv); }
    else if (d.link_state == GPS_LINK_CONNECTED) { gps_col = 0x38BDF8; lv_label_set_text_fmt(st_sv, "0/%d", g.sv_view); }
    else if (d.link_state == GPS_LINK_RAW_ONLY) { gps_col = 0xFFA030; lv_label_set_text(st_sv, "BAUD"); }
    else if (d.link_state == GPS_LINK_PROBING) { gps_col = 0x38BDF8; lv_label_set_text(st_sv, "DO"); }
    else { gps_col = 0xFF4848; lv_label_set_text(st_sv, "NO GPS"); }

    lv_obj_set_style_text_color(st_gps, lv_color_hex(gps_col), 0);
    lv_obj_set_style_text_color(st_sv, lv_color_hex(d.link_state == GPS_LINK_DISCONNECTED ? 0xFF6060 : 0xFFFFFF), 0);
    if (btn_menu_quick) {
        lv_obj_set_style_border_width(btn_menu_quick, 2, 0);
        lv_obj_set_style_border_color(btn_menu_quick, lv_color_hex(gps_col), 0);
    }

    if (sim) lv_obj_remove_flag(st_sim, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(st_sim, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_text_color(st_ble, lv_color_hex(ble_nav_connected() ? 0x40A0FF : 0x606060), 0);

    if (hw_radar_is_alarming() || hw_radar_human_detected()) {
        lv_obj_remove_flag(st_rad, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(st_rad, lv_color_hex(0xDC2626), 0);
        lv_label_set_text(st_rad, "RAD!");
    } else if (hw_radar_is_armed()) {
        lv_obj_remove_flag(st_rad, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(st_rad, lv_color_hex(0x16A34A), 0);
        lv_label_set_text(st_rad, "LOCK");
    } else lv_obj_add_flag(st_rad, LV_OBJ_FLAG_HIDDEN);

    if (log_active) lv_obj_remove_flag(st_log, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(st_log, LV_OBJ_FLAG_HIDDEN);
    int pct = hw_battery_percent();
    lv_label_set_text_fmt(st_bat, "%d%%", pct);
    lv_obj_set_style_text_color(st_bat, lv_color_hex(pct < 20 ? 0xFF5050 : 0xB0E0B0), 0);

    if (wp_banner) {
        if (cur_view == VIEW_MAP && !route_on && !pick_mode && active_wp >= 0 && active_wp < MAX_WAYPOINTS &&
            waypoints[active_wp].valid && (g.have_pos || sim)) {
            double lat = g.have_pos ? g.lat : FALLBACK_LAT, lon = g.have_pos ? g.lon : FALLBACK_LON;
            float dm = dist_m((float)lat, (float)lon, (float)waypoints[active_wp].lat, (float)waypoints[active_wp].lon);
            float brg = bearing_deg((float)lat, (float)lon, (float)waypoints[active_wp].lat, (float)waypoints[active_wp].lon);
            char dbuf[24]; fmt_dist(dbuf, sizeof(dbuf), dm);
            lv_label_set_text_fmt(wp_banner_lbl, "Về %s: %s - %s (%d)", WP_NAMES[active_wp], dbuf, compass_dir_vn(brg), (int)lroundf(brg));
            lv_obj_remove_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);
        } else lv_obj_add_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);
    }

    static int led_phase;
    led_phase++;
    if (hw_radar_is_alarming()) hw_led_set_rgb((led_phase & 1) ? 40 : 15, (led_phase & 1) ? 0 : 15, (led_phase & 1) ? 0 : 25);
    else if (fix3d || sim) hw_led_set_rgb(0, 14, 4);
    else if (d.link_state == GPS_LINK_CONNECTED || d.link_state == GPS_LINK_RAW_ONLY) hw_led_set_rgb(20, 10, 0);
    else if (d.link_state == GPS_LINK_DISCONNECTED) hw_led_set_rgb((led_phase & 1) ? 24 : 0, 0, 0);
    else hw_led_set_rgb(0, 10, 22);

    update_hud(&g, &d);
    update_menu_content(&g, &d);
}

// ---------- Vòng lặp 30 Hz theo dõi GPS, Nút BOOT, Quá tốc độ, Tự động Đêm ----------
static void on_follow_timer(lv_timer_t *t)
{
    static uint32_t last_cnt;
    static int64_t last_status, last_street, last_log, last_over_chime;
    static const char *shown_street;
    int64_t now = esp_timer_get_time();

    if (toast_until_us && now >= toast_until_us) {
        toast_until_us = 0;
        if (toast_box) lv_obj_add_flag(toast_box, LV_OBJ_FLAG_HIDDEN);
    }

    boot_btn_evt_t bevt = hw_boot_btn_poll();
    if (bevt == BTN_EVT_SHORT) {
        if (dest_panel && !lv_obj_has_flag(dest_panel, LV_OBJ_FLAG_HIDDEN)) dest_close();
        else if (menu_panel && !lv_obj_has_flag(menu_panel, LV_OBJ_FLAG_HIDDEN)) { menu_close(); set_view_mode(VIEW_MAP); }
        else if (cur_view == VIEW_MAP) set_view_mode(VIEW_HUD);
        else menu_open_tab(0);
    } else if (bevt == BTN_EVT_LONG) {
        hw_light_set(!hw_light_get());
        hw_play_chime(CHIME_ARMED);
        show_toast(hw_light_get() ? "Đã BẬT đèn IO2" : "Đã TẮT đèn IO2", hw_light_get() ? 0xD97706 : 0x475569, 1500);
        update_status();
    }

    taskENTER_CRITICAL(&gps_lock);
    gps_data_t g = gps;
    taskEXIT_CRITICAL(&gps_lock);
    if (sim) sim_fill(&g, now);

    if (auto_night && !sim && g.year >= 2020) {
        int vn_min = ((g.hour + 7) % 24) * 60 + g.min;
        bool want_night = (vn_min >= 18 * 60 || vn_min < 5 * 60 + 30);
        if (want_night != theme_night) {
            theme_night = want_night;
            xSemaphoreTake(cache_mtx, portMAX_DELAY);
            for (int i = 0; i < CACHE_N; i++) if (cache[i].state != T_LOADING) cache[i].state = T_FREE;
            req_n = 0;
            xSemaphoreGive(cache_mtx);
            theme_apply(); reload_all();
        }
    }

    if (now - last_status > 500000) {
        last_status = now;
        trip_update(&g, now);
        update_status();
        update_guidance(&g, now);
    }

    if (now - last_street > 500000) {
        last_street = now;
        const char *st = g.have_pos ? current_street(g.lat, g.lon, g.heading, g.speed_mps >= HEAD_MIN_MPS) : NULL;
        if (st != shown_street) {
            shown_street = st;
            if (st) {
                set_street_text(st);
                if (cur_view == VIEW_MAP && !pick_mode) lv_obj_remove_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);
            } else lv_obj_add_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (now - last_log > 500000) {
        last_log = now;
        char line[LOG_LINE_MAX], utc[24] = "", stname[40] = "";
        if (g.year >= 2020) snprintf(utc, sizeof(utc), "%04u-%02u-%02uT%02u:%02u:%02uZ", g.year, g.month, g.day, g.hour, g.min, g.sec);
        if (shown_street) {
            strncpy(stname, shown_street, sizeof(stname) - 1);
            for (char *c = stname; *c; c++) if (*c == ',' || *c == '"') *c = ';';
        }
        taskENTER_CRITICAL(&nav_lock); nav_status_t ns = nav_st; taskEXIT_CRITICAL(&nav_lock);
        snprintf(line, sizeof(line), "P,%lld,%s,%u,%u,%.1f,%.7f,%.7f,%.1f,%.1f,%d,%d,%d,%08lx,%u,%d,%.1f,%d,%lu,%lu,%d,%u,%u,%u,%u,%.1f,%s,\n",
                 now / 1000, utc, g.fix_type, g.num_sv, g.h_acc_m, g.have_pos ? g.lat : 0, g.have_pos ? g.lon : 0,
                 g.have_pos ? g.speed_mps * 3.6f : 0, g.have_pos ? g.heading : 0, sim, ble_nav_connected(), route_on,
                 (unsigned long)rt_crc, ns.state, route_on ? rt_seg : -1, nav_route_dist,
                 ns.next_step == 0xFFFF ? -1 : ns.next_step, (unsigned long)ns.dist_next_m, (unsigned long)ns.remain_m,
                 fps_now, (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024), g.sv_view, g.cno_max, g.cno_mean, stname);
        log_put(line);
    }

    if (!g.have_pos) return;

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
        if (over && now - last_over_chime > 12000000) { last_over_chime = now; hw_play_chime(CHIME_OVERSPEED); }
        if (follow && !pick_mode) auto_zoom(kmh, zoom_speed_trusted(&g), now);
    }

    if (cur_view != VIEW_MAP) return;

    if (g.speed_mps >= HEAD_MIN_MPS) smooth_heading(g.heading);
    bool rot_changed = apply_rotation();
    if (!follow || pick_mode) { if (rot_changed) layout_tiles(); return; }

    float dt = (now - g.t_us) / 1e6f;
    if (dt < 0) dt = 0; if (dt > gps_interp_s) dt = gps_interp_s;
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
    last_frame_ms = ms; tiles_changed = false;
}

// ---------- Sự kiện UI ----------
static void set_view_mode(int view)
{
    cur_view = view;
    if (view == VIEW_HUD) {
        pick_mode_set(false);
        lv_obj_remove_flag(hud_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);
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
        if (i == tab) { lv_obj_remove_flag(tab_pages[i], LV_OBJ_FLAG_HIDDEN); lv_obj_set_style_bg_color(tab_btns[i], lv_color_hex(0x0284C7), 0); }
        else { lv_obj_add_flag(tab_pages[i], LV_OBJ_FLAG_HIDDEN); lv_obj_set_style_bg_color(tab_btns[i], lv_color_hex(0x1E293B), 0); }
    }
    update_status();
}

static void menu_open_tab(int tab)
{
    if (!menu_panel) return;
    dest_close(); pick_mode_set(false);
    lv_obj_remove_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(menu_panel);
    menu_select_tab(tab);
}

static void menu_close(void) { if (menu_panel) lv_obj_add_flag(menu_panel, LV_OBJ_FLAG_HIDDEN); }

static void on_open_gps_tab(lv_event_t *e)  { menu_open_tab(0); }
static void on_open_dest_btn(lv_event_t *e) { dest_open(); }
static void on_close_dest_btn(lv_event_t *e){ dest_close(); }
static void on_open_menu_btn(lv_event_t *e)
{
    if (menu_panel && !lv_obj_has_flag(menu_panel, LV_OBJ_FLAG_HIDDEN)) menu_close();
    else menu_open_tab(cur_menu_tab);
}
static void on_close_menu_btn(lv_event_t *e){ menu_close(); }
static void on_tab_click(lv_event_t *e)     { menu_select_tab((int)(intptr_t)lv_event_get_user_data(e)); }
static void on_switch_hud(lv_event_t *e)    { menu_close(); dest_close(); set_view_mode(VIEW_HUD); }
static void on_switch_map(lv_event_t *e)    { menu_close(); dest_close(); set_view_mode(VIEW_MAP); }

static void on_dest_cat(lv_event_t *e)          { dest_cat = (dest_cat + 1) % 9; dest_page = 0; dest_refresh_list(); }
static void on_dest_toggle_saved(lv_event_t *e) { dest_cat = (dest_cat == DEST_CAT_SAVED) ? 7 : DEST_CAT_SAVED; dest_page = 0; dest_refresh_list(); }
static void on_dest_prev(lv_event_t *e)         { if (dest_page > 0) { dest_page--; dest_refresh_list(); } }
static void on_dest_next(lv_event_t *e)         { if ((dest_page + 1) * DEST_ROWS < dest_total) { dest_page++; dest_refresh_list(); } }
static void on_dest_pick_map(lv_event_t *e)     { pick_mode_set(true); }

static void save_location_action(double lat, double lon, const char *opt_name, uint8_t tag)
{
    char nm[48];
    if (opt_name && opt_name[0]) { strncpy(nm, opt_name, sizeof(nm) - 1); nm[sizeof(nm) - 1] = 0; }
    else saved_auto_name(lat, lon, nm, sizeof(nm));
    saved_add(lat, lon, nm, tag, true);
    hw_play_chime(CHIME_TURN_SOON);
    char toast[72];
    snprintf(toast, sizeof(toast), "Đã lưu: %s", nm);
    show_toast(toast, 0x7C3AED, 2200);
    reload_all();
    dest_refresh_list();
}

static void on_dest_save_here(lv_event_t *e)
{
    taskENTER_CRITICAL(&gps_lock);
    bool hp = gps.have_pos; double gla = gps.lat, glo = gps.lon;
    taskEXIT_CRITICAL(&gps_lock);
    double lat, lon;
    if (hp) { lat = gla; lon = glo; }
    else px_to_latlon(cx, cy, zoom, &lat, &lon);
    save_location_action(lat, lon, NULL, 5);
    dest_cat = DEST_CAT_SAVED;
    dest_page = 0;
    dest_refresh_list();
}

static void on_dest_cancel_route(lv_event_t *e)
{
    if (sim) sim_set(false, "huy tuyen");
    route_unload();
    route_ui_refresh();
    dest_close();
    show_toast("Đã hủy tuyến dẫn đường", 0x475569, 1800);
}

static void dest_confirm_refresh_saved(void)
{
    if (picked_saved_idx < 0 || picked_saved_idx >= MAX_SAVED_PLACES || !saved_places[picked_saved_idx].valid) return;
    const saved_place_t *sp = &saved_places[picked_saved_idx];
    lv_label_set_text_fmt(dest_confirm_title, "[%s] %s", SAVED_TAGS[sp->tag < 7 ? sp->tag : 5], sp->name);
    lv_label_set_text_fmt(dest_confirm_info, "%.5f, %.5f", sp->lat, sp->lon);
}

static void on_dest_row_click(lv_event_t *e)
{
    int row = (int)(intptr_t)lv_event_get_user_data(e);
    int idx = dest_page * DEST_ROWS + row;
    if (idx < 0 || idx >= dest_total) return;

    if (dest_cat == DEST_CAT_SAVED) {
        if (idx >= MAX_SAVED_PLACES || !saved_places[idx].valid) return;
        const saved_place_t *sp = &saved_places[idx];
        picked_saved_idx = idx;
        picked_lat = sp->lat; picked_lon = sp->lon;
        strncpy(picked_name, sp->name, sizeof(picked_name) - 1); picked_name[sizeof(picked_name) - 1] = 0;
        dest_confirm_refresh_saved();
        lv_label_set_text(dest_cfm_btn3_lbl, "Nhãn");
        lv_obj_set_style_bg_color(dest_cfm_btn3, lv_color_hex(0x7C3AED), 0);
        lv_label_set_text(dest_cfm_btn4_lbl, "Xóa");
        lv_obj_set_style_bg_color(dest_cfm_btn4, lv_color_hex(0xDC2626), 0);
    } else {
        if (!dest_ids) return;
        double pla, plo; uint8_t tp; const char *nm;
        if (!nvm_get_place(dest_ids[idx], &pla, &plo, &tp, &nm)) return;
        picked_saved_idx = -1;
        picked_poi_tag = (tp == 1) ? 4 : (tp == 3 ? 3 : 5);
        picked_lat = pla; picked_lon = plo;
        strncpy(picked_name, nm, sizeof(picked_name) - 1); picked_name[sizeof(picked_name) - 1] = 0;
        lv_label_set_text(dest_confirm_title, picked_name);
        lv_label_set_text_fmt(dest_confirm_info, "%s | %.5f, %.5f", nvm_category_name(tp), pla, plo);
        lv_label_set_text(dest_cfm_btn3_lbl, "Lưu");
        lv_obj_set_style_bg_color(dest_cfm_btn3, lv_color_hex(0x7C3AED), 0);
        lv_label_set_text(dest_cfm_btn4_lbl, "Lại");
        lv_obj_set_style_bg_color(dest_cfm_btn4, lv_color_hex(0x475569), 0);
    }
    lv_obj_remove_flag(dest_confirm_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(dest_confirm_box);
}

static void on_confirm_route(lv_event_t *e)
{
    dest_close();
    start_offline_route(picked_lat, picked_lon, picked_name, false, false);
}

static void on_confirm_sim(lv_event_t *e)
{
    dest_close();
    start_offline_route(picked_lat, picked_lon, picked_name, true, false);
}

static void on_confirm_btn3(lv_event_t *e)
{
    if (picked_saved_idx >= 0) {
        saved_cycle_tag(picked_saved_idx);
        dest_confirm_refresh_saved();
        dest_refresh_list();
        hw_play_chime(CHIME_ARMED);
    } else {
        save_location_action(picked_lat, picked_lon, picked_name, picked_poi_tag);
        lv_obj_add_flag(dest_confirm_box, LV_OBJ_FLAG_HIDDEN);
    }
}

static void on_confirm_btn4(lv_event_t *e)
{
    if (picked_saved_idx >= 0) {
        saved_delete(picked_saved_idx);
        picked_saved_idx = -1;
        lv_obj_add_flag(dest_confirm_box, LV_OBJ_FLAG_HIDDEN);
        dest_refresh_list();
        reload_all();
        show_toast("Đã xóa địa điểm", 0xDC2626, 1600);
    } else {
        lv_obj_add_flag(dest_confirm_box, LV_OBJ_FLAG_HIDDEN);
    }
}

static void on_confirm_back(lv_event_t *e) { lv_obj_add_flag(dest_confirm_box, LV_OBJ_FLAG_HIDDEN); }

static void on_pick_go(lv_event_t *e)
{
    bool run_sim = (intptr_t)lv_event_get_user_data(e) != 0;
    double tla, tlo;
    px_to_latlon(cx, cy, zoom, &tla, &tlo);
    char nm[48];
    saved_auto_name(tla, tlo, nm, sizeof(nm));
    pick_mode_set(false);
    start_offline_route(tla, tlo, nm, run_sim, false);
}

static void on_pick_save(lv_event_t *e)
{
    double tla, tlo;
    px_to_latlon(cx, cy, zoom, &tla, &tlo);
    pick_mode_set(false);
    save_location_action(tla, tlo, NULL, 5);
}

static void on_pick_cancel(lv_event_t *e) { pick_mode_set(false); }

static void on_cfg_switch_region(lv_event_t *e)
{
    double mla, mlo;
    px_to_latlon(cx, cy, zoom, &mla, &mlo);
    follow = false;
    lv_obj_remove_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);
    if (nvm_contains_latlon(mla, mlo)) {
        latlon_to_px(BMT_CENTER_LAT, BMT_CENTER_LON, zoom, &cx, &cy);
        show_toast("Đã chuyển xem Buôn Ma Thuột HD", 0x0284C7, 2000);
    } else if (nvm_is_ready()) {
        double la, lo;
        nvm_get_center(&la, &lo, NULL);
        latlon_to_px(la, lo, zoom, &cx, &cy);
        show_toast("Đã chuyển xem Lâm Đồng 20 km", 0x16A34A, 2000);
    }
    menu_close();
    set_view_mode(VIEW_MAP);
    reload_all();
}

static void on_gps_rescan(lv_event_t *e)  { gps_request_rescan(); update_status(); }
static void on_toggle_sim(lv_event_t *e)  { sim_set(!sim, "nut SIM"); update_status(); }
static void on_toggle_light(lv_event_t *e){ hw_light_set(!hw_light_get()); update_status(); }
static void on_radar_arm(lv_event_t *e)   { hw_radar_set_armed(!hw_radar_is_armed()); update_status(); }
static void on_radar_siren(lv_event_t *e) { if (hw_radar_is_alarming()) hw_radar_silence(); else hw_radar_test_siren(2500); update_status(); }
static void on_rad_tone(lv_event_t *e)    { hw_alarm_cycle_tone(); update_status(); }
static void on_rad_vol(lv_event_t *e)     { hw_alarm_cycle_vol(); update_status(); }
static void on_rad_dur(lv_event_t *e)     { hw_alarm_cycle_duration(); update_status(); }
static void on_reset_trip(lv_event_t *e)  { trip.trip_m = 0; trip.max_kmh = 0; trip.move_us = 0; hw_play_chime(CHIME_ARMED); update_status(); }
static void on_reset_odo(lv_event_t *e)   { trip.odo_m = 0; app_prefs_save_odo(); update_status(); }

static void save_current_waypoint(int idx)
{
    if (idx < 0 || idx >= MAX_WAYPOINTS) return;
    taskENTER_CRITICAL(&gps_lock); gps_data_t g = gps; taskEXIT_CRITICAL(&gps_lock);
    double lat, lon;
    if (g.have_pos) { lat = g.lat; lon = g.lon; } else px_to_latlon(cx, cy, zoom, &lat, &lon);
    waypoints[idx].valid = true; waypoints[idx].lat = lat; waypoints[idx].lon = lon;
    app_prefs_save_wp(idx);
    // Đồng bộ vào danh sách 16 Địa điểm đã lưu để dễ quản lý & chỉ đường
    char nm[48];
    saved_auto_name(lat, lon, nm, sizeof(nm));
    saved_add(lat, lon, nm, idx == 0 ? 0 : (idx == 1 ? 1 : 5), true);
    hw_play_chime(CHIME_TURN_SOON);
    show_toast("Đã lưu vị trí vào bộ nhớ!", 0x7C3AED, 1800);
    reload_all();
}

static void on_wp_save(lv_event_t *e)     { save_current_waypoint((int)(intptr_t)lv_event_get_user_data(e)); }
static void on_wp_quick_pin(lv_event_t *e){ save_current_waypoint(1); }

static void on_wp_go(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= MAX_WAYPOINTS || !waypoints[idx].valid) return;
    // Nếu điểm ghim nằm trong vùng .nvm -> tính đường A* Turn-by-Turn thật tới điểm ghim luôn!
    if (nvm_contains_latlon(waypoints[idx].lat, waypoints[idx].lon)) {
        menu_close();
        if (start_offline_route(waypoints[idx].lat, waypoints[idx].lon, WP_NAMES[idx], false, false)) return;
    }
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
    theme_apply(); reload_all(); app_prefs_save_cfg();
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
    app_prefs_save_cfg(); update_status();
}

// ---------- Trợ giúp tạo nút LVGL ----------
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

// ---------- Màn hình Splash khởi động ----------
static void splash_create(lv_display_t *disp)
{
    splash_scr = lv_obj_create(lv_screen_active());
    lv_obj_set_size(splash_scr, LCD_W, LCD_H);
    lv_obj_set_pos(splash_scr, 0, 0);
    lv_obj_set_style_bg_color(splash_scr, lv_color_hex(0x0B1120), 0);
    lv_obj_set_style_border_width(splash_scr, 0, 0);
    lv_obj_set_style_radius(splash_scr, 0, 0);
    lv_obj_remove_flag(splash_scr, LV_OBJ_FLAG_SCROLLABLE);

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
    lv_label_set_text(badge, "NOVARA PRO v3.1.1  |  ES3C28P");
    lv_obj_align(badge, LV_ALIGN_TOP_MID, 0, 8);

    lv_obj_t *brand = lv_label_create(card);
    lv_obj_set_style_text_font(brand, &font_vn_16, 0);
    lv_obj_set_style_text_color(brand, lv_color_white(), 0);
    lv_label_set_text(brand, "TRẦN TIÊN NAVIGATION");
    lv_obj_align(brand, LV_ALIGN_CENTER, 0, -4);

    lv_obj_t *sub = lv_label_create(card);
    lv_obj_set_width(sub, 272);
    lv_label_set_long_mode(sub, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(sub, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(sub, &font_vn_12, 0);
    lv_obj_set_style_text_color(sub, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(sub, "Bản đồ Vector Offline - Chỉ đường A* - Loa & Radar");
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

// ---------- Dựng toàn bộ UI Novara Trần Tiên PRO v3.0 ----------
static void ui_create(lv_display_t *disp)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x10161D), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(scr, on_drag, LV_EVENT_PRESSING, NULL);

    // 1. Ảnh ghép 3x3 tile trong PSRAM
    comp_buf = heap_caps_malloc(COMP_W * COMP_H * 2, MALLOC_CAP_SPIRAM);
    ESP_ERROR_CHECK(comp_buf ? ESP_OK : ESP_ERR_NO_MEM);
    comp_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    comp_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    comp_dsc.header.w = COMP_W; comp_dsc.header.h = COMP_H; comp_dsc.header.stride = COMP_W * 2;
    comp_dsc.data = (const uint8_t *)comp_buf; comp_dsc.data_size = COMP_W * COMP_H * 2;
    map_img = lv_image_create(scr);
    lv_image_set_src(map_img, &comp_dsc);
    lv_image_set_antialias(map_img, MAP_ANTIALIAS);
    lv_obj_remove_flag(map_img, LV_OBJ_FLAG_CLICKABLE);
    for (int k = 0; k < NSLOT; k++) tile_key[k][0] = -2;

    // 2. Hồ nhãn tên đường & POI đứng thẳng
    for (int k = 0; k < MAX_LABELS; k++) {
        lv_obj_t *o = lv_label_create(scr);
        lv_obj_set_style_text_font(o, &font_vn_14, 0);
        lv_obj_set_style_text_color(o, lv_color_hex(0x202020), 0);
        lv_obj_set_style_bg_color(o, lv_color_white(), 0);
        lv_obj_set_style_bg_opa(o, LV_OPA_70, 0);
        lv_obj_set_style_radius(o, 3, 0);
        lv_obj_set_style_pad_hor(o, 4, 0); lv_obj_set_style_pad_ver(o, 1, 0);
        lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
        lbl_pool[k] = o; lbl_pool_name[k] = -1;
    }
    lv_timer_create(on_tiles_timer, 20, NULL);

    // 3. Mũi tên vị trí xe
    static uint8_t __attribute__((aligned(4))) arrow_buf[LV_CANVAS_BUF_SIZE(28, 28, 32, LV_DRAW_BUF_STRIDE_ALIGN)];
    arrow = lv_canvas_create(scr);
    lv_canvas_set_buffer(arrow, arrow_buf, 28, 28, LV_COLOR_FORMAT_ARGB8888);
    lv_canvas_fill_bg(arrow, lv_color_black(), LV_OPA_TRANSP);
    lv_layer_t layer;
    lv_canvas_init_layer(arrow, &layer);
    static const int ARROW[2][4][2] = { { {14,0},{27,27},{14,20},{1,27} }, { {14,4},{24,24},{14,18},{4,24} } };
    for (int a = 0; a < 2; a++) {
        lv_draw_triangle_dsc_t tri; lv_draw_triangle_dsc_init(&tri);
        tri.bg_color = a ? lv_color_hex(0x1DB954) : lv_color_white(); tri.bg_opa = LV_OPA_COVER;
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

    // 4. Cột nút phải (+, -, H/N, ĐÍCH tìm đường, MENU 4 tab) + nút về GPS
    make_map_btn(scr, "+", -4, 4, on_zoom_in);
    make_map_btn(scr, "-", -4, 42, on_zoom_out);
    lv_obj_t *bm = make_map_btn(scr, "H", -4, 80, on_toggle_mode);
    lbl_mode = lv_obj_get_child(bm, 0);
    btn_dest_quick = make_map_btn(scr, "ĐÍCH", -4, 118, on_open_dest_btn);
    lv_obj_set_style_text_font(lv_obj_get_child(btn_dest_quick, 0), &font_vn_12, 0);
    lv_obj_set_style_bg_color(btn_dest_quick, lv_color_hex(0x16A34A), 0);
    btn_menu_quick = make_map_btn(scr, "MENU", -4, 156, on_open_menu_btn);
    lv_obj_set_style_text_font(lv_obj_get_child(btn_menu_quick, 0), &lv_font_montserrat_12, 0);
    btn_follow = make_map_btn(scr, LV_SYMBOL_GPS, -50, 4, on_follow);
    lv_obj_add_flag(btn_follow, LV_OBJ_FLAG_HIDDEN);

    // 5. Ô tốc độ lớn góc dưới trái (chạm vào mở Buồng lái HUD!)
    lv_obj_t *box = lv_obj_create(scr);
    theme_box = box;
    lv_obj_set_size(box, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(box, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(box, LV_OPA_70, 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_set_style_radius(box, 8, 0);
    lv_obj_set_style_pad_ver(box, 2, 0); lv_obj_set_style_pad_hor(box, 6, 0);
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
    lv_obj_set_style_pad_all(s_col, 0, 0); lv_obj_set_style_pad_left(s_col, 3, 0);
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

    // 6. Thanh trạng thái góc trên trái (bấm mở ngay Tab GPS Check)
    lbl_status = lv_obj_create(scr);
    lv_obj_set_size(lbl_status, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(lbl_status, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(lbl_status, LV_OPA_70, 0);
    lv_obj_set_style_border_width(lbl_status, 0, 0);
    lv_obj_set_style_radius(lbl_status, 5, 0);
    lv_obj_set_style_pad_hor(lbl_status, 5, 0); lv_obj_set_style_pad_ver(lbl_status, 2, 0);
    lv_obj_set_style_pad_column(lbl_status, 4, 0);
    lv_obj_set_style_text_color(lbl_status, lv_color_white(), 0);
    lv_obj_set_flex_flow(lbl_status, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(lbl_status, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_flag(lbl_status, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(lbl_status, on_open_gps_tab, LV_EVENT_CLICKED, NULL);
    lv_obj_remove_flag(lbl_status, LV_OBJ_FLAG_SCROLLABLE);

    st_gps = lv_label_create(lbl_status); lv_label_set_text(st_gps, LV_SYMBOL_GPS);
    st_sv  = lv_label_create(lbl_status); lv_obj_set_style_text_font(st_sv, &lv_font_montserrat_12, 0); lv_label_set_text(st_sv, "DO");

    st_sim = lv_label_create(lbl_status); lv_label_set_text(st_sim, "SIM");
    lv_obj_set_style_text_font(st_sim, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(st_sim, lv_color_white(), 0);
    lv_obj_set_style_bg_color(st_sim, lv_color_hex(0xD32020), 0);
    lv_obj_set_style_bg_opa(st_sim, LV_OPA_COVER, 0); lv_obj_set_style_radius(st_sim, 3, 0); lv_obj_set_style_pad_hor(st_sim, 3, 0);
    lv_obj_add_flag(st_sim, LV_OBJ_FLAG_HIDDEN);

    st_rad = lv_label_create(lbl_status); lv_label_set_text(st_rad, "LOCK");
    lv_obj_set_style_text_font(st_rad, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(st_rad, lv_color_white(), 0);
    lv_obj_set_style_bg_color(st_rad, lv_color_hex(0x16A34A), 0);
    lv_obj_set_style_bg_opa(st_rad, LV_OPA_COVER, 0); lv_obj_set_style_radius(st_rad, 3, 0); lv_obj_set_style_pad_hor(st_rad, 3, 0);
    lv_obj_add_flag(st_rad, LV_OBJ_FLAG_HIDDEN);

    st_ble = lv_label_create(lbl_status); lv_label_set_text(st_ble, LV_SYMBOL_BLUETOOTH);
    st_log = lv_label_create(lbl_status); lv_label_set_text(st_log, LV_SYMBOL_SD_CARD);
    lv_obj_set_style_text_color(st_log, lv_color_hex(0x40E060), 0); lv_obj_add_flag(st_log, LV_OBJ_FLAG_HIDDEN);
    st_bat = lv_label_create(lbl_status); lv_obj_set_style_text_font(st_bat, &lv_font_montserrat_12, 0); lv_label_set_text(st_bat, "100%");
    lv_obj_align(lbl_status, LV_ALIGN_TOP_LEFT, 4, 4);

    // Dải dẫn đường chim bay về Điểm ghim
    wp_banner = lv_obj_create(scr);
    lv_obj_set_size(wp_banner, 240, 24);
    lv_obj_align(wp_banner, LV_ALIGN_TOP_LEFT, 4, 28);
    lv_obj_set_style_bg_color(wp_banner, lv_color_hex(0xB45309), 0);
    lv_obj_set_style_bg_opa(wp_banner, LV_OPA_90, 0);
    lv_obj_set_style_border_width(wp_banner, 0, 0); lv_obj_set_style_radius(wp_banner, 6, 0); lv_obj_set_style_pad_all(wp_banner, 0, 0);
    lv_obj_remove_flag(wp_banner, LV_OBJ_FLAG_SCROLLABLE);
    wp_banner_lbl = lv_label_create(wp_banner);
    lv_obj_set_style_text_font(wp_banner_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(wp_banner_lbl, lv_color_white(), 0);
    lv_obj_center(wp_banner_lbl);
    lv_obj_add_flag(wp_banner, LV_OBJ_FLAG_HIDDEN);

    // 7. Ô chỉ dẫn rẽ Turn-by-Turn 240x46 (bấm vào để mở Trình Điểm đến / Hủy tuyến)
    turn_panel = lv_obj_create(scr);
    lv_obj_set_size(turn_panel, 240, 46);
    lv_obj_align(turn_panel, LV_ALIGN_TOP_LEFT, 4, 4);
    lv_obj_set_style_bg_color(turn_panel, lv_color_hex(0x1E4FB0), 0);
    lv_obj_set_style_bg_opa(turn_panel, LV_OPA_90, 0);
    lv_obj_set_style_border_width(turn_panel, 0, 0); lv_obj_set_style_radius(turn_panel, 6, 0); lv_obj_set_style_pad_all(turn_panel, 3, 0);
    lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(turn_panel, on_open_dest_btn, LV_EVENT_CLICKED, NULL);
    lv_obj_remove_flag(turn_panel, LV_OBJ_FLAG_SCROLLABLE);
    turn_icon = lv_canvas_create(turn_panel);
    lv_canvas_set_buffer(turn_icon, turn_icon_buf, 48, 48, LV_COLOR_FORMAT_ARGB8888);
    lv_obj_set_style_transform_scale(turn_icon, 256 * 40 / 48, 0);
    lv_obj_set_style_transform_pivot_x(turn_icon, 0, 0); lv_obj_set_style_transform_pivot_y(turn_icon, 24, 0);
    lv_obj_align(turn_icon, LV_ALIGN_LEFT_MID, 0, 0);
    lbl_turn_dist = lv_label_create(turn_panel);
    lv_obj_set_style_text_color(lbl_turn_dist, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_turn_dist, &lv_font_montserrat_20, 0);
    lv_label_set_long_mode(lbl_turn_dist, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(lbl_turn_dist, 80); lv_obj_align(lbl_turn_dist, LV_ALIGN_TOP_LEFT, 44, -3);
    lbl_turn_name = lv_label_create(turn_panel);
    lv_obj_set_style_text_color(lbl_turn_name, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_turn_name, &font_vn_14, 0);
    lv_label_set_long_mode(lbl_turn_name, LV_LABEL_LONG_DOT);
    lv_obj_set_width(lbl_turn_name, 186); lv_obj_align(lbl_turn_name, LV_ALIGN_BOTTOM_LEFT, 44, 3);
    lbl_remain = lv_label_create(turn_panel);
    lv_obj_set_style_text_color(lbl_remain, lv_color_hex(0xC8D8FF), 0);
    lv_obj_set_style_text_font(lbl_remain, &font_vn_12, 0);
    lv_obj_set_style_text_align(lbl_remain, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(lbl_remain, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(lbl_remain, 110); lv_obj_align(lbl_remain, LV_ALIGN_TOP_RIGHT, 0, 0);
    lv_label_set_text(lbl_remain, "");
    lv_obj_add_flag(turn_panel, LV_OBJ_FLAG_HIDDEN);

    // 8. Thanh tên đường đang đi dưới đáy + bản quyền
    lbl_street = lv_label_create(scr);
    lv_obj_set_style_text_font(lbl_street, &font_vn_16, 0);
    lv_obj_set_style_text_color(lbl_street, lv_color_white(), 0);
    lv_obj_set_style_bg_color(lbl_street, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(lbl_street, LV_OPA_70, 0);
    lv_obj_set_style_pad_hor(lbl_street, 4, 0); lv_obj_set_style_pad_top(lbl_street, -1, 0); lv_obj_set_style_pad_bottom(lbl_street, 3, 0);
    lv_obj_set_style_text_align(lbl_street, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_size(lbl_street, LCD_W, STREET_H);
    lv_label_set_long_mode(lbl_street, LV_LABEL_LONG_CLIP);
    lv_obj_align(lbl_street, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_add_flag(lbl_street, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *attr = lv_label_create(scr);
    theme_attr = attr;
    lv_label_set_text(attr, "Tran Tien v3");
    lv_obj_set_style_text_font(attr, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(attr, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_color(attr, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(attr, LV_OPA_70, 0);
    lv_obj_align(attr, LV_ALIGN_BOTTOM_RIGHT, -2, -(STREET_H + 4));

    // =========================================================================
    // 9. CHẾ ĐỘ CHẤM ĐÍCH TRỰC TIẾP TRÊN BẢN ĐỒ (Tâm ngắm + thanh xác nhận)
    // =========================================================================
    pick_cross_h = lv_obj_create(scr);
    lv_obj_set_size(pick_cross_h, 24, 3);
    lv_obj_set_pos(pick_cross_h, MARK_X - 12, MARK_Y - 1);
    lv_obj_set_style_bg_color(pick_cross_h, lv_color_hex(0xEF4444), 0);
    lv_obj_set_style_border_width(pick_cross_h, 0, 0);
    lv_obj_remove_flag(pick_cross_h, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(pick_cross_h, LV_OBJ_FLAG_HIDDEN);

    pick_cross_v = lv_obj_create(scr);
    lv_obj_set_size(pick_cross_v, 3, 24);
    lv_obj_set_pos(pick_cross_v, MARK_X - 1, MARK_Y - 12);
    lv_obj_set_style_bg_color(pick_cross_v, lv_color_hex(0xEF4444), 0);
    lv_obj_set_style_border_width(pick_cross_v, 0, 0);
    lv_obj_remove_flag(pick_cross_v, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(pick_cross_v, LV_OBJ_FLAG_HIDDEN);

    pick_bar = lv_obj_create(scr);
    lv_obj_set_size(pick_bar, 314, 38);
    lv_obj_align(pick_bar, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_obj_set_style_bg_color(pick_bar, lv_color_hex(0x0B1120), 0);
    lv_obj_set_style_border_color(pick_bar, lv_color_hex(0xF59E0B), 0);
    lv_obj_set_style_border_width(pick_bar, 2, 0);
    lv_obj_set_style_radius(pick_bar, 8, 0);
    lv_obj_set_style_pad_all(pick_bar, 2, 0);
    lv_obj_set_style_pad_column(pick_bar, 4, 0);
    lv_obj_set_flex_flow(pick_bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(pick_bar, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(pick_bar, LV_OBJ_FLAG_SCROLLABLE);
    make_action_btn(pick_bar, "Chỉ đường", 84, 30, 0x16A34A, on_pick_go, (void *)0, NULL);
    make_action_btn(pick_bar, "SIM",       56, 30, 0xD97706, on_pick_go, (void *)1, NULL);
    make_action_btn(pick_bar, "Lưu điểm",  84, 30, 0x7C3AED, on_pick_save, NULL, NULL);
    make_action_btn(pick_bar, "Hủy",       56, 30, 0xDC2626, on_pick_cancel, NULL, NULL);
    lv_obj_add_flag(pick_bar, LV_OBJ_FLAG_HIDDEN);

    // =========================================================================
    // 10. BUỒNG LÁI HUD XE MÁY (VIEW_HUD)
    // =========================================================================
    hud_layer = lv_obj_create(scr);
    lv_obj_set_size(hud_layer, LCD_W, LCD_H);
    lv_obj_set_pos(hud_layer, 0, 0);
    lv_obj_set_style_bg_color(hud_layer, lv_color_hex(0x090F1A), 0);
    lv_obj_set_style_border_width(hud_layer, 0, 0); lv_obj_set_style_radius(hud_layer, 0, 0); lv_obj_set_style_pad_all(hud_layer, 0, 0);
    lv_obj_remove_flag(hud_layer, LV_OBJ_FLAG_SCROLLABLE);

    hud_meta_lbl = lv_label_create(hud_layer);
    lv_obj_set_style_text_font(hud_meta_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(hud_meta_lbl, lv_color_hex(0x94A3B8), 0);
    lv_obj_align(hud_meta_lbl, LV_ALIGN_TOP_MID, 0, 4);

    hud_nav_bar = lv_obj_create(hud_layer);
    lv_obj_set_size(hud_nav_bar, 312, 24);
    lv_obj_align(hud_nav_bar, LV_ALIGN_TOP_MID, 0, 2);
    lv_obj_set_style_bg_color(hud_nav_bar, lv_color_hex(0x1D4ED8), 0);
    lv_obj_set_style_border_width(hud_nav_bar, 0, 0); lv_obj_set_style_radius(hud_nav_bar, 6, 0); lv_obj_set_style_pad_hor(hud_nav_bar, 6, 0);
    lv_obj_remove_flag(hud_nav_bar, LV_OBJ_FLAG_SCROLLABLE);
    hud_nav_lbl = lv_label_create(hud_nav_bar);
    lv_obj_set_style_text_font(hud_nav_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(hud_nav_lbl, lv_color_white(), 0);
    lv_label_set_long_mode(hud_nav_lbl, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(hud_nav_lbl, 298); lv_obj_center(hud_nav_lbl);
    lv_obj_add_flag(hud_nav_bar, LV_OBJ_FLAG_HIDDEN);

    hud_arc = lv_arc_create(hud_layer);
    lv_obj_set_size(hud_arc, 146, 146); lv_obj_set_pos(hud_arc, 8, 34);
    lv_arc_set_rotation(hud_arc, 135); lv_arc_set_bg_angles(hud_arc, 0, 270); lv_arc_set_range(hud_arc, 0, 120); lv_arc_set_value(hud_arc, 0);
    lv_obj_remove_style(hud_arc, NULL, LV_PART_KNOB); lv_obj_remove_flag(hud_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(hud_arc, 12, LV_PART_MAIN); lv_obj_set_style_arc_width(hud_arc, 12, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(hud_arc, lv_color_hex(0x1E293B), LV_PART_MAIN);
    lv_obj_set_style_arc_color(hud_arc, lv_color_hex(0x38BDF8), LV_PART_INDICATOR);

    hud_speed_lbl = lv_label_create(hud_arc);
    lv_obj_set_style_text_font(hud_speed_lbl, &lv_font_montserrat_38, 0);
    lv_obj_set_style_text_color(hud_speed_lbl, lv_color_white(), 0);
    lv_label_set_text(hud_speed_lbl, "--"); lv_obj_align(hud_speed_lbl, LV_ALIGN_CENTER, 0, -4);

    hud_limit_lbl = lv_label_create(hud_arc);
    lv_obj_set_style_text_font(hud_limit_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(hud_limit_lbl, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(hud_limit_lbl, "km/h"); lv_obj_align(hud_limit_lbl, LV_ALIGN_BOTTOM_MID, 0, -14);

    lv_obj_t *comp_box = lv_obj_create(hud_layer);
    lv_obj_set_size(comp_box, 154, 48); lv_obj_set_pos(comp_box, 160, 32);
    lv_obj_set_style_bg_color(comp_box, lv_color_hex(0x111C2D), 0);
    lv_obj_set_style_border_color(comp_box, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_width(comp_box, 1, 0); lv_obj_set_style_radius(comp_box, 8, 0);
    lv_obj_set_style_pad_hor(comp_box, 8, 0); lv_obj_set_style_pad_ver(comp_box, 4, 0);
    lv_obj_remove_flag(comp_box, LV_OBJ_FLAG_SCROLLABLE);

    hud_dir_lbl = lv_label_create(comp_box); lv_obj_set_style_text_font(hud_dir_lbl, &font_vn_16, 0);
    lv_obj_set_style_text_color(hud_dir_lbl, lv_color_hex(0x22C55E), 0); lv_label_set_text(hud_dir_lbl, "B");
    lv_obj_align(hud_dir_lbl, LV_ALIGN_TOP_LEFT, 0, 0);
    hud_deg_lbl = lv_label_create(comp_box); lv_obj_set_style_text_font(hud_deg_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(hud_deg_lbl, lv_color_hex(0xCBD5E1), 0); lv_label_set_text(hud_deg_lbl, "0 deg");
    lv_obj_align(hud_deg_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    hud_time_lbl = lv_label_create(comp_box); lv_obj_set_style_text_font(hud_time_lbl, &font_vn_14, 0);
    lv_obj_set_style_text_color(hud_time_lbl, lv_color_white(), 0); lv_label_set_text(hud_time_lbl, "--:-- VN");
    lv_obj_align(hud_time_lbl, LV_ALIGN_RIGHT_MID, 0, 0);

    lv_obj_t *c1 = make_hud_stat_card(hud_layer, "Chuyến km", &hud_trip_val); lv_obj_set_pos(c1, 160, 86);
    lv_obj_t *c2 = make_hud_stat_card(hud_layer, "Max km/h", &hud_max_val);  lv_obj_set_pos(c2, 240, 86);
    lv_obj_t *c3 = make_hud_stat_card(hud_layer, "TB km/h", &hud_avg_val);   lv_obj_set_pos(c3, 160, 134);
    lv_obj_t *c4 = make_hud_stat_card(hud_layer, "ODO km", &hud_odo_val);    lv_obj_set_pos(c4, 240, 134);

    lv_obj_t *hrow = lv_obj_create(hud_layer);
    lv_obj_set_size(hrow, 314, 38); lv_obj_align(hrow, LV_ALIGN_BOTTOM_MID, 0, -4);
    lv_obj_set_style_bg_opa(hrow, LV_OPA_TRANSP, 0); lv_obj_set_style_border_width(hrow, 0, 0);
    lv_obj_set_style_pad_all(hrow, 0, 0); lv_obj_set_style_pad_column(hrow, 4, 0);
    lv_obj_set_flex_flow(hrow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(hrow, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(hrow, LV_OBJ_FLAG_SCROLLABLE);

    make_action_btn(hrow, "Bản đồ", 59, 32, 0x0284C7, on_switch_map, NULL, NULL);
    make_action_btn(hrow, "Đích",   59, 32, 0x16A34A, on_open_dest_btn, NULL, NULL);
    hud_btn_light = make_action_btn(hrow, "Đèn", 59, 32, 0x1E293B, on_toggle_light, NULL, &hud_light_btn_lbl);
    make_action_btn(hrow, "Lưu chỗ", 59, 32, 0x7C3AED, on_wp_quick_pin, NULL, NULL);
    make_action_btn(hrow, "Menu",   59, 32, 0x475569, on_open_menu_btn, NULL, NULL);
    lv_obj_add_flag(hud_layer, LV_OBJ_FLAG_HIDDEN);

    // =========================================================================
    // 11. TRÌNH CHỌN ĐIỂM ĐẾN & CHỈ ĐƯỜNG OFFLINE (514 POI + Chấm bản đồ)
    // =========================================================================
    dest_panel = lv_obj_create(scr);
    lv_obj_set_size(dest_panel, 312, 232);
    lv_obj_center(dest_panel);
    lv_obj_set_style_bg_color(dest_panel, lv_color_hex(0x0B1120), 0);
    lv_obj_set_style_bg_opa(dest_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(dest_panel, lv_color_hex(0x22C55E), 0);
    lv_obj_set_style_border_width(dest_panel, 2, 0);
    lv_obj_set_style_radius(dest_panel, 10, 0);
    lv_obj_set_style_pad_all(dest_panel, 6, 0);
    lv_obj_remove_flag(dest_panel, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *dtop = lv_obj_create(dest_panel);
    lv_obj_set_size(dtop, 296, 30); lv_obj_align(dtop, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_opa(dtop, LV_OPA_TRANSP, 0); lv_obj_set_style_border_width(dtop, 0, 0);
    lv_obj_set_style_pad_all(dtop, 0, 0); lv_obj_set_style_pad_column(dtop, 4, 0);
    lv_obj_set_flex_flow(dtop, LV_FLEX_FLOW_ROW); lv_obj_remove_flag(dtop, LV_OBJ_FLAG_SCROLLABLE);
    make_action_btn(dtop, "Tất cả",   112, 28, 0x0284C7, on_dest_cat, NULL, &dest_cat_lbl);
    make_action_btn(dtop, "Lưu(0)",    66, 28, 0x7C3AED, on_dest_toggle_saved, NULL, &dest_saved_btn_lbl);
    make_action_btn(dtop, "Chấm",      64, 28, 0xD97706, on_dest_pick_map, NULL, NULL);
    make_action_btn(dtop, "X",         36, 28, 0xDC2626, on_close_dest_btn, NULL, NULL);

    for (int i = 0; i < DEST_ROWS; i++) {
        lv_obj_t *rb = lv_button_create(dest_panel);
        lv_obj_set_size(rb, 294, 27);
        lv_obj_set_pos(rb, 1, 34 + i * 29);
        lv_obj_set_style_bg_color(rb, lv_color_hex(0x1E293B), 0);
        lv_obj_set_style_radius(rb, 6, 0);
        lv_obj_set_style_pad_hor(rb, 8, 0); lv_obj_set_style_pad_ver(rb, 0, 0);
        lv_obj_set_style_shadow_width(rb, 0, 0);
        lv_obj_add_event_cb(rb, on_dest_row_click, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_t *rl = lv_label_create(rb);
        lv_obj_set_style_text_font(rl, &font_vn_12, 0);
        lv_obj_set_style_text_color(rl, lv_color_white(), 0);
        lv_label_set_long_mode(rl, LV_LABEL_LONG_CLIP);
        lv_obj_set_width(rl, 276);
        lv_obj_align(rl, LV_ALIGN_LEFT_MID, 0, 0);
        dest_row_btns[i] = rb;
        dest_row_lbls[i] = rl;
    }

    lv_obj_t *dbot = lv_obj_create(dest_panel);
    lv_obj_set_size(dbot, 296, 32); lv_obj_align(dbot, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_opa(dbot, LV_OPA_TRANSP, 0); lv_obj_set_style_border_width(dbot, 0, 0);
    lv_obj_set_style_pad_all(dbot, 0, 0); lv_obj_set_style_pad_column(dbot, 4, 0);
    lv_obj_set_flex_flow(dbot, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(dbot, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(dbot, LV_OBJ_FLAG_SCROLLABLE);

    make_action_btn(dbot, "Trước", 52, 28, 0x334155, on_dest_prev, NULL, NULL);
    dest_page_lbl = lv_label_create(dbot);
    lv_obj_set_style_text_font(dest_page_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(dest_page_lbl, lv_color_hex(0x94A3B8), 0);
    lv_label_set_text(dest_page_lbl, "1/1");
    make_action_btn(dbot, "Sau",     46, 28, 0x334155, on_dest_next, NULL, NULL);
    make_action_btn(dbot, "Lưu đây", 72, 28, 0x7C3AED, on_dest_save_here, NULL, NULL);
    dest_cancel_btn = make_action_btn(dbot, "Hủy", 50, 28, 0xDC2626, on_dest_cancel_route, NULL, NULL);
    lv_obj_add_flag(dest_cancel_btn, LV_OBJ_FLAG_HIDDEN);

    // Hộp xác nhận khi chạm 1 địa điểm (POI: Chỉ đường / SIM / Lưu / Lại | Đã lưu: Chỉ đường / SIM / Nhãn / Xóa)
    dest_confirm_box = lv_obj_create(dest_panel);
    lv_obj_set_size(dest_confirm_box, 292, 140);
    lv_obj_center(dest_confirm_box);
    lv_obj_set_style_bg_color(dest_confirm_box, lv_color_hex(0x111C2D), 0);
    lv_obj_set_style_border_color(dest_confirm_box, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_width(dest_confirm_box, 2, 0);
    lv_obj_set_style_radius(dest_confirm_box, 10, 0);
    lv_obj_set_style_pad_all(dest_confirm_box, 6, 0);
    lv_obj_remove_flag(dest_confirm_box, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *cclose = make_action_btn(dest_confirm_box, "X", 26, 24, 0x475569, on_confirm_back, NULL, NULL);
    lv_obj_align(cclose, LV_ALIGN_TOP_RIGHT, 0, 0);

    dest_confirm_title = lv_label_create(dest_confirm_box);
    lv_obj_set_width(dest_confirm_title, 240);
    lv_label_set_long_mode(dest_confirm_title, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_align(dest_confirm_title, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_text_font(dest_confirm_title, &font_vn_14, 0);
    lv_obj_set_style_text_color(dest_confirm_title, lv_color_white(), 0);
    lv_obj_align(dest_confirm_title, LV_ALIGN_TOP_LEFT, 4, 4);

    dest_confirm_info = lv_label_create(dest_confirm_box);
    lv_obj_set_width(dest_confirm_info, 270);
    lv_obj_set_style_text_align(dest_confirm_info, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(dest_confirm_info, &font_vn_12, 0);
    lv_obj_set_style_text_color(dest_confirm_info, lv_color_hex(0x94A3B8), 0);
    lv_obj_align(dest_confirm_info, LV_ALIGN_TOP_MID, 0, 38);

    lv_obj_t *crow = lv_obj_create(dest_confirm_box);
    lv_obj_set_size(crow, 276, 38); lv_obj_align(crow, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_obj_set_style_bg_opa(crow, LV_OPA_TRANSP, 0); lv_obj_set_style_border_width(crow, 0, 0);
    lv_obj_set_style_pad_all(crow, 0, 0); lv_obj_set_style_pad_column(crow, 4, 0);
    lv_obj_set_flex_flow(crow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(crow, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(crow, LV_OBJ_FLAG_SCROLLABLE);
    make_action_btn(crow, "Chỉ đường", 76, 34, 0x16A34A, on_confirm_route, NULL, NULL);
    make_action_btn(crow, "SIM",       52, 34, 0xD97706, on_confirm_sim, NULL, NULL);
    dest_cfm_btn3 = make_action_btn(crow, "Lưu", 66, 34, 0x7C3AED, on_confirm_btn3, NULL, &dest_cfm_btn3_lbl);
    dest_cfm_btn4 = make_action_btn(crow, "Lại", 56, 34, 0x475569, on_confirm_btn4, NULL, &dest_cfm_btn4_lbl);
    lv_obj_add_flag(dest_confirm_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(dest_panel, LV_OBJ_FLAG_HIDDEN);

    // =========================================================================
    // 12. TRUNG TÂM ĐIỀU KHIỂN 4 TAB (GPS | Radar | Xe/Ghim | Cài đặt)
    // =========================================================================
    menu_panel = lv_obj_create(scr);
    lv_obj_set_size(menu_panel, 312, 232); lv_obj_center(menu_panel);
    lv_obj_set_style_bg_color(menu_panel, lv_color_hex(0x0B1120), 0);
    lv_obj_set_style_bg_opa(menu_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(menu_panel, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_width(menu_panel, 2, 0); lv_obj_set_style_radius(menu_panel, 10, 0); lv_obj_set_style_pad_all(menu_panel, 6, 0);
    lv_obj_remove_flag(menu_panel, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *tbar = lv_obj_create(menu_panel);
    lv_obj_set_size(tbar, 296, 30); lv_obj_align(tbar, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_opa(tbar, LV_OPA_TRANSP, 0); lv_obj_set_style_border_width(tbar, 0, 0);
    lv_obj_set_style_pad_all(tbar, 0, 0); lv_obj_set_style_pad_column(tbar, 3, 0);
    lv_obj_set_flex_flow(tbar, LV_FLEX_FLOW_ROW); lv_obj_remove_flag(tbar, LV_OBJ_FLAG_SCROLLABLE);

    static const char *TAB_NAMES[4] = { "GPS", "Radar", "Xe/Ghim", "Cài đặt" };
    for (int i = 0; i < 4; i++)
        tab_btns[i] = make_action_btn(tbar, TAB_NAMES[i], 62, 28, i == 0 ? 0x0284C7 : 0x1E293B, on_tab_click, (void *)(intptr_t)i, NULL);
    make_action_btn(tbar, "X", 34, 28, 0xDC2626, on_close_menu_btn, NULL, NULL);

    for (int i = 0; i < 4; i++) {
        tab_pages[i] = lv_obj_create(menu_panel);
        lv_obj_set_size(tab_pages[i], 296, 184); lv_obj_align(tab_pages[i], LV_ALIGN_BOTTOM_MID, 0, 0);
        lv_obj_set_style_bg_opa(tab_pages[i], LV_OPA_TRANSP, 0); lv_obj_set_style_border_width(tab_pages[i], 0, 0);
        lv_obj_set_style_pad_all(tab_pages[i], 2, 0); lv_obj_remove_flag(tab_pages[i], LV_OBJ_FLAG_SCROLLABLE);
        if (i != 0) lv_obj_add_flag(tab_pages[i], LV_OBJ_FLAG_HIDDEN);
    }

    // Tab 0: GPS Check
    gps_badge = lv_obj_create(tab_pages[0]);
    lv_obj_set_size(gps_badge, 290, 28); lv_obj_align(gps_badge, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(gps_badge, lv_color_hex(0x0284C7), 0); lv_obj_set_style_border_width(gps_badge, 0, 0);
    lv_obj_set_style_radius(gps_badge, 6, 0); lv_obj_set_style_pad_all(gps_badge, 0, 0); lv_obj_remove_flag(gps_badge, LV_OBJ_FLAG_SCROLLABLE);
    gps_badge_lbl = lv_label_create(gps_badge); lv_obj_set_style_text_font(gps_badge_lbl, &font_vn_14, 0);
    lv_obj_set_style_text_color(gps_badge_lbl, lv_color_white(), 0); lv_obj_center(gps_badge_lbl);

    gps_info1 = lv_label_create(tab_pages[0]); lv_obj_set_width(gps_info1, 290); lv_label_set_long_mode(gps_info1, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_font(gps_info1, &font_vn_12, 0); lv_obj_set_style_text_color(gps_info1, lv_color_hex(0x93C5FD), 0); lv_obj_set_pos(gps_info1, 2, 34);
    gps_info2 = lv_label_create(tab_pages[0]); lv_obj_set_width(gps_info2, 290); lv_label_set_long_mode(gps_info2, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_font(gps_info2, &font_vn_12, 0); lv_obj_set_style_text_color(gps_info2, lv_color_white(), 0); lv_obj_set_pos(gps_info2, 2, 56);
    gps_snr_lbl = lv_label_create(tab_pages[0]); lv_obj_set_style_text_font(gps_snr_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(gps_snr_lbl, lv_color_hex(0xFDE047), 0); lv_obj_set_pos(gps_snr_lbl, 2, 80);
    gps_snr_bar = lv_bar_create(tab_pages[0]); lv_obj_set_size(gps_snr_bar, 206, 12); lv_obj_set_pos(gps_snr_bar, 84, 83);
    lv_bar_set_range(gps_snr_bar, 0, 50); lv_obj_set_style_bg_color(gps_snr_bar, lv_color_hex(0x1E293B), LV_PART_MAIN);
    gps_info3 = lv_label_create(tab_pages[0]); lv_obj_set_width(gps_info3, 290); lv_label_set_long_mode(gps_info3, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_font(gps_info3, &font_vn_12, 0); lv_obj_set_style_text_color(gps_info3, lv_color_hex(0xCBD5E1), 0); lv_obj_set_pos(gps_info3, 2, 104);

    lv_obj_t *grow = lv_obj_create(tab_pages[0]);
    lv_obj_set_size(grow, 292, 36); lv_obj_align(grow, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_obj_set_style_bg_opa(grow, LV_OPA_TRANSP, 0); lv_obj_set_style_border_width(grow, 0, 0);
    lv_obj_set_style_pad_all(grow, 0, 0); lv_obj_set_style_pad_column(grow, 5, 0);
    lv_obj_set_flex_flow(grow, LV_FLEX_FLOW_ROW); lv_obj_set_flex_align(grow, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(grow, LV_OBJ_FLAG_SCROLLABLE);
    make_action_btn(grow, "Dò lại GPS", 92, 32, 0x0284C7, on_gps_rescan, NULL, NULL);
    make_action_btn(grow, "Chạy SIM",   92, 32, 0xD97706, on_toggle_sim, NULL, &gps_btn_sim_lbl);
    make_action_btn(grow, "Mở HUD",     92, 32, 0x16A34A, on_switch_hud, NULL, NULL);

    // Tab 1: Radar chống trộm
    rad_badge = lv_obj_create(tab_pages[1]);
    lv_obj_set_size(rad_badge, 290, 30); lv_obj_align(rad_badge, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(rad_badge, lv_color_hex(0x334155), 0); lv_obj_set_style_border_width(rad_badge, 0, 0);
    lv_obj_set_style_radius(rad_badge, 6, 0); lv_obj_set_style_pad_all(rad_badge, 0, 0); lv_obj_remove_flag(rad_badge, LV_OBJ_FLAG_SCROLLABLE);
    rad_badge_lbl = lv_label_create(rad_badge); lv_obj_set_style_text_font(rad_badge_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(rad_badge_lbl, lv_color_white(), 0); lv_obj_center(rad_badge_lbl);

    rad_arm_btn = make_action_btn(tab_pages[1], "Bật khóa trộm", 140, 44, 0x16A34A, on_radar_arm, NULL, &rad_arm_lbl); lv_obj_set_pos(rad_arm_btn, 2, 42);
    rad_siren_btn = make_action_btn(tab_pages[1], "Thử còi (2.5s)", 140, 44, 0x0284C7, on_radar_siren, NULL, &rad_siren_lbl); lv_obj_set_pos(rad_siren_btn, 150, 42);
    lv_obj_t *rt1 = make_action_btn(tab_pages[1], "Còi: Còi hú", 112, 44, 0x1E293B, on_rad_tone, NULL, &rad_tone_lbl); lv_obj_set_pos(rt1, 2, 98);
    lv_obj_t *rt2 = make_action_btn(tab_pages[1], "Âm: To", 84, 44, 0x1E293B, on_rad_vol, NULL, &rad_vol_lbl); lv_obj_set_pos(rt2, 120, 98);
    lv_obj_t *rt3 = make_action_btn(tab_pages[1], "Hú: 15s", 80, 44, 0x1E293B, on_rad_dur, NULL, &rad_dur_lbl); lv_obj_set_pos(rt3, 210, 98);
    lv_obj_t *rhint = lv_label_create(tab_pages[1]); lv_obj_set_style_text_font(rhint, &font_vn_12, 0);
    lv_obj_set_style_text_color(rhint, lv_color_hex(0x94A3B8), 0); lv_label_set_text(rhint, "Radar IO3 | Loa ES8311 tự ngắt chống ù");
    lv_obj_align(rhint, LV_ALIGN_BOTTOM_MID, 0, -4);

    // Tab 2: Xe & Điểm ghim
    veh_light_btn = make_action_btn(tab_pages[2], "Đèn IO2: TẮT", 142, 32, 0x334155, on_toggle_light, NULL, &veh_light_lbl); lv_obj_set_pos(veh_light_btn, 2, 0);
    lv_obj_t *rtrip = make_action_btn(tab_pages[2], "Reset Trip", 72, 32, 0x475569, on_reset_trip, NULL, NULL); lv_obj_set_pos(rtrip, 148, 0);
    lv_obj_t *rodo  = make_action_btn(tab_pages[2], "Xóa ODO", 66, 32, 0x7F1D1D, on_reset_odo, NULL, NULL); lv_obj_set_pos(rodo, 224, 0);
    veh_trip_lbl = lv_label_create(tab_pages[2]); lv_obj_set_style_text_font(veh_trip_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(veh_trip_lbl, lv_color_hex(0x38BDF8), 0); lv_obj_set_pos(veh_trip_lbl, 2, 38);
    for (int i = 0; i < MAX_WAYPOINTS; i++) {
        int y = 64 + i * 38;
        wp_row_lbl[i] = lv_label_create(tab_pages[2]); lv_obj_set_style_text_font(wp_row_lbl[i], &font_vn_12, 0);
        lv_obj_set_style_text_color(wp_row_lbl[i], lv_color_white(), 0); lv_obj_set_width(wp_row_lbl[i], 156);
        lv_label_set_long_mode(wp_row_lbl[i], LV_LABEL_LONG_CLIP); lv_obj_set_pos(wp_row_lbl[i], 2, y + 7);
        lv_obj_t *bs = make_action_btn(tab_pages[2], "Ghim", 60, 30, 0x7C3AED, on_wp_save, (void *)(intptr_t)i, NULL); lv_obj_set_pos(bs, 162, y);
        lv_obj_t *bg = make_action_btn(tab_pages[2], "Dẫn",  62, 30, 0x0284C7, on_wp_go,   (void *)(intptr_t)i, &wp_go_btn_lbl[i]); lv_obj_set_pos(bg, 228, y);
    }

    // Tab 3: Cài đặt & Hệ thống (6 nút gọn + chuyển nhanh BMT HD <-> Lâm Đồng 20km)
    lv_obj_t *cb1 = make_action_btn(tab_pages[3], "Nền: Ngày",   92, 34, 0x1E293B, on_cfg_theme, NULL, &cfg_theme_lbl); lv_obj_set_pos(cb1, 2, 0);
    lv_obj_t *cb2 = make_action_btn(tab_pages[3], "Tự đêm: TẮT", 96, 34, 0x1E293B, on_cfg_autonight, NULL, &cfg_autonight_lbl); lv_obj_set_pos(cb2, 98, 0);
    lv_obj_t *cb3 = make_action_btn(tab_pages[3], "Loa rẽ: BẬT", 92, 34, 0x1E293B, on_cfg_sound, NULL, &cfg_sound_lbl); lv_obj_set_pos(cb3, 198, 0);
    lv_obj_t *cb4 = make_action_btn(tab_pages[3], "Báo >60",     92, 34, 0x1E293B, on_cfg_speed_limit, NULL, &cfg_spd_lbl); lv_obj_set_pos(cb4, 2, 42);
    lv_obj_t *cb5 = make_action_btn(tab_pages[3], "LED: BẬT",    96, 34, 0x1E293B, on_cfg_led, NULL, &cfg_led_lbl); lv_obj_set_pos(cb5, 98, 42);
    lv_obj_t *cb6 = make_action_btn(tab_pages[3], "Xem LĐ",      92, 34, 0x0284C7, on_cfg_switch_region, NULL, &cfg_region_lbl); lv_obj_set_pos(cb6, 198, 42);

    lv_obj_t *sbox = lv_obj_create(tab_pages[3]);
    lv_obj_set_size(sbox, 288, 92); lv_obj_align(sbox, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_obj_set_style_bg_color(sbox, lv_color_hex(0x111C2D), 0); lv_obj_set_style_border_color(sbox, lv_color_hex(0x1E3A5F), 0);
    lv_obj_set_style_border_width(sbox, 1, 0); lv_obj_set_style_radius(sbox, 6, 0); lv_obj_set_style_pad_all(sbox, 6, 0);
    lv_obj_remove_flag(sbox, LV_OBJ_FLAG_SCROLLABLE);
    cfg_sys_lbl = lv_label_create(sbox); lv_obj_set_width(cfg_sys_lbl, 274);
    lv_obj_set_style_text_font(cfg_sys_lbl, &font_vn_12, 0); lv_obj_set_style_text_color(cfg_sys_lbl, lv_color_hex(0xCBD5E1), 0);
    lv_obj_add_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);

    // 13. Toast thông báo ngắn
    toast_box = lv_obj_create(scr);
    lv_obj_set_size(toast_box, LV_SIZE_CONTENT, 30);
    lv_obj_align(toast_box, LV_ALIGN_BOTTOM_MID, 0, -34);
    lv_obj_set_style_bg_color(toast_box, lv_color_hex(0x16A34A), 0);
    lv_obj_set_style_border_width(toast_box, 0, 0); lv_obj_set_style_radius(toast_box, 8, 0);
    lv_obj_set_style_pad_hor(toast_box, 12, 0); lv_obj_set_style_pad_ver(toast_box, 4, 0);
    lv_obj_remove_flag(toast_box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(toast_box, LV_OBJ_FLAG_CLICKABLE);
    toast_lbl = lv_label_create(toast_box);
    lv_obj_set_style_text_font(toast_lbl, &font_vn_12, 0);
    lv_obj_set_style_text_color(toast_lbl, lv_color_white(), 0);
    lv_obj_center(toast_lbl);
    lv_obj_add_flag(toast_box, LV_OBJ_FLAG_HIDDEN);

    lv_display_add_event_cb(disp, on_refr_start, LV_EVENT_REFR_START, NULL);
    lv_display_add_event_cb(disp, on_refr_ready, LV_EVENT_REFR_READY, NULL);
    lv_timer_create(on_follow_timer, 33, NULL);

    // Khởi động ngay trên bản đồ HD nhúng sẵn trong Flash (Buôn Ma Thuột / Nguyễn Tất Thành), hoặc Lâm Đồng 20km!
    double init_lat = BMT_CENTER_LAT, init_lon = BMT_CENTER_LON;
    if (!flash_pak_is_ready() && nvm_is_ready()) nvm_get_center(&init_lat, &init_lon, NULL);
    latlon_to_px(init_lat, init_lon, zoom, &cx, &cy);
    reload_all();
}

// ---------- Giao diện Ngày/Đêm ----------
static void theme_apply(void)
{
    const bool n = theme_night;
    lv_obj_set_style_bg_color(lv_screen_active(), lv_color_hex(n ? 0x10161D : 0xECE9E2), 0);
    for (int i = 0; i < theme_btn_n; i++) {
        if (theme_btns[i] == btn_dest_quick) {
            lv_obj_set_style_bg_color(theme_btns[i], lv_color_hex(n ? 0x15803D : 0x16A34A), 0);
            lv_obj_set_style_text_color(theme_btns[i], lv_color_white(), 0);
        } else {
            lv_obj_set_style_bg_color(theme_btns[i], n ? lv_color_hex(0x1E293B) : lv_color_hex(0x0284C7), 0);
            lv_obj_set_style_text_color(theme_btns[i], n ? lv_color_hex(0xE2E8F0) : lv_color_white(), 0);
        }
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
    theme_apply(); reload_all();
    lvgl_port_unlock();
    app_prefs_save_cfg();
}

// ---------- Khởi động an toàn ----------
void app_main(void)
{
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);
    app_prefs_load();
    hw_early_init();

    // 1. Màn hình ILI9341V ES3C28P + Splash trước khi bật đèn nền
    lv_display_t *disp = hw_display_init();
    lvgl_port_lock(0);
    splash_create(disp);
    lvgl_port_unlock();
    vTaskDelay(pdMS_TO_TICKS(60));
    hw_backlight_set(true);
    vTaskDelay(pdMS_TO_TICKS(40));

    // 2. Cảm ứng FT6336G & I2C0
    splash_step(disp, 25, "Khởi tạo cảm ứng FT6336G...");
    lvgl_port_lock(0);
    hw_i2c_touch_init();
    lvgl_port_unlock();

    // 3. Loa ES8311 & Radar chống trộm IO3 (tắt amp FM8002E trước, chỉ phát chime sau khi BLE/UI ổn định)
    splash_step(disp, 42, "Khởi tạo loa ES8311 & Radar chống trộm...");
    hw_audio_radar_init();

    // 4. Nạp cả 2 gói bản đồ nhúng trực tiếp trong Flash ESP32-S3 (Buôn Ma Thuột HD + Lâm Đồng 20km A*)
    splash_step(disp, 56, "Nạp bản đồ HD & Vector từ bộ nhớ ESP32...");
    bool fpk_ok = flash_pak_init();
    bool nvm_ok = nvm_init();

    // 5. Thẻ nhớ MicroSD + Cache 20 tile PSRAM + Tên đường & 514 nhãn POI
    splash_step(disp, 78, "Kiểm tra thẻ MicroSD & chuẩn bị bản đồ...");
    sd_ok = sd_try_mount();
    if (sd_ok) navmap_present();
    streets_init();
    cache_init();

    // 6. Logger CSV & Tự dò GPS 4 chân
    splash_step(disp, 92, "Bật tự dò GPS 4 chân an toàn...");
    log_init();
    gps_init();

    splash_step(disp, 100, (fpk_ok || nvm_ok) ? "Bản đồ Flash nội & Chỉ đường sẵn sàng!" : "Sẵn sàng mở bản đồ!");
    vTaskDelay(pdMS_TO_TICKS(450));

    // 7. Mở giao diện chính trước khi bật BLE
    lvgl_port_lock(0);
    if (splash_scr) { lv_obj_del(splash_scr); splash_scr = splash_bar = splash_status = NULL; }
    ui_create(disp);
    theme_apply();
    if (sd_ok) route_try_load_sd_csv();
    lv_refr_now(disp);
    lvgl_port_unlock();

    ble_nav_init();
    vTaskDelay(pdMS_TO_TICKS(60));
    hw_play_chime(CHIME_BOOT_OK);
    ESP_LOGI(TAG, "Novara Pro v3.1.1 OK - FPK=%d (%d tiles), NVM=%d (%d POI), Saved=%d, RAM=%u KB, PSRAM=%u KB",
             fpk_ok, flash_pak_total_tiles(), nvm_ok, nvm_place_count(), saved_count(),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}
