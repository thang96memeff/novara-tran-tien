/*
 * Triển khai bản đồ Vector Offline NVM1 (Zero-Copy Flash MMAP + Spatial Grid 32x32 + A* Turn-by-Turn)
 */
#include "offline_nvm.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "offline_nvm";

#define NVM_PI           3.14159265358979323846
#define NVM_METERS_DEG   (6371000.0 * NVM_PI / 180.0)
#define NVM_GRID_N       32
#define NVM_GRID_CELLS   (NVM_GRID_N * NVM_GRID_N)
#define NVM_NONE         0xFFFFFFFFu

// Khớp enum K_* trong main.c
enum {
    RK_STRAIGHT = 0, RK_SLIGHT_RIGHT = 1, RK_RIGHT = 2, RK_SHARP_RIGHT = 3,
    RK_UTURN = 4, RK_SHARP_LEFT = 5, RK_LEFT = 6, RK_SLIGHT_LEFT = 7,
    RK_ROUNDABOUT = 8, RK_ARRIVE = 9, RK_DEPART = 10
};

typedef struct {
    char magic[4];
    uint32_t version;
    int32_t lat_e7, lon_e7;
    uint32_t radius, segments, places, nodes, arcs, names, turns;
} __attribute__((packed)) nvm_header_t;

static esp_partition_mmap_handle_t mmap_handle;
static bool nvm_ready;
static double center_lat, center_lon, lon_scale;
static uint32_t radius_m;

static const nvm_seg_t *segs;
static const nvm_place_t *places;
static const nvm_node_t *nodes;
static const nvm_arc_t *arcs;
static const nvm_street_t *names;
static const nvm_turn_t *turns;
static uint32_t n_segs, n_places, n_nodes, n_arcs, n_names, n_turns;

// Spatial Grid Index 32x32 trong PSRAM giúp vẽ 1 tile 256x256 chỉ mất 2-5 ms
static uint32_t grid_offs[NVM_GRID_CELLS + 1];
static uint32_t *grid_idx;
static float grid_cell_m;

static inline void project_ll(double lat, double lon, float *ox, float *oy)
{
    *ox = (float)((lon - center_lon) * lon_scale);
    *oy = (float)((lat - center_lat) * NVM_METERS_DEG);
}

static inline void unproject_xy(float x, float y, double *lat, double *lon)
{
    *lat = center_lat + (double)y / NVM_METERS_DEG;
    *lon = center_lon + (double)x / lon_scale;
}

static inline int grid_clamp(int v)
{
    return v < 0 ? 0 : (v >= NVM_GRID_N ? NVM_GRID_N - 1 : v);
}

static inline int coord_to_cell(float m)
{
    return grid_clamp((int)((m + (float)radius_m) / grid_cell_m));
}

static bool build_spatial_grid(void)
{
    grid_cell_m = (2.0f * (float)radius_m) / (float)NVM_GRID_N;
    uint32_t *counts = heap_caps_calloc(NVM_GRID_CELLS, sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    if (!counts) return false;

    uint32_t total_refs = 0;
    for (uint32_t i = 0; i < n_segs; i++) {
        const nvm_seg_t *s = &segs[i];
        int x0 = coord_to_cell(s->ax < s->bx ? s->ax : s->bx);
        int x1 = coord_to_cell(s->ax > s->bx ? s->ax : s->bx);
        int y0 = coord_to_cell(s->ay < s->by ? s->ay : s->by);
        int y1 = coord_to_cell(s->ay > s->by ? s->ay : s->by);
        for (int gy = y0; gy <= y1; gy++) {
            for (int gx = x0; gx <= x1; gx++) {
                counts[gy * NVM_GRID_N + gx]++;
                total_refs++;
            }
        }
    }

    grid_offs[0] = 0;
    for (int c = 0; c < NVM_GRID_CELLS; c++) {
        grid_offs[c + 1] = grid_offs[c] + counts[c];
        counts[c] = grid_offs[c];
    }

    grid_idx = heap_caps_malloc(total_refs * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    if (!grid_idx) {
        heap_caps_free(counts);
        return false;
    }

    for (uint32_t i = 0; i < n_segs; i++) {
        const nvm_seg_t *s = &segs[i];
        int x0 = coord_to_cell(s->ax < s->bx ? s->ax : s->bx);
        int x1 = coord_to_cell(s->ax > s->bx ? s->ax : s->bx);
        int y0 = coord_to_cell(s->ay < s->by ? s->ay : s->by);
        int y1 = coord_to_cell(s->ay > s->by ? s->ay : s->by);
        for (int gy = y0; gy <= y1; gy++) {
            for (int gx = x0; gx <= x1; gx++) {
                grid_idx[counts[gy * NVM_GRID_N + gx]++] = i;
            }
        }
    }

    heap_caps_free(counts);
    ESP_LOGI(TAG, "Spatial Grid 32x32 OK: %lu refs (%lu KB PSRAM)",
             (unsigned long)total_refs, (unsigned long)(total_refs * 4 / 1024));
    return true;
}

bool nvm_init(void)
{
    const esp_partition_t *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "mapdata");
    if (!part) {
        ESP_LOGW(TAG, "Khong tim thay phan vung mapdata");
        return false;
    }
    const void *ptr = NULL;
    esp_err_t err = esp_partition_mmap(part, 0, part->size, ESP_PARTITION_MMAP_DATA, &ptr, &mmap_handle);
    if (err != ESP_OK || !ptr) {
        ESP_LOGE(TAG, "mmap mapdata that bai: %s", esp_err_to_name(err));
        return false;
    }
    const uint8_t *base = (const uint8_t *)ptr;
    nvm_header_t h;
    memcpy(&h, base, sizeof(h));
    if (memcmp(h.magic, "NVM1", 4) != 0 || h.version != 1 ||
        h.radius == 0 || h.radius > 30000 || h.segments == 0 || h.segments > 250000 ||
        h.nodes < 2 || h.nodes > 150000 || h.arcs == 0 || h.arcs > 300000 || h.names == 0) {
        ESP_LOGW(TAG, "Phan vung mapdata chua co du lieu NVM1 hop le");
        return false;
    }
    size_t off_segs   = sizeof(nvm_header_t);
    size_t off_places = off_segs + (size_t)h.segments * sizeof(nvm_seg_t);
    size_t off_nodes  = off_places + (size_t)h.places * sizeof(nvm_place_t);
    size_t off_arcs   = off_nodes + (size_t)h.nodes * sizeof(nvm_node_t);
    size_t off_names  = off_arcs + (size_t)h.arcs * sizeof(nvm_arc_t);
    size_t off_turns  = off_names + (size_t)h.names * sizeof(nvm_street_t);
    size_t total_sz   = off_turns + (size_t)h.turns * sizeof(nvm_turn_t);
    if (total_sz > part->size) {
        ESP_LOGE(TAG, "Du lieu NVM1 vuot kich thuoc phan vung");
        return false;
    }

    segs     = (const nvm_seg_t *)(base + off_segs);
    places   = (const nvm_place_t *)(base + off_places);
    nodes    = (const nvm_node_t *)(base + off_nodes);
    arcs     = (const nvm_arc_t *)(base + off_arcs);
    names    = (const nvm_street_t *)(base + off_names);
    turns    = (const nvm_turn_t *)(base + off_turns);
    n_segs   = h.segments;
    n_places = h.places;
    n_nodes  = h.nodes;
    n_arcs   = h.arcs;
    n_names  = h.names;
    n_turns  = h.turns;

    center_lat = h.lat_e7 * 1e-7;
    center_lon = h.lon_e7 * 1e-7;
    lon_scale  = NVM_METERS_DEG * cos(center_lat * NVM_PI / 180.0);
    radius_m   = h.radius;

    int64_t t0 = esp_timer_get_time();
    if (!build_spatial_grid()) return false;
    nvm_ready = true;
    ESP_LOGI(TAG, "Nap NVM1 Flash ZERO-COPY OK (%lld ms): tam %.5f,%.5f R=%lum, %lu doan, %lu POI, %lu nut",
             (esp_timer_get_time() - t0) / 1000, center_lat, center_lon,
             (unsigned long)radius_m, (unsigned long)n_segs, (unsigned long)n_places, (unsigned long)n_nodes);
    return true;
}

bool nvm_is_ready(void) { return nvm_ready; }
int nvm_place_count(void) { return (int)n_places; }
int nvm_segment_count(void) { return (int)n_segs; }

void nvm_get_center(double *lat, double *lon, int *rad)
{
    if (lat) *lat = center_lat;
    if (lon) *lon = center_lon;
    if (rad) *rad = (int)radius_m;
}

bool nvm_contains_latlon(double lat, double lon)
{
    if (!nvm_ready) return false;
    float x, y;
    project_ll(lat, lon, &x, &y);
    return (x * x + y * y) <= (float)radius_m * (float)radius_m;
}

const char *nvm_category_name(int cat)
{
    static const char *CATS[] = {
        "Khu dân cư", "Xăng dầu", "Y tế", "Ăn uống", "Du lịch", "Trường học", "Khác", "Tất cả"
    };
    return (cat >= 0 && cat <= 7) ? CATS[cat] : "Tất cả";
}

bool nvm_get_place(int idx, double *lat, double *lon, uint8_t *type, const char **name)
{
    if (!nvm_ready || idx < 0 || (uint32_t)idx >= n_places) return false;
    const nvm_place_t *p = &places[idx];
    double la, lo;
    unproject_xy((float)p->x, (float)p->y, &la, &lo);
    if (lat) *lat = la;
    if (lon) *lon = lo;
    if (type) *type = p->type;
    if (name) *name = p->name;
    return true;
}

typedef struct { uint16_t id; float d2; } place_sort_t;
static int place_cmp(const void *a, const void *b)
{
    float da = ((const place_sort_t *)a)->d2, db = ((const place_sort_t *)b)->d2;
    return (da < db) ? -1 : (da > db ? 1 : 0);
}

int nvm_query_places(double ref_lat, double ref_lon, int cat, uint16_t *out_ids, int max_out)
{
    if (!nvm_ready || !out_ids || max_out <= 0 || n_places == 0) return 0;
    float rx, ry;
    project_ll(ref_lat, ref_lon, &rx, &ry);
    place_sort_t *arr = heap_caps_malloc(n_places * sizeof(place_sort_t), MALLOC_CAP_SPIRAM);
    if (!arr) return 0;
    int cnt = 0;
    for (uint32_t i = 0; i < n_places; i++) {
        if (cat >= 0 && cat < 7 && places[i].type != cat) continue;
        float dx = (float)places[i].x - rx, dy = (float)places[i].y - ry;
        arr[cnt++] = (place_sort_t){ (uint16_t)i, dx * dx + dy * dy };
    }
    qsort(arr, cnt, sizeof(place_sort_t), place_cmp);
    int out_n = cnt < max_out ? cnt : max_out;
    for (int i = 0; i < out_n; i++) out_ids[i] = arr[i].id;
    heap_caps_free(arr);
    return out_n;
}

// ---------- Vẽ đoạn thẳng nhanh có cắt vùng & độ dày trên tile 256x256 RGB565 ----------
static inline void tile_disc(uint16_t *dst, int cx, int cy, int r, uint16_t col)
{
    if (r <= 0) {
        if ((unsigned)cx < 256u && (unsigned)cy < 256u) dst[cy * 256 + cx] = col;
        return;
    }
    if (r == 1) {
        int y0 = cy > 0 ? cy - 1 : 0, y1 = cy < 255 ? cy + 1 : 255;
        int x0 = cx > 0 ? cx - 1 : 0, x1 = cx < 255 ? cx + 1 : 255;
        for (int y = y0; y <= y1; y++) {
            uint16_t *row = dst + y * 256;
            for (int x = x0; x <= x1; x++) row[x] = col;
        }
        return;
    }
    int r2 = r * r;
    int y0 = cy - r < 0 ? 0 : cy - r;
    int y1 = cy + r > 255 ? 255 : cy + r;
    for (int y = y0; y <= y1; y++) {
        int dy = y - cy;
        int half = r;
        while (half > 0 && half * half + dy * dy > r2) half--;
        int x0 = cx - half < 0 ? 0 : cx - half;
        int x1 = cx + half > 255 ? 255 : cx + half;
        uint16_t *row = dst + y * 256;
        for (int x = x0; x <= x1; x++) row[x] = col;
    }
}

// Cắt đoạn thẳng Liang-Barsky vào hình vuông [-8 .. 264] rồi vẽ Bresenham nhanh
static void tile_draw_seg(uint16_t *dst, float x0, float y0, float x1, float y1, int rad, uint16_t col)
{
    const float lo = -8.0f, hi = 264.0f;
    float dx = x1 - x0, dy = y1 - y0;
    float t0 = 0.0f, t1 = 1.0f;
    float p[4] = { -dx, dx, -dy, dy };
    float q[4] = { x0 - lo, hi - x0, y0 - lo, hi - y0 };
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0.0f) {
            if (q[i] < 0.0f) return;
        } else {
            float t = q[i] / p[i];
            if (p[i] < 0.0f) { if (t > t0) t0 = t; }
            else { if (t < t1) t1 = t; }
            if (t0 > t1) return;
        }
    }
    int ix0 = (int)lroundf(x0 + dx * t0), iy0 = (int)lroundf(y0 + dy * t0);
    int ix1 = (int)lroundf(x0 + dx * t1), iy1 = (int)lroundf(y0 + dy * t1);

    int adx = abs(ix1 - ix0), ady = abs(iy1 - iy0);
    int sx = ix0 < ix1 ? 1 : -1, sy = iy0 < iy1 ? 1 : -1;
    int err = adx - ady;
    while (1) {
        tile_disc(dst, ix0, iy0, rad, col);
        if (ix0 == ix1 && iy0 == iy1) break;
        int e2 = err * 2;
        if (e2 > -ady) { err -= ady; ix0 += sx; }
        if (e2 < adx)  { err += adx; iy0 += sy; }
    }
}

static void tile_to_latlon_bounds(int z, int tx, int ty, double *lat_n, double *lat_s, double *lon_w, double *lon_e)
{
    double n = (double)(1 << z);
    *lon_w = (double)tx / n * 360.0 - 180.0;
    *lon_e = (double)(tx + 1) / n * 360.0 - 180.0;
    double mn = NVM_PI * (1.0 - 2.0 * (double)ty / n);
    double ms = NVM_PI * (1.0 - 2.0 * (double)(ty + 1) / n);
    *lat_n = atan(sinh(mn)) * 180.0 / NVM_PI;
    *lat_s = atan(sinh(ms)) * 180.0 / NVM_PI;
}

bool nvm_render_tile(int z, int tx, int ty, bool night, uint16_t *dst)
{
    if (!nvm_ready || !grid_idx) return false;

    double lat_n, lat_s, lon_w, lon_e;
    tile_to_latlon_bounds(z, tx, ty, &lat_n, &lat_s, &lon_w, &lon_e);

    float wx0, wy_s, wx1, wy_n;
    project_ll(lat_s, lon_w, &wx0, &wy_s);
    project_ll(lat_n, lon_e, &wx1, &wy_n);

    // Mở rộng lề kiểm tra 10 px để nét đường nối liền mượt giữa các ô tile
    float tile_w_m = wx1 - wx0;
    float tile_h_m = wy_n - wy_s;
    if (tile_w_m <= 1.0f || tile_h_m <= 1.0f) return false;
    float pad_x = tile_w_m * (10.0f / 256.0f);
    float pad_y = tile_h_m * (10.0f / 256.0f);

    float r = (float)radius_m;
    if (wx1 + pad_x < -r || wx0 - pad_x > r || wy_n + pad_y < -r || wy_s - pad_y > r) return false;

    // Bảng màu Ngày (tương phản rõ ngoài nắng) & Đêm (xanh đen dịu mắt kiểu Google Maps Night)
    // style: 0=nước, 1=xanh, 2=mòn, 3=hẻm, 4=phố, 5=nhánh, 6=tỉnh lộ, 7=quốc lộ, 8=đường sắt
    static const uint16_t DAY_COL[9] = {
        0x763E, 0xCF39, 0xC618, 0xD699, 0xFFFF, 0xFFDA, 0xFECE, 0xFDA5, 0x9CF3
    };
    static const uint16_t DAY_EDGE[9] = {
        0x763E, 0xCF39, 0xC618, 0xAD55, 0xBDD7, 0xD5CE, 0xCB63, 0xB2A1, 0x6B4D
    };
    static const uint16_t NIGHT_COL[9] = {
        0x1A50, 0x1A05, 0x2948, 0x39E9, 0x52AA, 0x6B6D, 0xAD94, 0xF542, 0x632C
    };
    static const uint16_t NIGHT_EDGE[9] = {
        0x1A50, 0x1A05, 0x18E4, 0x2125, 0x2966, 0x31A8, 0x422B, 0x8241, 0x3186
    };

    const uint16_t *cols  = night ? NIGHT_COL : DAY_COL;
    const uint16_t *edges = night ? NIGHT_EDGE : DAY_EDGE;
    const uint16_t bg     = night ? 0x10A3 : 0xEF5C;   // khớp 100% màu nền gói tỉnh esp32_nav

    for (int i = 0; i < 256 * 256; i++) dst[i] = bg;

    const float sx = 256.0f / tile_w_m;
    const float sy = 256.0f / tile_h_m;
    const int min_road_style = (z <= 14) ? 4 : (z == 15 ? 3 : 2);
    const int z_add = (z >= 17) ? 1 : 0;

    int gx0 = coord_to_cell(wx0 - pad_x);
    int gx1 = coord_to_cell(wx1 + pad_x);
    int gy0 = coord_to_cell(wy_s - pad_y);
    int gy1 = coord_to_cell(wy_n + pad_y);

    // 4 lớp vẽ từ nền lên quốc lộ giúp giao lộ sạch đẹp như Google Maps
    // pass 0: nước/xanh/đường sắt (0,1,8); pass 1: đường nhỏ (2,3); pass 2: viền đường chính (4..7); pass 3: lõi đường chính (4..7)
    for (int pass = 0; pass < 4; pass++) {
        for (int gy = gy0; gy <= gy1; gy++) {
            for (int gx = gx0; gx <= gx1; gx++) {
                uint32_t a = grid_offs[gy * NVM_GRID_N + gx];
                uint32_t b = grid_offs[gy * NVM_GRID_N + gx + 1];
                for (uint32_t k = a; k < b; k++) {
                    const nvm_seg_t *s = &segs[grid_idx[k]];
                    uint8_t st = s->style;
                    if (st > 8) continue;

                    if (pass == 0) {
                        if (st != 0 && st != 1 && st != 8) continue;
                        if (z <= 14 && st == 1) continue;
                    } else if (pass == 1) {
                        if (st != 2 && st != 3) continue;
                        if (st < min_road_style) continue;
                    } else {
                        if (st < 4 || st > 7) continue;
                    }

                    // Kiểm tra giao bounding box tile
                    float smin_x = s->ax < s->bx ? s->ax : s->bx;
                    float smax_x = s->ax > s->bx ? s->ax : s->bx;
                    float smin_y = s->ay < s->by ? s->ay : s->by;
                    float smax_y = s->ay > s->by ? s->ay : s->by;
                    if (smax_x < wx0 - pad_x || smin_x > wx1 + pad_x ||
                        smax_y < wy_s - pad_y || smin_y > wy_n + pad_y) continue;

                    float px0 = ((float)s->ax - wx0) * sx;
                    float py0 = (wy_n - (float)s->ay) * sy;
                    float px1 = ((float)s->bx - wx0) * sx;
                    float py1 = (wy_n - (float)s->by) * sy;

                    if (pass == 0) {
                        int rad = (st == 0) ? (1 + z_add) : 1;
                        tile_draw_seg(dst, px0, py0, px1, py1, rad, cols[st]);
                    } else if (pass == 1) {
                        int rad = (st == 3 && z >= 16) ? 1 : 0;
                        tile_draw_seg(dst, px0, py0, px1, py1, rad, cols[st]);
                    } else if (pass == 2) {
                        int rad = (st == 7) ? (3 + z_add) : (st == 6) ? (2 + z_add) : (st == 5) ? (2 + z_add) : (1 + z_add);
                        tile_draw_seg(dst, px0, py0, px1, py1, rad, edges[st]);
                    } else {
                        int rad = (st == 7) ? (2 + z_add) : (st == 6) ? (1 + z_add) : (st == 5) ? (1 + z_add) : z_add;
                        tile_draw_seg(dst, px0, py0, px1, py1, rad, cols[st]);
                    }
                }
            }
        }
    }

    // Vẽ chấm địa điểm POI nổi bật trên tile
    if (z >= 15) {
        for (uint32_t i = 0; i < n_places; i++) {
            const nvm_place_t *p = &places[i];
            if (p->type != 0 && z < 16) continue;
            if ((float)p->x < wx0 || (float)p->x > wx1 || (float)p->y < wy_s || (float)p->y > wy_n) continue;
            int px = (int)lroundf(((float)p->x - wx0) * sx);
            int py = (int)lroundf((wy_n - (float)p->y) * sy);
            uint16_t pcol = (p->type == 1) ? 0xF800 : (p->type == 2) ? 0x07E0 :
                            (p->type == 3) ? 0xFD20 : (p->type == 0) ? 0x05FF : 0xFFE0;
            tile_disc(dst, px, py, 3, night ? 0x0000 : 0xFFFF);
            tile_disc(dst, px, py, 2, pcol);
        }
    }
    return true;
}

// ---------- Tra cứu tên đường gần nhất từ đồ thị .nvm ----------
static inline uint32_t node_edge_begin(uint32_t u) { return nodes[u].first_edge; }
static inline uint32_t node_edge_end(uint32_t u)   { return (u + 1 < n_nodes) ? nodes[u + 1].first_edge : n_arcs; }

const char *nvm_nearest_street(double lat, double lon)
{
    if (!nvm_ready) return NULL;
    float px, py;
    project_ll(lat, lon, &px, &py);
    if (px * px + py * py > (float)radius_m * (float)radius_m) return NULL;
    float best_d2 = 45.0f * 45.0f;
    const char *best_name = NULL;
    for (uint32_t i = 0; i < n_nodes; i++) {
        float dx = (float)nodes[i].x - px, dy = (float)nodes[i].y - py;
        float d2 = dx * dx + dy * dy;
        if (d2 >= best_d2) continue;
        uint32_t b = node_edge_begin(i), e = node_edge_end(i);
        for (uint32_t k = b; k < e; k++) {
            uint16_t sid = arcs[k].street;
            if (sid < n_names && names[sid].name[0]) {
                best_d2 = d2;
                best_name = names[sid].name;
                break;
            }
        }
    }
    return best_name;
}

// ---------- Bộ tìm đường A* xe máy (Binary Min-Heap trong PSRAM, tự sinh bước rẽ Turn-by-Turn) ----------
static uint32_t find_nearest_node(float px, float py, float max_m, bool need_outgoing)
{
    uint32_t best = NVM_NONE;
    float best_d2 = max_m * max_m;
    for (uint32_t i = 0; i < n_nodes; i++) {
        if (need_outgoing && node_edge_begin(i) == node_edge_end(i)) continue;
        float dx = (float)nodes[i].x - px, dy = (float)nodes[i].y - py;
        float d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best_d2 = d2; best = i; }
    }
    return best;
}

static inline uint32_t astar_h(uint32_t u, float gx, float gy)
{
    float dx = (float)nodes[u].x - gx, dy = (float)nodes[u].y - gy;
    return (uint32_t)(sqrtf(dx * dx + dy * dy) * (36.0f / 70.0f));
}

static uint32_t find_edge_source(uint32_t edge)
{
    uint32_t lo = 0, hi = n_nodes;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        if (nodes[mid].first_edge <= edge) lo = mid + 1;
        else hi = mid;
    }
    return (lo > 0) ? (lo - 1) : 0;
}

static uint8_t classify_turn(float ax, float ay, float px, float py, float bx, float by, bool junction)
{
    float dx = px - ax, dy = py - ay;
    float ox = bx - px, oy = by - py;
    if (dx * dx + dy * dy < 9.0f || ox * ox + oy * oy < 9.0f) return RK_STRAIGHT;
    // Tọa độ phẳng NVM: x = Đông (+), y = Bắc (+) -> cross > 0 là rẽ TRÁI, cross < 0 là rẽ PHẢI
    float ang = atan2f(dx * oy - dy * ox, dx * ox + dy * oy) * 180.0f / (float)NVM_PI;
    float mag = fabsf(ang);
    if (mag >= 155.0f) return RK_UTURN;
    if (!junction && mag < 42.0f) return RK_STRAIGHT;
    if (mag >= 115.0f) return ang > 0 ? RK_SHARP_LEFT : RK_SHARP_RIGHT;
    if (mag >= 45.0f)  return ang > 0 ? RK_LEFT : RK_RIGHT;
    if (mag >= 25.0f)  return ang > 0 ? RK_SLIGHT_LEFT : RK_SLIGHT_RIGHT;
    return RK_STRAIGHT;
}

bool nvm_find_route(double from_lat, double from_lon, double to_lat, double to_lon,
                    const char *dest_name, nvm_route_result_t *out, char *err_buf, size_t err_sz)
{
    memset(out, 0, sizeof(*out));
    if (!nvm_ready) {
        if (err_buf) snprintf(err_buf, err_sz, "Chưa có dữ liệu bản đồ offline");
        return false;
    }
    float fx, fy, tx, ty;
    project_ll(from_lat, from_lon, &fx, &fy);
    project_ll(to_lat, to_lon, &tx, &ty);
    float r2 = (float)radius_m * (float)radius_m;
    if (fx * fx + fy * fy > r2 || tx * tx + ty * ty > r2) {
        if (err_buf) snprintf(err_buf, err_sz, "Vị trí nằm ngoài vùng bản đồ 20 km");
        return false;
    }

    uint32_t start = find_nearest_node(fx, fy, 400.0f, true);
    uint32_t goal  = find_nearest_node(tx, ty, 500.0f, false);
    if (start == NVM_NONE || goal == NVM_NONE) {
        if (err_buf) snprintf(err_buf, err_sz, "Không thấy đường xe máy gần điểm chọn");
        return false;
    }
    if (start == goal) {
        if (err_buf) snprintf(err_buf, err_sz, "Bạn đang ở ngay điểm đến");
        return false;
    }

    int64_t t0 = esp_timer_get_time();
    uint32_t *costs  = heap_caps_malloc(n_nodes * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    uint32_t *rank   = heap_caps_malloc(n_nodes * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    uint32_t *parent = heap_caps_malloc(n_nodes * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    uint32_t *heap   = heap_caps_malloc(n_nodes * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    uint32_t *pos    = heap_caps_malloc(n_nodes * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    if (!costs || !rank || !parent || !heap || !pos) {
        heap_caps_free(costs); heap_caps_free(rank); heap_caps_free(parent);
        heap_caps_free(heap); heap_caps_free(pos);
        if (err_buf) snprintf(err_buf, err_sz, "Không đủ PSRAM tính tuyến");
        return false;
    }
    memset(costs, 0xFF, n_nodes * sizeof(uint32_t));
    memset(parent, 0xFF, n_nodes * sizeof(uint32_t));
    memset(pos, 0xFF, n_nodes * sizeof(uint32_t));

    float gx = (float)nodes[goal].x, gy = (float)nodes[goal].y;
    uint32_t hsz = 0;

    #define HEAP_SWAP(i, j) do { \
        uint32_t _tmp = heap[i]; heap[i] = heap[j]; heap[j] = _tmp; \
        pos[heap[i]] = (i); pos[heap[j]] = (j); \
    } while (0)

    costs[start] = 0;
    rank[start] = astar_h(start, gx, gy);
    heap[hsz] = start; pos[start] = hsz; hsz++;

    bool reached = false;
    uint32_t iters = 0;
    while (hsz > 0) {
        uint32_t u = heap[0];
        hsz--;
        if (hsz > 0) {
            heap[0] = heap[hsz];
            pos[heap[0]] = 0;
        }
        pos[u] = NVM_NONE;
        uint32_t i = 0;
        while (1) {
            uint32_t c = 2 * i + 1;
            if (c >= hsz) break;
            if (c + 1 < hsz && rank[heap[c + 1]] < rank[heap[c]]) c++;
            if (rank[heap[i]] <= rank[heap[c]]) break;
            HEAP_SWAP(i, c);
            i = c;
        }

        if ((++iters & 2047u) == 0) vTaskDelay(1);
        if (u == goal) { reached = true; break; }

        uint32_t eb = node_edge_begin(u), ee = node_edge_end(u);
        uint32_t cu = costs[u];
        for (uint32_t e = eb; e < ee; e++) {
            uint32_t v = arcs[e].destination;
            uint32_t nc = cu + arcs[e].cost;
            if (nc >= costs[v]) continue;
            costs[v] = nc;
            rank[v] = nc + astar_h(v, gx, gy);
            parent[v] = e;
            if (pos[v] == NVM_NONE) {
                pos[v] = hsz;
                heap[hsz++] = v;
            }
            uint32_t cur = pos[v];
            while (cur > 0) {
                uint32_t par = (cur - 1) / 2;
                if (rank[heap[par]] <= rank[heap[cur]]) break;
                HEAP_SWAP(par, cur);
                cur = par;
            }
        }
    }
    #undef HEAP_SWAP

    uint32_t *edges = NULL;
    int n_edges = 0;
    if (reached) {
        // Đếm độ dài đường đi
        uint32_t cur = goal;
        while (cur != start && n_edges < 12000) {
            uint32_t e = parent[cur];
            if (e == NVM_NONE) { reached = false; break; }
            n_edges++;
            cur = find_edge_source(e);
        }
        if (reached && n_edges > 0) {
            edges = heap_caps_malloc(n_edges * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
            if (!edges) reached = false;
            else {
                cur = goal;
                for (int k = n_edges - 1; k >= 0; k--) {
                    uint32_t e = parent[cur];
                    edges[k] = e;
                    cur = find_edge_source(e);
                }
            }
        }
    }

    heap_caps_free(costs);
    heap_caps_free(rank);
    heap_caps_free(parent);
    heap_caps_free(heap);
    heap_caps_free(pos);

    if (!reached || !edges || n_edges == 0) {
        heap_caps_free(edges);
        if (err_buf) snprintf(err_buf, err_sz, "Không tìm được tuyến đường kết nối");
        return false;
    }

    // Dựng mảng tọa độ pts[] và sinh các bước rẽ Turn-by-Turn sạch (lọc rẽ giả sát nhau < 25m)
    int np = n_edges + 1;
    nvm_route_pt_t *pts = heap_caps_malloc(np * sizeof(nvm_route_pt_t), MALLOC_CAP_SPIRAM);
    nvm_route_step_t *steps = heap_caps_calloc(256, sizeof(nvm_route_step_t), MALLOC_CAP_SPIRAM);
    if (!pts || !steps) {
        heap_caps_free(edges); heap_caps_free(pts); heap_caps_free(steps);
        if (err_buf) snprintf(err_buf, err_sz, "Không đủ PSRAM tạo tuyến");
        return false;
    }

    double la, lo;
    unproject_xy((float)nodes[start].x, (float)nodes[start].y, &la, &lo);
    pts[0] = (nvm_route_pt_t){ (float)la, (float)lo };

    float total_m = 0.0f;
    float last_step_m = -100.0f;
    int ns = 0;

    // Bước xuất phát
    steps[ns].idx = 0;
    steps[ns].kind = RK_DEPART;
    uint16_t s0 = arcs[edges[0]].street;
    if (s0 < n_names && names[s0].name[0]) strncpy(steps[ns].name, names[s0].name, sizeof(steps[ns].name) - 1);
    ns++;

    float prev_x = (float)nodes[start].x, prev_y = (float)nodes[start].y;
    for (int i = 0; i < n_edges; i++) {
        const nvm_arc_t *a = &arcs[edges[i]];
        float ax = (float)nodes[a->destination].x, ay = (float)nodes[a->destination].y;
        total_m += hypotf(ax - prev_x, ay - prev_y);
        unproject_xy(ax, ay, &la, &lo);
        pts[i + 1] = (nvm_route_pt_t){ (float)la, (float)lo };

        if (i + 1 < n_edges && ns < 254) {
            const nvm_arc_t *nxt = &arcs[edges[i + 1]];
            float bx = (float)nodes[nxt->destination].x, by = (float)nodes[nxt->destination].y;
            uint32_t deg = node_edge_end(a->destination) - node_edge_begin(a->destination);
            bool junc = (deg >= 3) || (nxt->street != a->street);
            uint8_t kind = classify_turn(prev_x, prev_y, ax, ay, bx, by, junc);
            if (kind != RK_STRAIGHT && (total_m - last_step_m >= 25.0f)) {
                steps[ns].idx = i + 1;
                steps[ns].kind = kind;
                const char *sn = (nxt->street < n_names && names[nxt->street].name[0])
                                     ? names[nxt->street].name : "đường phía trước";
                strncpy(steps[ns].name, sn, sizeof(steps[ns].name) - 1);
                last_step_m = total_m;
                ns++;
            }
        }
        prev_x = ax; prev_y = ay;
    }

    // Bước đến nơi
    steps[ns].idx = np - 1;
    steps[ns].kind = RK_ARRIVE;
    strncpy(steps[ns].name, (dest_name && dest_name[0]) ? dest_name : "Điểm đến", sizeof(steps[ns].name) - 1);
    ns++;

    heap_caps_free(edges);
    out->pts = pts;
    out->n_pts = np;
    out->steps = steps;
    out->n_steps = ns;
    out->total_m = total_m;
    ESP_LOGI(TAG, "A* tim duong OK (%lld ms, %lu iters): %d diem, %d buoc re, %.0f m",
             (esp_timer_get_time() - t0) / 1000, (unsigned long)iters, np, ns, total_m);
    return true;
}

void nvm_free_route(nvm_route_result_t *res)
{
    if (!res) return;
    heap_caps_free(res->pts);
    heap_caps_free(res->steps);
    memset(res, 0, sizeof(*res));
}

bool nvm_pick_demo_dest(double from_lat, double from_lon, double *to_lat, double *to_lon, const char **dest_name)
{
    if (!nvm_ready || n_places == 0) return false;
    float fx, fy;
    project_ll(from_lat, from_lon, &fx, &fy);
    int best = -1;
    float best_err = 1e9f;
    // Tìm địa điểm POI cách vị trí hiện tại khoảng ~2.5 km để chạy thử SIM thật sinh động
    for (uint32_t i = 0; i < n_places; i++) {
        float d = hypotf((float)places[i].x - fx, (float)places[i].y - fy);
        if (d < 800.0f || d > 7000.0f) continue;
        float err = fabsf(d - 2500.0f);
        if (err < best_err) { best_err = err; best = (int)i; }
    }
    if (best < 0) return false;
    return nvm_get_place(best, to_lat, to_lon, NULL, dest_name);
}
