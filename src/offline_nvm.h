/*
 * Bản đồ Vector Offline NVM1 + Spatial Grid Renderer + Bộ tìm đường A* xe máy (Zero-Copy Flash MMAP)
 * Đọc trực tiếp phân vùng Flash "mapdata" (hoặc thẻ SD /sdcard/navora/*.nvm) mà không tốn PSRAM chứa 4.5 MB dữ liệu gốc.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    int16_t ax, ay, bx, by;
    uint8_t style, reserved;
} __attribute__((packed)) nvm_seg_t;

typedef struct {
    int16_t x, y;
    uint8_t type, reserved[3];
    char name[68];
} __attribute__((packed)) nvm_place_t;

typedef struct {
    int16_t x, y;
    uint32_t first_edge;
} __attribute__((packed)) nvm_node_t;

typedef struct {
    uint32_t destination;
    uint16_t cost, street;
} __attribute__((packed)) nvm_arc_t;

typedef struct {
    char name[68];
} __attribute__((packed)) nvm_street_t;

typedef struct {
    uint32_t incoming, outgoing;
} __attribute__((packed)) nvm_turn_t;

// Kết quả tìm đường A* trả về cho hệ thống chỉ đường Turn-by-Turn
typedef struct {
    float lat, lon;
} nvm_route_pt_t;

typedef struct {
    int idx;            // chỉ số điểm rẽ trong mảng pts[]
    uint8_t kind;       // khớp enum K_STRAIGHT..K_DEPART trong main.c
    uint8_t exit;
    char name[96];
} nvm_route_step_t;

typedef struct {
    nvm_route_pt_t *pts;
    int n_pts;
    nvm_route_step_t *steps;
    int n_steps;
    float total_m;
} nvm_route_result_t;

// Khởi tạo từ phân vùng Flash "mapdata" (zero-copy mmap + xây Spatial Grid 32x32 trong PSRAM)
bool nvm_init(void);
bool nvm_is_ready(void);
void nvm_get_center(double *lat, double *lon, int *radius_m);
bool nvm_contains_latlon(double lat, double lon);
int nvm_place_count(void);
int nvm_segment_count(void);

// Đọc thông tin địa điểm POI theo chỉ số
const char *nvm_category_name(int cat);
bool nvm_get_place(int idx, double *lat, double *lon, uint8_t *type, const char **name);

// Lọc và sắp xếp địa điểm POI gần nhất quanh (ref_lat, ref_lon) (cat=7 -> Tất cả)
int nvm_query_places(double ref_lat, double ref_lon, int cat, uint16_t *out_ids, int max_out);

// Vẽ 1 ô bản đồ vector 256x256 RGB565 tại tile Mercator (z, tx, ty); trả false nếu ngoài vùng .nvm
bool nvm_render_tile(int z, int tx, int ty, bool night, uint16_t *dst);

// Tìm tên đường gần nhất trong phạm vi 35 m (trả NULL nếu không có)
const char *nvm_nearest_street(double lat, double lon);

// Tìm đường A* xe máy giữa 2 tọa độ -> sinh danh sách điểm tuyến & các bước rẽ Turn-by-Turn
bool nvm_find_route(double from_lat, double from_lon, double to_lat, double to_lon,
                    const char *dest_name, nvm_route_result_t *out, char *err_buf, size_t err_sz);
void nvm_free_route(nvm_route_result_t *res);

// Chọn 1 tuyến demo thật (~2-3 km) ngay quanh vị trí trong vùng .nvm để chạy thử SIM
bool nvm_pick_demo_dest(double from_lat, double from_lon, double *to_lat, double *to_lon, const char **dest_name);
