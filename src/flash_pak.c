/*
 * Triển khai đọc gói bản đồ ảnh HD (FPK1 chứa các gói NPK1 LZ4) trực tiếp từ phân vùng Flash "flashpak"
 */
#include "flash_pak.h"

#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_log.h"
#include "lvgl.h"
#include "libs/lz4/lz4.h"

static const char *TAG = "flash_pak";

#define FPK_MAX_PACKS  32
#define FPK_TILE_BYTES (256 * 256 * 2)

typedef struct {
    int32_t set;
    int32_t x14, y14;
    uint32_t off, size;
    uint16_t n_tiles;
    uint8_t *idx;       // n_tiles * 12 bytes
} fpk_entry_t;

static const esp_partition_t *fpk_part;
static fpk_entry_t fpk_entries[FPK_MAX_PACKS];
static int fpk_n;
static int fpk_tiles_sum;
static bool fpk_ready;

static inline uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int32_t rd_i32(const uint8_t *p)
{
    return (int32_t)rd_u32(p);
}

bool flash_pak_init(void)
{
    fpk_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x41, "flashpak");
    if (!fpk_part) {
        ESP_LOGW(TAG, "Khong tim thay phan vung flashpak");
        return false;
    }

    uint8_t hdr[12];
    if (esp_partition_read(fpk_part, 0, hdr, sizeof(hdr)) != ESP_OK || memcmp(hdr, "FPK1", 4) != 0) {
        ESP_LOGW(TAG, "Phan vung flashpak chua co du lieu FPK1 hop le");
        return false;
    }

    uint32_t cnt = rd_u32(hdr + 4);
    if (cnt == 0 || cnt > FPK_MAX_PACKS) return false;

    uint8_t raw_ent[FPK_MAX_PACKS * 20];
    if (esp_partition_read(fpk_part, 12, raw_ent, cnt * 20) != ESP_OK) return false;

    fpk_n = 0;
    fpk_tiles_sum = 0;
    for (uint32_t i = 0; i < cnt; i++) {
        const uint8_t *e = raw_ent + i * 20;
        fpk_entry_t ent = {
            .set = rd_i32(e),
            .x14 = rd_i32(e + 4),
            .y14 = rd_i32(e + 8),
            .off = rd_u32(e + 12),
            .size = rd_u32(e + 16),
            .n_tiles = 0,
            .idx = NULL,
        };
        if (ent.off + ent.size > fpk_part->size || ent.size < 16) continue;

        uint8_t npk[16];
        if (esp_partition_read(fpk_part, ent.off, npk, sizeof(npk)) != ESP_OK || memcmp(npk, "NPK1", 4) != 0) continue;
        uint16_t nt = (uint16_t)(npk[4] | (npk[5] << 8));
        if (nt == 0 || 16u + (uint32_t)nt * 12u > ent.size) continue;

        ent.idx = heap_caps_malloc((size_t)nt * 12u, MALLOC_CAP_SPIRAM);
        if (!ent.idx) continue;
        if (esp_partition_read(fpk_part, ent.off + 16u, ent.idx, (size_t)nt * 12u) != ESP_OK) {
            heap_caps_free(ent.idx);
            continue;
        }
        ent.n_tiles = nt;
        fpk_entries[fpk_n++] = ent;
        fpk_tiles_sum += nt;
    }

    fpk_ready = (fpk_n > 0);
    if (fpk_ready) {
        ESP_LOGI(TAG, "Nap ban do HD Flash OK: %d goi NPK1 (%d tile z14-z17)", fpk_n, fpk_tiles_sum);
    }
    return fpk_ready;
}

bool flash_pak_is_ready(void) { return fpk_ready; }
int flash_pak_count(void) { return fpk_n; }
int flash_pak_total_tiles(void) { return fpk_tiles_sum; }

static void apply_night_filter(uint16_t *px_buf)
{
    for (int i = 0; i < 256 * 256; i++) {
        uint16_t p = px_buf[i];
        int r = (p >> 11) & 31;
        int g = (p >> 5) & 63;
        int b = p & 31;
        // Nền đất sáng (#ECE9E2 -> R~29, G~58, B~28) chuyển mượt sang xanh đen đêm #10161D (0x10A3)
        if (r >= 26 && r <= 30 && g >= 53 && g <= 60 && b >= 25 && b <= 29) {
            px_buf[i] = 0x10A3;
        } else if (r >= 30 && g >= 60 && b >= 30) {
            // Đường phố màu trắng -> xám xanh nổi rõ trên nền đêm
            px_buf[i] = 0x52EC;
        } else if (r > b + 6 && g >= 28) {
            // Quốc lộ / tỉnh lộ vàng cam -> giữ nổi bật tông hổ phách dịu mắt
            int nr = (r * 26) / 31;
            int ng = (g * 44) / 63;
            int nb = b / 3;
            px_buf[i] = (uint16_t)((nr << 11) | (ng << 5) | nb);
        } else {
            // Công viên, sông hồ, tòa nhà, viền đường -> hạ độ sáng mượt cho nền đêm
            int nr = 2 + (r * 13) / 31;
            int ng = 4 + (g * 26) / 63;
            int nb = 5 + (b * 15) / 31;
            px_buf[i] = (uint16_t)((nr << 11) | (ng << 5) | nb);
        }
    }
}

bool flash_pak_load_tile(int z, int tx, int ty, bool night, uint8_t *dst, uint8_t *tmp)
{
    if (!fpk_ready || !fpk_part || z < 14 || z > 17) return false;

    int sh = z - 14;
    int x14 = tx >> sh, y14 = ty >> sh;
    int rx = tx - (x14 << sh), ry = ty - (y14 << sh);

    const fpk_entry_t *found = NULL;
    bool exact_night = false;
    if (night) {
        for (int i = 0; i < fpk_n; i++) {
            if (fpk_entries[i].set == 1 && fpk_entries[i].x14 == x14 && fpk_entries[i].y14 == y14) {
                found = &fpk_entries[i];
                exact_night = true;
                break;
            }
        }
    }
    if (!found) {
        for (int i = 0; i < fpk_n; i++) {
            if (fpk_entries[i].set == 0 && fpk_entries[i].x14 == x14 && fpk_entries[i].y14 == y14) {
                found = &fpk_entries[i];
                break;
            }
        }
    }
    if (!found) return false;

    uint32_t tile_off = 0;
    bool hit = false;
    for (int i = 0; i < found->n_tiles; i++) {
        const uint8_t *e = found->idx + i * 12;
        if (e[0] == z && e[1] == rx && e[2] == ry) {
            tile_off = rd_u32(e + 4);
            hit = true;
            break;
        }
    }
    if (!hit || tile_off + 24u > found->size) return false;

    uint8_t meta[24];
    if (esp_partition_read(fpk_part, found->off + tile_off, meta, sizeof(meta)) != ESP_OK) return false;
    if (meta[0] != LV_IMAGE_HEADER_MAGIC || meta[1] != LV_COLOR_FORMAT_RGB565) return false;

    uint32_t algo = rd_u32(meta + 12);
    uint32_t clen = rd_u32(meta + 16);
    uint32_t ulen = rd_u32(meta + 20);
    if (algo != 2 || clen == 0 || clen > FPK_TILE_BYTES + 1024u || ulen != FPK_TILE_BYTES) return false;
    if (tile_off + 24u + clen > found->size) return false;

    if (esp_partition_read(fpk_part, found->off + tile_off + 24u, tmp, clen) != ESP_OK) return false;
    if (LZ4_decompress_safe((const char *)tmp, (char *)dst, (int)clen, FPK_TILE_BYTES) != FPK_TILE_BYTES) return false;

    if (night && !exact_night) {
        apply_night_filter((uint16_t *)dst);
    }
    return true;
}
