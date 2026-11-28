/*
 * Bộ đọc gói bản đồ ảnh HD NavESP (FPK1 -> NPK1 LZ4) nhúng trực tiếp trong Flash nội ESP32-S3 (phân vùng flashpak)
 * Dùng esp_partition_read() nên tốn 0 trang MMU và < 12 KB PSRAM cho bảng mục lục, giải nén < 2 ms/tile.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

bool flash_pak_init(void);
bool flash_pak_is_ready(void);
int flash_pak_count(void);
int flash_pak_total_tiles(void);

// Giải nén 1 tile 256x256 RGB565 (131072 B) vào dst (tmp cần >= 132096 B). Trả true nếu có tile trong Flash.
bool flash_pak_load_tile(int z, int tx, int ty, bool night, uint8_t *dst, uint8_t *tmp);
