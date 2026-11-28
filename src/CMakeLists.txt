idf_component_register(
    SRCS "main.c" "es3c28p_hw.c" "offline_nvm.c" "flash_pak.c" "ble_nav.c" "font_vn_16.c" "font_vn_14.c" "font_vn_12.c"
    INCLUDE_DIRS "."
    EMBED_FILES "streets.bin" "route.bin"
    REQUIRES
        bt
        driver
        esp_adc
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_i2s
        esp_driver_rmt
        esp_driver_sdmmc
        esp_driver_spi
        esp_driver_uart
        esp_lcd
        esp_partition
        esp_timer
        fatfs
        nvs_flash
        sdmmc
        espressif__esp_lcd_ili9341
        espressif__esp_lvgl_port
        lvgl__lvgl
)
