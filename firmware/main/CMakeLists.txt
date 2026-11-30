idf_component_register(
    SRCS
        "main.c"
        "board_power.c"
        "st7789_dma.c"
        "cst816s_touch.c"
        "htpa32x32.c"
        "thermal_dsp.c"
        "hud_render.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_adc
        esp_lcd
        esp_timer
        nvs_flash
        app_update
)
