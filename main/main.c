#include "epd_image.h"
#include "epd_ssd1619a.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const uint8_t s_badge_1bpp_24x24[] = {
    0x01, 0xFF, 0x80,
    0x07, 0xFF, 0xE0,
    0x0F, 0x00, 0xF0,
    0x1C, 0x00, 0x38,
    0x38, 0x3C, 0x1C,
    0x70, 0x7E, 0x0E,
    0x60, 0xE7, 0x06,
    0xC1, 0xC3, 0x83,
    0xC3, 0x81, 0xC3,
    0xC7, 0x00, 0xE3,
    0xCE, 0x18, 0x73,
    0xDC, 0x3C, 0x3B,
    0xDC, 0x3C, 0x3B,
    0xCE, 0x18, 0x73,
    0xC7, 0x00, 0xE3,
    0xC3, 0x81, 0xC3,
    0xC1, 0xC3, 0x83,
    0x60, 0xE7, 0x06,
    0x70, 0x7E, 0x0E,
    0x38, 0x3C, 0x1C,
    0x1C, 0x00, 0x38,
    0x0F, 0x00, 0xF0,
    0x07, 0xFF, 0xE0,
    0x01, 0xFF, 0x80,
};

static const uint8_t s_tile_bw_16x16[] = {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xC0, 0x03, 0xC0, 0x03,
    0xC3, 0xC3, 0xC3, 0xC3,
    0xC0, 0x03, 0xC0, 0x03,
    0xC0, 0x03, 0xC0, 0x03,
    0xC3, 0xC3, 0xC3, 0xC3,
    0xC0, 0x03, 0xC0, 0x03,
    0xFF, 0xFF, 0xFF, 0xFF,
};

static const uint8_t s_tile_red_16x16[] = {
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x18, 0x18, 0x3C, 0x3C,
    0x7E, 0x7E, 0xFF, 0xFF,
    0xFF, 0xFF, 0x7E, 0x7E,
    0x3C, 0x3C, 0x18, 0x18,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
};

/**
 * @brief Draw a titled test section.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Section width.
 * @param h Section height.
 * @param title Section title.
 */
static void draw_section(int x, int y, int w, int h, const char *title)
{
    epd_draw_rect(x, y, w, h, EPD_COLOR_BLACK);
    epd_fill_rect(x + 1, y + 1, w - 2, 14, EPD_COLOR_BLACK);
    epd_draw_string_5x7(x + 5, y + 5, title, EPD_COLOR_WHITE, 1);
}

/**
 * @brief Draw a small pixel grid that tests single-pixel writes.
 *
 * @param x Left coordinate of the grid.
 * @param y Top coordinate of the grid.
 */
static void draw_pixel_grid(int x, int y)
{
    epd_draw_rect(x, y, 78, 42, EPD_COLOR_BLACK);

    for (int xx = 0; xx <= 72; xx += 8) {
        epd_draw_vline(x + 3 + xx, y + 3, 36, EPD_COLOR_BLACK);
    }

    for (int yy = 0; yy <= 32; yy += 8) {
        epd_draw_hline(x + 3, y + 3 + yy, 72, EPD_COLOR_BLACK);
    }

    for (int i = 0; i < 18; i++) {
        epd_set_pixel(x + 8 + i * 3, y + 8 + (i % 5) * 6, EPD_COLOR_RED);
    }
}

/**
 * @brief Draw a sectioned driver test page into the internal framebuffer.
 */
static void draw_driver_test_page(void)
{
    epd_clear(EPD_COLOR_WHITE);

    epd_draw_rect(0, 0, EPD_WIDTH, EPD_HEIGHT, EPD_COLOR_BLACK);
    epd_draw_rect(5, 5, EPD_WIDTH - 10, EPD_HEIGHT - 10, EPD_COLOR_RED);

    epd_fill_rect(12, 12, 376, 30, EPD_COLOR_BLACK);
    epd_draw_string_5x7(24, 20, "SSD1619A DRIVER TEST", EPD_COLOR_WHITE, 2);
    epd_draw_text_utf8(268, 18, "中文测试", EPD_COLOR_RED);

    draw_section(12, 52, 118, 72, "COLOR");
    epd_fill_rect(24, 75, 26, 26, EPD_COLOR_BLACK);
    epd_fill_rect(57, 75, 26, 26, EPD_COLOR_RED);
    epd_draw_rect(90, 75, 26, 26, EPD_COLOR_BLACK);
    epd_draw_string_5x7(25, 107, "B", EPD_COLOR_BLACK, 1);
    epd_draw_string_5x7(60, 107, "R", EPD_COLOR_RED, 1);
    epd_draw_string_5x7(93, 107, "W", EPD_COLOR_BLACK, 1);

    draw_section(141, 52, 118, 72, "GEOMETRY");
    epd_draw_line(153, 79, 245, 79, EPD_COLOR_BLACK);
    epd_draw_line(153, 88, 245, 112, EPD_COLOR_RED);
    epd_draw_rect(153, 97, 28, 18, EPD_COLOR_BLACK);
    epd_fill_rect(189, 97, 28, 18, EPD_COLOR_RED);
    epd_draw_circle(235, 106, 11, EPD_COLOR_BLACK);

    draw_section(270, 52, 118, 72, "TEXT");
    epd_draw_string_5x7(282, 75, "ASCII 5X7", EPD_COLOR_BLACK, 1);
    epd_draw_text_utf8(282, 94, "驱动文字", EPD_COLOR_BLACK);

    draw_section(12, 134, 118, 72, "PIXEL");
    draw_pixel_grid(31, 157);

    draw_section(141, 134, 118, 72, "BITMAP");
    epd_draw_bitmap_1bpp(
        154,
        160,
        24,
        24,
        s_badge_1bpp_24x24,
        EPD_COLOR_RED,
        true,
        EPD_COLOR_WHITE
    );
    epd_draw_bitmap_2plane(196, 164, 16, 16, s_tile_bw_16x16, s_tile_red_16x16);
    epd_draw_bitmap_2plane(220, 164, 16, 16, s_tile_bw_16x16, s_tile_red_16x16);

    draw_section(270, 134, 118, 72, "IMAGE FIT");
    epd_draw_bitmap_2plane_fit(
        290,
        155,
        76,
        44,
        EPD_IMAGE_WIDTH,
        EPD_IMAGE_HEIGHT,
        epd_image_bw,
        epd_image_red
    );
    epd_draw_rect(288, 153, 80, 48, EPD_COLOR_RED);

    draw_section(12, 216, 376, 66, "DRIVER API COVERAGE");
    epd_draw_text_utf8(24, 238, "中文测试 驱动 图片 文字", EPD_COLOR_BLACK);
    epd_draw_string_5x7(24, 263, "20MHZ SPI  AREA UPDATE  FRAME RATE  LUT  SLEEP", EPD_COLOR_RED, 1);
}

/**
 * @brief Application entry point that initializes the panel and displays a test page.
 */
void app_main(void)
{
    ESP_ERROR_CHECK(epd_init());
    ESP_ERROR_CHECK(epd_set_frame_rate(90));

    draw_driver_test_page();
    ESP_ERROR_CHECK(epd_display_framebuffer());

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
