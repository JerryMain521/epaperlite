#ifndef EPD_SSD1619A_H
#define EPD_SSD1619A_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define EPD_WIDTH       400
#define EPD_HEIGHT      300
#define EPD_X_BYTES     (EPD_WIDTH / 8)
#define EPD_BUFSIZE     (EPD_X_BYTES * EPD_HEIGHT)

typedef enum {
    EPD_COLOR_WHITE = 0,
    EPD_COLOR_BLACK = 1,
    EPD_COLOR_RED   = 2
} epd_color_t;

typedef enum {
    EPD_DEEP_SLEEP_RETAIN_RAM = 0x01,
    EPD_DEEP_SLEEP_NO_RAM     = 0x03
} epd_deep_sleep_mode_t;

/**
 * @brief Initialize ESP32 GPIO, hardware SPI, and the SSD1619A controller.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when GPIO/SPI setup or
 *         command transfer fails.
 */
esp_err_t epd_init(void);

/**
 * @brief Fill the internal framebuffer with one e-paper color.
 *
 * @param color Color used to fill the whole framebuffer.
 */
void epd_clear(epd_color_t color);

/**
 * @brief Set one pixel in the internal framebuffer.
 *
 * @param x Pixel x coordinate, valid range is 0 to EPD_WIDTH - 1.
 * @param y Pixel y coordinate, valid range is 0 to EPD_HEIGHT - 1.
 * @param color Color written to the pixel.
 */
void epd_set_pixel(int x, int y, epd_color_t color);

/**
 * @brief Draw a horizontal line into the internal framebuffer.
 *
 * @param x Start x coordinate.
 * @param y Y coordinate.
 * @param w Line width in pixels.
 * @param color Line color.
 */
void epd_draw_hline(int x, int y, int w, epd_color_t color);

/**
 * @brief Draw a vertical line into the internal framebuffer.
 *
 * @param x X coordinate.
 * @param y Start y coordinate.
 * @param h Line height in pixels.
 * @param color Line color.
 */
void epd_draw_vline(int x, int y, int h, epd_color_t color);

/**
 * @brief Draw a line into the internal framebuffer.
 *
 * @param x0 Start x coordinate.
 * @param y0 Start y coordinate.
 * @param x1 End x coordinate.
 * @param y1 End y coordinate.
 * @param color Line color.
 */
void epd_draw_line(int x0, int y0, int x1, int y1, epd_color_t color);

/**
 * @brief Draw an unfilled rectangle into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Rectangle width in pixels.
 * @param h Rectangle height in pixels.
 * @param color Rectangle border color.
 */
void epd_draw_rect(int x, int y, int w, int h, epd_color_t color);

/**
 * @brief Draw a filled rectangle into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Rectangle width in pixels.
 * @param h Rectangle height in pixels.
 * @param color Fill color.
 */
void epd_fill_rect(int x, int y, int w, int h, epd_color_t color);

/**
 * @brief Draw an unfilled circle into the internal framebuffer.
 *
 * @param x0 Center x coordinate.
 * @param y0 Center y coordinate.
 * @param r Circle radius in pixels.
 * @param color Circle border color.
 */
void epd_draw_circle(int x0, int y0, int r, epd_color_t color);

/**
 * @brief Draw a filled circle into the internal framebuffer.
 *
 * @param x0 Center x coordinate.
 * @param y0 Center y coordinate.
 * @param r Circle radius in pixels.
 * @param color Fill color.
 */
void epd_fill_circle(int x0, int y0, int r, epd_color_t color);

/**
 * @brief Draw a 1-bit bitmap into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Bitmap width in pixels.
 * @param h Bitmap height in pixels.
 * @param bitmap Row-major, MSB-first bitmap data.
 * @param fg Color used for 1 bits.
 * @param transparent If true, 0 bits are skipped.
 * @param bg Color used for 0 bits when transparent is false.
 */
void epd_draw_bitmap_1bpp(
    int x,
    int y,
    int w,
    int h,
    const uint8_t *bitmap,
    epd_color_t fg,
    bool transparent,
    epd_color_t bg
);

/**
 * @brief Draw a two-plane tri-color bitmap into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Bitmap width in pixels.
 * @param h Bitmap height in pixels.
 * @param bw_plane Black/white plane, row-major and MSB-first.
 * @param red_plane Red plane, row-major and MSB-first.
 */
void epd_draw_bitmap_2plane(
    int x,
    int y,
    int w,
    int h,
    const uint8_t *bw_plane,
    const uint8_t *red_plane
);

/**
 * @brief Draw a two-plane bitmap scaled to fit inside a destination box.
 *
 * Aspect ratio is preserved. The scaled image is aligned to the top-left of
 * the destination box and rendered with nearest-neighbor sampling.
 *
 * @param x Left coordinate of the destination box.
 * @param y Top coordinate of the destination box.
 * @param max_w Maximum rendered width in pixels.
 * @param max_h Maximum rendered height in pixels.
 * @param src_w Source bitmap width in pixels.
 * @param src_h Source bitmap height in pixels.
 * @param bw_plane Source black/white plane, row-major and MSB-first.
 * @param red_plane Source red plane, row-major and MSB-first.
 */
void epd_draw_bitmap_2plane_fit(
    int x,
    int y,
    int max_w,
    int max_h,
    int src_w,
    int src_h,
    const uint8_t *bw_plane,
    const uint8_t *red_plane
);

/**
 * @brief Draw one 5x7 ASCII character into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param c Character to draw. Unsupported characters are rendered as space.
 * @param color Character color.
 * @param scale Pixel scale factor. Values below 1 are treated as 1.
 */
void epd_draw_char_5x7(int x, int y, char c, epd_color_t color, int scale);

/**
 * @brief Draw a 5x7 ASCII string into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param s Null-terminated string to draw.
 * @param color Text color.
 * @param scale Pixel scale factor. Values below 1 are treated as 1.
 */
void epd_draw_string_5x7(int x, int y, const char *s, epd_color_t color, int scale);

/**
 * @brief Draw UTF-8 text using the built-in SarasaMonoSC LVGL font data.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param s Null-terminated UTF-8 string.
 * @param color Text color.
 */
void epd_draw_text_utf8(int x, int y, const char *s, epd_color_t color);

/**
 * @brief Upload the internal framebuffer to SSD1619A RAM and refresh the panel.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when SPI transfer fails.
 */
esp_err_t epd_display_framebuffer(void);

/**
 * @brief Upload and refresh a clipped rectangle from the internal framebuffer.
 *
 * The SSD1619A RAM X window is byte-addressed, so x and w are expanded to
 * 8-pixel boundaries internally.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Area width in pixels.
 * @param h Area height in pixels.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when SPI transfer fails.
 */
esp_err_t epd_display_area(int x, int y, int w, int h);

/**
 * @brief Select the SSD1619A display update control byte used before activation.
 *
 * Common values from the datasheet include 0xC7/0xCF for full clock, analog,
 * display, analog off, clock off sequences, and 0xF7 as the tested module value.
 *
 * @param control2 Value written to command 0x22 before command 0x20.
 */
void epd_set_update_control(uint8_t control2);

/**
 * @brief Set the SSD1619A frame scan timing from a datasheet lookup table.
 *
 * @param hz Requested frame frequency from the supported table, 15 to 200 Hz.
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for unsupported frequencies,
 *         or an ESP-IDF SPI transfer error.
 */
esp_err_t epd_set_frame_rate(uint16_t hz);

/**
 * @brief Write a 70-byte custom waveform LUT to command 0x32.
 *
 * Custom LUTs are panel-specific. Use only with a known-good LUT for this panel.
 *
 * @param lut Pointer to the 70-byte LUT.
 * @param len Number of bytes, must be 70.
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for bad arguments, or an SPI error.
 */
esp_err_t epd_write_lut(const uint8_t *lut, uint32_t len);

/**
 * @brief Put the SSD1619A controller into deep sleep mode.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when SPI transfer fails.
 */
esp_err_t epd_deep_sleep(void);

/**
 * @brief Put the SSD1619A controller into the selected deep sleep mode.
 *
 * @param mode Deep sleep mode. Mode 1 retains RAM; mode 2 does not.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when SPI transfer fails.
 */
esp_err_t epd_deep_sleep_mode(epd_deep_sleep_mode_t mode);

#endif
