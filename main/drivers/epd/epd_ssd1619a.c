/*
 * SSD1619A 4.2" 400x300 B/W/R e-paper driver for ESP-IDF.
 *
 * Hardware SPI wiring:
 *   ESP32 GPIO18 -> EPD SCL / SCK / CLK
 *   ESP32 GPIO23 -> EPD SDA / DIN / MOSI
 *   ESP32 GPIO16 -> EPD RES# / RST
 *   ESP32 GPIO17 -> EPD D/C#
 *   ESP32 GPIO5  -> EPD CS#
 *   ESP32 GPIO19 -> EPD BUSY
 *
 * Required panel straps:
 *   BS1  -> GND   for 4-wire SPI
 *   M/S# -> 3.3V  for single-chip master mode
 */

#include "epd_ssd1619a.h"

#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sarasa_subset.h"

#define EPD_BUSY_LEVEL     1
#define EPD_PIN_CS         5
#define EPD_PIN_DC         17
#define EPD_PIN_RST        16
#define EPD_PIN_BUSY       19
#define EPD_PIN_SCK        18
#define EPD_PIN_MOSI       23
#define EPD_SPI_HOST       SPI3_HOST
#define EPD_SPI_CLOCK_HZ   (20 * 1000 * 1000)
#define EPD_UPDATE_CTRL2   0xF7
#define EPD_LUT_SIZE       70

static const char *TAG = "epd_ssd1619a";

static spi_device_handle_t s_epd_spi;
static bool s_bus_initialized;
static uint8_t s_update_ctrl2 = EPD_UPDATE_CTRL2;

static uint8_t s_fb_bw[EPD_BUFSIZE];
static uint8_t s_fb_red[EPD_BUFSIZE];

typedef struct {
    uint16_t hz;
    uint8_t dummy_line;
    uint8_t gate_width;
} epd_frame_rate_setting_t;

static const epd_frame_rate_setting_t s_frame_rate_table[] = {
    {15, 0x79, 0x0E},
    {20, 0x10, 0x0E},
    {25, 0x26, 0x0D},
    {30, 0x4E, 0x0C},
    {35, 0x18, 0x0C},
    {40, 0x43, 0x0B},
    {45, 0x1A, 0x0B},
    {50, 0x2C, 0x0A},
    {55, 0x0D, 0x0A},
    {60, 0x21, 0x09},
    {65, 0x07, 0x09},
    {70, 0x28, 0x08},
    {75, 0x11, 0x08},
    {80, 0x2F, 0x07},
    {85, 0x1A, 0x07},
    {90, 0x08, 0x07},
    {95, 0x32, 0x06},
    {100, 0x21, 0x06},
    {105, 0x11, 0x06},
    {110, 0x03, 0x06},
    {115, 0x22, 0x05},
    {120, 0x14, 0x05},
    {125, 0x07, 0x05},
    {135, 0x24, 0x04},
    {140, 0x18, 0x04},
    {145, 0x0D, 0x04},
    {150, 0x03, 0x04},
    {155, 0x27, 0x03},
    {160, 0x1C, 0x03},
    {165, 0x12, 0x03},
    {170, 0x09, 0x03},
    {175, 0x00, 0x03},
    {180, 0x2F, 0x02},
    {185, 0x25, 0x02},
    {190, 0x1C, 0x02},
    {195, 0x14, 0x02},
    {200, 0x0C, 0x02},
};

/**
 * @brief Delay for the requested number of milliseconds using FreeRTOS ticks.
 *
 * @param ms Delay time in milliseconds.
 */
static void delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/**
 * @brief Set one GPIO output level.
 *
 * @param pin GPIO number.
 * @param level Output level, where 0 is low and non-zero is high.
 */
static void gpio_write_i(int pin, int level)
{
    gpio_set_level((gpio_num_t)pin, level ? 1 : 0);
}

/**
 * @brief Read one GPIO input level.
 *
 * @param pin GPIO number.
 *
 * @return GPIO input level.
 */
static int gpio_read_i(int pin)
{
    return gpio_get_level((gpio_num_t)pin);
}

/**
 * @brief Configure non-SPI control GPIO pins used by the e-paper panel.
 *
 * @return ESP_OK on success, or an ESP-IDF GPIO configuration error.
 */
static esp_err_t epd_gpio_init(void)
{
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << EPD_PIN_DC) | (1ULL << EPD_PIN_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&out_conf);
    if (err != ESP_OK) {
        return err;
    }

    gpio_config_t busy_conf = {
        .pin_bit_mask = (1ULL << EPD_PIN_BUSY),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    err = gpio_config(&busy_conf);
    if (err != ESP_OK) {
        return err;
    }

    gpio_write_i(EPD_PIN_DC, 0);
    gpio_write_i(EPD_PIN_RST, 1);

    return ESP_OK;
}

/**
 * @brief Initialize the ESP32 hardware SPI bus and attach the e-paper device.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI setup error.
 */
static esp_err_t epd_spi_init(void)
{
    if (s_epd_spi != NULL) {
        return ESP_OK;
    }

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = EPD_PIN_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = EPD_PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = EPD_BUFSIZE,
    };

    if (!s_bus_initialized) {
        esp_err_t err = spi_bus_initialize(EPD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
        if (err != ESP_OK) {
            return err;
        }
        s_bus_initialized = true;
    }

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = EPD_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = EPD_PIN_CS,
        .queue_size = 1,
        .flags = SPI_DEVICE_NO_DUMMY,
    };

    esp_err_t err = spi_bus_add_device(EPD_SPI_HOST, &dev_cfg, &s_epd_spi);
    if (err != ESP_OK) {
        spi_bus_free(EPD_SPI_HOST);
        s_bus_initialized = false;
    }

    return err;
}

/**
 * @brief Transfer one byte through the hardware SPI device.
 *
 * @param data Byte to transmit.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_spi_write_byte(uint8_t data)
{
    spi_transaction_t trans = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 8,
        .tx_data = {data},
    };

    return spi_device_polling_transmit(s_epd_spi, &trans);
}

/**
 * @brief Transfer a buffer through the hardware SPI device.
 *
 * @param data Pointer to bytes to transmit.
 * @param len Number of bytes to transmit.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_spi_write_buf(const uint8_t *data, uint32_t len)
{
    if (data == NULL || len == 0) {
        return ESP_OK;
    }

    spi_transaction_t trans = {
        .length = len * 8,
        .tx_buffer = data,
    };

    return spi_device_polling_transmit(s_epd_spi, &trans);
}

/**
 * @brief Send one SSD1619A command byte.
 *
 * @param cmd Command byte.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_send_cmd(uint8_t cmd)
{
    gpio_write_i(EPD_PIN_DC, 0);
    return epd_spi_write_byte(cmd);
}

/**
 * @brief Send one SSD1619A data byte.
 *
 * @param data Data byte.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_send_data(uint8_t data)
{
    gpio_write_i(EPD_PIN_DC, 1);
    return epd_spi_write_byte(data);
}

/**
 * @brief Send a data buffer to the SSD1619A controller.
 *
 * @param buf Pointer to data bytes.
 * @param len Number of bytes to send.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_send_data_buf(const uint8_t *buf, uint32_t len)
{
    gpio_write_i(EPD_PIN_DC, 1);
    return epd_spi_write_buf(buf, len);
}

/**
 * @brief Wait until the SSD1619A BUSY pin becomes inactive or a timeout occurs.
 *
 * @param timeout_ms Maximum time to wait in milliseconds.
 */
static void epd_wait_busy(uint32_t timeout_ms)
{
    uint32_t elapsed = 0;

    ESP_LOGI(TAG, "BUSY wait start: BUSY=%d", gpio_read_i(EPD_PIN_BUSY));

    while (gpio_read_i(EPD_PIN_BUSY) == EPD_BUSY_LEVEL) {
        delay_ms(10);
        elapsed += 10;

        if ((elapsed % 1000) == 0) {
            ESP_LOGI(TAG, "BUSY=%d elapsed=%lu ms",
                     gpio_read_i(EPD_PIN_BUSY),
                     (unsigned long)elapsed);
        }

        if (elapsed >= timeout_ms) {
            ESP_LOGW(TAG, "BUSY timeout, continue");
            break;
        }
    }

    ESP_LOGI(TAG, "BUSY wait end: BUSY=%d, elapsed=%lu ms",
             gpio_read_i(EPD_PIN_BUSY),
             (unsigned long)elapsed);
}

/**
 * @brief Reset the SSD1619A controller using the hardware reset pin.
 */
static void epd_reset(void)
{
    ESP_LOGI(TAG, "HW reset");

    gpio_write_i(EPD_PIN_RST, 1);
    delay_ms(200);

    gpio_write_i(EPD_PIN_RST, 0);
    delay_ms(200);

    gpio_write_i(EPD_PIN_RST, 1);
    delay_ms(200);

    ESP_LOGI(TAG, "After reset BUSY=%d", gpio_read_i(EPD_PIN_BUSY));
}

/**
 * @brief Send a command followed by one data byte.
 *
 * @param cmd SSD1619A command byte.
 * @param data First data byte for the command.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_cmd_data1(uint8_t cmd, uint8_t data)
{
    esp_err_t err = epd_send_cmd(cmd);
    if (err != ESP_OK) {
        return err;
    }

    return epd_send_data(data);
}

/**
 * @brief Configure SSD1619A RAM addressing to cover the whole display.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_set_ram_area_full(void)
{
    esp_err_t err = epd_cmd_data1(0x11, 0x03);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x44);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x00);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x31);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x45);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x00);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x00);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x2B);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x01);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_cmd_data1(0x4E, 0x00);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x4F);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x00);
    if (err != ESP_OK) {
        return err;
    }

    return epd_send_data(0x00);
}

/**
 * @brief Configure SSD1619A RAM addressing for a rectangular byte-aligned area.
 *
 * @param x_start_byte Start X byte address.
 * @param x_end_byte End X byte address.
 * @param y_start Start Y pixel address.
 * @param y_end End Y pixel address.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_set_ram_area(
    uint8_t x_start_byte,
    uint8_t x_end_byte,
    uint16_t y_start,
    uint16_t y_end
) {
    esp_err_t err = epd_cmd_data1(0x11, 0x03);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x44);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(x_start_byte);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(x_end_byte);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x45);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data((uint8_t)(y_start & 0xFF));
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data((uint8_t)((y_start >> 8) & 0x01));
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data((uint8_t)(y_end & 0xFF));
    if (err != ESP_OK) {
        return err;
    }

    return epd_send_data((uint8_t)((y_end >> 8) & 0x01));
}

/**
 * @brief Move the RAM address counter to a byte-aligned x address and y address.
 *
 * @param x_byte X byte address.
 * @param y Y pixel address.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_set_ram_counter(uint8_t x_byte, uint16_t y)
{
    esp_err_t err = epd_cmd_data1(0x4E, x_byte);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x4F);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data((uint8_t)(y & 0xFF));
    if (err != ESP_OK) {
        return err;
    }

    return epd_send_data((uint8_t)((y >> 8) & 0x01));
}

/**
 * @brief Move the SSD1619A RAM write cursor to the top-left pixel.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_set_ram_counter_zero(void)
{
    return epd_set_ram_counter(0x00, 0x0000);
}

/**
 * @brief Run the SSD1619A controller initialization sequence.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_init_ssd1619a(void)
{
    ESP_LOGI(TAG, "SSD1619A init");

    epd_reset();

    esp_err_t err = epd_send_cmd(0x12);
    if (err != ESP_OK) {
        return err;
    }
    epd_wait_busy(5000);

    err = epd_cmd_data1(0x74, 0x54);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_cmd_data1(0x7E, 0x3B);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x01);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x2B);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x01);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x00);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x0F);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x00);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data(0x00);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_cmd_data1(0x21, 0x00);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_cmd_data1(0x3A, 0x1A);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_cmd_data1(0x3B, 0x08);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_cmd_data1(0x3C, 0x33);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_set_ram_area_full();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "SSD1619A init done");
    }

    return err;
}

/**
 * @brief Upload both internal framebuffer planes to SSD1619A RAM.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_write_fb_to_ram(void)
{
    esp_err_t err = epd_set_ram_counter_zero();
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "Write B/W framebuffer");
    err = epd_send_cmd(0x24);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_send_data_buf(s_fb_bw, EPD_BUFSIZE);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_set_ram_counter_zero();
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "Write RED framebuffer");
    err = epd_send_cmd(0x26);
    if (err != ESP_OK) {
        return err;
    }

    return epd_send_data_buf(s_fb_red, EPD_BUFSIZE);
}

/**
 * @brief Upload one rectangular area from both framebuffer planes to SSD1619A RAM.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Area width in pixels.
 * @param h Area height in pixels.
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for empty clipped area, or SPI error.
 */
static esp_err_t epd_write_area_to_ram(int x, int y, int w, int h)
{
    if (w <= 0 || h <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    int x0 = x < 0 ? 0 : x;
    int y0 = y < 0 ? 0 : y;
    int x1 = (x + w - 1) >= EPD_WIDTH ? (EPD_WIDTH - 1) : (x + w - 1);
    int y1 = (y + h - 1) >= EPD_HEIGHT ? (EPD_HEIGHT - 1) : (y + h - 1);

    if (x0 > x1 || y0 > y1) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t x_start_byte = (uint8_t)(x0 >> 3);
    uint8_t x_end_byte = (uint8_t)(x1 >> 3);
    uint32_t window_bytes = (uint32_t)x_end_byte - x_start_byte + 1;

    esp_err_t err = epd_set_ram_area(x_start_byte, x_end_byte, (uint16_t)y0, (uint16_t)y1);
    if (err != ESP_OK) {
        return err;
    }
    err = epd_set_ram_counter(x_start_byte, (uint16_t)y0);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x24);
    if (err != ESP_OK) {
        return err;
    }
    for (int row = y0; row <= y1; row++) {
        const uint8_t *src = &s_fb_bw[(row * EPD_X_BYTES) + x_start_byte];
        err = epd_send_data_buf(src, window_bytes);
        if (err != ESP_OK) {
            return err;
        }
    }

    err = epd_set_ram_counter(x_start_byte, (uint16_t)y0);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x26);
    if (err != ESP_OK) {
        return err;
    }
    for (int row = y0; row <= y1; row++) {
        const uint8_t *src = &s_fb_red[(row * EPD_X_BYTES) + x_start_byte];
        err = epd_send_data_buf(src, window_bytes);
        if (err != ESP_OK) {
            return err;
        }
    }

    return epd_set_ram_area_full();
}

/**
 * @brief Trigger a full display refresh using the configured waveform command.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
static esp_err_t epd_update_display(void)
{
    ESP_LOGI(TAG, "Display update: 0x22 0x%02X, 0x20", s_update_ctrl2);

    esp_err_t err = epd_cmd_data1(0x22, s_update_ctrl2);
    if (err != ESP_OK) {
        return err;
    }

    err = epd_send_cmd(0x20);
    if (err != ESP_OK) {
        return err;
    }

    epd_wait_busy(60000);
    return ESP_OK;
}

/**
 * @brief Convert an x/y pixel coordinate into an internal framebuffer byte index.
 *
 * @param x Pixel x coordinate.
 * @param y Pixel y coordinate.
 *
 * @return Byte index in one framebuffer plane.
 */
static inline uint32_t fb_index(int x, int y)
{
    return ((uint32_t)y * EPD_X_BYTES) + ((uint32_t)x >> 3);
}

/**
 * @brief Convert an x pixel coordinate into its MSB-first bit mask.
 *
 * @param x Pixel x coordinate.
 *
 * @return Bit mask for the pixel inside its framebuffer byte.
 */
static inline uint8_t fb_mask(int x)
{
    return (uint8_t)(0x80 >> (x & 7));
}

/**
 * @brief Look up a 5x7 font column table for one supported character.
 *
 * @param c Character to find.
 *
 * @return Pointer to five font columns, or the space glyph when unsupported.
 */
static const uint8_t *font5x7_get(char c);

typedef struct {
    char c;
    uint8_t col[5];
} font5x7_char_t;

static const font5x7_char_t s_font5x7[] = {
    {'0', {0x3E, 0x51, 0x49, 0x45, 0x3E}},
    {'1', {0x00, 0x42, 0x7F, 0x40, 0x00}},
    {'2', {0x42, 0x61, 0x51, 0x49, 0x46}},
    {'3', {0x21, 0x41, 0x45, 0x4B, 0x31}},
    {'4', {0x18, 0x14, 0x12, 0x7F, 0x10}},
    {'5', {0x27, 0x45, 0x45, 0x45, 0x39}},
    {'6', {0x3C, 0x4A, 0x49, 0x49, 0x30}},
    {'7', {0x01, 0x71, 0x09, 0x05, 0x03}},
    {'8', {0x36, 0x49, 0x49, 0x49, 0x36}},
    {'9', {0x06, 0x49, 0x49, 0x29, 0x1E}},
    {'A', {0x7E, 0x11, 0x11, 0x11, 0x7E}},
    {'B', {0x7F, 0x49, 0x49, 0x49, 0x36}},
    {'C', {0x3E, 0x41, 0x41, 0x41, 0x22}},
    {'D', {0x7F, 0x41, 0x41, 0x22, 0x1C}},
    {'E', {0x7F, 0x49, 0x49, 0x49, 0x41}},
    {'F', {0x7F, 0x09, 0x09, 0x09, 0x01}},
    {'G', {0x3E, 0x41, 0x49, 0x49, 0x7A}},
    {'H', {0x7F, 0x08, 0x08, 0x08, 0x7F}},
    {'I', {0x00, 0x41, 0x7F, 0x41, 0x00}},
    {'J', {0x20, 0x40, 0x41, 0x3F, 0x01}},
    {'K', {0x7F, 0x08, 0x14, 0x22, 0x41}},
    {'L', {0x7F, 0x40, 0x40, 0x40, 0x40}},
    {'M', {0x7F, 0x02, 0x0C, 0x02, 0x7F}},
    {'N', {0x7F, 0x04, 0x08, 0x10, 0x7F}},
    {'O', {0x3E, 0x41, 0x41, 0x41, 0x3E}},
    {'P', {0x7F, 0x09, 0x09, 0x09, 0x06}},
    {'Q', {0x3E, 0x41, 0x51, 0x21, 0x5E}},
    {'R', {0x7F, 0x09, 0x19, 0x29, 0x46}},
    {'S', {0x46, 0x49, 0x49, 0x49, 0x31}},
    {'T', {0x01, 0x01, 0x7F, 0x01, 0x01}},
    {'U', {0x3F, 0x40, 0x40, 0x40, 0x3F}},
    {'V', {0x1F, 0x20, 0x40, 0x20, 0x1F}},
    {'W', {0x7F, 0x20, 0x18, 0x20, 0x7F}},
    {'X', {0x63, 0x14, 0x08, 0x14, 0x63}},
    {'Y', {0x07, 0x08, 0x70, 0x08, 0x07}},
    {'Z', {0x61, 0x51, 0x49, 0x45, 0x43}},
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00}},
    {'-', {0x08, 0x08, 0x08, 0x08, 0x08}},
    {'.', {0x00, 0x60, 0x60, 0x00, 0x00}},
    {':', {0x00, 0x36, 0x36, 0x00, 0x00}},
};

/**
 * @brief Look up a 5x7 font column table for one supported character.
 *
 * @param c Character to find.
 *
 * @return Pointer to five font columns, or the space glyph when unsupported.
 */
static const uint8_t *font5x7_get(char c)
{
    for (uint32_t i = 0; i < sizeof(s_font5x7) / sizeof(s_font5x7[0]); i++) {
        if (s_font5x7[i].c == c) {
            return s_font5x7[i].col;
        }
    }

    return font5x7_get(' ');
}

/**
 * @brief Draw one 5x7 ASCII character into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param c Character to draw.
 * @param color Character color.
 * @param scale Pixel scale factor.
 */
void epd_draw_char_5x7(int x, int y, char c, epd_color_t color, int scale)
{
    const uint8_t *cols = font5x7_get(c);

    if (scale < 1) {
        scale = 1;
    }

    for (int col = 0; col < 5; col++) {
        uint8_t line = cols[col];

        for (int row = 0; row < 7; row++) {
            if ((line & (1 << row)) == 0) {
                continue;
            }

            if (scale == 1) {
                epd_set_pixel(x + col, y + row, color);
            } else {
                epd_fill_rect(
                    x + col * scale,
                    y + row * scale,
                    scale,
                    scale,
                    color
                );
            }
        }
    }
}

/**
 * @brief Draw a 5x7 ASCII string into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param s Null-terminated string to draw.
 * @param color Text color.
 * @param scale Pixel scale factor.
 */
void epd_draw_string_5x7(int x, int y, const char *s, epd_color_t color, int scale)
{
    if (s == NULL) {
        return;
    }

    if (scale < 1) {
        scale = 1;
    }

    int cursor_x = x;

    while (*s) {
        epd_draw_char_5x7(cursor_x, y, *s, color, scale);
        cursor_x += 6 * scale;
        s++;
    }
}

/**
 * @brief Initialize ESP32 GPIO, hardware SPI, and the SSD1619A controller.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when initialization fails.
 */
esp_err_t epd_init(void)
{
    esp_err_t err = epd_gpio_init();
    if (err != ESP_OK) {
        return err;
    }

    err = epd_spi_init();
    if (err != ESP_OK) {
        return err;
    }

    return epd_init_ssd1619a();
}

/**
 * @brief Fill the internal framebuffer with one e-paper color.
 *
 * @param color Color used to fill the whole framebuffer.
 */
void epd_clear(epd_color_t color)
{
    if (color == EPD_COLOR_WHITE) {
        memset(s_fb_bw, 0xFF, sizeof(s_fb_bw));
        memset(s_fb_red, 0x00, sizeof(s_fb_red));
    } else if (color == EPD_COLOR_BLACK) {
        memset(s_fb_bw, 0x00, sizeof(s_fb_bw));
        memset(s_fb_red, 0x00, sizeof(s_fb_red));
    } else {
        memset(s_fb_bw, 0x00, sizeof(s_fb_bw));
        memset(s_fb_red, 0xFF, sizeof(s_fb_red));
    }
}

/**
 * @brief Set one pixel in the internal framebuffer.
 *
 * @param x Pixel x coordinate.
 * @param y Pixel y coordinate.
 * @param color Color written to the pixel.
 */
void epd_set_pixel(int x, int y, epd_color_t color)
{
    if (x < 0 || x >= EPD_WIDTH || y < 0 || y >= EPD_HEIGHT) {
        return;
    }

    uint32_t idx = fb_index(x, y);
    uint8_t mask = fb_mask(x);

    if (color == EPD_COLOR_WHITE) {
        s_fb_bw[idx] |= mask;
        s_fb_red[idx] &= (uint8_t)~mask;
    } else if (color == EPD_COLOR_BLACK) {
        s_fb_bw[idx] &= (uint8_t)~mask;
        s_fb_red[idx] &= (uint8_t)~mask;
    } else {
        s_fb_bw[idx] &= (uint8_t)~mask;
        s_fb_red[idx] |= mask;
    }
}

/**
 * @brief Draw a horizontal line into the internal framebuffer.
 *
 * @param x Start x coordinate.
 * @param y Y coordinate.
 * @param w Line width in pixels.
 * @param color Line color.
 */
void epd_draw_hline(int x, int y, int w, epd_color_t color)
{
    if (y < 0 || y >= EPD_HEIGHT || w <= 0) {
        return;
    }

    if (x < 0) {
        w += x;
        x = 0;
    }

    if (x + w > EPD_WIDTH) {
        w = EPD_WIDTH - x;
    }

    if (w <= 0) {
        return;
    }

    for (int i = 0; i < w; i++) {
        epd_set_pixel(x + i, y, color);
    }
}

/**
 * @brief Draw a vertical line into the internal framebuffer.
 *
 * @param x X coordinate.
 * @param y Start y coordinate.
 * @param h Line height in pixels.
 * @param color Line color.
 */
void epd_draw_vline(int x, int y, int h, epd_color_t color)
{
    if (x < 0 || x >= EPD_WIDTH || h <= 0) {
        return;
    }

    if (y < 0) {
        h += y;
        y = 0;
    }

    if (y + h > EPD_HEIGHT) {
        h = EPD_HEIGHT - y;
    }

    if (h <= 0) {
        return;
    }

    for (int i = 0; i < h; i++) {
        epd_set_pixel(x, y + i, color);
    }
}

/**
 * @brief Draw a line into the internal framebuffer using Bresenham's algorithm.
 *
 * @param x0 Start x coordinate.
 * @param y0 Start y coordinate.
 * @param x1 End x coordinate.
 * @param y1 End y coordinate.
 * @param color Line color.
 */
void epd_draw_line(int x0, int y0, int x1, int y1, epd_color_t color)
{
    int dx = abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (1) {
        epd_set_pixel(x0, y0, color);

        if (x0 == x1 && y0 == y1) {
            break;
        }

        int e2 = 2 * err;

        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }

        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

/**
 * @brief Draw an unfilled rectangle into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Rectangle width in pixels.
 * @param h Rectangle height in pixels.
 * @param color Rectangle border color.
 */
void epd_draw_rect(int x, int y, int w, int h, epd_color_t color)
{
    if (w <= 0 || h <= 0) {
        return;
    }

    epd_draw_hline(x, y, w, color);
    epd_draw_hline(x, y + h - 1, w, color);
    epd_draw_vline(x, y, h, color);
    epd_draw_vline(x + w - 1, y, h, color);
}

/**
 * @brief Draw a filled rectangle into the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Rectangle width in pixels.
 * @param h Rectangle height in pixels.
 * @param color Fill color.
 */
void epd_fill_rect(int x, int y, int w, int h, epd_color_t color)
{
    if (w <= 0 || h <= 0) {
        return;
    }

    for (int yy = 0; yy < h; yy++) {
        epd_draw_hline(x, y + yy, w, color);
    }
}

/**
 * @brief Draw an unfilled circle into the internal framebuffer.
 *
 * @param x0 Center x coordinate.
 * @param y0 Center y coordinate.
 * @param r Circle radius in pixels.
 * @param color Circle border color.
 */
void epd_draw_circle(int x0, int y0, int r, epd_color_t color)
{
    int x = -r;
    int y = 0;
    int err = 2 - 2 * r;

    do {
        epd_set_pixel(x0 - x, y0 + y, color);
        epd_set_pixel(x0 - y, y0 - x, color);
        epd_set_pixel(x0 + x, y0 - y, color);
        epd_set_pixel(x0 + y, y0 + x, color);

        int e2 = err;

        if (e2 <= y) {
            y++;
            err += y * 2 + 1;
        }

        if (e2 > x || err > y) {
            x++;
            err += x * 2 + 1;
        }
    } while (x < 0);
}

/**
 * @brief Draw a filled circle into the internal framebuffer.
 *
 * @param x0 Center x coordinate.
 * @param y0 Center y coordinate.
 * @param r Circle radius in pixels.
 * @param color Fill color.
 */
void epd_fill_circle(int x0, int y0, int r, epd_color_t color)
{
    int x = -r;
    int y = 0;
    int err = 2 - 2 * r;

    do {
        epd_draw_vline(x0 - x, y0 - y, 2 * y + 1, color);
        epd_draw_vline(x0 + x, y0 - y, 2 * y + 1, color);
        epd_draw_vline(x0 - y, y0 + x, -2 * x + 1, color);
        epd_draw_vline(x0 + y, y0 + x, -2 * x + 1, color);

        int e2 = err;

        if (e2 <= y) {
            y++;
            err += y * 2 + 1;
        }

        if (e2 > x || err > y) {
            x++;
            err += x * 2 + 1;
        }
    } while (x < 0);
}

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
) {
    if (bitmap == NULL || w <= 0 || h <= 0) {
        return;
    }

    int row_bytes = (w + 7) / 8;

    for (int yy = 0; yy < h; yy++) {
        for (int xx = 0; xx < w; xx++) {
            uint8_t b = bitmap[yy * row_bytes + (xx / 8)];
            bool bit = (b & (0x80 >> (xx & 7))) != 0;

            if (bit) {
                epd_set_pixel(x + xx, y + yy, fg);
            } else if (!transparent) {
                epd_set_pixel(x + xx, y + yy, bg);
            }
        }
    }
}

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
) {
    if (bw_plane == NULL || red_plane == NULL || w <= 0 || h <= 0) {
        return;
    }

    int row_bytes = (w + 7) / 8;

    for (int yy = 0; yy < h; yy++) {
        for (int xx = 0; xx < w; xx++) {
            uint8_t mask = 0x80 >> (xx & 7);
            int idx = yy * row_bytes + (xx / 8);

            bool bw_bit = (bw_plane[idx] & mask) != 0;
            bool red_bit = (red_plane[idx] & mask) != 0;

            if (bw_bit && !red_bit) {
                epd_set_pixel(x + xx, y + yy, EPD_COLOR_WHITE);
            } else if (!bw_bit && !red_bit) {
                epd_set_pixel(x + xx, y + yy, EPD_COLOR_BLACK);
            } else {
                epd_set_pixel(x + xx, y + yy, EPD_COLOR_RED);
            }
        }
    }
}

/**
 * @brief Read one source color from a two-plane bitmap.
 *
 * @param x Pixel x coordinate inside source.
 * @param y Pixel y coordinate inside source.
 * @param w Source width in pixels.
 * @param bw_plane Black/white source plane.
 * @param red_plane Red source plane.
 *
 * @return Pixel color.
 */
static epd_color_t bitmap_2plane_get_pixel(
    int x,
    int y,
    int w,
    const uint8_t *bw_plane,
    const uint8_t *red_plane
) {
    int row_bytes = (w + 7) / 8;
    int idx = y * row_bytes + (x >> 3);
    uint8_t mask = (uint8_t)(0x80 >> (x & 7));
    bool bw_bit = (bw_plane[idx] & mask) != 0;
    bool red_bit = (red_plane[idx] & mask) != 0;

    if (bw_bit && !red_bit) {
        return EPD_COLOR_WHITE;
    }

    if (!bw_bit && !red_bit) {
        return EPD_COLOR_BLACK;
    }

    return EPD_COLOR_RED;
}

/**
 * @brief Draw a two-plane bitmap scaled to fit inside a destination box.
 *
 * @param x Left coordinate of the destination box.
 * @param y Top coordinate of the destination box.
 * @param max_w Maximum rendered width in pixels.
 * @param max_h Maximum rendered height in pixels.
 * @param src_w Source bitmap width in pixels.
 * @param src_h Source bitmap height in pixels.
 * @param bw_plane Source black/white plane.
 * @param red_plane Source red plane.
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
) {
    if (bw_plane == NULL || red_plane == NULL ||
        max_w <= 0 || max_h <= 0 || src_w <= 0 || src_h <= 0) {
        return;
    }

    int dst_w = max_w;
    int dst_h = (src_h * dst_w) / src_w;

    if (dst_h > max_h) {
        dst_h = max_h;
        dst_w = (src_w * dst_h) / src_h;
    }

    if (dst_w <= 0 || dst_h <= 0) {
        return;
    }

    for (int yy = 0; yy < dst_h; yy++) {
        int src_y = (yy * src_h) / dst_h;

        for (int xx = 0; xx < dst_w; xx++) {
            int src_x = (xx * src_w) / dst_w;
            epd_set_pixel(
                x + xx,
                y + yy,
                bitmap_2plane_get_pixel(src_x, src_y, src_w, bw_plane, red_plane)
            );
        }
    }
}

/**
 * @brief Decode one UTF-8 code point and advance the input pointer.
 *
 * @param text Pointer to a UTF-8 string pointer.
 *
 * @return Unicode code point, or 0 when the string ends.
 */
static uint32_t utf8_next_codepoint(const char **text)
{
    const uint8_t *s = (const uint8_t *)*text;

    if (*s == 0) {
        return 0;
    }

    if (*s < 0x80) {
        *text += 1;
        return *s;
    }

    if ((*s & 0xE0) == 0xC0 && s[1] != 0) {
        *text += 2;
        return ((uint32_t)(s[0] & 0x1F) << 6) |
               (uint32_t)(s[1] & 0x3F);
    }

    if ((*s & 0xF0) == 0xE0 && s[1] != 0 && s[2] != 0) {
        *text += 3;
        return ((uint32_t)(s[0] & 0x0F) << 12) |
               ((uint32_t)(s[1] & 0x3F) << 6) |
               (uint32_t)(s[2] & 0x3F);
    }

    if ((*s & 0xF8) == 0xF0 && s[1] != 0 && s[2] != 0 && s[3] != 0) {
        *text += 4;
        return ((uint32_t)(s[0] & 0x07) << 18) |
               ((uint32_t)(s[1] & 0x3F) << 12) |
               ((uint32_t)(s[2] & 0x3F) << 6) |
               (uint32_t)(s[3] & 0x3F);
    }

    *text += 1;
    return '?';
}

/**
 * @brief Find one glyph in the compact SarasaMonoSC subset.
 *
 * @param codepoint Unicode code point.
 *
 * @return Glyph pointer, or NULL when not found.
 */
static const sarasa_subset_glyph_t *sarasa_subset_find(uint32_t codepoint)
{
    for (uint32_t i = 0; i < sarasa_subset_glyph_count; i++) {
        if (sarasa_subset_glyphs[i].codepoint == codepoint) {
            return &sarasa_subset_glyphs[i];
        }
    }

    return NULL;
}

/**
 * @brief Draw one 4bpp subset glyph into the internal framebuffer.
 *
 * @param x Left coordinate of the glyph origin.
 * @param y Top coordinate of the line box.
 * @param glyph Glyph descriptor.
 * @param color Text color.
 */
static void epd_draw_subset_glyph(
    int x,
    int y,
    const sarasa_subset_glyph_t *glyph,
    epd_color_t color
) {
    int draw_x = x + glyph->ofs_x;
    int draw_y = y + (int)sarasa_subset_line_height -
                 (int)sarasa_subset_base_line -
                 (int)glyph->box_h -
                 (int)glyph->ofs_y;

    for (uint8_t yy = 0; yy < glyph->box_h; yy++) {
        for (uint8_t xx = 0; xx < glyph->box_w; xx++) {
            uint32_t pixel_index = (uint32_t)yy * glyph->box_w + xx;
            uint8_t packed = glyph->bitmap[pixel_index >> 1];
            uint8_t alpha = (pixel_index & 1) == 0 ? (packed >> 4) : (packed & 0x0F);

            if (alpha >= 8) {
                epd_set_pixel(draw_x + xx, draw_y + yy, color);
            }
        }
    }
}

/**
 * @brief Draw UTF-8 text using the built-in SarasaMonoSC LVGL font data.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param s Null-terminated UTF-8 string.
 * @param color Text color.
 */
void epd_draw_text_utf8(int x, int y, const char *s, epd_color_t color)
{
    if (s == NULL) {
        return;
    }

    int cursor_x = x;
    const char *cursor = s;

    while (*cursor != 0) {
        uint32_t codepoint = utf8_next_codepoint(&cursor);

        if (codepoint == '\n') {
            cursor_x = x;
            y += sarasa_subset_line_height;
            continue;
        }

        if (codepoint < 0x80) {
            epd_draw_char_5x7(cursor_x, y + 4, (char)codepoint, color, 1);
            cursor_x += 8;
            continue;
        }

        const sarasa_subset_glyph_t *glyph = sarasa_subset_find(codepoint);
        if (glyph == NULL) {
            cursor_x += 16;
            continue;
        }

        epd_draw_subset_glyph(cursor_x, y, glyph, color);
        cursor_x += (glyph->adv_w + 8) >> 4;
    }
}

/**
 * @brief Upload the internal framebuffer to SSD1619A RAM and refresh the panel.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when SPI transfer fails.
 */
esp_err_t epd_display_framebuffer(void)
{
    esp_err_t err = epd_write_fb_to_ram();
    if (err != ESP_OK) {
        return err;
    }

    return epd_update_display();
}

/**
 * @brief Upload and refresh a clipped rectangle from the internal framebuffer.
 *
 * @param x Left coordinate.
 * @param y Top coordinate.
 * @param w Area width in pixels.
 * @param h Area height in pixels.
 *
 * @return ESP_OK on success, or an ESP-IDF error code when SPI transfer fails.
 */
esp_err_t epd_display_area(int x, int y, int w, int h)
{
    esp_err_t err = epd_write_area_to_ram(x, y, w, h);
    if (err != ESP_OK) {
        return err;
    }

    return epd_update_display();
}

/**
 * @brief Select the SSD1619A display update control byte used before activation.
 *
 * @param control2 Value written to command 0x22 before command 0x20.
 */
void epd_set_update_control(uint8_t control2)
{
    s_update_ctrl2 = control2;
}

/**
 * @brief Set the SSD1619A frame scan timing from the datasheet lookup table.
 *
 * @param hz Requested frame frequency from the supported table.
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for unsupported frequencies,
 *         or an ESP-IDF SPI transfer error.
 */
esp_err_t epd_set_frame_rate(uint16_t hz)
{
    for (uint32_t i = 0; i < sizeof(s_frame_rate_table) / sizeof(s_frame_rate_table[0]); i++) {
        if (s_frame_rate_table[i].hz != hz) {
            continue;
        }

        esp_err_t err = epd_cmd_data1(0x3A, s_frame_rate_table[i].dummy_line);
        if (err != ESP_OK) {
            return err;
        }

        return epd_cmd_data1(0x3B, s_frame_rate_table[i].gate_width);
    }

    return ESP_ERR_INVALID_ARG;
}

/**
 * @brief Write a 70-byte custom waveform LUT to command 0x32.
 *
 * @param lut Pointer to the LUT data.
 * @param len Number of bytes, must be 70.
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for bad arguments, or SPI error.
 */
esp_err_t epd_write_lut(const uint8_t *lut, uint32_t len)
{
    if (lut == NULL || len != EPD_LUT_SIZE) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = epd_send_cmd(0x32);
    if (err != ESP_OK) {
        return err;
    }

    return epd_send_data_buf(lut, len);
}

/**
 * @brief Put the SSD1619A controller into deep sleep mode 1.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
esp_err_t epd_deep_sleep(void)
{
    return epd_deep_sleep_mode(EPD_DEEP_SLEEP_RETAIN_RAM);
}

/**
 * @brief Put the SSD1619A controller into the selected deep sleep mode.
 *
 * @param mode Deep sleep mode. Mode 1 retains RAM; mode 2 does not.
 *
 * @return ESP_OK on success, or an ESP-IDF SPI transfer error.
 */
esp_err_t epd_deep_sleep_mode(epd_deep_sleep_mode_t mode)
{
    ESP_LOGI(TAG, "Deep sleep mode 0x%02X", (uint8_t)mode);

    esp_err_t err = epd_send_cmd(0x10);
    if (err != ESP_OK) {
        return err;
    }

    return epd_send_data((uint8_t)mode);
}
