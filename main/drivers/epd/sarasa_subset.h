#ifndef SARASA_SUBSET_H
#define SARASA_SUBSET_H

#include <stdint.h>

typedef struct {
    uint32_t codepoint;
    uint16_t adv_w;
    uint16_t bitmap_len;
    uint8_t box_w;
    uint8_t box_h;
    int8_t ofs_x;
    int8_t ofs_y;
    const uint8_t *bitmap;
} sarasa_subset_glyph_t;

extern const uint16_t sarasa_subset_line_height;
extern const uint16_t sarasa_subset_base_line;
extern const uint32_t sarasa_subset_glyph_count;
extern const sarasa_subset_glyph_t sarasa_subset_glyphs[];

#endif
