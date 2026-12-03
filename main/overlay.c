#include "photo.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// Three pixels per row, most significant bit on the left.
static const uint8_t glyphs['z' + 1][5] = {
    ['0'] = {7, 5, 5, 5, 7}, ['1'] = {2, 6, 2, 2, 7},
    ['2'] = {7, 1, 7, 4, 7}, ['3'] = {7, 1, 7, 1, 7},
    ['4'] = {5, 5, 7, 1, 1}, ['5'] = {7, 4, 7, 1, 7},
    ['6'] = {7, 4, 7, 5, 7}, ['7'] = {7, 1, 2, 2, 2},
    ['8'] = {7, 5, 7, 5, 7}, ['9'] = {7, 5, 7, 1, 7},
    ['I'] = {7, 2, 2, 2, 7}, ['D'] = {6, 5, 5, 5, 6},
    ['X'] = {5, 5, 2, 5, 5}, ['Y'] = {5, 5, 2, 2, 2},
    ['Z'] = {7, 1, 2, 4, 7}, ['m'] = {0, 0, 7, 7, 5},
    ['-'] = {0, 0, 7, 0, 0},
};

static void draw_label(image_u8_t *im, int cx, int top, int bottom, const char *text)
{
    int scale = im->width >= 320 ? 2 : 1;
    int width = 2 + 4 * scale * (int)strlen(text);
    int height = 2 + 5 * scale;
    if (width > im->width || height > im->height) {
        return;
    }
    int x = fmax(0, fmin(cx - width / 2, im->width - width));
    int y = top - height - 2;
    if (y < 0) {
        y = fmin(bottom + 2, im->height - height);
    }
    for (int row = 0; row < height; ++row) {
        memset(im->buf + (y + row) * im->stride + x, 0, width);
    }
    for (int n = 0; text[n]; ++n) {
        const uint8_t *glyph = glyphs[(unsigned char)text[n]];
        for (int row = 0; row < 5; ++row) {
            for (int col = 0; col < 3; ++col) {
                if (glyph[row] & (4 >> col)) {
                    for (int dy = 0; dy < scale; ++dy) {
                        int index = (y + 1 + row * scale + dy) * im->stride
                                    + x + 1 + (4*n + col) * scale;
                        memset(im->buf + index, 255, scale);
                    }
                }
            }
        }
    }
}

void mark_photo(image_u8_t *im, const apriltag_detection_t *det, double z_mm)
{
    // The accepted quad is already projected onto the original camera image.
    int top = im->height - 1, bottom = 0;
    for (int i = 0; i < 4; ++i) {
        const double *a = det->p[i], *b = det->p[(i + 1) % 4];
        top = fmin(top, a[1]);
        bottom = fmax(bottom, a[1]);
        image_u8_draw_line(im, a[0] + 1, a[1], b[0] + 1, b[1], 0, 1);
        image_u8_draw_line(im, a[0], a[1] + 1, b[0], b[1] + 1, 0, 1);
        image_u8_draw_line(im, a[0], a[1], b[0], b[1], 255, 1);
    }
    int cx = lround(det->c[0]), cy = lround(det->c[1]);
    image_u8_draw_circle(im, cx, cy, 2, 0);
    image_u8_draw_circle(im, cx, cy, 1, 255);
    char label[64];
    if (isfinite(z_mm)) {
        snprintf(label, sizeof(label), "ID%d X%d Y%d Z%.0fmm", det->id, cx, cy, z_mm);
    } else {
        snprintf(label, sizeof(label), "ID%d X%d Y%d Z-", det->id, cx, cy);
    }
    draw_label(im, cx, top, bottom, label);
}
