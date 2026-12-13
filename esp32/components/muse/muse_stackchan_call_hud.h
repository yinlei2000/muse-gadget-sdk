/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Call-only controls. HOME listening is a separate opt-in. Same persistent
 * rectangles for native LVGL, direct-video overlay and touch routing. */
#define MUSE_STACKCHAN_CALL_MIC_X 8
#define MUSE_STACKCHAN_CALL_MIC_Y 8
#define MUSE_STACKCHAN_CALL_MIC_SIZE 56
#define MUSE_STACKCHAN_CALL_END_Y 8
#define MUSE_STACKCHAN_CALL_END_SIZE 56
static inline int muse_stackchan_call_end_x(int width) { return width - 64; }
typedef enum {
    MUSE_STACKCHAN_CALL_HIT_NONE,
    MUSE_STACKCHAN_CALL_HIT_MIC,
    MUSE_STACKCHAN_CALL_HIT_END,
} muse_stackchan_call_hit_t;
static inline muse_stackchan_call_hit_t muse_stackchan_call_hit(int x, int y, int width)
{
    if (width < 128 || y < 8 || y >= 64) {
        return MUSE_STACKCHAN_CALL_HIT_NONE;
    }
    if (x >= 8 && x < 64) {
        return MUSE_STACKCHAN_CALL_HIT_MIC;
    }
    if (x >= width - 64 && x < width - 8) {
        return MUSE_STACKCHAN_CALL_HIT_END;
    }
    return MUSE_STACKCHAN_CALL_HIT_NONE;
}

/* Big-endian RGB565 piece, safely clipped. Material icons are painted on top
 * by the call engine; this helper only paints backgrounds and a mute slash. */
static inline void muse_stackchan_call_hud_paint(uint8_t *dst, int stride, int x, int y, int w, int rows,
                                                int width, bool mic_on, bool slash_only)
{
    if (!dst || w <= 0 || rows <= 0 || stride < w * 2 || width < 128) return;
    for (int r = 0; r < rows; r++) {
        int py = y + r;
        if (py < 8 || py >= 64) continue;
        for (int c = 0; c < w; c++) {
            int px = x + c;
            muse_stackchan_call_hit_t hit = muse_stackchan_call_hit(px, py, width);
            if (!hit) continue;
            int cx = hit == MUSE_STACKCHAN_CALL_HIT_MIC ? 36 : width - 36;
            int dx = px - cx, dy = py - 36;
            if (dx * dx + dy * dy > 27 * 27) continue;
            bool slash = hit == MUSE_STACKCHAN_CALL_HIT_MIC && !mic_on &&
                         dx >= -16 && dx <= 16 && dy >= -16 && dy <= 16 &&
                         dx - dy >= -1 && dx - dy <= 1;
            if (slash_only && !slash) continue;
            uint16_t color = slash ? 0xf9a6 : hit == MUSE_STACKCHAN_CALL_HIT_END ? 0xb968 : mic_on ? 0x1bca : 0x39a8;
            uint8_t *p = dst + (size_t)r * stride + c * 2;
            p[0] = (uint8_t)(color >> 8);
            p[1] = (uint8_t)color;
        }
    }
}

/* A8 Material-icon mask, centered in its control; no private images or
 * handwritten phone glyph. Out-of-mask/piece bytes are never touched. */
static inline void muse_stackchan_call_icon_paint(uint8_t *dst, int stride, int x, int y, int w, int rows,
    int control_x, const uint8_t *mask, int mw, int mh, int mask_stride)
{
    if (!dst || !mask || w <= 0 || rows <= 0 || stride < w * 2 || mw <= 0 || mh <= 0 ||
        mw > 56 || mh > 56 || mask_stride < mw) return;
    int ox = control_x + (56 - mw) / 2, oy = 8 + (56 - mh) / 2;
    for (int r = 0; r < rows; r++) {
        int my = y + r - oy;
        if (my < 0 || my >= mh) continue;
        for (int c = 0; c < w; c++) {
            int mx = x + c - ox;
            if (mx < 0 || mx >= mw) continue;
            unsigned a = mask[(size_t)my * mask_stride + mx];
            uint8_t *p = dst + (size_t)r * stride + c * 2;
            unsigned v = (unsigned)p[0] << 8 | p[1];
            unsigned red = (((v >> 11) * (255 - a)) + 31 * a + 127) / 255;
            unsigned green = ((((v >> 5) & 63) * (255 - a)) + 63 * a + 127) / 255;
            unsigned blue = (((v & 31) * (255 - a)) + 31 * a + 127) / 255;
            v = red << 11 | green << 5 | blue;
            p[0] = (uint8_t)(v >> 8);
            p[1] = (uint8_t)v;
        }
    }
}
