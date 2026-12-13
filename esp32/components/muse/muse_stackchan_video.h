/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include "sdkconfig.h"
#include "bsp/m5stack_core_s3.h"
#include "muse_board.h"

/* The Stack-Chan's BLE audio builds, with or without video (MUSE_STACKCHAN_BRIDGE).
 * Uses CoreS3 4.1.0's panel/touch construction and esp_lvgl_port; no second
 * LCD driver and no change to the stock profile (a Wi-Fi build with
 * MUSE_VIDEO=1 too keeps the BSP's display path, with no draw_frame).
 * The touch indev reads the controller itself, reporting each read's result
 * (muse_touch_read_status) as the frame its driver read shows it
 * (muse_lcd_touch_fetch: a corrupt frame is a failed read too); a failed read
 * is no lift for the prompts (muse_input_touch_unread) and no click for LVGL,
 * and an LVGL flush that never reaches the panel is a display fault
 * (muse_display_fault), so a prompt in it doesn't arm. A failed start is
 * undone before NULL returns. */
#define MUSE_STACKCHAN_BRIDGE (CONFIG_MUSE_GADGET_BLE_AUDIO)
lv_display_t *muse_stackchan_video_display(const bsp_display_cfg_t *cfg, lv_indev_t **touch);
#if MUSE_STACKCHAN_BRIDGE && CONFIG_MUSE_VIDEO
/* Two 5120-byte, FIFO-owned DMA pieces overlap conversion and SPI transfer.
 * One panel window per rectangle; this call returns only after all color-done
 * callbacks, or reports the failure (muse_video_draw_failed). On ambiguous
 * failure buffers remain retained until failure reset. */
void muse_stackchan_video_frame(int x1, int y1, int x2, int y2, int rows,
    void (*fill)(uint8_t *, int, int, int, void *), void *arg);
#endif

/*
 * LVGL's drawing on the panel, for a control that may act only once it is on
 * screen. LVGL draws into a buffer first: a flush can still be dropped (video
 * holds the panel, a refused command), and a control drawn into it is then
 * not on the panel at all. From the control's own draw event
 * (LV_EVENT_DRAW_POST_END), on the LVGL task: mark the refresh drawing it.
 * Then, from any task: 1 once every flush of that refresh finished its color
 * transfer and no LVGL flush has been dropped since that refresh began
 * rendering; 0 while it is still on its way; -1 when a flush was dropped in
 * it or since, or the mark wasn't taken while LVGL rendered for the panel:
 * invalidate the control and mark it again at its next drawing.
 */
typedef struct {
    uint32_t refresh, lost;
} muse_stackchan_panel_mark_t;
/*
 * LVGL's hold on the panel, as a count that moves on when video takes the
 * panel from LVGL and when LVGL gets it back (muse_lvgl_hold, under the LVGL
 * lock). LVGL's pointer keeps a press through the pause and reports its lift
 * after: a contact that began at another count spans a time LVGL's drawing
 * wasn't on the panel, so its lift acts on nothing. Any task.
 */
#if MUSE_STACKCHAN_BRIDGE
muse_stackchan_panel_mark_t muse_stackchan_panel_mark(void);
int muse_stackchan_panel_seen(muse_stackchan_panel_mark_t mark);
uint32_t muse_stackchan_panel_epoch(void);
#else
/* No bridge (the stock profile): the BSP's flush reports nothing back, so a
 * drawn control counts as shown, as it always did there. */
static inline muse_stackchan_panel_mark_t muse_stackchan_panel_mark(void)
{
    return (muse_stackchan_panel_mark_t){ 1, 0 };
}
static inline int muse_stackchan_panel_seen(muse_stackchan_panel_mark_t mark)
{
    (void)mark;
    return 1;
}
static inline uint32_t muse_stackchan_panel_epoch(void)
{
    return 0;   /* no video takes the panel from LVGL */
}
#endif
