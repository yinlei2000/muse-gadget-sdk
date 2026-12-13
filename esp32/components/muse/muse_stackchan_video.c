/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "muse_stackchan_video.h"
#include "muse_lvgl_hold.h"
#if CONFIG_MUSE_VIDEO
#include "muse_mic_ring.h"
#include "muse_turn_dot.h"
#include "muse_video.h"
#endif
#include "muse_restart.h"
#include "muse_touch.h"
#include "muse_ui.h"   /* muse_ui_prompts_covered */
#if CONFIG_MUSE_HANDSFREE_VAD
#include "muse_call.h"   /* muse_call_panel_back */
#endif
#include "muse_board_win.h"   /* muse_display_fault */
#include "bsp/display.h"
#include "esp_lcd_touch.h"
#include "boards/muse_lcd_touch_report.h"   /* muse_lcd_touch_fetch: what each touch read brought */
#include "bsp/touch.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_lvgl_port_touch.h"
#include "freertos/semphr.h"

#include <stdatomic.h>

/* Video's part of the bridge (its DMA pieces and draw_frame); sdkconfig.h
 * leaves a disabled option undefined, so a plain 0/1 for expressions. */
#if CONFIG_MUSE_VIDEO
#define BRIDGE_VIDEO 1
#else
#define BRIDGE_VIDEO 0
#endif
#define PIECE_ROWS 8
#define PIECE_BUFFERS 2
#define PIECE_BYTES (BSP_LCD_H_RES * PIECE_ROWS * 2)
#define WIRE_WAIT_MS 1000
#define TOUCH_WAIT_MS 20
static const char *TAG = "stackchan_video";
static esp_lcd_panel_handle_t s_panel;
static esp_lcd_panel_io_handle_t s_io;   /* same CoreS3 panel IO, never a second SPI device */
static lv_display_t *s_display;
static SemaphoreHandle_t s_gate, s_done, s_touch_lock;
static esp_lcd_touch_handle_t s_tp;
static uint8_t *s_pixels;   /* video's two DMA pieces; NULL without video */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
enum { WIRE_IDLE, WIRE_LVGL, WIRE_VIDEO };
static unsigned s_wire, s_holders, s_gave_up;
/* FIFO counters, under s_mux. One IDF color-done callback per <=PIECE_BYTES
 * submission. A slot is reusable only after its own ordered completion. */
static uint32_t s_video_sent, s_video_done;
static bool s_paused, s_stopped, s_broken, s_ready;
/* A failed start undone whole: no display, panel IO or callback is left that
 * could render, so a render pause has nothing to wait for. */
static bool s_retired;
/* LVGL's drawing on the panel (muse_stackchan_panel_mark/_seen). Refreshes
 * are numbered as their last flush is handed over (s_refr_issued, the LVGL
 * task's); s_lvgl_refr is the refresh whose last flush is on the wire, and
 * s_refr_shown the last one whose flushes all finished their color transfer.
 * s_native_lost counts LVGL flushes that never reached the panel, and
 * s_lost_at_render what it was when the refresh being rendered began. Written
 * on the LVGL task (s_refr_shown in color_done), under s_mux. */
static bool s_rendering;
static uint32_t s_refr_issued, s_lvgl_refr, s_refr_shown, s_native_lost, s_lost_at_render;
static atomic_uint s_panel_epoch;   /* muse_stackchan_panel_epoch: moved under the LVGL lock */

/* The sole color-done callback, installed before the LVGL worker is released.
 * LVGL owns its buffers until this callback, video owns its fixed DMA buffer.
 * CoreS3's default callback is exactly lv_display_flush_ready(disp); preserve
 * that behavior for LVGL transfers, never signal it for a video transfer. */
static bool color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *event, void *ctx)
{
    (void)io;
    (void)event;
    (void)ctx;
    portENTER_CRITICAL_ISR(&s_mux);
    unsigned owner = s_wire;
    if (owner == WIRE_VIDEO) {
        if (s_video_done != s_video_sent) ++s_video_done;
        if (s_video_done == s_video_sent) s_wire = WIRE_IDLE;
    } else {
        s_wire = WIRE_IDLE;
        if (owner == WIRE_LVGL && s_lvgl_refr) {
            s_refr_shown = s_lvgl_refr;   /* its last flush, so all of it: one LVGL transfer at a time, in order */
            s_lvgl_refr = 0;
        }
    }
    portEXIT_CRITICAL_ISR(&s_mux);
    BaseType_t wake = pdFALSE;
    if (owner == WIRE_LVGL) lv_display_flush_ready(s_display);
    if (owner != WIRE_IDLE) xSemaphoreGiveFromISR(s_done, &wake);
    /* IDF v6.0.3 lcd_spi_post_trans_color_cb discards this callback's bool.
     * Request the context switch here (as muse_lcd_bands does) so a ready
     * panel task need not wait for the 1 ms scheduler tick between pieces.
     * FreeRTOS still schedules higher-priority audio/host tasks first. */
    if (wake == pdTRUE) portYIELD_FROM_ISR();
    return wake == pdTRUE;
}

static bool wire_idle(void)
{
    portENTER_CRITICAL(&s_mux);
    bool idle = s_wire == WIRE_IDLE;
    portEXIT_CRITICAL(&s_mux);
    if (idle) return true;
    /* A stale completion may be in the semaphore, so recheck the owner after
     * taking it. A live transfer is never freed or reused on timeout. */
    TickType_t start = xTaskGetTickCount(), limit = pdMS_TO_TICKS(WIRE_WAIT_MS);
    do {
        TickType_t spent = xTaskGetTickCount() - start;
        if (spent >= limit || xSemaphoreTake(s_done, limit - spent) != pdTRUE) return false;
        portENTER_CRITICAL(&s_mux);
        idle = s_wire == WIRE_IDLE;
        portEXIT_CRITICAL(&s_mux);
    } while (!idle);
    return true;
}

static void wire_broken(void)
{
    /* Keep the DMA allocation and render gate closed. Resuming LVGL or
     * reusing pixels with an unacknowledged transfer would corrupt its buffer.
     * Same failure recovery policy as muse_video's stuck-panel watchdog. */
    portENTER_CRITICAL(&s_mux);
    s_broken = true;
    s_paused = true;
    s_stopped = false;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGE(TAG, "LCD completion timed out; buffers retained, restarting safely");
    muse_restart_failure_soon();
}

/* CoreS3 4.1.0 / ILI9341 2.1.0: 8-bit CASET/RASET, zero panel gap, native
 * landscape orientation (end exclusive here). IDF v6.0.3 tx_param drains the
 * queued transfers and sends polled: a refusal leaves nothing queued. */
static bool panel_window(int x1, int y1, int x2, int y2)
{
    const uint8_t columns[4] = { x1 >> 8, x1, (x2 - 1) >> 8, x2 - 1 };
    const uint8_t lines[4] = { y1 >> 8, y1, (y2 - 1) >> 8, y2 - 1 };
    return esp_lcd_panel_io_tx_param(s_io, 0x2a, columns, sizeof(columns)) == ESP_OK &&
           esp_lcd_panel_io_tx_param(s_io, 0x2b, lines, sizeof(lines)) == ESP_OK;
}

/* An LVGL flush whose pixels will not reach the panel: whatever LVGL drew into
 * it is not on screen (muse_stackchan_panel_seen), and a prompt in it doesn't
 * arm (muse_display_fault). */
static void native_lost(void)
{
    portENTER_CRITICAL(&s_mux);
    s_native_lost++;
    portEXIT_CRITICAL(&s_mux);
    muse_display_fault();
}

static void flush(lv_display_t *disp, const lv_area_t *area, uint8_t *pixels)
{
    /* esp_lvgl_port_stop only disables timers, not the worker or direct
     * refreshes. Guard EVERY flush, including external refresh and touch paths. */
    bool last = lv_display_flush_is_last(disp);
    portENTER_CRITICAL(&s_mux);
    uint32_t refr = s_refr_issued + 1;
    if (last) s_refr_issued = refr;
    bool skip = s_paused || s_broken;
    bool idle = s_wire == WIRE_IDLE;
    bool lvgl_busy = s_wire == WIRE_LVGL;
    if (!skip && idle) {
        s_wire = WIRE_LVGL;
        s_lvgl_refr = last ? refr : 0;   /* before the transfer: its completion may come at once */
    }
    portEXIT_CRITICAL(&s_mux);
    if (skip) {
        /* flush_ready releases LVGL's buffer globally, not just this callback's
         * pixels. An unacknowledged earlier LVGL DMA must retain ownership;
         * only color_done (or the pending restart) may release it. */
        native_lost();
        if (!lvgl_busy) lv_display_flush_ready(disp);
        return;
    }
    if (!idle) {
        /* Never prematurely release a buffer still owned by the prior DMA. */
        native_lost();
        wire_broken();
        return;
    }
    lv_draw_sw_rgb565_swap(pixels, lv_area_get_size(area));
    /* Not esp_lcd_panel_draw_bitmap: ILI9341 2.1.0 discards tx_color's
     * result, so a refused color transfer looked accepted and its buffer
     * waited for a completion that never came. Same window and RAMWR, each
     * result checked. */
    if (!panel_window(area->x1, area->y1, area->x2 + 1, area->y2 + 1)) {
        portENTER_CRITICAL(&s_mux);
        s_wire = WIRE_IDLE;
        s_lvgl_refr = 0;
        s_native_lost++;
        portEXIT_CRITICAL(&s_mux);
        muse_display_fault();
        lv_display_flush_ready(disp);
        ESP_LOGE(TAG, "LVGL panel window refused");
        return;
    }
    esp_err_t err = esp_lcd_panel_io_tx_color(s_io, 0x2c, pixels, lv_area_get_size(area) * 2);
    if (err != ESP_OK) {
        /* A long transfer is queued in chunks, and RAMWR may have gone out:
         * part of it may still be on the wire. Keep LVGL's buffer and the
         * wire reserved, as for a lost completion. */
        ESP_LOGE(TAG, "LVGL color transfer refused: %s", esp_err_to_name(err));
        native_lost();
        wire_broken();
    }
}

/* LVGL's rendering for the panel: a draw event outside it (a snapshot) puts
 * nothing on screen. A mark counts drops from the start of its refresh, so
 * one dropped before the control was drawn spoils it too. */
static void render_edge(lv_event_t *e)
{
    bool start = lv_event_get_code(e) == LV_EVENT_RENDER_START;
    portENTER_CRITICAL(&s_mux);
    if (start) s_lost_at_render = s_native_lost;
    s_rendering = start;
    portEXIT_CRITICAL(&s_mux);
}

uint32_t muse_stackchan_panel_epoch(void)
{
    return atomic_load(&s_panel_epoch);
}

muse_stackchan_panel_mark_t muse_stackchan_panel_mark(void)
{
    portENTER_CRITICAL(&s_mux);
    muse_stackchan_panel_mark_t m = { s_rendering ? s_refr_issued + 1 : 0, s_lost_at_render };
    portEXIT_CRITICAL(&s_mux);
    return m;
}

int muse_stackchan_panel_seen(muse_stackchan_panel_mark_t mark)
{
    portENTER_CRITICAL(&s_mux);
    bool lost = !mark.refresh || s_native_lost != mark.lost;
    bool shown = (int32_t)(s_refr_shown - mark.refresh) >= 0;
    portEXIT_CRITICAL(&s_mux);
    return lost ? -1 : shown ? 1 : 0;
}

/* This translation unit replaces muse_lvgl_hold.c for the Stack-Chan's video
 * and BLE audio builds (one bridge for the checked touch and panel either way).
 * A render pause is acknowledged by the LVGL mutex + disabled timer + guarded
 * flush + completed DMA. It does not suspend the worker, touch or panel rails. */
bool muse_lvgl_hold(muse_lvgl_holder_t who, bool hold)
{
    if (!s_ready || !s_gate || !s_display || !s_done || !s_panel || !s_io || (BRIDGE_VIDEO && !s_pixels)) {
        return false;
    }
    xSemaphoreTake(s_gate, portMAX_DELAY);
    s_holders = hold ? s_holders | (unsigned)who : s_holders & ~(unsigned)who;
    if (s_holders && !s_stopped && !s_broken) {
        if (lvgl_port_lock(MUSE_LVGL_PAUSE_MS)) {
            /* Set the gate while owning the same mutex as lv_timer_handler. */
            portENTER_CRITICAL(&s_mux);
            s_paused = true;
            portEXIT_CRITICAL(&s_mux);
            /* LVGL's frames stop reaching the panel here, and its tick (which disarms a covered prompt) stops with
             * its timers: the prompts' showings go now, and arm again only from a frame drawn after the resume. A
             * contact LVGL saw begin before this acts on nothing at its lift (muse_stackchan_panel_epoch). */
            atomic_fetch_add(&s_panel_epoch, 1);
            muse_ui_prompts_covered();
            esp_err_t err = lvgl_port_stop();
            bool idle = wire_idle();
            portENTER_CRITICAL(&s_mux);
            s_stopped = err == ESP_OK && idle;
            portEXIT_CRITICAL(&s_mux);
            lvgl_port_unlock();
            if (!idle) wire_broken();
            if (err != ESP_OK && idle) {
                portENTER_CRITICAL(&s_mux);
                s_paused = false;
                portEXIT_CRITICAL(&s_mux);
                (void)lvgl_port_resume();
            }
        }
        if (!s_stopped) {
            s_gave_up++;
            ESP_LOGE(TAG, "video render pause not acknowledged");
        }
    } else if (!s_holders && s_stopped && !s_broken) {
        if (lvgl_port_lock(MUSE_LVGL_PAUSE_MS)) {
            portENTER_CRITICAL(&s_mux);
            s_paused = false;
            s_stopped = false;
            portEXIT_CRITICAL(&s_mux);
            atomic_fetch_add(&s_panel_epoch, 1);   /* before LVGL reads again: a press it kept from before is spent */
#if CONFIG_MUSE_HANDSFREE_VAD
            muse_call_panel_back();   /* before LVGL draws again: a card up now takes Mic and End's place */
#endif
            esp_err_t resumed = lvgl_port_resume();
            if (resumed == ESP_OK) lv_obj_invalidate(lv_screen_active());
            lvgl_port_unlock();
            if (resumed != ESP_OK) wire_broken();
        } else {
            /* A refused resume is not a successful return to the avatar. */
            wire_broken();
        }
    }
    bool holders = s_holders != 0;
    xSemaphoreGive(s_gate);
    return holders;
}

bool muse_lvgl_hold_stopped(void)
{
    portENTER_CRITICAL(&s_mux);
    bool stopped = s_stopped || s_retired;
    portEXIT_CRITICAL(&s_mux);
    return stopped;
}
unsigned muse_lvgl_hold_gave_up(void) { return s_gave_up; }

/* LVGL's touch read for this panel, in place of lvgl_port_touchpad_read: the
 * same controller and first point, scale 1, but each read is judged by the
 * frame its driver read (muse_lcd_touch_fetch, as the stock profile's reader
 * judges it): a failed read, or a corrupt frame such as a point count the
 * FT6336U can't send, is told apart from a lift (muse_touch_read_status)
 * instead of passing as no touch or as a finger.
 * One reader at a time: the FT5x06 driver hands the points it read to the
 * next get and clears them, so two tasks reading at once could see a lift
 * that never happened. A press a failed read cut short is lost: the finger
 * still down when reads work again is that press, not a new one, so those
 * reads count as failed too (no touch, no lift) until a read that works shows
 * no finger, as muse_lcd_touch_read does for the BSP's own reader. */
static atomic_bool s_touch_down, s_touch_gone;   /* the last read that worked had a finger; a lost press's finger */

static void touch_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    esp_lcd_touch_point_data_t points[CONFIG_ESP_LCD_TOUCH_MAX_POINTS];
    uint8_t n = 0;
    bool ok = false;
    if (xSemaphoreTake(s_touch_lock, pdMS_TO_TICKS(TOUCH_WAIT_MS)) == pdTRUE) {
        bool read = muse_lcd_touch_fetch(s_tp, points, &n, CONFIG_ESP_LCD_TOUCH_MAX_POINTS) == MUSE_LCD_REPORT_NEW;
        ok = read;
        if (ok && !n) {
            atomic_store(&s_touch_gone, false);   /* a lift read: any lost press is over */
        } else if (ok && atomic_load(&s_touch_gone)) {
            ok = false;   /* the lost press's finger: no read */
        } else if (!ok && atomic_load(&s_touch_down)) {
            atomic_store(&s_touch_gone, true);   /* a press under way, cut short */
        }
        if (read) atomic_store(&s_touch_down, n > 0);
        xSemaphoreGive(s_touch_lock);
    } else if (atomic_load(&s_touch_down)) {
        atomic_store(&s_touch_gone, true);   /* no read at all: as a failed one */
    }
    muse_touch_read_status(ok);
    if (ok && n > 0) {
        data->point.x = points[0].x;
        data->point.y = points[0].y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;   /* as the port reports a failed read; the status says which */
    }
}

/* A start that failed part way, undone in reverse. Nothing has been drawn:
 * the LVGL lock is held from before the display exists until here, and video
 * is admitted only once s_ready is set, so no transfer can own a buffer that
 * is freed. Call with the LVGL lock held when `locked`. One thing stays: when
 * the FT5x06 constructor inside bsp_touch_new fails, the BSP (4.1.0) returns
 * no handle and keeps the touch I2C IO it made for it, which nothing here can
 * reach (a one-time leak of a start that already failed). */
static void start_unwind(bool port, bool locked, bool panel, bool callbacks, esp_lcd_touch_handle_t tp,
                         lv_indev_t *indev)
{
    bool whole = true;
    if (indev) whole &= lvgl_port_remove_touch(indev) == ESP_OK;
    if (tp) {
        esp_lcd_panel_io_handle_t tp_io = tp->io;   /* bsp_touch_new's own I2C IO: the driver's del leaves it */
        whole &= esp_lcd_touch_del(tp) == ESP_OK;
        if (tp_io) whole &= esp_lcd_panel_io_del(tp_io) == ESP_OK;
    }
    if (callbacks) {
        const esp_lcd_panel_io_callbacks_t none = { .on_color_trans_done = NULL };
        whole &= esp_lcd_panel_io_register_event_callbacks(s_io, &none, NULL) == ESP_OK;
    }
    if (s_display) whole &= lvgl_port_remove_disp(s_display) == ESP_OK;
    if (panel) bsp_display_delete();   /* the panel, its IO and the SPI bus */
    if (locked) lvgl_port_unlock();
    if (port) whole &= lvgl_port_deinit() == ESP_OK;   /* the worker ends on its own; it renders no display */
    s_display = NULL;
    s_panel = NULL;
    s_io = NULL;
    s_tp = NULL;
    heap_caps_free(s_pixels);
    s_pixels = NULL;
    if (s_touch_lock) vSemaphoreDelete(s_touch_lock);
    if (s_done) vSemaphoreDelete(s_done);
    if (s_gate) vSemaphoreDelete(s_gate);
    s_touch_lock = s_done = s_gate = NULL;
    portENTER_CRITICAL(&s_mux);
    s_retired = whole;
    portEXIT_CRITICAL(&s_mux);
}

lv_display_t *muse_stackchan_video_display(const bsp_display_cfg_t *cfg, lv_indev_t **touch)
{
    *touch = NULL;
    bool port = false, locked = false, panel = false, callbacks = false;
    esp_lcd_touch_handle_t tp = NULL;
    lv_indev_t *indev = NULL;
    s_gate = xSemaphoreCreateMutex();
    s_done = xSemaphoreCreateCounting(PIECE_BUFFERS + 1, 0);   /* two video callbacks plus a stale LVGL completion */
    s_touch_lock = xSemaphoreCreateMutex();
#if CONFIG_MUSE_VIDEO
    s_pixels = heap_caps_aligned_alloc(16, PIECE_BYTES * PIECE_BUFFERS,
                                      MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
#endif
    bool ok = s_gate && s_done && s_touch_lock && (!BRIDGE_VIDEO || s_pixels);
    if (ok) ok = port = lvgl_port_init(&cfg->lvgl_port_cfg) == ESP_OK;
    if (ok) ok = locked = lvgl_port_lock(MUSE_LVGL_PAUSE_MS);
    esp_lcd_panel_io_handle_t io = NULL;
    if (ok) {
        int max_rows = CONFIG_BSP_LCD_DRAW_BUF_HEIGHT > PIECE_ROWS ? CONFIG_BSP_LCD_DRAW_BUF_HEIGHT : PIECE_ROWS;
        bsp_display_config_t pc = { .max_transfer_sz = BSP_LCD_H_RES * max_rows * 2 };
        ok = panel = bsp_display_new(&pc, &s_panel, &io) == ESP_OK;   /* its own failure deletes what it made */
    }
    s_io = panel ? io : NULL;
    if (!panel) s_panel = NULL;
    if (ok) ok = esp_lcd_panel_disp_on_off(s_panel, true) == ESP_OK;
    if (ok) {
        lvgl_port_display_cfg_t dc = {
            .io_handle = io, .panel_handle = s_panel,
            .buffer_size = cfg->buffer_size, .double_buffer = cfg->double_buffer,
            .hres = BSP_LCD_H_RES, .vres = BSP_LCD_V_RES,
            .flags = { .buff_dma = true, .buff_spiram = false, .swap_bytes = false },
        };
        s_display = lvgl_port_add_disp(&dc);
        ok = s_display != NULL;
    }
    if (ok) {
        const esp_lcd_panel_io_callbacks_t callbacks_cfg = { .on_color_trans_done = color_done };
        ok = callbacks = esp_lcd_panel_io_register_event_callbacks(io, &callbacks_cfg, NULL) == ESP_OK;
        if (ok) lv_display_set_flush_cb(s_display, flush);
        if (ok) ok = lv_display_add_event_cb(s_display, render_edge, LV_EVENT_RENDER_START, NULL) &&
                     lv_display_add_event_cb(s_display, render_edge, LV_EVENT_RENDER_READY, NULL);   /* go with the display */
    }
    if (ok) ok = bsp_touch_new(NULL, &tp) == ESP_OK;
    if (ok) {
        lvgl_port_touch_cfg_t tc = { .disp = s_display, .handle = tp };
        indev = lvgl_port_add_touch(&tc);
        ok = indev != NULL;
    }
    if (ok) {
        s_tp = tp;
        lv_indev_set_read_cb(indev, touch_read);   /* before muse_touch_attach wraps the indev's read */
    }
    s_ready = ok;   /* no draw/hold admission until panel, callback, DMA and touch initialization all succeeded */
    if (!ok) {
        start_unwind(port, locked, panel, callbacks, tp, indev);
        ESP_LOGE(TAG, "video/display bridge initialization failed");
        return NULL;
    }
    lvgl_port_unlock();
    *touch = indev;
    ESP_LOGI(TAG, "CoreS3 BSP panel: RGB565 big-endian, two 5120-byte DMA pieces, guarded LVGL pause");
    return s_display;
}

#if CONFIG_MUSE_VIDEO
/* Wait for the next FIFO-owned DMA slot, not the entire wire. Its completion
 * counter is authoritative; semaphore credits only wake a waiter, and stale
 * credits can never free a slot. At most two accepted pieces are in flight. */
static bool video_slot_free(void)
{
    TickType_t start = xTaskGetTickCount(), limit = pdMS_TO_TICKS(WIRE_WAIT_MS);
    for (;;) {
        portENTER_CRITICAL(&s_mux);
        bool room = s_video_sent - s_video_done < PIECE_BUFFERS;
        bool broken = s_broken;
        portEXIT_CRITICAL(&s_mux);
        if (broken) return false;
        if (room) return true;
        TickType_t spent = xTaskGetTickCount() - start;
        if (spent >= limit || xSemaphoreTake(s_done, limit - spent) != pdTRUE) return false;
    }
}

void muse_stackchan_video_frame(int x1, int y1, int x2, int y2, int rows,
    void (*fill)(uint8_t *, int, int, int, void *), void *arg)
{
    bool ok = s_ready && s_gate && s_pixels && s_panel && s_io && s_done && s_display && fill &&
              x1 >= 0 && y1 >= 0 && x2 <= BSP_LCD_H_RES && y2 <= BSP_LCD_V_RES &&
              x2 > x1 && y2 > y1 && rows > 0;
    if (!ok) {
        muse_video_draw_failed();
        return;
    }
    xSemaphoreTake(s_gate, portMAX_DELAY);
    if (!muse_video_draw_current()) {
        xSemaphoreGive(s_gate);
        return;   /* its call or stream changed since it was chosen: nothing drawn, and no fault */
    }
    ok = s_paused && s_stopped && !s_broken && !(s_holders & MUSE_LVGL_HOLD_SCREEN) && wire_idle();
    int stride = (x2 - x1) * 2;
    int piece = rows < PIECE_ROWS ? rows : PIECE_ROWS;
    bool ring = muse_mic_ring_on();
    if (ok) {
        /* Big-endian RGB565 on the same IO. IDF v6.0.3 tx_param and
         * tx_color(command) drain queued transactions: calling draw_bitmap
         * for each 8-row piece would defeat pipelining. Set one window, start
         * RAMWR with the first piece, then data-only tx_color(-1) uses IDF's
         * data-only queue path without another command. Each call ends its
         * SPI transaction/CS; the panel's RAMWR cursor is continued, never
         * reset by per-piece CASET/RASET/RAMWR commands. Each <=PIECE_BYTES
         * call is one transaction and one color-done callback. */
        ok = panel_window(x1, y1, x2, y2);
        portENTER_CRITICAL(&s_mux);
        s_video_sent = s_video_done = 0;
        portEXIT_CRITICAL(&s_mux);
    }
    for (int y = y1; ok && y < y2; y += piece) {
        if (!video_slot_free()) {
            wire_broken();
            ok = false;
            break;
        }
        int h = y2 - y < piece ? y2 - y : piece;
        uint8_t *pixels = s_pixels + (s_video_sent % PIECE_BUFFERS) * PIECE_BYTES;
        /* Filling the next slot overlaps the preceding DMA. No artificial
         * tick delay; blocking for a full pipeline yields to the ISR/audio. */
        fill(pixels, stride, y - y1, h, arg);
        muse_mic_ring_apply_as(ring, pixels, stride, x1, y, x2 - x1, h);
        muse_turn_dot_apply(pixels, stride, x1, y, x2 - x1, h);
        /* Reserve BEFORE the driver can invoke its callback (even inline).
         * After a failed queue call acceptance is not assumed: retain the
         * reservation and both buffers, restart rather than let a late
         * callback release a different frame's slot. */
        portENTER_CRITICAL(&s_mux);
        ++s_video_sent;
        s_wire = WIRE_VIDEO;
        portEXIT_CRITICAL(&s_mux);
        esp_err_t err = esp_lcd_panel_io_tx_color(s_io, y == y1 ? 0x2c : -1, pixels, (size_t)stride * h);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "video color queue refused: %s; buffers retained", esp_err_to_name(err));
            wire_broken();
            ok = false;
        }
    }
    /* draw_frame never returns without a failure report while DMA is using
     * either slot; no wire data left behind. */
    if (ok && !wire_idle()) {
        wire_broken();
        ok = false;
    }
    xSemaphoreGive(s_gate);
    if (!ok) {
        /* To the show task, whose draw this is: it closes only the stream
         * this frame belongs to, never one that replaced it meanwhile. */
        ESP_LOGE(TAG, "video frame not displayed; returning the stream to avatar fallback");
        muse_video_draw_failed();
    }
}
#endif
