/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "muse_touch.h"
#include "muse_input.h"
#include "muse_link.h"
#include "muse_passcode.h"
#include "muse_passcode_ui.h"
#include "muse_touch_script.h"

#include <stdatomic.h>
#include <stdlib.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "esp_timer.h"
#include "muse_touch_log.h"

#if CONFIG_MUSE_VIDEO
#include "muse_video.h"
#endif

/* LVGL reads its pointer every ~30 ms while it runs; quiet this long, it isn't. */
#define LVGL_QUIET_US 100000

static const muse_touch_sink_t *volatile s_sink;
static lv_indev_t *s_indev;
static lv_indev_read_cb_t s_board_read;
static volatile int64_t s_lvgl_read_t;
static volatile bool s_injecting;      /* a bench touch is on: the panel's own samples wait */
static muse_touch_script_t s_press;    /* a bench press on Muse's own screen (muse_touch_press) */
static portMUX_TYPE s_press_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_real;                    /* the last LVGL read was the panel's (no bench press on) */
static bool s_press_wireless;          /* the bench press was armed by a Nordic UART console line */
static bool s_user_down;               /* the last read's finger (the panel's or a bench press) */
static bool s_sink_down;               /* the sink's last sample was a press */
static bool s_held;                    /* a passcode screen took the panel: nothing reaches the sink until a lift */
static muse_touch_ring_t s_downs;      /* recent touch-downs (a call's start/end line counts them) */
/* Checked reads (muse_touch_sample), kept apart for each task that reads:
 * LVGL's own, and the input task's polls while video holds LVGL paused. Around
 * a render handoff both can read; each task's record is written only by that
 * task, so one read's result never lands on another's sample. A record keeps
 * samples and freshness only: whether a read failed is the read's own word
 * (s_report), so it holds for a task with no record too. */
typedef struct {
    TaskHandle_t task;
    muse_touch_sample_t sample;
    uint32_t at;                      /* the read under way: its number, taken before the board's read */
    uint32_t up_at, contact_up;       /* the last checked release; the one before the last down */
    bool down, up_checked, contact_checked, lifted;
} touch_reader_t;
#define TOUCH_READERS 4
static touch_reader_t s_readers[TOUCH_READERS];
static portMUX_TYPE s_readers_mux = portMUX_INITIALIZER_UNLOCKED;
static atomic_uint s_reads;           /* reads begun so far, every task's: one order for arming */

/* A user's touch-down (the panel's, or a bench press: automation behaves like
 * a user): link modes sleep -> ready, through the input task. */
static void user_touch(bool down)
{
    if (down && !s_user_down) {
        muse_input_user_touch();
        muse_touch_ring_add(&s_downs, esp_timer_get_time());
    }
    s_user_down = down;
}

int muse_touch_downs_within(int ms)
{
    return muse_touch_ring_count(&s_downs, esp_timer_get_time(), ms);
}

void muse_touch_set_sink(const muse_touch_sink_t *sink)
{
    s_sink = sink;
}

static bool ui_stream(void)
{
#if CONFIG_MUSE_VIDEO
    return muse_video_ui_active();
#else
    return false;
#endif
}

/* The passcode's screens own LVGL's touches: locked (a UI stream stays held
 * behind the locked face) or a keypad up. They never reach the phone. */
static bool passcode_owns(void)
{
    return muse_passcode_locked() || muse_passcode_ui_covering();
}

bool muse_touch_private(void)
{
    return passcode_owns();
}

/* A passcode screen has the panel: a touch the sink has under way ends at its last point before (one lift), and
 * the finger that's down now stays out after it closes, until it lifts. */
static void hold_back(void)
{
    const muse_touch_sink_t *sink = s_sink;
    s_held = true;
    if (s_sink_down && sink) {
        sink->sample(false, 0, 0);
    }
    s_sink_down = false;
}

static bool (*volatile s_shareable)(void);
static atomic_bool s_lost_pending;   /* a read failed: LVGL's press under way is lost (read_cb) */
/* The prompts' touch order (muse_input_touch_sample) takes each read's showing before the read and its sample after
 * it: two tasks reading the panel (LVGL's, and a direct-video poll while LVGL is paused) must not land a sample read
 * under an older showing after one read under a newer showing, or a lift could be followed by a press seen before
 * it. Each read takes the showing, reads the panel and samples under this lock; one that can't take it in time makes
 * no read (no board read beside the one under way, so no lift and no touch): LVGL's own tells LVGL what its last read
 * did and loses its press (no click, at its real release), any other returns none. NULL until muse_touch_attach: no
 * read yet. */
static SemaphoreHandle_t s_order_lock;
#define ORDER_WAIT_MS 30
/* The board's word on the read under way (muse_touch_read_status): 0 none, 1 ok, 2 failed. Only with the order held:
 * cleared once a read takes it, set from inside the board's read, taken before the read gives it back. */
static uint8_t s_report;
/* What LVGL's own last read told it (read_cb, LVGL's task only): a read of LVGL's that can't take the order, or that
 * the board said failed, tells it the same again, so a finger held across that read stays one press, which its real
 * release ends, or LVGL_LOST_READS such reads in a row (lvgl_unread). */
static bool s_lvgl_down;
static int32_t s_lvgl_x, s_lvgl_y;
/* Reads of LVGL's in a row with nothing it can use, while it was told a press, before that press ends as lost (no
 * click), as muse_lcd_touch_read's MUSE_LCD_TOUCH_LOST_READS. LVGL's task only. */
#define LVGL_LOST_READS 3
static uint8_t s_lvgl_missed;   /* such reads in a row */
static bool s_lvgl_gone;        /* a press they ended, its finger not yet read up: no finger for LVGL until then */

static bool order_take(void)
{
    return !s_order_lock || xSemaphoreTake(s_order_lock, pdMS_TO_TICKS(ORDER_WAIT_MS)) == pdTRUE;
}

static void order_give(bool held)
{
    if (held && s_order_lock) {
        xSemaphoreGive(s_order_lock);
    }
}

/* LVGL's read with nothing it can use (it couldn't take the order, or the board said its read failed): LVGL is told
 * what its last read told it, and its press under way ends as lost (read_panel sets LVGL's wait). The
 * LVGL_LOST_READS-th in a row with a press told ends that press now: RELEASED, with the wait set, is PRESS_LOST and no
 * click. Its finger then stays out until a read that works shows none (s_lvgl_gone), so it starts no new press. */
static void lvgl_unread(lv_indev_data_t *data)
{
    if (s_lvgl_down && ++s_lvgl_missed >= LVGL_LOST_READS) {
        s_lvgl_gone = true;
    }
    data->state = s_lvgl_down && !s_lvgl_gone ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
    data->point.x = s_lvgl_x;
    data->point.y = s_lvgl_y;
}

/* The calling task's record; claim: take a free one if it has none. NULL when
 * all are taken by other tasks: its reads then count as UNKNOWN. */
static touch_reader_t *reader(bool claim)
{
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    touch_reader_t *r = NULL;
    portENTER_CRITICAL(&s_readers_mux);
    for (int i = 0; i < TOUCH_READERS && !r; i++) {
        if (s_readers[i].task == me) r = &s_readers[i];
    }
    for (int i = 0; i < TOUCH_READERS && !r && claim; i++) {
        if (!s_readers[i].task) {
            s_readers[i].task = me;
            r = &s_readers[i];
        }
    }
    portEXIT_CRITICAL(&s_readers_mux);
    return r;
}

/* Before the board's read: its number, taken now so that a control armed while the read is under way
 * (muse_touch_reads) never counts it as one made after the arming. */
static touch_reader_t *read_begin(void)
{
    touch_reader_t *r = reader(true);
    uint32_t n = atomic_fetch_add(&s_reads, 1) + 1;
    if (r) {
        r->at = n;
    }
    return r;
}

/* What the board said about the read it just made (s_report, taken before the order went). */
static muse_touch_sample_t read_kind(uint8_t report)
{
    return report == 1 ? MUSE_TOUCH_SAMPLE_PHYSICAL : MUSE_TOUCH_SAMPLE_UNKNOWN;
}

/* The board said the read it just made failed (muse_touch_read_status): no touch from it for anyone, whichever task
 * read, and LVGL's press under way ends as lost (no click). A board that says nothing: no. */
static bool read_failed(uint8_t report)
{
    return report == 2;
}

void muse_touch_read_status(bool ok)
{
    s_report = ok ? 1 : 2;   /* from inside the board's read, which holds the order (read_panel, muse_touch_poll) */
    if (!ok) {
        muse_input_touch_unread();   /* the prompts' order: the sample that follows counts for nothing */
    }
}

/* One read's kind and level, in its task's record (r: read_begin's, so a release counts from the read's own number).
 * A contact counts as checked from a checked release through checked reads only; anything else spoils it until the
 * next checked release (a failed read reported as a lift is no lift). */
static void note_sample(touch_reader_t *r, muse_touch_sample_t kind, bool down)
{
    if (!r) return;
    bool checked = kind == MUSE_TOUCH_SAMPLE_PHYSICAL;
    r->sample = kind;
    r->lifted = r->down && !down;
    if (down && !r->down) {
        r->contact_up = r->up_at;
        r->contact_checked = checked && r->up_checked;
    } else if (r->down) {
        r->contact_checked = r->contact_checked && checked;
    }
    if (!down) {
        r->up_checked = checked;
        r->up_at = r->at;
    }
    r->down = down;
}

/* A read that couldn't take the order read nothing (r: read_begin's): this task's last read is no checked read, and
 * the contact under way or just lifted no longer counts, now that a read of it saw nothing. No release is made up: a
 * finger down before stays down until a read shows it lifted. */
static void note_no_read(touch_reader_t *r)
{
    if (!r) return;
    r->sample = MUSE_TOUCH_SAMPLE_UNKNOWN;
    r->lifted = false;
    r->contact_checked = false;
}

muse_touch_sample_t muse_touch_sample(void)
{
    const touch_reader_t *r = reader(false);
    return r ? r->sample : MUSE_TOUCH_SAMPLE_UNKNOWN;
}

uint32_t muse_touch_reads(void)
{
    return atomic_load(&s_reads);
}

bool muse_touch_contact_fresh(uint32_t armed)
{
    const touch_reader_t *r = reader(false);
    return r && r->contact_checked && r->sample == MUSE_TOUCH_SAMPLE_PHYSICAL && (r->down || r->lifted) &&
           (int32_t)(r->contact_up - armed) > 0;
}

void muse_touch_set_shareable(bool (*shareable)(void))
{
    s_shareable = shareable;
}

static void feed(const lv_indev_data_t *d)
{
    const muse_touch_sink_t *sink = s_sink;
    bool (*shareable)(void) = s_shareable;
    bool pressed = d->state == LV_INDEV_STATE_PRESSED;
    if (s_held) {
        if (pressed) {
            return;   /* the finger that was on a passcode screen: none of it reaches the sink */
        }
        s_held = false;
    }
    if (!ui_stream() && shareable && !shareable()) {
        return;   /* Settings, a keyboard, the passcode, the menu: nobody else's */
    }
    if (sink && sink->wanted && !s_injecting && sink->wanted()) {
        s_sink_down = pressed;
        sink->sample(pressed, (uint16_t)(d->point.x < 0 ? 0 : d->point.x), (uint16_t)(d->point.y < 0 ? 0 : d->point.y));
    }
}

/* A read of the panel, through the board's. A bench press (muse_touch_press) takes the panel's place while it lasts,
 * for Muse's own screens only. lvgl: LVGL's own read (read_cb), the only one where this code may end LVGL's press as
 * lost; else another task's (muse_touch_read_direct), where it leaves LVGL's input device alone (the board's read
 * callback may still end LVGL's press). False: no touch from it, for anyone: it couldn't take the prompts' order in
 * time and made no read of the panel (a bench press in the panel's place still answers), or the board said its read
 * failed (muse_touch_read_status). */
static bool read_panel(lv_indev_t *indev, lv_indev_data_t *data, bool lvgl)
{
    int64_t now = esp_timer_get_time();
    s_lvgl_read_t = now;
    touch_reader_t *r = read_begin();
    bool ordered = order_take();
    uint8_t report = 0;
    if (ordered) {
        s_report = 0;
        /* The showing before the read: a touch-down after a read with no finger began after it. */
        uint32_t seq = muse_link_prompt_seq();
        s_board_read(indev, data);
        report = s_report;   /* this read's word, before the order goes */
        /* The panel's own reading, whatever a script shows: a scripted lift is no lift of a finger on the glass. A read
         * the board said failed counts for nothing there (muse_touch_read_status). */
        muse_input_touch_sample(data->state == LV_INDEV_STATE_PRESSED, seq);
        if (read_failed(report)) {
            atomic_store(&s_lost_pending, true);   /* before the order goes: no later read can come between */
        }
        order_give(true);
    } else if (!lvgl) {
        data->state = LV_INDEV_STATE_RELEASED;   /* no read of the panel beside the one that has it */
    }
    int x = 0, y = 0;
    portENTER_CRITICAL(&s_press_mux);
    int scripted = muse_touch_script_at(&s_press, now, &x, &y);
    portEXIT_CRITICAL(&s_press_mux);
    if (lvgl) {
        s_real = scripted < 0;   /* LVGL's read's touch (muse_touch_real): the panel's, or a bench press */
    }
    /* Only inside LVGL's own read of this panel (a direct-video poll reads it on another task, LVGL paused): the
     * press under way ends as lost, no click, now or at LVGL's next read after one that failed elsewhere; and so
     * does LVGL's press when its own read couldn't take the order (it read nothing). */
    if (lvgl && scripted < 0 && lv_indev_active() == indev &&
        (atomic_exchange(&s_lost_pending, false) || !ordered)) {
        lv_indev_wait_release(indev);
    }
    if (scripted >= 0) {
        note_sample(r, MUSE_TOUCH_SAMPLE_SYNTHETIC, scripted != 0);
        user_touch(scripted != 0);
        data->state = scripted ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
        data->point.x = (int32_t)x;
        data->point.y = (int32_t)y;
        data->continue_reading = false;
        return true;   /* not the phone's: no sample for the sink */
    }
    if (!ordered) {
        if (lvgl) {
            /* No read of the panel beside the one that has it: LVGL is told what its last read told it, and its press
             * ends as lost (above), so the next read that has the order decides the lift. */
            lvgl_unread(data);
        }
        note_no_read(r);
        return false;
    }
    bool failed = read_failed(report);
    bool finger = data->state == LV_INDEV_STATE_PRESSED;
    /* The finger's, before a UI stream takes it. */
    note_sample(r, read_kind(report), finger);
    if (failed && lvgl) {
        /* LVGL is told what its last read told it, as when its read can't take the order: its press ends as lost
         * (above) and stays lost while the finger stays, until a read that works shows the lift. */
        lvgl_unread(data);
    } else if (lvgl) {
        s_lvgl_missed = 0;
        s_lvgl_gone = s_lvgl_gone && finger;   /* read up: the finger failed reads lost is gone (read_cb) */
    }
    if (!failed) {
        user_touch(finger);   /* a UI stream's touch too: the phone's picture takes it */
    }
    if (passcode_owns()) {
        hold_back();
        return !failed;
    }
    if (!failed) {
        feed(data);   /* a failed read: the sink keeps the touch it has until a read that works */
    }
    if (ui_stream()) {
        data->state = LV_INDEV_STATE_RELEASED;   /* the phone's picture has the touches */
    }
    return !failed;
}

/* LVGL's read, through the board's (muse_touch_attach puts it in the board's place). */
static void read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    read_panel(indev, data, true);
    if (s_lvgl_gone && s_real) {
        data->state = LV_INDEV_STATE_RELEASED;   /* the finger of a press failed reads ended: no new press for it */
    }
    s_lvgl_down = data->state == LV_INDEV_STATE_PRESSED;   /* what LVGL is told: a read without the order repeats it */
    s_lvgl_x = data->point.x;
    s_lvgl_y = data->point.y;
}

bool muse_touch_real(void)
{
    return s_real;
}

bool muse_touch_press_wireless(void)
{
    return !s_real && s_press_wireless;
}

void muse_touch_attach(lv_indev_t *indev)
{
    if (!indev || s_indev) {
        return;
    }
    lv_indev_read_cb_t cb = lv_indev_get_read_cb(indev);
    if (!cb) {
        return;
    }
    static StaticSemaphore_t order_lock;
    s_order_lock = xSemaphoreCreateMutexStatic(&order_lock);
    s_indev = indev;
    s_board_read = cb;
    lv_indev_set_read_cb(indev, read_cb);
}

bool muse_touch_read_direct(bool *down, int32_t *x, int32_t *y)
{
    if (!s_indev) {
        return false;
    }
    lv_indev_data_t d = { .state = LV_INDEV_STATE_RELEASED };
    if (!read_panel(s_indev, &d, false)) {
        return false;
    }
    *down = d.state == LV_INDEV_STATE_PRESSED;
    *x = d.point.x;
    *y = d.point.y;
    return true;
}

void muse_touch_poll(void)
{
    const muse_touch_sink_t *sink = s_sink;
    if (!s_indev || !sink || !sink->wanted || esp_timer_get_time() - s_lvgl_read_t < LVGL_QUIET_US) {
        return;
    }
#if CONFIG_MUSE_VIDEO
    /* Only while the video view holds LVGL paused: with the screen off the
     * touch controller sleeps. */
    if (!muse_video_is_open()) {
        return;
    }
#else
    return;
#endif
    if (!sink->wanted()) {
        return;
    }
    lv_indev_data_t d = { .state = LV_INDEV_STATE_RELEASED };
    touch_reader_t *r = read_begin();
    if (!order_take()) {
        note_no_read(r);
        return;   /* another task's read has the panel: no read beside it */
    }
    s_report = 0;
    uint32_t seq = muse_link_prompt_seq();
    s_board_read(s_indev, &d);
    uint8_t report = s_report;
    bool failed = read_failed(report);
    note_sample(r, read_kind(report), d.state == LV_INDEV_STATE_PRESSED);
    if (!failed) {
        user_touch(d.state == LV_INDEV_STATE_PRESSED);
    }
    muse_input_touch_sample(d.state == LV_INDEV_STATE_PRESSED, seq);   /* a failed read: for nothing (read_panel) */
    if (failed) {
        atomic_store(&s_lost_pending, true);   /* LVGL's press, if any, ends at its next read */
    }
    order_give(true);
    if (passcode_owns()) {
        hold_back();
        return;   /* the lock or a keypad is taking the screen back from the video view */
    }
    if (!failed) {
        feed(&d);   /* as read_panel: a failed read is no touch for the sink */
    }
}

typedef struct {
    int x1, y1, x2, y2, ms;
} inject_t;

static void inject_task(void *arg)
{
    inject_t j = *(inject_t *)arg;
    free(arg);
    const muse_touch_sink_t *sink = s_sink;
    int steps = j.ms / 10 > 0 ? j.ms / 10 : 1;
    for (int i = 0; sink && i <= steps && !passcode_owns(); i++) {   /* a passcode screen ends it */
        int x = j.x1 + (j.x2 - j.x1) * i / steps, y = j.y1 + (j.y2 - j.y1) * i / steps;
        sink->sample(true, (uint16_t)x, (uint16_t)y);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (sink) {
        sink->sample(false, 0, 0);
    }
    s_injecting = false;
    vTaskDelete(NULL);
}

void muse_touch_inject(int x1, int y1, int x2, int y2, int ms)
{
    inject_t *j = malloc(sizeof(*j));
    if (!j) {
        return;
    }
    *j = (inject_t){ x1, y1, x2, y2, ms };
    muse_input_user_touch();   /* the bench's touch, a user's for link modes */
    s_injecting = true;
    if (xTaskCreate(inject_task, "touch_inject", 3072, j, 5, NULL) != pdPASS) {
        s_injecting = false;
        free(j);
    }
}

bool muse_touch_press(int x1, int y1, int x2, int y2, int ms)
{
    if (!s_indev) {
        return false;   /* no touch screen */
    }
    bool wireless = muse_input_line_wireless();
    portENTER_CRITICAL(&s_press_mux);
    muse_touch_script_arm(&s_press, x1, y1, x2, y2, ms, esp_timer_get_time());
    s_press_wireless = wireless;
    portEXIT_CRITICAL(&s_press_mux);
    return true;
}

bool muse_touch_press_path(const int *xs, const int *ys, int n, int ms)
{
    if (!s_indev) {
        return false;
    }
    bool wireless = muse_input_line_wireless();
    portENTER_CRITICAL(&s_press_mux);
    muse_touch_script_arm_path(&s_press, xs, ys, n, ms, esp_timer_get_time());
    s_press_wireless = wireless;
    portEXIT_CRITICAL(&s_press_mux);
    return true;
}

bool muse_touch_tap_obj(lv_obj_t *obj, int ms, muse_touch_gesture_t *g)
{
    if (!obj || !lv_obj_is_visible(obj)) {
        return false;
    }
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    int x = (a.x1 + a.x2) / 2, y = (a.y1 + a.y2) / 2;
    *g = (muse_touch_gesture_t){ x, y, x, y, ms };
    return true;
}

bool muse_touch_slide_obj(lv_obj_t *slider, int value, muse_touch_gesture_t *g)
{
    if (!slider || !lv_obj_is_visible(slider)) {
        return false;
    }
    lv_area_t a;
    lv_obj_get_coords(slider, &a);
    int w = a.x2 - a.x1;
    int lo = lv_slider_get_min_value(slider), hi = lv_slider_get_max_value(slider);
    int now = lv_slider_get_value(slider);
    int from = a.x1 + (hi > lo ? w * (now - lo) / (hi - lo) : 0);
    int to = value <= 0 ? a.x1 - 24 : value >= 100 ? a.x2 + 24 : a.x1 + w * value / 100;
    int y = (a.y1 + a.y2) / 2;
    *g = (muse_touch_gesture_t){ from, y, to, y, MUSE_TOUCH_DRAG_MS };
    return true;
}
