#!/usr/bin/env python3
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""muse_touch.c's reads of the panel from more than one task (LVGL's, and the input task's while LVGL is paused),
the whole unmodified file on fake LVGL and FreeRTOS, each task a thread:

- Each task keeps its own record of its reads (muse_touch_sample, muse_touch_contact_fresh): a read on another task,
  failed or not, never changes the answer; a task past the record limit gets UNKNOWN, never a checked read, and its
  failed read is no touch either.
- A contact counts as fresh only from a checked release read begun after the control armed, and a failed read spoils
  it; a failed read reaches no one as a lift (the prompts' order, the phone's touch sink, a direct reader) and ends
  LVGL's press as lost, only on LVGL's own task.
- Samples reach the prompts' order (muse_input_touch_sample) in the order the panel was read; a read that can't take
  that order in time makes no read of the panel at all. LVGL's own is told what LVGL's last read was, so a finger
  held across it stays one press, ended as lost (no click) by its real release, or by the third such read in a row.
  Either way the reading task's record takes it as no checked read: the contact under way or just lifted is no longer
  fresh, and no lift is made up.
- A press a failed read ends stays ended while its finger stays: LVGL's (told its last read again) and the call
  video's (muse_call.c's poll_video_touch, compiled whole beside this file) start no new press for that finger, and
  its real lift clicks or taps nothing. Reads that keep failing end LVGL's press at the third in a row, the finger
  lifted meanwhile or not; the video's stays ended across a pause in its drawing, and a press LVGL begins in that pause,
  its finger still down when the drawing goes on, ends there without its tap.
"""

import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MUSE = ROOT / "components" / "muse"
REAL = ("muse_touch.c", "muse_touch.h", "muse_touch_script.h", "muse_touch_log.h")

FAKES = {
    "lvgl.h": r"""
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef enum { LV_INDEV_STATE_RELEASED, LV_INDEV_STATE_PRESSED } lv_indev_state_t;
typedef struct { int32_t x, y; } lv_point_t;
typedef struct { struct { int32_t x, y; } point; lv_indev_state_t state; bool continue_reading; } lv_indev_data_t;
typedef struct lv_indev lv_indev_t;
typedef void (*lv_indev_read_cb_t)(lv_indev_t *indev, lv_indev_data_t *data);
struct lv_indev { lv_indev_read_cb_t read_cb; };
typedef struct { int32_t x1, y1, x2, y2; } lv_area_t;
typedef struct lv_obj lv_obj_t;
lv_indev_t *lv_indev_active(void);
void lv_indev_wait_release(lv_indev_t *indev);
lv_indev_read_cb_t lv_indev_get_read_cb(lv_indev_t *indev);
void lv_indev_set_read_cb(lv_indev_t *indev, lv_indev_read_cb_t cb);
bool lv_obj_is_visible(const lv_obj_t *obj);
void lv_obj_get_coords(const lv_obj_t *obj, lv_area_t *area);
int32_t lv_slider_get_value(const lv_obj_t *obj);
int32_t lv_slider_get_min_value(const lv_obj_t *obj);
int32_t lv_slider_get_max_value(const lv_obj_t *obj);
""",
    "freertos/FreeRTOS.h": r"""
#pragma once
#include <pthread.h>
#include <stdint.h>
typedef void *TaskHandle_t;
typedef int BaseType_t;
typedef uint32_t TickType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
typedef struct { pthread_mutex_t mu; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED { PTHREAD_MUTEX_INITIALIZER }
void port_enter(portMUX_TYPE *m);
void port_exit(portMUX_TYPE *m);
#define portENTER_CRITICAL(m) port_enter(m)
#define portEXIT_CRITICAL(m) port_exit(m)
""",
    "freertos/semphr.h": r"""
#pragma once
#include "freertos/FreeRTOS.h"
typedef struct { int unused; } StaticSemaphore_t;
typedef StaticSemaphore_t *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buffer);
BaseType_t xSemaphoreTake(SemaphoreHandle_t lock, TickType_t wait);
BaseType_t xSemaphoreGive(SemaphoreHandle_t lock);
""",
    "freertos/task.h": r"""
#pragma once
#include "freertos/FreeRTOS.h"
TaskHandle_t xTaskGetCurrentTaskHandle(void);
BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack, void *arg, unsigned prio, TaskHandle_t *task);
void vTaskDelay(TickType_t ticks);
void vTaskDelete(TaskHandle_t task);
""",
    "esp_timer.h": "#pragma once\n#include <stdint.h>\nint64_t esp_timer_get_time(void);\n",
    "sdkconfig.h": "#pragma once\n#define CONFIG_MUSE_VIDEO 1\n",
    "muse_video.h": "#pragma once\n#include <stdbool.h>\nbool muse_video_ui_active(void);\nbool muse_video_is_open(void);\n",
    "muse_input.h": r"""
#pragma once
#include <stdbool.h>
#include <stdint.h>
void muse_input_user_touch(void);
void muse_input_touch_sample(bool down, uint32_t seq);
void muse_input_touch_unread(void);
bool muse_input_line_wireless(void);
""",
    "muse_link.h": "#pragma once\n#include <stdint.h>\nuint32_t muse_link_prompt_seq(void);\n",
    "muse_passcode.h": "#pragma once\n#include <stdbool.h>\nbool muse_passcode_locked(void);\n",
    "muse_passcode_ui.h": "#pragma once\n#include <stdbool.h>\nbool muse_passcode_ui_covering(void);\n",
}

HARNESS = r"""
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "muse_touch.c"

/* Each thread is a task: its handle, its own address. */
static _Thread_local int task_self;
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return &task_self; }
BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack, void *arg, unsigned prio, TaskHandle_t *task)
{
    (void)fn; (void)name; (void)stack; (void)arg; (void)prio; (void)task;
    return pdFALSE;   /* the bench's injected touch: not here */
}
void vTaskDelay(TickType_t ticks) { (void)ticks; }
void vTaskDelete(TaskHandle_t task) { (void)task; }

/* Milestones: every interleaving below is pinned by them, none by the clock. */
static pthread_mutex_t gate = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t gate_cv = PTHREAD_COND_INITIALIZER;
static int stage;
static void set_stage(int n) { pthread_mutex_lock(&gate); stage = n; pthread_cond_broadcast(&gate_cv); pthread_mutex_unlock(&gate); }
static void wait_stage(int n) { pthread_mutex_lock(&gate); while (stage < n) pthread_cond_wait(&gate_cv, &gate); pthread_mutex_unlock(&gate); }

/* A read's tail: once it has given the prompts' order back, before its result is noted in its task's record. */
static _Thread_local void (*after_order)(void);
void port_enter(portMUX_TYPE *m) { pthread_mutex_lock(&m->mu); }
void port_exit(portMUX_TYPE *m)
{
    pthread_mutex_unlock(&m->mu);
    if (m == &s_press_mux && after_order) {
        void (*f)(void) = after_order;
        after_order = NULL;
        f();
    }
}

/* muse_touch.c's order lock (muse_touch_attach's): a take while another task holds it waits for it (order_waiting
 * tells the holder), or with order_refuse times out at once, as one whose ORDER_WAIT_MS ran out. */
static StaticSemaphore_t *order_obj;
static pthread_mutex_t order_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t order_cv = PTHREAD_COND_INITIALIZER;
static bool order_held, order_waiting, order_refuse;
static _Thread_local int takes_refused;
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buffer) { order_obj = buffer; return buffer; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t lock, TickType_t wait)
{
    assert(lock && lock == order_obj && wait == pdMS_TO_TICKS(ORDER_WAIT_MS));
    pthread_mutex_lock(&order_mu);
    if (order_held && order_refuse) {
        pthread_mutex_unlock(&order_mu);
        takes_refused++;
        return pdFALSE;
    }
    while (order_held) {
        order_waiting = true;
        pthread_cond_broadcast(&order_cv);
        pthread_cond_wait(&order_cv, &order_mu);
    }
    order_held = true;
    order_waiting = false;
    pthread_mutex_unlock(&order_mu);
    return pdTRUE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t lock)
{
    assert(lock == order_obj);
    pthread_mutex_lock(&order_mu);
    assert(order_held);
    order_held = false;
    pthread_cond_broadcast(&order_cv);
    pthread_mutex_unlock(&order_mu);
    return pdTRUE;
}
static void wait_order_waiting(void)
{
    pthread_mutex_lock(&order_mu);
    while (!order_waiting) pthread_cond_wait(&order_cv, &order_mu);
    pthread_mutex_unlock(&order_mu);
}
static void refuse_order(bool on) { pthread_mutex_lock(&order_mu); order_refuse = on; pthread_mutex_unlock(&order_mu); }

static _Atomic int64_t clock_us = 1000000;
int64_t esp_timer_get_time(void) { return atomic_load(&clock_us); }

/* The prompts' order, as muse_input.c keeps it: one unread flag, from a board's read to the sample after it. */
static _Atomic uint32_t prompt_seq = 5;
uint32_t muse_link_prompt_seq(void) { return atomic_load(&prompt_seq); }
static bool touch_unread;
void muse_input_touch_unread(void) { touch_unread = true; }
static pthread_mutex_t log_mu = PTHREAD_MUTEX_INITIALIZER;
static struct { bool down; uint32_t seq; } sample_log[64];
static int samples_logged, samples_unread;
static _Thread_local int my_samples, my_unread, my_fed;   /* this task's reads: sampled, counted for nothing, fed */
void muse_input_touch_sample(bool down, uint32_t seq)
{
    pthread_mutex_lock(&log_mu);
    if (touch_unread) {
        touch_unread = false;
        samples_unread++;
        my_unread++;
    } else if (samples_logged < 64) {
        sample_log[samples_logged].down = down;
        sample_log[samples_logged].seq = seq;
        samples_logged++;
        my_samples++;
    }
    pthread_mutex_unlock(&log_mu);
}
void muse_input_user_touch(void) {}
bool muse_input_line_wireless(void) { return false; }
bool muse_passcode_locked(void) { return false; }
bool muse_passcode_ui_covering(void) { return false; }
bool muse_video_ui_active(void) { return false; }
bool muse_video_is_open(void) { return true; }   /* the video view holds LVGL paused: muse_touch_poll reads */

/* The phone's touch sink: it takes every touch muse_touch hands it. */
static bool sink_wanted(void) { return true; }
static void sink_sample(bool pressed, uint16_t x, uint16_t y) { (void)pressed; (void)x; (void)y; my_fed++; }
static const muse_touch_sink_t sink = { sink_wanted, sink_sample };

/* The board's LVGL read callback, one that reports each read (muse_touch_read_status). What each task's next read
 * finds: a finger down, or no answer (a failed read, which reports no finger). in_read runs inside the read, with
 * the prompts' order held. */
static _Thread_local bool finger, failing;
static _Thread_local void (*in_read)(void);
static _Thread_local int board_reads;
static atomic_int all_board_reads;
static void board_read(lv_indev_t *indev, lv_indev_data_t *d)
{
    (void)indev;
    board_reads++;
    atomic_fetch_add(&all_board_reads, 1);
    muse_touch_read_status(!failing);
    d->state = finger && !failing ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
    d->point.x = 10;
    d->point.y = 20;
    if (in_read) {
        void (*f)(void) = in_read;
        in_read = NULL;
        f();
    }
}

/* LVGL 9's active input device is one global, set while LVGL's task processes it: any task reads the same value.
 * Only LVGL's task may end its press (lv_indev_wait_release writes that device). */
static lv_indev_t panel = { board_read };
static lv_indev_t *_Atomic lvgl_active;
static pthread_t lvgl_thread;
static atomic_bool lvgl_thread_set;
static atomic_int wait_releases;
/* LVGL 9.6's pointer, as far as its presses and clicks go (lv_indev.c, indev_proc_press/indev_proc_release): a read
 * pressed after one released starts a press; a released read ends it with a click, unless lv_indev_wait_release()
 * came first: then reads pressed are ignored and the next released one ends it with no click. LVGL's task only. */
static bool lv_down, lv_wait;
static int lv_presses, lv_clicks, lv_lost;
static void lv_process(const lv_indev_data_t *d)
{
    if (lv_wait) {
        if (d->state == LV_INDEV_STATE_RELEASED) {
            lv_lost += lv_down;
            lv_wait = lv_down = false;
        }
    } else if (d->state == LV_INDEV_STATE_PRESSED && !lv_down) {
        lv_down = true;
        lv_presses++;
    } else if (d->state == LV_INDEV_STATE_RELEASED && lv_down) {
        lv_down = false;
        lv_clicks++;
    }
}
lv_indev_t *lv_indev_active(void) { return atomic_load(&lvgl_active); }
void lv_indev_wait_release(lv_indev_t *indev)
{
    assert(indev == &panel && atomic_load(&lvgl_thread_set) && pthread_equal(pthread_self(), lvgl_thread));
    atomic_fetch_add(&wait_releases, 1);
    lv_wait = true;
}
lv_indev_read_cb_t lv_indev_get_read_cb(lv_indev_t *indev) { return indev->read_cb; }
void lv_indev_set_read_cb(lv_indev_t *indev, lv_indev_read_cb_t cb) { indev->read_cb = cb; }
bool lv_obj_is_visible(const lv_obj_t *obj) { (void)obj; return false; }
void lv_obj_get_coords(const lv_obj_t *obj, lv_area_t *area) { (void)obj; memset(area, 0, sizeof(*area)); }
int32_t lv_slider_get_value(const lv_obj_t *obj) { (void)obj; return 0; }
int32_t lv_slider_get_min_value(const lv_obj_t *obj) { (void)obj; return 0; }
int32_t lv_slider_get_max_value(const lv_obj_t *obj) { (void)obj; return 100; }

/* LVGL's own read (its task, with its active device set), and another task's (muse_touch_read_direct). */
static void lvgl_read(bool down, bool fails, lv_indev_data_t *d)
{
    finger = down;
    failing = fails;
    memset(d, 0, sizeof(*d));
    lvgl_thread = pthread_self();
    atomic_store(&lvgl_thread_set, true);
    atomic_store(&lvgl_active, &panel);
    panel.read_cb(&panel, d);
    lv_process(d);
    atomic_store(&lvgl_active, NULL);
}
static bool direct_read(bool down, bool fails, bool *pressed)
{
    finger = down;
    failing = fails;
    int32_t x = -1, y = -1;
    bool read = muse_touch_read_direct(pressed, &x, &y);
    assert(!read || (x == 10 && y == 20));
    return read;
}
static void run(void *(*first)(void *), void *(*second)(void *))
{
    pthread_t a, b;
    pthread_create(&a, NULL, first, NULL);
    pthread_create(&b, NULL, second, NULL);
    pthread_join(a, NULL);
    pthread_join(b, NULL);
}

static uint32_t armed;
static atomic_int claimed;   /* tasks done with their reads, still alive */

/* Records: LVGL's task and the input task, each read's result in its own task's record. */
static void pause_after_order(void) { set_stage(2); wait_stage(3); }
static void *records_lvgl(void *u)
{
    (void)u;
    lv_indev_data_t d;
    lvgl_read(false, false, &d);   /* a checked lift */
    assert(my_samples == 1 && my_fed == 1);
    set_stage(1);
    after_order = pause_after_order;   /* the input task reads well while this read's word waits to be noted */
    lvgl_read(true, true, &d);   /* the controller doesn't answer */
    assert(d.state == LV_INDEV_STATE_RELEASED);
    assert(my_samples == 1 && my_unread == 1 && my_fed == 1);   /* no lift for the prompts or the phone */
    assert(atomic_load(&wait_releases) == 1);                   /* no click for LVGL */
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_UNKNOWN);   /* its own read's word, not the other task's */
    assert(!muse_touch_contact_fresh(armed));
    set_stage(4);
    wait_stage(5);
    lvgl_read(true, false, &d);   /* a finger down, but no checked lift since the arming */
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_PHYSICAL && !muse_touch_contact_fresh(armed));
    lvgl_read(false, false, &d);
    lvgl_read(true, false, &d);
    assert(muse_touch_contact_fresh(armed));
    set_stage(6);
    wait_stage(7);
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_PHYSICAL && muse_touch_contact_fresh(armed));   /* unmoved by it */
    lvgl_read(false, false, &d);
    assert(muse_touch_contact_fresh(armed));   /* the contact this read lifted */
    assert(atomic_load(&wait_releases) == 2);   /* the input task's failed read: LVGL's press ends at its own read */
    lvgl_read(false, false, &d);
    assert(!muse_touch_contact_fresh(armed));   /* a later lift read lifted nothing */
    assert(my_samples == 6 && my_unread == 1);
    atomic_fetch_add(&claimed, 1);
    wait_stage(9);   /* alive, its record held, until the end */
    return NULL;
}
static void *records_input(void *u)
{
    (void)u;
    bool down = true;
    wait_stage(1);
    armed = muse_touch_reads();
    assert(direct_read(false, false, &down) && !down);   /* a checked lift after the arming */
    wait_stage(2);
    assert(direct_read(true, false, &down) && down);     /* its own, fully: a checked down */
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_PHYSICAL && muse_touch_contact_fresh(armed));
    set_stage(3);
    wait_stage(4);
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_PHYSICAL && muse_touch_contact_fresh(armed));
    set_stage(5);
    wait_stage(6);
    assert(!direct_read(false, true, &down));   /* mid-contact the read fails: no lift for anyone */
    assert(my_samples == 2 && my_unread == 1 && my_fed == 2);
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_UNKNOWN && !muse_touch_contact_fresh(armed));   /* spoiled */
    set_stage(7);
    atomic_fetch_add(&claimed, 1);
    wait_stage(9);
    return NULL;
}
static void *records_claim(void *u)
{
    (void)u;
    bool down = false;
    assert(direct_read(false, false, &down));
    atomic_fetch_add(&claimed, 1);
    wait_stage(9);
    return NULL;
}
static void *records_fifth(void *u)   /* every record taken by a live task: this one has none */
{
    (void)u;
    bool down = true;
    uint32_t at = muse_touch_reads();
    assert(direct_read(false, false, &down) && !down && my_fed == 1);
    assert(!direct_read(false, true, &down) && my_fed == 1);   /* a failed read: no touch, record or not */
    assert(direct_read(true, false, &down) && down && my_fed == 2);   /* its touches still read */
    assert(my_samples == 2 && my_unread == 1);         /* the prompts' order takes them, a failed one for nothing */
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_UNKNOWN && !muse_touch_contact_fresh(at));   /* never as checked */
    return NULL;
}
static void records(void)
{
    pthread_t a, b, c[2], e;
    pthread_create(&a, NULL, records_lvgl, NULL);
    pthread_create(&b, NULL, records_input, NULL);
    for (int i = 0; i < 2; i++) pthread_create(&c[i], NULL, records_claim, NULL);
    while (atomic_load(&claimed) < 4) sched_yield();
    pthread_create(&e, NULL, records_fifth, NULL);
    pthread_join(e, NULL);
    set_stage(9);
    pthread_join(a, NULL);
    pthread_join(b, NULL);
    for (int i = 0; i < 2; i++) pthread_join(c[i], NULL);
    assert(muse_touch_reads() == 15);   /* every read counts, a failed one too */
}

/* Order a: the input task reads the finger down under showing 5 and holds its read; a prompt shows (6) and LVGL reads
 * the finger lifted. The prompts see the down before the lift, never a lift under 6 then a press seen under 5. */
static void a_held(void) { set_stage(1); wait_order_waiting(); }
static void *a_input(void *u) { (void)u; bool down = false; in_read = a_held; assert(direct_read(true, false, &down) && down); return NULL; }
static void *a_lvgl(void *u)
{
    (void)u;
    wait_stage(1);
    atomic_store(&prompt_seq, 6);
    lv_indev_data_t d;
    lvgl_read(false, false, &d);
    return NULL;
}

/* Order b: the input task's own read fails while LVGL waits to read the lift. The failed read counts for nothing,
 * returns no touch, and its loss is LVGL's before LVGL's next read can run: that read ends the press as lost. */
static void b_after(void) { wait_stage(3); }
static void b_held(void) { set_stage(2); wait_order_waiting(); after_order = b_after; }
static void *b_input(void *u)
{
    (void)u;
    bool down = true;
    in_read = b_held;
    assert(!direct_read(true, true, &down));
    assert(my_unread == 1 && my_samples == 0 && my_fed == 0);
    return NULL;
}
static void *b_lvgl(void *u)
{
    (void)u;
    wait_stage(2);
    lv_indev_data_t d;
    lvgl_read(false, false, &d);
    assert(atomic_load(&wait_releases) == 1 && !atomic_load(&s_lost_pending));
    set_stage(3);
    return NULL;
}

/* Timeout c: a finger held on LVGL's press while LVGL's read can't take the order in time. That read reads nothing
 * (no board read beside the input task's) and samples nothing; LVGL is told its last read again (the finger down, at
 * its point) and its press ends as lost: no click and no new press while the finger stays, and its real release ends
 * it with no click. The read that saw nothing leaves LVGL's task no checked read and its contact no longer fresh, with
 * no lift made up. The next touch is a whole tap, and a fresh contact again. */
static void c_held(void) { set_stage(2); wait_stage(3); }
static void *c_input(void *u)
{
    (void)u;
    bool down = false;
    wait_stage(1);
    in_read = c_held;
    assert(direct_read(true, false, &down) && down);
    return NULL;
}
static void *c_lvgl(void *u)
{
    (void)u;
    lv_indev_data_t d;
    armed = muse_touch_reads();
    lvgl_read(false, false, &d);   /* a checked lift after the arming */
    lvgl_read(true, false, &d);    /* a finger down: LVGL's press, a fresh contact */
    assert(d.state == LV_INDEV_STATE_PRESSED && lv_presses == 1 && muse_touch_contact_fresh(armed));
    set_stage(1);
    wait_stage(2);
    refuse_order(true);
    lvgl_read(true, false, &d);   /* the input task's read has the order */
    assert(takes_refused == 1 && board_reads == 2 && my_samples == 2 && my_unread == 0 && my_fed == 2);
    assert(d.state == LV_INDEV_STATE_PRESSED && d.point.x == 10 && d.point.y == 20);   /* LVGL's last read, again */
    assert(atomic_load(&wait_releases) == 1 && lv_presses == 1 && !lv_clicks && !lv_lost);
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_UNKNOWN && !muse_touch_contact_fresh(armed));
    refuse_order(false);
    set_stage(3);
    lvgl_read(true, false, &d);   /* the finger still down: nothing for LVGL */
    assert(d.state == LV_INDEV_STATE_PRESSED && lv_presses == 1 && !lv_clicks && !lv_lost);
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_PHYSICAL && !muse_touch_contact_fresh(armed));
    lvgl_read(false, false, &d);   /* its real release: the press ends with no click */
    assert(lv_presses == 1 && !lv_clicks && lv_lost == 1 && !muse_touch_contact_fresh(armed));
    lvgl_read(true, false, &d);
    assert(muse_touch_contact_fresh(armed));
    lvgl_read(false, false, &d);
    assert(lv_presses == 2 && lv_clicks == 1 && lv_lost == 1 && atomic_load(&wait_releases) == 1);
    return NULL;
}

/* Timeout d: the input task's reads can't take the order while LVGL's read holds it: the input task's poll reads
 * nothing and a direct read returns false; neither touches LVGL's press. The poll that saw nothing leaves the input
 * task no checked read, and the contact its last read lifted no longer counts. */
static void d_held(void) { atomic_fetch_add(&clock_us, LVGL_QUIET_US); set_stage(6); wait_stage(7); }
static void *d_lvgl(void *u)
{
    (void)u;
    lv_indev_data_t d;
    wait_stage(5);   /* the input task's own reads first */
    in_read = d_held;
    lvgl_read(true, false, &d);
    assert(d.state == LV_INDEV_STATE_PRESSED);
    return NULL;
}
static void *d_input(void *u)
{
    (void)u;
    bool down = false;
    armed = muse_touch_reads();
    assert(direct_read(false, false, &down) && direct_read(true, false, &down) && direct_read(false, false, &down));
    /* The contact its last read lifted: fresh. */
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_PHYSICAL && muse_touch_contact_fresh(armed));
    set_stage(5);
    wait_stage(6);
    refuse_order(true);
    muse_touch_poll();
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_UNKNOWN && !muse_touch_contact_fresh(armed));
    assert(!direct_read(true, false, &down));
    assert(takes_refused == 2 && board_reads == 3 && my_samples == 3 && my_fed == 3);
    assert(atomic_load(&wait_releases) == 0);
    refuse_order(false);
    set_stage(7);
    return NULL;
}

/* Arming e: a control arms on another task after a lift was read but before that read's result is noted. The lift
 * counts as read before the arming, so the touch after it is no fresh contact; a lift read after the arming is. */
static void e_arm_now(void) { set_stage(1); wait_stage(2); }
static void *e_lvgl(void *u)
{
    (void)u;
    lv_indev_data_t d;
    after_order = e_arm_now;
    lvgl_read(false, false, &d);
    lvgl_read(true, false, &d);
    assert(muse_touch_sample() == MUSE_TOUCH_SAMPLE_PHYSICAL && !muse_touch_contact_fresh(armed));
    lvgl_read(false, false, &d);
    lvgl_read(true, false, &d);
    assert(muse_touch_contact_fresh(armed));
    return NULL;
}
static void *e_arm(void *u) { (void)u; wait_stage(1); armed = muse_touch_reads(); set_stage(2); return NULL; }

/* Failed f: a finger held on LVGL's press while the board says one read failed (reporting no finger). LVGL is told its
 * last read again (the finger down, at its point) and its press ends as lost: no new press while the finger stays,
 * and its real release ends it with no click. The next touch is a whole tap. Reads that keep failing end the press at
 * the third in a row, as lost with no click, whether the finger lifted meanwhile or not; a finger still down when reads
 * work again starts no press, and its lift clicks nothing. */
static void f_lvgl(void)
{
    lv_indev_data_t d;
    lvgl_read(true, false, &d);   /* a finger down: LVGL's press */
    assert(d.state == LV_INDEV_STATE_PRESSED && lv_presses == 1);
    lvgl_read(true, true, &d);    /* the controller doesn't answer */
    assert(d.state == LV_INDEV_STATE_PRESSED && d.point.x == 10 && d.point.y == 20);   /* LVGL's last read, again */
    assert(atomic_load(&wait_releases) == 1 && lv_presses == 1 && !lv_clicks && !lv_lost);
    lvgl_read(true, false, &d);   /* the finger still down: nothing for LVGL */
    assert(lv_presses == 1 && !lv_clicks && !lv_lost);
    lvgl_read(false, false, &d);   /* its real release: the press ends with no click */
    assert(lv_presses == 1 && !lv_clicks && lv_lost == 1);
    lvgl_read(true, false, &d);
    lvgl_read(false, false, &d);
    assert(lv_presses == 2 && lv_clicks == 1 && lv_lost == 1 && atomic_load(&wait_releases) == 1);
    lvgl_read(true, false, &d);    /* a press, then reads that fail on past its lift */
    lvgl_read(true, true, &d);
    lvgl_read(false, true, &d);    /* lifted meanwhile: LVGL is still told the finger is down */
    assert(d.state == LV_INDEV_STATE_PRESSED && lv_presses == 3 && lv_clicks == 1 && lv_lost == 1);
    lvgl_read(false, true, &d);    /* the third in a row: released, so the press ends as lost */
    assert(d.state == LV_INDEV_STATE_RELEASED && lv_presses == 3 && lv_clicks == 1 && lv_lost == 2);
    lvgl_read(false, false, &d);
    lvgl_read(true, false, &d);
    lvgl_read(false, false, &d);
    assert(lv_presses == 4 && lv_clicks == 2 && lv_lost == 2);
    lvgl_read(true, false, &d);    /* a press, then three failed reads with the finger held */
    lvgl_read(true, true, &d);
    lvgl_read(true, true, &d);
    lvgl_read(true, true, &d);
    assert(d.state == LV_INDEV_STATE_RELEASED && lv_presses == 5 && lv_clicks == 2 && lv_lost == 3);
    lvgl_read(true, false, &d);    /* reads work again, the finger still down: no new press */
    lvgl_read(true, false, &d);
    assert(d.state == LV_INDEV_STATE_RELEASED && lv_presses == 5);
    lvgl_read(false, false, &d);   /* its lift clicks nothing */
    assert(lv_presses == 5 && lv_clicks == 2 && lv_lost == 3);
    lvgl_read(true, false, &d);
    lvgl_read(false, false, &d);
    assert(lv_presses == 6 && lv_clicks == 3 && lv_lost == 3 && atomic_load(&wait_releases) == 7);
}

/* Call video h: muse_call.c's poll of the panel while a live call's video draws (poll.c, through
 * muse_touch_read_direct). A press one failed read ends goes without its tap; its finger, still down at the reads that
 * follow, starts no new press, also when the video pauses its drawing (LVGL has the panel) and draws again in the same
 * call, and its real lift taps nothing. A press LVGL begins in that pause, its finger still down when the drawing goes
 * on, ends there without its tap: LVGL's release, at the next pause, taps nothing. The next touch is a whole tap. */
void video_poll(void);
bool video_press_down(void);
void video_drawing(bool on);
void video_lvgl_pressed(void);
void video_lvgl_released(void);
extern int video_presses, video_taps;
static void video_read(bool down, bool fails) { finger = down; failing = fails; video_poll(); }
static void h_video(void)
{
    video_read(true, false);    /* a finger on the call's video: a press */
    video_read(true, true);     /* the controller doesn't answer: the press ends without its tap */
    assert(video_presses == 1 && !video_press_down() && !video_taps);
    video_drawing(false);       /* the drawing pauses */
    video_read(true, false);
    video_lvgl_pressed();       /* LVGL, which has the panel, starts a press */
    video_drawing(true);        /* and goes on, the finger still down */
    video_read(true, false);
    video_read(true, false);
    assert(video_presses == 1 && !video_press_down());   /* LVGL's press ended too */
    video_read(false, false);   /* its real lift */
    assert(video_presses == 1 && !video_taps);
    video_drawing(false);       /* the next pause: LVGL reads the release */
    video_lvgl_released();
    video_drawing(true);
    assert(!video_taps);
    video_read(true, false);
    video_read(false, false);
    assert(video_presses == 2 && video_taps == 1);
}

/* One case per process: its tasks are the only readers its records ever see. */
int main(int argc, char **argv)
{
    assert(argc == 2);
    muse_touch_set_sink(&sink);
    muse_touch_attach(&panel);
    assert(order_obj && panel.read_cb == read_cb);
    const char *c = argv[1];
    if (!strcmp(c, "records")) {
        records();
    } else if (!strcmp(c, "a")) {
        run(a_input, a_lvgl);
        assert(samples_logged == 2 && sample_log[0].down && sample_log[0].seq == 5 && !sample_log[1].down &&
               sample_log[1].seq == 6 && !atomic_load(&wait_releases));
    } else if (!strcmp(c, "b")) {
        run(b_input, b_lvgl);
        assert(samples_logged == 1 && !sample_log[0].down && samples_unread == 1);   /* LVGL's lift only */
    } else if (!strcmp(c, "c")) {
        run(c_input, c_lvgl);
        assert(samples_logged == 7 && atomic_load(&all_board_reads) == 7);   /* every read but the one without the order */
    } else if (!strcmp(c, "d")) {
        run(d_input, d_lvgl);
        assert(samples_logged == 4 && sample_log[3].down && atomic_load(&all_board_reads) == 4);   /* LVGL's last */
    } else if (!strcmp(c, "e")) {
        run(e_arm, e_lvgl);
    } else if (!strcmp(c, "f")) {
        f_lvgl();
    } else if (!strcmp(c, "h")) {
        h_video();
    } else {
        return 2;
    }
    printf("PASS %s\n", c);
    return 0;
}
"""

# muse_call.c's poll of the panel during a live call's video, whole, in a file of its own as in the firmware (it reaches
# muse_touch only through muse_touch_read_direct). Its callees at their least: a call whose video draws (or pauses its
# drawing), and a press whose lift taps only while that press is under way (press_up's own check). LVGL's PRESSED and
# RELEASED, while the drawing pauses, start and end the same press (on_touch's press_down and press_up).
POLL = r"""
#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"
#include "muse_touch.h"
#include "sdkconfig.h"
enum { MUSE_CALL_NONE, MUSE_CALL_LIVE };
static lv_indev_t touch_indev;
static lv_indev_t *s_touch = &touch_indev;
static struct { bool down; } s_press;
int video_presses, video_taps;
static int call_phase(void) { return MUSE_CALL_LIVE; }
static bool drawing = true;   /* the video draws (LVGL paused), or pauses and LVGL has the panel */
static bool muse_video_drawing(void) { return drawing; }
static void muse_state_poke(void) {}
static void press_down(int x, int y, bool talk_surface, bool lvgl)
{
    (void)x; (void)y; (void)talk_surface;
    s_press.down = true;
    video_presses += !lvgl;   /* the video's own presses */
}
static void press_move(int x, int y) { (void)x; (void)y; }
static void press_up(int x, int y)
{
    (void)x; (void)y;
    if (s_press.down) {
        s_press.down = false;
        video_taps++;
    }
}
@POLL_VIDEO_TOUCH@
void video_poll(void) { poll_video_touch(); }
bool video_press_down(void) { return s_press.down; }
void video_drawing(bool on) { drawing = on; }
void video_lvgl_pressed(void) { press_down(10, 20, false, true); }
void video_lvgl_released(void) { press_up(10, 20); }
"""


def poll_video_touch() -> str:
    call = (MUSE / "muse_call.c").read_text()
    start = call.index("static void poll_video_touch(void)\n{")
    return call[start:call.index("\n}\n", start) + 3]


class TouchReadsFromTwoTasks(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cc = shlex.split(os.environ.get("CC", "cc"))
        if not cc or shutil.which(cc[0]) is None:
            raise unittest.SkipTest("C compiler not available")
        cls.tmp = tempfile.TemporaryDirectory(prefix="muse-touch-")
        cls.addClassCleanup(cls.tmp.cleanup)
        d = Path(cls.tmp.name)
        for name in REAL:
            shutil.copyfile(MUSE / name, d / name)   # byte-identical: its includes resolve to the fakes beside it
        for name, text in FAKES.items():
            (d / name).parent.mkdir(parents=True, exist_ok=True)
            (d / name).write_text(text)
        (d / "h.c").write_text(HARNESS)
        (d / "poll.c").write_text(POLL.replace("@POLL_VIDEO_TOUCH@", poll_video_touch()))
        cls.exe = d / "h"
        r = subprocess.run([*cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-pthread", *sanitizer_flags(),
                            "-I", str(d), str(d / "h.c"), str(d / "poll.c"), "-o", str(cls.exe)],
                           capture_output=True, text=True)
        if r.returncode:
            raise AssertionError(r.stdout + r.stderr)

    def run_case(self, case: str) -> None:
        r = subprocess.run([str(self.exe), case], capture_output=True, text=True, timeout=60)   # a watchdog only
        self.assertEqual(r.returncode, 0, (case, r.stdout + r.stderr))
        self.assertIn(f"PASS {case}", r.stdout)

    def test_each_task_keeps_its_own_record_and_one_past_the_limit_is_never_checked(self) -> None:
        self.run_case("records")

    def test_samples_reach_the_prompts_in_the_order_of_their_reads(self) -> None:
        for case in ("a", "b"):
            with self.subTest(case=case):
                self.run_case(case)

    def test_a_read_that_cannot_take_the_order_reads_nothing(self) -> None:
        for case in ("c", "d"):
            with self.subTest(case=case):
                self.run_case(case)

    def test_a_control_armed_during_a_read_never_counts_that_read_as_after_it(self) -> None:
        self.run_case("e")

    def test_a_press_a_failed_read_ends_stays_ended_until_its_finger_lifts(self) -> None:
        for case in ("f", "h"):
            with self.subTest(case=case):
                self.run_case(case)


if __name__ == "__main__":
    unittest.main()
