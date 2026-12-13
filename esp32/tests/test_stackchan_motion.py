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

"""Stack-Chan's servo writer, stall handling, motion task and power-offs, from
board_m5stack_stackchan.c, compiled on the host against a fake servo bus and
LED expander.

The motion task runs on its own thread, one loop at a time: each of its
vTaskDelay()s hands control back to the test, which lets it take the next
loop. The fake bus records every servo frame and LED write, and which thread
sent it."""

import os
import re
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
BOARD = ROOT / "components/muse/boards/board_m5stack_stackchan.c"
POLICY = ROOT / "components/muse/muse_battery_policy.h"


def function(source: str, name: str) -> str:
    match = re.search(r"^static [\w \*]+?\b" + name + r"\([^;{]*\)\s*\{", source, re.M)
    if not match:
        raise AssertionError(f"{name} not found in {BOARD.name}")
    pos, depth = match.end(), 1
    while depth:
        depth += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[match.start():pos]


HEADER = r"""
#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_TIMEOUT 0x107
#define ESP_ERR_NO_MEM 0x101
#define ESP_LOGI(tag, ...) ((void)(tag))
#define ESP_LOGW(tag, ...) ((void)(tag))
#define ESP_LOGE(tag, ...) ((void)(tag))
#define ESP_LOGD(tag, ...) ((void)(tag))
#define ESP_RETURN_ON_FALSE(c, e, tag, ...) do { if (!(c)) return (e); } while (0)
#define ESP_RETURN_ON_ERROR(x, tag, ...) do { esp_err_t err_ = (x); if (err_ != ESP_OK) return err_; } while (0)
typedef int uart_port_t;
#define UART_NUM_1 1
typedef int gpio_num_t;
#define GPIO_NUM_6 6
#define GPIO_NUM_7 7
typedef unsigned TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define pdTRUE 1
#define portMAX_DELAY 0xffffffffu
typedef void *TaskHandle_t;
typedef void *esp_codec_dev_handle_t;
typedef void *i2c_master_dev_handle_t;
typedef enum { MUSE_MODE_BOOT, MUSE_MODE_IDLE, MUSE_MODE_LISTENING, MUSE_MODE_THINKING,
               MUSE_MODE_SPEAKING, MUSE_MODE_OFF } muse_mode_t;
typedef struct { bool usb; int battery_pct, battery_mv; } muse_power_t;

/* The clock: real time, or (g_fake) only what waits and a case's own steps move it by. */
static bool g_fake;
static int64_t g_now;
static int64_t esp_timer_get_time(void) {
    if (g_fake) return g_now;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

#define CONFIG_MUSE_GADGET_BLE_LIVE_CALL 1
#define CONFIG_MUSE_HANDSFREE_VAD 1
/* What the board sees. */
static muse_mode_t g_mode = MUSE_MODE_IDLE;
static bool g_asleep, g_usb = true, g_owner_call, g_handsfree, g_quiet_ack;
static bool muse_call_owner_active(void) { return g_owner_call; }
static bool muse_handsfree_enabled(void) { return g_handsfree; }
static void muse_handsfree_motion_quiet(bool quiet) { g_quiet_ack = quiet; }
static int g_pct = 80;   /* the latest reading's percentage; -1: none (the gauge off, or its control unread) */
static muse_mode_t muse_state_mode(float *secs) { if (secs) *secs = 0; return g_mode; }
static float muse_state_level(void) { return 0.5f; }
static muse_power_t muse_state_power(void) { return (muse_power_t){ .usb = g_usb, .battery_pct = g_pct, .battery_mv = 4000 }; }
static bool muse_state_asleep(void) { return g_asleep; }

/* The bus: every servo frame and LED write, and whether the motion task sent it. */
enum { TORQUE, GOAL, READ, LED };
typedef struct { int kind, id, value; bool from_task; } write_t;
static write_t g_writes[100000];
static int g_nwrites;
static pthread_t g_task_thread;
static bool g_task_started, g_parked, g_preempt;
/* Counting semaphores from a mutex and a condition (macOS has no unnamed POSIX ones). */
typedef struct { pthread_mutex_t m; pthread_cond_t c; int n; } sem_t;
static sem_t g_go = { PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0 },
             g_done = { PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0 },
             g_notify = { PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0 };
static void sem_post(sem_t *s) { pthread_mutex_lock(&s->m); s->n++; pthread_cond_signal(&s->c); pthread_mutex_unlock(&s->m); }
static void sem_wait(sem_t *s) {
    pthread_mutex_lock(&s->m);
    while (!s->n) pthread_cond_wait(&s->c, &s->m);
    s->n--;
    pthread_mutex_unlock(&s->m);
}
static void record(int kind, int id, int value) {
    assert(g_nwrites < (int)(sizeof(g_writes) / sizeof(g_writes[0])));
    bool from_task = g_task_started && pthread_equal(pthread_self(), g_task_thread);
    g_writes[g_nwrites++] = (write_t){ kind, id, value, from_task };
    /* The motion task runs beside the caller: unless it's parked, it may take
     * a loop between any two of the caller's writes. */
    if (g_preempt && g_task_started && !from_task && !g_parked) {
        sem_post(&g_go);
        sem_wait(&g_done);
    }
}
/* Frames the UART refuses (g_uart_refuse more), and whether what it took leaves in time (g_tx_late: not). */
static int g_uart_refuse;
static bool g_tx_late;
static int uart_write_bytes(uart_port_t port, const char *src, size_t len) {
    (void)port;
    const uint8_t *b = (const uint8_t *)src;
    assert(len >= 8 && b[0] == 0xFF && b[1] == 0xFF);
    if (g_uart_refuse > 0) { --g_uart_refuse; return -1; }   /* not on the bus */
    if (b[4] == 0x03 && b[5] == 40) record(TORQUE, b[2], b[6]);
    else if (b[4] == 0x03 && b[5] == 42) record(GOAL, b[2], (b[6] << 8) | b[7]);
    else if (b[4] == 0x02) record(READ, b[2], 0);
    else assert(!"unknown servo frame");
    return (int)len;
}
/* The pitch servo's feedback: position, load and current. */
static int g_fb_pos = 690, g_fb_load, g_fb_current;
static bool g_fb_ok = true;
static int uart_flush_input(uart_port_t port) { (void)port; return 0; }
static int uart_wait_tx_done(uart_port_t port, TickType_t t) { (void)port; (void)t; return g_tx_late ? ESP_ERR_TIMEOUT : ESP_OK; }
static int uart_read_bytes(uart_port_t port, void *buf, uint32_t len, TickType_t t) {
    (void)port; (void)t;
    if (!g_fb_ok) return 0;
    uint8_t f[21] = { 0xFF, 0xFF, 2, 17, 0 };
    uint8_t *m = f + 5;
    m[0] = (uint8_t)(g_fb_pos >> 8); m[1] = (uint8_t)g_fb_pos;
    m[4] = (uint8_t)(g_fb_load >> 8); m[5] = (uint8_t)g_fb_load;
    m[13] = (uint8_t)(g_fb_current >> 8); m[14] = (uint8_t)g_fb_current;
    uint8_t sum = 0;
    for (int k = 2; k < 20; k++) sum += f[k];
    f[20] = (uint8_t)~sum;
    assert(len >= sizeof(f));
    memcpy(buf, f, sizeof(f));
    return sizeof(f);
}
/* The LED refreshes (each shows what the LED RAM holds), counted apart from g_writes, where the cases count servo
 * frames and LED RAM writes: how many, and g_nwrites at the latest one (more than i if it came after write i). */
static int g_refreshes, g_refresh_at = -1;
static esp_err_t i2c_master_transmit(i2c_master_dev_handle_t dev, const uint8_t *buf, size_t len, int timeout) {
    (void)dev; (void)len; (void)timeout;
    if (buf[0] == 0x30) record(LED, 0, buf[1] | buf[2] << 8);   /* the LED RAM: the first LED's RGB565 */
    else if (buf[0] == 0x24 && (buf[1] & 0x40)) { g_refreshes++; g_refresh_at = g_nwrites; }
    return ESP_OK;
}

/* Scheduling: the motion task and the test take turns, one loop at a time.
 * g_hung: no motion task thread (a case playing its part): a wait only moves
 * the fake clock (by g_jump_us once, if set), and a park runs g_on_park. */
static bool g_hung;
static int64_t g_jump_us;
static void (*g_on_park)(void);
static void vTaskDelay(TickType_t ticks) {
    if (g_fake) {
        g_now += g_jump_us ? g_jump_us : (int64_t)ticks * 1000;
        g_jump_us = 0;
    }
    if (g_hung) {
        return;
    }
    if (g_task_started && pthread_equal(pthread_self(), g_task_thread)) {
        sem_post(&g_done);
        sem_wait(&g_go);
    } else {
        sem_post(&g_go);   /* the test waiting (power_off's wait): the task takes a loop */
        sem_wait(&g_done);
    }
}
static unsigned ulTaskNotifyTake(int clear, TickType_t wait) {
    (void)clear; (void)wait;
    if (g_hung) { assert(g_on_park); g_on_park(); return 1; }
    g_parked = true;
    sem_post(&g_done);   /* parked: the test goes on */
    sem_wait(&g_notify);
    g_parked = false;
    return 1;
}
static void xTaskNotifyGive(TaskHandle_t task) {
    (void)task;
    if (g_hung) return;
    sem_post(&g_notify);
    sem_wait(&g_done);   /* until the task's next delay */
}

/* The power-offs' own steps: the display and codecs taken down (g_teardown), the PMU's cut. */
static esp_err_t g_pmu_off_result = ESP_FAIL;
static int g_writes_at_pmu_off = -1, g_teardown, g_below_pct;
static esp_err_t bsp_display_backlight_off(void) { ++g_teardown; return ESP_OK; }
static bool bsp_display_lock(int ms) { (void)ms; return true; }
static void bsp_display_unlock(void) {}
static esp_err_t lvgl_port_stop(void) { ++g_teardown; return ESP_OK; }
static int esp_codec_dev_close(esp_codec_dev_handle_t dev) { (void)dev; ++g_teardown; return 0; }
static esp_err_t muse_pmu_power_off(void) { g_writes_at_pmu_off = g_nwrites; return g_pmu_off_result; }
/* The low-battery cut: refused, as the AXP2101 does once VBUS is back. */
static esp_err_t muse_pmu_power_off_if_battery_below(int pct) {
    g_below_pct = pct;
    g_writes_at_pmu_off = g_nwrites;
    return ESP_ERR_INVALID_STATE;
}
/* The backlight: the last level the BSP took (a bridge build's failed power-off restores it). */
static int g_bright_level = -1;
static esp_err_t bsp_display_brightness_set(int pct) { g_bright_level = pct; return ESP_OK; }
/* The power key's reads (poll_buttons): nothing latched. */
#define PMU_KEY_EVERY 2
#define MUSE_PMU_KEY_PRESS 1u
#define MUSE_PMU_KEY_RELEASE 2u
#define MUSE_PMU_KEY_CLICK 4u
#define MUSE_BTN_TALK_PRESS 1u
#define MUSE_BTN_TALK_RELEASE 2u
static int g_key_reads;
static esp_err_t muse_pmu_poll_key_witnessed(unsigned *seen, uint32_t *up_seq) {
    ++g_key_reads; *seen = 0; if (up_seq) *up_seq = 0; return ESP_OK;
}
static bool muse_pmu_key_due(unsigned *tick, unsigned every) { return (*tick)++ % every == 0; }
static unsigned muse_pmu_key_order(unsigned seen, uint32_t up_seq) { (void)up_seq; return seen; }
static void muse_pmu_key_order_drop(unsigned seen) { (void)seen; }
static esp_err_t muse_pmu_set_key_shutdown(bool on) { (void)on; return ESP_OK; }
static const char *esp_err_to_name(esp_err_t err) { (void)err; return "error"; }
#if MUSE_STACKCHAN_BRIDGE
/* A video (or bridge) build's power-off: LVGL's render hold (g_hold_stops: acknowledged), the codecs through muse_audio
 * (open until closed), and the brightness setting. */
typedef enum { MUSE_LVGL_HOLD_SCREEN = 1 } muse_lvgl_holder_t;
static bool g_hold, g_hold_stops = true, g_audio_on = true;
static int g_audio_calls;
static bool muse_lvgl_hold(muse_lvgl_holder_t who, bool hold) { assert(who == MUSE_LVGL_HOLD_SCREEN); g_hold = hold; return hold; }
static bool muse_lvgl_hold_stopped(void) { assert(g_hold); return g_hold_stops; }
static void muse_audio_power(bool on) { assert(on != g_audio_on); g_audio_on = on; ++g_audio_calls; }
static bool g_audio_lock_held;     /* another task keeps the audio lock past any wait */
static bool g_audio_reopen_held;   /* ...once the codecs closed: taken meanwhile */
static bool muse_audio_power_within(bool on, int timeout_ms) {
    assert(timeout_ms > 0);
    if (g_audio_lock_held || (on && g_audio_reopen_held)) return false;
    muse_audio_power(on);
    return true;
}
static int muse_settings_brightness(void) { return 70; }
#endif
"""

CASES = r"""
static void *task_main(void *arg) { stackchan_motion_task(arg); return NULL; }
static void start(void) {
    s_servos_ready = true;
    s_py32_dev = (i2c_master_dev_handle_t)1;
    s_pmu = true;
    s_motion_task = (TaskHandle_t)1;
    g_task_started = true;
    assert(pthread_create(&g_task_thread, NULL, task_main, NULL) == 0);
    sem_wait(&g_done);   /* at its start-up delay */
    sem_post(&g_go); sem_wait(&g_done);   /* centred, at its first loop's delay */
}
static void loops(int n) { for (int i = 0; i < n; i++) { sem_post(&g_go); sem_wait(&g_done); } }
static int count(int from, int kind) {
    int n = 0;
    for (int i = from; i < g_nwrites; i++) n += g_writes[i].kind == kind;
    return n;
}
/* Writes of `kind` from `from` to servo `id` (the LEDs: 0) with `value` (the LEDs: the first LED's RGB565). */
static int count_of(int from, int kind, int id, int value) {
    int n = 0;
    for (int i = from; i < g_nwrites; i++) {
        n += g_writes[i].kind == kind && g_writes[i].id == id && g_writes[i].value == value;
    }
    return n;
}

/* Each servo's goal stays inside its fixed window, whatever asked for it. */
static void writer_limits(void) {
    s_servos_ready = true;
    scs_write_pos(SERVO_ID_PITCH, 950, 0, 0);
    scs_write_pos(SERVO_ID_PITCH, 500, 0, 0);
    scs_write_pos(SERVO_ID_PITCH, 700, 0, 0);
    scs_write_pos(SERVO_ID_YAW, 1000, 0, 0);
    scs_write_pos(SERVO_ID_YAW, 0, 0, 0);
    int want[][2] = { { SERVO_ID_PITCH, PITCH_MAX }, { SERVO_ID_PITCH, PITCH_MIN }, { SERVO_ID_PITCH, 700 },
                      { SERVO_ID_YAW, YAW_MAX }, { SERVO_ID_YAW, YAW_MIN } };
    assert(g_nwrites == 5);
    for (int i = 0; i < 5; i++) assert(g_writes[i].id == want[i][0] && g_writes[i].value == want[i][1]);
}

/* The head held below the window (moved there with torque off) and blocked
 * on its way up: no limit is taken from there and nothing is held there. */
static void stall_outside_the_window(void) {
    s_servos_ready = true;
    s_py32_dev = (i2c_master_dev_handle_t)1;
    g_fb_pos = 600; g_fb_current = 400; g_fb_load = 700;
    for (int i = 0; i < 6; i++) assert(!pitch_check_stall(690));
    assert(s_pitch_stall.runtime_min == PITCH_MIN && s_pitch_stall.runtime_max == PITCH_MAX);
    assert(count(0, GOAL) == 0);
    /* Inside the window a stall still sets the limit and holds there. */
    g_fb_pos = 700;
    bool stalled = false;
    for (int i = 0; i < 6 && !stalled; i++) stalled = pitch_check_stall(760);
    assert(stalled && s_pitch_stall.runtime_max == 700 && s_pitch_stall.runtime_min == PITCH_MIN);
    assert(g_writes[g_nwrites - 1].kind == GOAL && g_writes[g_nwrites - 1].value == 700);
}

/* An idle's settle, from `at` (its first loop) and `shown` (the LED refreshes by then): every goal at its servo's
 * center, on both servos, then torque off on both and the LEDs off (black), once each, as the last three writes,
 * and the black shown once, after its write. */
static void settled(int at, int shown) {
    int n = g_nwrites;
    assert(n - at >= 3);
    for (int i = at; i < n - 3; i++) {
        const write_t *w = &g_writes[i];
        if (w->kind == GOAL) {
            assert(w->value == (w->id == SERVO_ID_YAW ? YAW_CENTER : PITCH_CENTER));
        } else {
            assert(w->kind == READ);   /* the pitch's stall check */
        }
    }
    assert(count_of(at, GOAL, SERVO_ID_YAW, YAW_CENTER) >= 1 && count_of(at, GOAL, SERVO_ID_PITCH, PITCH_CENTER) >= 1);
    assert(count_of(n - 3, TORQUE, SERVO_ID_YAW, 0) == 1 && count_of(n - 3, TORQUE, SERVO_ID_PITCH, 0) == 1 &&
           count_of(n - 3, LED, 0, 0) == 1);
    int black = n - 1;
    while (g_writes[black].kind != LED) black--;
    assert(g_refreshes - shown == 1 && g_refresh_at > black);
}

/* Idle on USB: centred, then torque and LEDs off once settled (~1.4 s), and
 * nothing more on the bus however long it stays idle. A turn takes torque
 * back, and the next idle centres the head and lets go again. */
static void idle_writes_nothing_once_settled(void) {
    start();   /* idle, on USB */
    int at = g_nwrites, shown = g_refreshes;
    loops(40);
    settled(at, shown);
    at = g_nwrites;
    shown = g_refreshes;
    loops(800);   /* 32 s */
    assert(g_nwrites == at && g_refreshes == shown);
    g_mode = MUSE_MODE_LISTENING;
    loops(4);
    assert(count(at, TORQUE) == 2 && count_of(at, TORQUE, SERVO_ID_YAW, 1) == 1 &&
           count_of(at, TORQUE, SERVO_ID_PITCH, 1) == 1 && count(at, GOAL) >= 2);
    g_mode = MUSE_MODE_IDLE;
    at = g_nwrites;
    shown = g_refreshes;
    loops(40);
    settled(at, shown);
}

/* A reply on battery at 15 %: torque let go (by the low-battery guard, if it
 * was on) and the LEDs off. USB plugged in mid-reply lights them again, with
 * torque still off. */
static void lit_with_torque_off(void) {
    g_pct = 15;
    g_usb = false;
    g_mode = MUSE_MODE_SPEAKING;
    loops(4);
    int at = g_nwrites;
    g_usb = true;
    loops(4);
    assert(count(at, LED) == 4 && count_of(at, LED, 0, 0) == 0 && count(at, TORQUE) == 0 && count(at, GOAL) == 0);
}

/* An idle that begins with torque off and the LEDs lit takes no torque back, whatever the latest reading says
 * (USB, or unplugged again as the reply ends): no torque and no goals, so the head stays where it was let go.
 * The settle turns the LEDs off once, and nothing more goes on the bus after that. */
static void idle_after_a_low_battery_release(void) {
    start();
    for (int usb = 1; usb >= 0; usb--) {
        lit_with_torque_off();
        g_usb = usb;
        g_mode = MUSE_MODE_IDLE;
        int at = g_nwrites, shown = g_refreshes;
        loops(40);
        assert(g_nwrites - at == 1 && count_of(at, LED, 0, 0) == 1);
        assert(g_refreshes - shown == 1 && g_refresh_at > at);   /* the black shown, once */
        at = g_nwrites;
        shown = g_refreshes;
        loops(800);   /* 32 s */
        assert(g_nwrites == at && g_refreshes == shown);
    }
}

/* Asleep: torque and LEDs off once, then nothing on the bus; awake again,
 * the head moves. */
static void asleep_writes_nothing(void) {
    start();
    g_mode = MUSE_MODE_LISTENING;
    int at = g_nwrites;
    loops(6);
    assert(count(at, LED) == 6 && count(at, GOAL) >= 3);
    g_asleep = true;
    at = g_nwrites;
    loops(1);
    assert(count(at, TORQUE) == 2 && count(at, LED) == 1 && g_nwrites - at == 3);
    for (int i = at; i < g_nwrites; i++) assert(g_writes[i].value == 0);
    at = g_nwrites;
    g_mode = MUSE_MODE_IDLE;
    loops(800);   /* 32 s */
    assert(g_nwrites == at);
    g_mode = MUSE_MODE_OFF;
    g_asleep = false;
    loops(20);
    assert(g_nwrites == at);
    g_mode = MUSE_MODE_LISTENING;
    loops(4);
    assert(count(at, TORQUE) == 2 && count(at, GOAL) >= 2 && count(at, LED) == 4);
}

/* On battery at 15 %: torque released. A reading with no percentage, the voltage fine, keeps that verdict, so
 * a turn takes no torque back; a reading with one ends it. A low reading taken while the screen is dark counts
 * the same: a wake with no percentage after it takes no torque back either. */
static void low_battery_kept_without_a_percentage(void) {
    g_usb = false;
    g_pct = 15;
    start();
    loops(1);
    int at = g_nwrites;
    g_pct = -1;
    g_mode = MUSE_MODE_LISTENING;
    loops(4);
    assert(count(at, TORQUE) == 0 && count(at, GOAL) == 0);
    g_pct = 50;
    g_mode = MUSE_MODE_THINKING;
    loops(2);
    assert(count(at, TORQUE) == 2 && count(at, GOAL) >= 1);
    g_asleep = true;
    loops(1);   /* torque and LEDs off */
    g_pct = 15;   /* read in the dark */
    loops(2);
    g_pct = -1;
    g_asleep = false;
    at = g_nwrites;
    loops(4);
    assert(count(at, TORQUE) == 0 && count(at, GOAL) == 0);
}

/* A power-off: the motion task stops between writes, the power-off's
 * torque-off and LEDs-off are the last writes; if it fails the task carries on. */
static void off_sequence(esp_err_t (*off)(void), esp_err_t refused) {
    s_spk = s_mic = (esp_codec_dev_handle_t)1;   /* both codecs open */
    start();
    g_mode = MUSE_MODE_SPEAKING;
    loops(4);
    g_preempt = true;
    int at = g_nwrites;
    assert(off() == refused);   /* the PMU refused */
    int resumed = g_writes_at_pmu_off;
    assert(g_writes_at_pmu_off > at);
    bool after_stop = false;
    int ours = 0;
    for (int i = at; i < g_writes_at_pmu_off; i++) {
        if (!g_writes[i].from_task) { after_stop = true; ours++; }
        else assert(!after_stop);   /* nothing from the task once power_off writes */
    }
    assert(ours == 3);   /* torque off twice, the LEDs off */
    assert(g_writes[g_writes_at_pmu_off - 1].kind == LED && g_writes[g_writes_at_pmu_off - 1].value == 0);
    loops(4);
    assert(count(resumed, TORQUE) == 2 && count(resumed, GOAL) >= 2);
    for (int i = resumed; i < g_nwrites; i++) assert(g_writes[i].from_task && (g_writes[i].kind != TORQUE || g_writes[i].value == 1));
}
static void power_off_sequence(void) {
    off_sequence(power_off, ESP_FAIL);
    assert(g_teardown == 4);   /* backlight, LVGL, both codecs */
}
/* The low-battery cut leaves the display and codecs as they are until the
 * PMU's own guarded cut (which refused here: USB came back). */
static void low_battery_sequence(void) {
    off_sequence(power_off_low_battery, ESP_ERR_INVALID_STATE);
    assert(g_teardown == 0 && g_below_pct == BATTERY_OFF_BELOW_PCT + MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT);
}
/* The motion task's park (motion_park), with the power-off's side played in
 * its waits: it acknowledges the exact word it parks on, a new request that
 * comes while it's parked (the last one's resume and the next request
 * between two of its wakes) is acknowledged as its own, and once a resume
 * lets it go its acknowledgement is the old word's, which no new request
 * takes for its own. */
static int g_park_step;
static unsigned g_park_seen[4];
static void park_script(void) {
    assert(g_park_step < 4);
    g_park_seen[g_park_step] = atomic_load(&s_motion_ack);
    if (g_park_step++ == 0) {
        motion_resume();
        (void)motion_request();
    } else {
        motion_resume();
    }
}
static void park_interleave(void) {
    s_motion_task = (TaskHandle_t)1;
    g_hung = true;
    g_on_park = park_script;
    assert(!motion_park());   /* nothing asked: no park */
    s_motion_gen = ~0u;
    assert(motion_request() == 1 && atomic_load(&s_motion_req) == 1);   /* past the last word: never 0 */
    motion_resume();
    unsigned first = motion_request();
    unsigned parked = motion_park();
    assert(g_park_step == 2 && parked && parked != first);   /* the last word it parked on: the new one */
    assert(g_park_seen[0] == first && g_park_seen[1] == parked && atomic_load(&s_motion_ack) == parked);
    assert(!atomic_load(&s_motion_req) && !motion_park());
    unsigned old = atomic_load(&s_motion_ack), next = motion_request();
    assert(next != old && next && atomic_load(&s_motion_ack) == old);   /* no stop for the new word yet */
    g_park_step = 1;   /* the script: only a resume */
    assert(motion_park() == next && g_park_seen[1] == next && atomic_load(&s_motion_ack) == next);
}

/* The real motion task, its stop acknowledged in time but seen by the cut only
 * after the deadline: the cut writes nothing, and the task, told nothing was
 * released, keeps its torque and goes on to release it itself in IDLE. One
 * that was released (a refused cut, in time) takes torque as off. */
static void rejected_ack_keeps_state(void) {
    g_fake = true;
    g_now = 1000000;
    s_spk = s_mic = (esp_codec_dev_handle_t)1;
    start();
    g_mode = MUSE_MODE_IDLE;
    loops(5);   /* settling in the centre, torque still on */
    int at = g_nwrites;
    g_jump_us = (MOTION_STOP_WAIT_MS + 100) * 1000;   /* the cut's first wait wakes past the deadline */
    assert(power_off_low_battery() == ESP_ERR_TIMEOUT && g_below_pct == 0 && g_writes_at_pmu_off == -1);
    assert(count(at, TORQUE) == 0);   /* the cut wrote nothing (the task's own loop went on after) */
    loops(40);
    assert(count(at, TORQUE) == 2);   /* released by the task itself, once settled */
    for (int i = at; i < g_nwrites; i++) assert(g_writes[i].kind != TORQUE || g_writes[i].value == 0);
    /* Torque back on (a turn), then a cut acknowledged in time that the PMU refuses: released by the cut. */
    g_mode = MUSE_MODE_LISTENING;
    loops(3);
    g_mode = MUSE_MODE_IDLE;
    at = g_nwrites;
    assert(power_off_low_battery() == ESP_ERR_INVALID_STATE && count(at, TORQUE) == 2);
    at = g_nwrites;
    loops(40);
    assert(count(at, TORQUE) == 0);   /* nothing left to release */
}

/* The microphone counts the head as quiet only once the torque-off went out: a frame the UART refuses, or a pair
 * that doesn't leave it in time, is sent again on the next loop and only then acknowledged; then nothing more. */
static void quiet_needs_the_frames_sent(void) {
    start();
    g_mode = MUSE_MODE_SPEAKING;
    loops(4);
    g_uart_refuse = 1;   /* the yaw's torque-off refused */
    g_handsfree = true;
    int at = g_nwrites;
    loops(1);
    assert(!g_quiet_ack && count(at, TORQUE) == 1);
    g_tx_late = true;    /* both taken, not sent in time */
    loops(1);
    assert(!g_quiet_ack && count(at, TORQUE) == 3);
    g_tx_late = false;
    loops(1);
    assert(g_quiet_ack && count(at, TORQUE) == 5);
    at = g_nwrites;
    loops(20);
    assert(g_quiet_ack && g_nwrites == at);
    for (int i = 0; i < g_nwrites; i++) assert(g_writes[i].kind != GOAL || i < at);
    g_handsfree = false;
    g_mode = MUSE_MODE_LISTENING;
    loops(4);
    assert(!g_quiet_ack && count(at, GOAL) >= 2);
}

/* With the servos' power cut and read back off (no servo writer this boot), the head is quiet without a frame. */
static void base_off_is_quiet(void) {
    s_base_off = true;
    g_uart_refuse = 1 << 30;
    start();
    g_owner_call = true;
    loops(2);
    assert(g_quiet_ack && count(0, TORQUE) == 0);
}

#if MUSE_STACKCHAN_BRIDGE
/* A person's power-off on a bridge build (video, or BLE audio without it). A render stop that isn't acknowledged, or
 * an audio lock that stays held, closes and releases nothing, and the backlight comes back. Once both are done, the
 * codecs close through muse_audio and the cut's torque-off and LEDs-off are the last writes; a cut that fails opens
 * the codecs the same way, lets the render hold go and restores the backlight. */
static void video_power_off(void) {
    start();
    g_mode = MUSE_MODE_SPEAKING;
    loops(4);
    g_hold_stops = false;
    int at = g_nwrites;
    assert(power_off() == ESP_ERR_TIMEOUT);
    assert(!g_audio_calls && g_audio_on && !g_hold && g_bright_level == 70 && g_writes_at_pmu_off == -1);
    for (int i = at; i < g_nwrites; i++) assert(g_writes[i].from_task);   /* the cut wrote nothing */
    /* The audio lock held past the codecs' wait: the same, the codecs left as they are. */
    g_hold_stops = true;
    g_audio_lock_held = true;
    g_bright_level = -1;
    at = g_nwrites;
    assert(power_off() == ESP_ERR_TIMEOUT);
    assert(!g_audio_calls && g_audio_on && !g_hold && g_bright_level == 70 && g_writes_at_pmu_off == -1);
    for (int i = at; i < g_nwrites; i++) assert(g_writes[i].from_task);
    g_audio_lock_held = false;
    g_bright_level = -1;
    at = g_nwrites;
    assert(power_off() == ESP_FAIL);
    assert(g_audio_calls == 2 && g_audio_on && !g_hold && g_bright_level == 70 && g_writes_at_pmu_off > at);
    int ours = 0;
    for (int i = at; i < g_writes_at_pmu_off; i++) ours += !g_writes[i].from_task;
    assert(ours == 3 && g_writes[g_writes_at_pmu_off - 1].kind == LED);
    at = g_writes_at_pmu_off;
    loops(4);
    assert(count(at, TORQUE) == 2 && count(at, GOAL) >= 2);   /* released by the cut: the task takes torque back */
    /* A cut that fails with the audio lock taken since the codecs closed: they stay closed, the panel and the
     * backlight come back, and the input task's polls open them once the lock is free, once. */
    g_audio_reopen_held = true;
    g_bright_level = -1;
    assert(power_off() == ESP_FAIL);
    assert(!g_audio_on && !g_hold && g_bright_level == 70);
    (void)poll_buttons();
    assert(!g_audio_on);
    g_audio_reopen_held = false;
    (void)poll_buttons();
    int calls = g_audio_calls;
    (void)poll_buttons();
    assert(g_audio_on && g_audio_calls == calls);
}
#endif

static void conversation_at_startup(void) {
    g_owner_call = true;
    start();
    assert(count(0, GOAL) == 0 && count(0, TORQUE) == 0);
    loops(20);
    assert(count(0, GOAL) == 0 && count(0, TORQUE) == 2 && g_quiet_ack);
    for (int i = 0; i < g_nwrites; i++) if (g_writes[i].kind == TORQUE) assert(g_writes[i].value == 0);
    int at = g_nwrites;
    loops(20);assert(g_nwrites == at);
    g_owner_call = false;
    g_mode = MUSE_MODE_LISTENING;
    loops(4);
    assert(count(0, GOAL) >= 2 && count(at, TORQUE) == 2);
}

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    if (!strcmp(argv[1], "limits")) writer_limits();
    else if (!strcmp(argv[1], "stall")) stall_outside_the_window();
    else if (!strcmp(argv[1], "idle")) idle_writes_nothing_once_settled();
    else if (!strcmp(argv[1], "idle_after_low")) idle_after_a_low_battery_release();
    else if (!strcmp(argv[1], "asleep")) asleep_writes_nothing();
    else if (!strcmp(argv[1], "gaugeless")) low_battery_kept_without_a_percentage();
    else if (!strcmp(argv[1], "power_off")) power_off_sequence();
    else if (!strcmp(argv[1], "low_battery")) low_battery_sequence();
    else if (!strcmp(argv[1], "park")) park_interleave();
    else if (!strcmp(argv[1], "rejected_ack")) rejected_ack_keeps_state();
    else if (!strcmp(argv[1], "startup_call")) conversation_at_startup();
    else if (!strcmp(argv[1], "quiet_sent")) quiet_needs_the_frames_sent();
    else if (!strcmp(argv[1], "base_off")) base_off_is_quiet();
#if MUSE_STACKCHAN_BRIDGE
    else if (!strcmp(argv[1], "video_power_off")) video_power_off();
#endif
    else return 2;
    return 0;
}
"""


class StackChanMotionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cc = shlex.split(os.environ.get("CC", "cc"))
        if not cc or not shutil.which(cc[0]):
            raise unittest.SkipTest("C compiler unavailable")
        source = BOARD.read_text()
        start = source.index('#define TAG "stackchan"')
        prelude = source[start:source.index("/* ----", start)]
        names = ("clamp_int", "scs_write_pos", "scs_set_torque", "scs_read_feedback", "pitch_stall_reset",
                 "pitch_check_stall", "py32_write_reg", "py32_write_reg8", "stackchan_set_leds_rgb",
                 "motion_park", "servos_quiet", "stackchan_conversation_quiet", "stackchan_motion_task",
                 "set_brightness", "motion_release", "power_off_now", "motion_request", "motion_pause", "motion_resume",
                 "power_off", "power_off_low_battery", "stale_keys_begin", "keys_stale", "key_hold_follows", "key_hold_sync", "stale_edges", "stale_keys_drain", "poll_buttons")
        # What the board takes from a shared header: the low-battery cut's hysteresis.
        shared = re.search(r"^#define MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT\b.*$", POLICY.read_text(), re.M).group(0)
        code = HEADER + shared + "\n" + prelude + "\n".join(function(source, n) for n in names) + CASES
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        out = Path(tmp.name)
        (out / "stackchan.c").write_text(code)
        cls.exe, cls.video_exe = out / "stackchan", out / "stackchan_video"
        # The stock build; the BLE profiles' video build.
        for exe, extra in ((cls.exe, []), (cls.video_exe, ["-DCONFIG_MUSE_VIDEO=1", "-DMUSE_STACKCHAN_BRIDGE=1"])):
            subprocess.run([*cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                            "-Wno-unused-parameter", "-g", *sanitizer_flags(), "-pthread", *extra,
                            str(out / "stackchan.c"), "-o", str(exe), "-lm"], check=True)

    def run_case(self, case, exe=None):
        result = subprocess.run([str(exe or self.exe), case], capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_goals_stay_inside_each_servos_fixed_window(self):
        self.run_case("limits")

    def test_a_stall_outside_the_window_sets_no_limit_and_holds_nothing(self):
        self.run_case("stall")

    def test_idle_the_motion_task_writes_nothing_once_settled(self):
        self.run_case("idle")

    def test_an_idle_after_a_low_battery_release_takes_no_torque_and_turns_the_leds_off_once(self):
        self.run_case("idle_after_low")

    def test_asleep_the_motion_task_writes_nothing_after_letting_go(self):
        self.run_case("asleep")

    def test_a_call_at_startup_suppresses_delayed_centering(self):
        self.run_case("startup_call")

    def test_a_reading_without_a_percentage_keeps_the_low_battery_guard(self):
        self.run_case("gaugeless")

    def test_power_off_writes_last_and_a_failed_one_resumes_motion(self):
        self.run_case("power_off")

    def test_low_battery_cut_tears_nothing_down_and_a_refused_one_resumes_motion(self):
        self.run_case("low_battery")

    def test_the_motion_task_acknowledges_the_exact_request_it_parks_on(self):
        self.run_case("park")

    def test_a_stop_seen_too_late_leaves_the_motion_tasks_own_state(self):
        self.run_case("rejected_ack")

    def test_the_head_counts_as_quiet_only_once_its_torque_off_went_out(self):
        self.run_case("quiet_sent")

    def test_with_the_servo_power_cut_the_head_is_quiet_without_a_frame(self):
        self.run_case("base_off")

    def test_a_failed_power_off_on_a_video_build_restores_through_the_owners(self):
        self.run_case("video_power_off", self.video_exe)


if __name__ == "__main__":
    unittest.main()
