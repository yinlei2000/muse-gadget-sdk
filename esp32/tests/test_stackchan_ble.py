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

"""Stack-Chan BLE profiles and the board's actual audio/key initialization.

All commands run against fakes in temporary directories. No serial device,
Bluetooth connection, account, production service or firmware flash is used.
"""

import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_sanitizers import sanitizer_flags

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "components/muse/boards/board_m5stack_stackchan.c"
TX = ROOT / "components/muse/muse_audio_tx_esp.c"


def function(source, name):
    match = re.search(r"^(?:static )?[\w \*]+?\b" + name + r"\([^;{]*\)\s*\{", source, re.M)
    if not match:
        raise AssertionError(f"function {name} not found")
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


AUDIO_HEADER = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM -2
#define CONFIG_MUSE_GADGET_BLE_AUDIO 1
#define CONFIG_BSP_I2S_NUM 0
#define BSP_I2C_NUM 0
#define MUSE_AUDIO_RATE 16000
#define MUSE_AUDIO_DMA_LIVE_DESC 3
#define MUSE_AUDIO_DMA_LIVE_FRAMES 160
#define MUSE_AUDIO_DMA_DEFAULT_DESC 6
#define BSP_I2S_MCLK 0
#define BSP_I2S_SCLK 34
#define BSP_I2S_LCLK 33
#define BSP_I2S_DOUT 13
#define BSP_I2S_DSIN 14
#define AW88298_CODEC_DEFAULT_ADDR 0x6c
#define ES7210_CODEC_DEFAULT_ADDR 0x80
#define I2S_ROLE_MASTER 1
#define I2S_DATA_BIT_WIDTH_16BIT 16
#define I2S_SLOT_MODE_STEREO 2
#define BSP_FEATURE_SPEAKER 0
#define BSP_FEATURE_MIC 1
#define ESP_CODEC_DEV_TYPE_OUT 1
#define ESP_CODEC_DEV_TYPE_IN 2
#define TAG "stackchan"
#define ESP_GOTO_ON_ERROR(call, label, tag, ...) do { ret = (call); if (ret != ESP_OK) goto label; } while (0)
#define ESP_GOTO_ON_FALSE(cond, error, label, tag, ...) do { if (!(cond)) { ret = (error); goto label; } } while (0)
#define I2S_STD_CLK_DEFAULT_CONFIG(rate) { .sample_rate_hz = (rate) }
#define I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(bits, mode) { .data_bit_width = (bits), .slot_mode = (mode) }
#define I2S_CHANNEL_DEFAULT_CONFIG(port, role_) { .id = (port), .role = (role_) }

typedef struct { unsigned sample_rate_hz; } clk_cfg_t;
typedef struct { unsigned data_bit_width, slot_mode; } slot_cfg_t;
typedef struct { int mclk, bclk, ws, dout, din; } gpio_cfg_t;
typedef struct { clk_cfg_t clk_cfg; slot_cfg_t slot_cfg; gpio_cfg_t gpio_cfg; } i2s_std_config_t;
typedef struct { int id, role; bool auto_clear; unsigned dma_desc_num, dma_frame_num; } i2s_chan_config_t;
typedef struct { bool ready, enabled; } channel_t;
typedef channel_t *i2s_chan_handle_t;
typedef void audio_codec_data_if_t;
typedef void audio_codec_ctrl_if_t;
typedef void audio_codec_gpio_if_t;
typedef void audio_codec_if_t;
typedef void *esp_codec_dev_handle_t;
typedef struct { int port; void *rx_handle, *tx_handle; } audio_codec_i2s_cfg_t;
typedef struct { int port, addr; void *bus_handle; } audio_codec_i2c_cfg_t;
typedef struct { const void *ctrl_if, *gpio_if; struct { int pa_gain; } hw_gain; } aw88298_codec_cfg_t;
typedef struct { const void *ctrl_if; } es7210_codec_cfg_t;
typedef struct { int dev_type; const void *codec_if, *data_if; } esp_codec_dev_cfg_t;
static esp_codec_dev_handle_t s_spk, s_mic;
static void *g_objects[64], *g_ring;
static int g_live, g_step, g_fail;
static channel_t *g_tx, *g_rx;
static bool g_power[2], g_attached;

static bool step(void) { return ++g_step != g_fail; }
static void *alloc_raw(size_t size) {
    void *p = calloc(1, size); assert(p);
    for (int i = 0; i < 64; i++) if (!g_objects[i]) { g_objects[i] = p; g_live++; return p; }
    abort();
}
static void *alloc(void) { return step() ? alloc_raw(8) : NULL; }
static void drop(const void *p) {
    for (int i = 0; i < 64; i++) if (g_objects[i] == p) {
        free(g_objects[i]); g_objects[i] = NULL; g_live--; return;
    }
    assert(!"unknown or already freed object");
}
static esp_err_t i2s_new_channel(const i2s_chan_config_t *cfg, channel_t **tx, channel_t **rx) {
    assert(cfg->id == 0 && cfg->role == I2S_ROLE_MASTER && cfg->auto_clear);
    assert(cfg->dma_desc_num == 3 && cfg->dma_frame_num == 160);
    if (!step()) return ESP_ERR_NO_MEM;   /* no room for the DMA buffers */
    *tx = g_tx = alloc_raw(sizeof(channel_t)); *rx = g_rx = alloc_raw(sizeof(channel_t)); return ESP_OK;
}
static esp_err_t i2s_channel_init_std_mode(channel_t *ch, const i2s_std_config_t *cfg) {
    assert(ch && cfg->clk_cfg.sample_rate_hz == 16000 && cfg->slot_cfg.data_bit_width == 16);
    assert(cfg->slot_cfg.slot_mode == 2 && cfg->gpio_cfg.mclk == 0 && cfg->gpio_cfg.bclk == 34);
    assert(cfg->gpio_cfg.ws == 33 && cfg->gpio_cfg.dout == 13 && cfg->gpio_cfg.din == 14);
    if (!step()) return ESP_FAIL;
    ch->ready = true; return ESP_OK;
}
static esp_err_t muse_audio_attach_tx(channel_t *ch) {
    assert(ch == g_tx && ch->ready && !ch->enabled);
    if (!step()) return ESP_FAIL;
    g_ring = alloc_raw(960); g_attached = true; return ESP_OK;
}
static esp_err_t i2s_channel_enable(channel_t *ch) {
    assert(ch->ready && !ch->enabled && g_attached);
    if (!step()) return ESP_FAIL;
    ch->enabled = true; return ESP_OK;
}
static esp_err_t i2s_channel_disable(channel_t *ch) { assert(ch->enabled); ch->enabled = false; return ESP_OK; }
static esp_err_t i2s_del_channel(channel_t *ch) {
    assert(!ch->enabled);
    if (ch == g_tx) g_tx = NULL;
    if (ch == g_rx) g_rx = NULL;
    drop(ch); return ESP_OK;
}
static void muse_audio_detach_tx(void) {
    assert(!g_tx && !g_rx);
    drop(g_ring); g_ring = NULL; g_attached = false;
}
static esp_err_t bsp_feature_enable(int feature, bool on) {
    if (on && !step()) return ESP_FAIL;
    g_power[feature] = on; return ESP_OK;
}
static void *bsp_i2c_get_handle(void) { return (void *)1; }
static const void *audio_codec_new_i2s_data(audio_codec_i2s_cfg_t *cfg) {
    assert(cfg->tx_handle == g_tx && cfg->rx_handle == g_rx && cfg->port == 0);
    assert(g_tx->enabled && g_rx->enabled && g_power[0] && g_power[1]); return alloc();
}
static const void *audio_codec_new_i2c_ctrl(audio_codec_i2c_cfg_t *cfg) {
    assert(cfg->port == 0 && cfg->bus_handle == (void *)1);
    assert(cfg->addr == AW88298_CODEC_DEFAULT_ADDR || cfg->addr == ES7210_CODEC_DEFAULT_ADDR); return alloc();
}
static const void *audio_codec_new_gpio(void) { return alloc(); }
static const void *aw88298_codec_new(const aw88298_codec_cfg_t *cfg) {
    assert(cfg->ctrl_if && cfg->gpio_if && cfg->hw_gain.pa_gain == 15); return alloc();
}
static const void *es7210_codec_new(const es7210_codec_cfg_t *cfg) { assert(cfg->ctrl_if); return alloc(); }
static void *esp_codec_dev_new(const esp_codec_dev_cfg_t *cfg) {
    assert(cfg->codec_if && cfg->data_if && (cfg->dev_type == 1 || cfg->dev_type == 2)); return alloc();
}
static void esp_codec_dev_delete(void *p) { drop(p); }
static int audio_codec_delete_codec_if(const void *p) { drop(p); return 0; }
static int audio_codec_delete_data_if(const void *p) { drop(p); return 0; }
static int audio_codec_delete_ctrl_if(const void *p) { drop(p); return 0; }
static int audio_codec_delete_gpio_if(const void *p) { drop(p); return 0; }
"""

AUDIO_CASES = r"""
int main(int argc, char **argv) {
    assert(argc == 2); g_fail = atoi(argv[1]);
    void *spk = (void *)1, *mic = (void *)1;
    int rc = audio_init(&spk, &mic);
    if (g_fail) {
        /* Never ESP_ERR_NO_MEM: muse_audio_init would take it as codecs that exist and open later. */
        assert(rc != ESP_OK && rc != ESP_ERR_NO_MEM && !spk && !mic && !s_spk && !s_mic);
        assert(g_live == 0 && !g_tx && !g_rx && !g_ring && !g_attached);
        assert(!g_power[0] && !g_power[1]);
    } else {
        assert(rc == ESP_OK && spk == s_spk && mic == s_mic && spk != mic);
        assert(g_tx->enabled && g_rx->enabled && g_attached && g_power[0] && g_power[1]);
        printf("steps=%d\n", g_step);
        i2s_channel_disable(g_tx); i2s_channel_disable(g_rx);
        i2s_del_channel(g_tx); i2s_del_channel(g_rx); muse_audio_detach_tx();
        for (int i = 0; i < 64; i++) if (g_objects[i]) drop(g_objects[i]);
        assert(g_live == 0);
    }
    return 0;
}
"""

KEY_HEADER = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM -2
#define ESP_ERR_NOT_FOUND -3
#define ESP_ERR_INVALID_STATE -4
#define CONFIG_MUSE_GADGET_BLE_AUDIO 1
#define TAG "stackchan"
#define PMU_KEY_EVERY 2
#define pdMS_TO_TICKS(ms) (ms)
#define pdTRUE 1
#define MUSE_PMU_KEY_PRESS 1
#define MUSE_PMU_KEY_RELEASE 2
#define MUSE_PMU_KEY_CLICK 4
#define MUSE_BTN_TALK_PRESS 1
#define MUSE_BTN_TALK_RELEASE 2
#define ESP_RETURN_ON_ERROR(call, tag, ...) do { int rc_ = (call); if (rc_ != ESP_OK) return rc_; } while (0)
#define ESP_RETURN_ON_FALSE(cond, error, tag, ...) do { if (!(cond)) return (error); } while (0)
#define ESP_LOGW(tag, ...) (++g_warnings)
#define ESP_LOGI(tag, ...) ((void)0)
#define PY32_I2C_ADDR 0x6f
#define PY32_REG_GPIO_O_L 5
#define PY32_BOOT_TIMEOUT_MS 1200
#define PY32_BOOT_RETRY_MS 150
#define I2C_ADDR_BIT_LEN_7 7
typedef void *SemaphoreHandle_t;
typedef void *i2c_master_dev_handle_t;
typedef void *i2c_master_bus_handle_t;
typedef struct { int dev_addr_length, device_address, scl_speed_hz; } i2c_device_config_t;
static bool s_pmu;
static bool g_locked, g_timeout, g_alloc_fail, g_pmu_fail, g_shutdown_fail;
static bool g_base_missing, g_read_fail, g_bad_readback;
static int g_mutexes, g_init, g_shutdown = -1, g_base_writes, g_base_deleted;
static int g_base_reads, g_retry, g_warnings, g_transient_reads, g_transient_writes;
static uint8_t g_base_value = 0xa5;
static unsigned g_key;
static int64_t g_now = 1000000;
static bool g_key_read_fail, g_key_clear_fail, g_clear_applied;
static unsigned g_key_next;   /* latched just after a read: the next read's */
static int64_t g_read_us, g_hold_us;   /* what the key's read and the hold-off write take on the fake clock */
static int g_probe_failures, g_probe_retry;
static int64_t esp_timer_get_time(void) { return g_now; }
static void *xSemaphoreCreateMutex(void) { if (g_alloc_fail) return NULL; g_mutexes++; return (void *)1; }
static void vSemaphoreDelete(void *p) { assert(p == (void *)1 && !g_locked); g_mutexes--; }
static int xSemaphoreTake(void *p, int timeout) {
    (void)timeout; assert(p == (void *)1); if (g_timeout) return 0; assert(!g_locked); g_locked = true; return pdTRUE;
}
static void xSemaphoreGive(void *p) { assert(p == (void *)1 && g_locked); g_locked = false; }
static esp_err_t bsp_i2c_init(void) { return ESP_OK; }
static void *bsp_i2c_get_handle(void) { return (void *)2; }
static esp_err_t muse_pmu_init(void *bus, bool irq) { assert(bus == (void *)2 && irq); g_init++; return g_pmu_fail ? ESP_FAIL : ESP_OK; }
/* muse_pmu_poll_key_witnessed: what a read saw, even when its clear fails (the clear taking effect or not:
 * g_clear_applied); nothing when the read fails. A clear is tried only when something is latched. */
static esp_err_t muse_pmu_poll_key_witnessed(unsigned *seen, uint32_t *up_seq) {
    assert(g_locked && !up_seq); *seen = 0; g_now += g_read_us;   /* the queued reader orders by its own lock */
    if (g_key_read_fail) return ESP_FAIL;
    *seen = g_key;
    if (g_key && g_key_clear_fail) {
        if (g_clear_applied) { g_key = g_key_next; g_key_next = 0; }
        return ESP_FAIL;
    }
    g_key = g_key_next; g_key_next = 0; return ESP_OK;
}
/* muse_pmu_key_due (every other poll here: no prompt shows) and muse_input_press_seen_up: a queued press says it was
 * seen up at no showing (0), so it confirms no prompt. */
static bool muse_pmu_key_due(unsigned *tick, unsigned every) { return (*tick)++ % every == 0; }
static int g_seen_up_calls;
static uint32_t g_seen_up = 1;
static void muse_input_press_seen_up(uint32_t seq) { g_seen_up_calls++; g_seen_up = seq; }
static esp_err_t muse_pmu_set_key_shutdown(bool on) {
    g_now += g_hold_us;
    /* Initial policy must precede readiness. Every later change holds the lock. */
    assert(g_locked || !s_pmu);
    if (g_shutdown_fail) return ESP_FAIL;
    g_shutdown = on; return ESP_OK;
}
static const char *esp_err_to_name(int err) { (void)err; return "fake"; }
static void vTaskDelay(int ms) {
    assert(ms == 25 || ms == 150);
    g_now += (int64_t)ms * 1000;
    if (ms == 25) g_retry++; else g_probe_retry++;
}
static int i2c_master_probe(void *bus, int addr, int timeout) {
    (void)timeout; assert(bus == (void *)2 && addr == 0x6f);
    if (g_probe_failures) { g_probe_failures--; return ESP_ERR_NOT_FOUND; }
    return g_base_missing ? ESP_ERR_NOT_FOUND : ESP_OK;
}
static int i2c_master_bus_add_device(void *bus, const i2c_device_config_t *cfg, void **out) {
    assert(bus == (void *)2 && cfg->device_address == 0x6f && cfg->scl_speed_hz == 100000);
    assert(!g_base_missing); *out = (void *)3; return ESP_OK;
}
static int i2c_master_transmit_receive(void *dev, const uint8_t *reg, int n, uint8_t *out, int len, int timeout) {
    (void)timeout; assert(dev == (void *)3 && n == 1 && len == 1 && *reg == 5); g_base_reads++;
    if (g_read_fail) return ESP_FAIL;
    if (g_transient_reads) { g_transient_reads--; return ESP_FAIL; }
    *out = g_bad_readback ? 0xa5 : g_base_value;
    return ESP_OK;
}
static int i2c_master_transmit(void *dev, const uint8_t *data, int n, int timeout) {
    (void)timeout; assert(dev == (void *)3 && n == 2 && data[0] == 5 && data[1] == 0xa4);
    if (g_transient_writes) { g_transient_writes--; return ESP_FAIL; }
    g_base_writes++; g_base_value = data[1]; return ESP_OK;
}
static int i2c_master_bus_rm_device(void *dev) { assert(dev == (void *)3); g_base_deleted++; return ESP_OK; }
"""

KEY_CASES = r"""
/* Initialized, and the start-up read drained (the first read has no window, the next finds the latch empty),
 * with the input task reading. */
static void ready(void) {
    assert(key_init() == ESP_OK);
    assert(key_poll(true) == 0 && s_key_stale);
    assert(key_poll(true) == 0 && !s_key_stale && s_key_read_us);
}
int main(int argc, char **argv) {
    assert(argc == 2);
    if (!strcmp(argv[1], "init_failure")) {
        g_alloc_fail = true; assert(key_init() == ESP_ERR_NO_MEM && !s_pmu && g_mutexes == 0);
        g_alloc_fail = false; g_pmu_fail = true; assert(key_init() == ESP_FAIL && !s_pmu && !s_key_lock && g_mutexes == 0);
        g_pmu_fail = false; g_shutdown_fail = true; assert(key_init() == ESP_FAIL && !s_pmu && !s_key_lock && g_mutexes == 0);
        g_shutdown_fail = false; assert(key_init() == ESP_OK && s_pmu && g_mutexes == 1 && g_shutdown == 1);
    } else if (!strcmp(argv[1], "keys")) {
        assert(!safe_key()); assert(key_init() == ESP_OK); assert(key_init() == ESP_OK && g_init == 1);
        ready();
        g_key = MUSE_PMU_KEY_PRESS; assert(safe_key() && g_shutdown == 0);
        assert(key_poll(true) == MUSE_BTN_TALK_PRESS && key_poll(true) == 0);
        g_key = MUSE_PMU_KEY_RELEASE; assert(!safe_key() && g_shutdown == 1);
        assert(key_poll(true) == MUSE_BTN_TALK_RELEASE);
        g_key = MUSE_PMU_KEY_PRESS | MUSE_PMU_KEY_RELEASE; assert(!safe_key());
        assert(key_poll(true) == MUSE_BTN_TALK_PRESS);
        assert(key_poll(true) == MUSE_BTN_TALK_RELEASE);
        g_key = MUSE_PMU_KEY_PRESS; assert(safe_key());
        /* A read that can't take the lock leaves the latch and a fresh level; the queue goes once it can. */
        g_key = MUSE_PMU_KEY_RELEASE; g_timeout = true; assert(safe_key() && g_key == MUSE_PMU_KEY_RELEASE);
        g_timeout = false; assert(!safe_key()); assert(key_poll(true) == 0);   /* the queued press discarded */
        g_key = MUSE_PMU_KEY_PRESS; assert(safe_key()); assert(poll_buttons() == MUSE_BTN_TALK_PRESS);
        assert(g_seen_up_calls == 1 && g_seen_up == 0);   /* no showing of its own: confirms no prompt */
    } else if (!strcmp(argv[1], "first_read")) {
        /* The first read since start-up has no window: drained first, its press none, its level kept. */
        assert(key_init() == ESP_OK);
        g_key = 1; assert(key_poll(true) == 0 && s_key_stale && s_key_down && safe_key());
        assert(!s_key_stale && !s_key_count);   /* that read found it empty: the window starts */
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1);
    } else if (!strcmp(argv[1], "combined_down")) {
        ready();
        g_key = MUSE_PMU_KEY_PRESS; assert(safe_key()); assert(key_poll(true) == 1);
        g_key = 3; assert(safe_key() && g_shutdown == 0);
        assert(key_poll(true) == 2 && !s_key_input_down);
        assert(key_poll(true) == 1 && s_key_input_down);
        assert(safe_key() && key_poll(true) == 0);
    } else if (!strcmp(argv[1], "combined_click")) {
        /* Held, then both edges with a short press latched inside one read: let go and clicked. Its release, the
         * click's press and release, and PWR up after them, the hold-off back on (muse_pmu_key_order's rule). */
        ready();
        g_key = MUSE_PMU_KEY_PRESS; assert(safe_key()); assert(key_poll(true) == 1);
        g_key = MUSE_PMU_KEY_PRESS | MUSE_PMU_KEY_RELEASE | MUSE_PMU_KEY_CLICK; assert(!safe_key() && g_shutdown == 1);
        assert(key_poll(true) == 2 && !s_key_input_down);
        assert(key_poll(true) == 1 && s_key_input_down);
        assert(key_poll(true) == 2 && !s_key_input_down);
        assert(!safe_key() && key_poll(true) == 0 && !s_key_input_down);
    } else if (!strcmp(argv[1], "chronology")) {
        ready();
        g_key = 1; assert(safe_key()); g_key = 2; assert(!safe_key()); g_key = 1; assert(safe_key());
        assert(key_poll(true) == 1 && s_key_input_down);
        assert(key_poll(true) == 2 && !s_key_input_down);
        assert(key_poll(true) == 1 && s_key_input_down);   /* the third edge, not lost */
    } else if (!strcmp(argv[1], "overflow")) {
        ready();
        g_key = 1; assert(safe_key()); assert(key_poll(true) == 1);
        for (int i = 0; i < KEY_PENDING_CAP; i++) { g_key = i % 2 ? 1 : 2; (void)safe_key(); }
        assert(s_key_count == KEY_PENDING_CAP && safe_key());
        g_key = 3; assert(safe_key() && s_key_overflow && g_shutdown == 0);   /* the input's overflow, not the level */
        assert(key_poll(true) == 2 && !s_key_input_down);   /* close an input hold */
        assert(key_poll(true) == 0 && s_key_overflow);     /* never manufacture a press */
        g_key = 2; assert(!safe_key() && !s_key_overflow); assert(key_poll(true) == 0);
        g_key = 1; assert(safe_key()); assert(key_poll(true) == 1);
    } else if (!strcmp(argv[1], "stale")) {
        ready(); g_key = 1; assert(safe_key());       /* queued for the input */
        g_now += 200000; assert(safe_key());           /* the watcher reads on: the window stays */
        g_now += 60000;
        assert(key_poll(true) == 0 && !s_key_input_down && !s_key_count && s_key_stale);   /* 260 ms: none */
        assert(safe_key());   /* the input's dropped press leaves the held level the SAFE watcher reads */
        g_key = 2; (void)key_poll(true); assert(!s_key_input_down && !s_key_stale);
        g_key = 1; assert(key_poll(true) == 1);
    } else if (!strcmp(argv[1], "slow_hold") || !strcmp(argv[1], "slow_read")) {
        /* The read, its clear and the hold-off write all take time: a press is reported only if, after all of
         * them, it can't have begun more than KEY_FRESH_MS ago (since the last complete read began). */
        bool hold = !strcmp(argv[1], "slow_hold");
        ready();
        g_now += 200000;
        if (hold) g_hold_us = 60000; else g_read_us = 60000;
        g_key = 1; assert(key_poll(true) == 0 && !s_key_input_down && s_key_stale && s_key_down && safe_key());
        g_hold_us = g_read_us = 0;
        g_key = 2; (void)key_poll(true); assert(!s_key_input_down && !s_key_stale);
        /* Within the window, the same costs: reported. */
        g_now += 150000;
        if (hold) g_hold_us = 60000; else g_read_us = 60000;
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        g_hold_us = g_read_us = 0;
        /* A release, however late, still ends it. */
        g_now += 200000; g_hold_us = 60000;
        g_key = 2; assert(key_poll(true) == 2 && !s_key_input_down);
    } else if (!strcmp(argv[1], "late_read")) {
        /* A read begun too long after the last complete one: its press may be older than a press may be. */
        ready();
        g_key = 1; g_now += 260000;
        assert(key_poll(true) == 0 && s_key_stale && s_key_down && !s_key_input_down);
        assert(safe_key() && !s_key_stale);   /* drained; the level kept */
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1);
    } else if (!strcmp(argv[1], "clear_fails") || !strcmp(argv[1], "clear_fails_applied")) {
        /* A clear that fails after its read: the read's release still ends the press (once), its press is none,
         * whether the clear took effect or not. */
        g_clear_applied = !strcmp(argv[1], "clear_fails_applied");
        ready();
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        g_key = 2; g_key_clear_fail = true;
        assert(key_poll(true) == 2 && !s_key_input_down && s_key_stale);
        assert(key_poll(true) == 0);                       /* nothing twice */
        g_key_clear_fail = false;
        assert(key_poll(true) == 0 && !s_key_stale && !s_key_down);
        g_key = 1; g_key_clear_fail = true;
        assert(key_poll(true) == 0 && s_key_stale && s_key_down && safe_key());   /* a press seen: none */
        g_key_clear_fail = false;
        assert(key_poll(true) == 0 && !s_key_stale);
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1);
    } else if (!strcmp(argv[1], "failed_read") || !strcmp(argv[1], "failed_clear") || !strcmp(argv[1], "timeout")) {
        bool clear = !strcmp(argv[1], "failed_clear");
        ready(); g_key = 1; assert(safe_key());
        g_key_read_fail = !strcmp(argv[1], "failed_read");
        g_key_clear_fail = clear;
        g_timeout = !strcmp(argv[1], "timeout");
        if (clear) g_key = 1;   /* latched again: read, then its clear fails (and doesn't take) */
        assert(key_poll(true) == 0 && s_key_known && safe_key());   /* a fresh level stands */
        g_now += 251000;   /* no read for longer: unknown, unless the reads still see the latch */
        assert(key_poll(true) == 0 && s_key_known == clear && safe_key() == clear);
        g_key_read_fail = g_key_clear_fail = g_timeout = false;
        assert(key_poll(true) == 0 && !s_key_count && !s_key_input_down && safe_key());
        g_key = 2; (void)key_poll(true); assert(!s_key_input_down && !safe_key());
        g_key = 1; assert(key_poll(true) == 1);
    } else if (!strcmp(argv[1], "held_at_boot")) {
        assert(key_init() == ESP_OK && g_shutdown == 1); assert(key_poll(true) == 0);
        /* Held through start-up: initialization cleared its edge, so no level and no SAFE press. */
        assert(!safe_key() && !s_key_known && !s_key_stale);
        g_key = 3; assert(!safe_key() && !s_key_known);   /* a latched pair leaves it unknown */
        assert(key_poll(true) == 1 && key_poll(true) == 2);
        g_key = 2; assert(!safe_key() && s_key_known);   /* let go: seen up */
        g_key = 1; assert(safe_key());                    /* pressed again: down */
    } else if (!strcmp(argv[1], "no_consumer")) {
        /* SAFE, or before the input task: the watcher queues nothing and follows the level. */
        assert(key_init() == ESP_OK);
        for (int i = 0; i < 4 * KEY_PENDING_CAP; i++) { g_key = i % 2 ? 2 : 1; assert(safe_key() == !(i % 2)); }
        assert(!s_key_count && !s_key_overflow);
        g_key = 1; assert(safe_key());
        g_now += 10000000; assert(safe_key());   /* held and read on: still down */
    } else if (!strcmp(argv[1], "input_gone")) {
        ready();
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        g_now += 300000;                                   /* the input task held up */
        g_key = 2; assert(!safe_key() && !s_key_count);    /* not queued for a reader that isn't there */
        assert(key_poll(true) == 2 && !s_key_input_down);  /* its press still gets its release */
        assert(key_poll(true) == 0 && !s_key_stale);
        g_key = 1; assert(key_poll(true) == 1);
        /* Held up again while the watcher reads on, its reads fresh but never queued: it sees the release and a new
         * press. The old press still ends, once, and the new one is none. */
        for (int i = 0; i < 6; i++) { g_now += 50000; assert(safe_key()); }
        g_now += 50000; g_key = 2; assert(!safe_key() && !s_key_count && !s_key_stale);
        g_now += 50000; g_key = 1; assert(safe_key() && !s_key_count && !s_key_stale);
        assert(key_poll(true) == 2 && !s_key_input_down);
        assert(key_poll(true) == 0 && !s_key_input_down && safe_key());
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        /* The same, and the input task's read then comes too late as well (the finite watcher done), finding the
         * latch empty: that stale read keeps the release owed, delivered once, and the new press is none. */
        for (int i = 0; i < 6; i++) { g_now += 50000; assert(safe_key()); }
        g_now += 50000; g_key = 2; assert(!safe_key() && !s_key_count && !s_key_stale);
        g_now += 50000; g_key = 1; assert(safe_key() && !s_key_count && !s_key_stale);
        g_now += 260000;
        assert(key_poll(true) == 2 && !s_key_input_down && s_key_stale);
        assert(key_poll(true) == 0 && !s_key_input_down && !s_key_stale && safe_key());
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
    } else if (!strcmp(argv[1], "stale_fence")) {
        ready();
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        g_key = 2; assert(!safe_key() && s_key_count == 1);   /* a release queued for the input */
        g_key = 1;                                             /* and a press latched while it was held up */
        keys_stale();
        g_key_next = 2;                                        /* a release latched between the drain's reads */
        assert(key_poll(true) == 2 && !s_key_input_down && s_key_stale);   /* the owed release; no press */
        assert(!s_key_count && s_key_known && !s_key_down);
        g_key = 1; g_key_read_fail = true;
        assert(key_poll(true) == 0 && s_key_stale);           /* a failed drain keeps the fence */
        g_key_read_fail = false;
        assert(key_poll(true) == 0 && !s_key_stale && s_key_down);   /* drained: the press is none, held */
        assert(safe_key());                                   /* the SAFE watcher still sees it held */
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);  /* a fresh press */
    } else if (!strcmp(argv[1], "stale_held")) {
        /* keys_stale while the input's press is held and the key is known down: the press goes on. */
        ready();
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        keys_stale();
        assert(key_poll(true) == 0 && s_key_input_down && !s_key_stale);
        g_key = 2; assert(key_poll(true) == 2 && !s_key_input_down);
    } else if (!strcmp(argv[1], "hold_off_retry")) {
        /* A hold-off write the PMU refuses is tried again at the reads after it, empty ones too, under the key lock,
         * with no edge of its own: the release's (hold-to-off back on), then the press's (off). */
        ready();
        g_key = 1; assert(key_poll(true) == 1 && g_shutdown == 0);
        g_shutdown_fail = true; g_key = 2;
        assert(key_poll(true) == 2 && g_shutdown == 0);   /* let go; the write refused */
        assert(key_poll(true) == 0 && g_shutdown == 0);
        g_shutdown_fail = false;
        assert(key_poll(true) == 0 && g_shutdown == 1);   /* an empty read: on again */
        g_shutdown_fail = true; g_key = 1;
        assert(key_poll(true) == 1 && g_shutdown == 1);   /* pressed; off refused */
        g_shutdown_fail = false;
        assert(safe_key() && g_shutdown == 0);            /* the watcher's read retries it too */
        assert(key_poll(true) == 0 && s_key_input_down);
    } else if (!strcmp(argv[1], "stale_repress")) {
        /* The input's press held; edges no press counts from show it let go and pressed again, PWR down at the
         * end: that press has ended (its release owed, once) and the new one is none. A read too late, the drain's
         * own read, and a release queued for it with a press after, dropped as the latch goes stale. */
        ready();
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        g_now += 260000; g_key = 3;
        assert(key_poll(true) == 2 && !s_key_input_down && s_key_stale && s_key_down);
        assert(key_poll(true) == 0 && !s_key_stale && safe_key());   /* drained, held: no press */
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);  /* a fresh press */
        keys_stale(); g_key = 3;
        assert(key_poll(true) == 2 && !s_key_input_down && !s_key_stale && s_key_down);
        g_key = 2; (void)key_poll(true);
        g_key = 1; assert(key_poll(true) == 1 && s_key_input_down);
        g_key = 2; assert(!safe_key() && s_key_count == 1);
        g_key = 1; assert(safe_key() && s_key_count == 2);
        keys_stale();
        assert(key_poll(true) == 2 && !s_key_input_down && s_key_down);
        assert(key_poll(true) == 0 && !s_key_input_down && !s_key_count);
    } else if (!strcmp(argv[1], "normal_init_held")) {
        assert(key_init() == ESP_OK && g_shutdown == 1);
        g_key = 1; assert(safe_key() && g_shutdown == 0);
        assert(init() == ESP_OK && g_shutdown == 0 && g_init == 1);   /* the actual normal-init PMU prefix */
    } else {
        g_base_missing = !strcmp(argv[1], "base_missing");
        g_read_fail = !strcmp(argv[1], "base_read_fail");
        g_bad_readback = !strcmp(argv[1], "base_bad_readback");
        g_transient_reads = !strcmp(argv[1], "base_retry_read");
        g_transient_writes = !strcmp(argv[1], "base_retry_write");
        g_probe_failures = !strcmp(argv[1], "base_retry_probe");
        g_pmu_fail = !strcmp(argv[1], "key_fail_base_cut");
        g_alloc_fail = !strcmp(argv[1], "mutex_fail_base_cut");
        int rc = safe_init();
        if (g_read_fail || g_bad_readback || g_pmu_fail || g_alloc_fail) {
            assert(rc != ESP_OK && g_warnings > 0);
        } else assert(rc == ESP_OK);
        if (g_base_missing) {
            assert(g_base_writes == 0 && g_base_deleted == 0 && g_warnings > 0);
        } else if (g_read_fail) {
            assert(g_base_writes == 0 && g_base_reads == 3 && g_retry == 2 && g_base_deleted == 1);
        } else if (g_bad_readback) {
            assert(g_base_writes == 3 && g_base_reads == 6 && g_retry == 2 && g_base_deleted == 1);
        } else {
            assert(g_base_writes == 1 && g_base_value == 0xa4 && g_base_deleted == 1);
            assert(g_retry == (!strcmp(argv[1], "base_retry_read") || !strcmp(argv[1], "base_retry_write")));
        }
        assert(s_pmu == !(g_pmu_fail || g_alloc_fail));
    }
    assert(!g_locked); if (s_key_lock) vSemaphoreDelete(s_key_lock);
    assert(g_mutexes == 0); return 0;
}
"""

DETACH_HEADER = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
static struct { int16_t *ring; unsigned ring_len, known; } s_tx;
static bool s_tx_on;
static int s_tx_mux;
#define portENTER_CRITICAL(m) do { assert(*(m) == 0); *(m) = 1; } while (0)
#define portEXIT_CRITICAL(m) do { assert(*(m) == 1); *(m) = 0; } while (0)
"""
DETACH_CASES = r"""
int main(void) {
    s_tx.ring = malloc(960); assert(s_tx.ring); s_tx.ring_len = 480; s_tx.known = 3; s_tx_on = true;
    muse_audio_detach_tx(); assert(!s_tx_on && !s_tx.ring && !s_tx.ring_len && !s_tx.known && !s_tx_mux);
    muse_audio_detach_tx(); assert(!s_tx_on && !s_tx.ring && !s_tx_mux); return 0;
}
"""


STARTUP_HEADER = r"""
#include <assert.h>
#include <stdbool.h>
#include <string.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define TAG "glue"
#define ESP_LOGE(tag, ...) (++g_errors)
#define MUSE_BOOT_SAFE 1
typedef struct { esp_err_t (*safe_key_init)(void); bool (*safe_key)(void); esp_err_t (*safe_early)(void); } muse_board_t;
static bool g_ready, g_fail, g_none, g_safe, g_early_fail;
static int g_calls, g_watches, g_errors, g_early;
static int muse_bootguard_mode(void) { return g_safe ? MUSE_BOOT_SAFE : 0; }
static int fake_early(void) { assert(!g_ready); g_early++; return g_early_fail ? ESP_FAIL : ESP_OK; }
static bool fake_key(void) { return false; }
static int fake_key_init(void) { g_calls++; if (g_fail) return ESP_FAIL; g_ready = true; return ESP_OK; }
static muse_board_t g_board = { .safe_key_init = fake_key_init, .safe_key = fake_key, .safe_early = fake_early };
static const muse_board_t *muse_board_get(void) { return g_none ? 0 : &g_board; }
static const char *esp_err_to_name(int err) { (void)err; return "fake"; }
static void muse_bootguard_entry_watch(bool (*key)(void)) {
    assert(key == fake_key && (g_ready || !g_board.safe_key_init)); g_watches++;
}
"""
STARTUP_CASES = r"""
int main(int argc, char **argv) {
    assert(argc == 2);
    g_fail = !strcmp(argv[1], "failed"); g_none = !strcmp(argv[1], "none");
    g_safe = !strcmp(argv[1], "early_safe") || !strcmp(argv[1], "early_failure");
    g_early_fail = !strcmp(argv[1], "early_failure");
    if (!strcmp(argv[1], "raw")) g_board.safe_key_init = 0;
    if (!strcmp(argv[1], "no_key")) g_board.safe_key = 0;
    muse_glue_start();
    if (g_safe) assert(g_early == 1 && g_calls == 1 && g_watches == 1 && g_errors == g_early_fail);
    else if (g_fail) assert(g_calls == 1 && !g_watches && g_errors == 1);
    else if (g_none || !g_board.safe_key) assert(!g_calls && !g_watches && !g_errors);
    else assert(g_watches == 1 && g_calls == (g_board.safe_key_init != 0) && !g_errors);
    return 0;
}
"""


class StackChanBleNativeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cc = shlex.split(os.environ.get("CC", "cc"))
        if not cls.cc or not shutil.which(cls.cc[0]):
            raise unittest.SkipTest("C compiler unavailable")
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.tmp = Path(tmp.name)
        source = BOARD.read_text()
        cls.audio_body = function(source, "audio_init")
        cls.audio = cls.compile("audio", AUDIO_HEADER + cls.audio_body + AUDIO_CASES)
        fields_start = source.index("#define KEY_PENDING_CAP")
        fields = source[fields_start:source.index("static esp_err_t key_init", fields_start)]
        fields = re.search(r"^#define KEY_FRESH_MS .*$", source, re.M).group(0) + "\n" + fields   # the board's
        keys = "\n".join(function(source, name) for name in
                         ("key_init", "key_discard", "key_stale_begin", "key_enqueue", "key_level", "key_drain", "key_poll",
                          "safe_key", "base_power_off", "safe_early", "safe_init", "keys_stale", "poll_buttons"))
        # The normal init's actual PMU prefix, before it starts any hardware.
        normal = function(source, "init").split("    /* Initialize PY32L020", 1)[0] + "    return ESP_OK;\n}\n"
        cls.keys = cls.compile("keys", KEY_HEADER + fields + keys + normal + KEY_CASES)
        glue = (ROOT / "main/muse_glue.c").read_text()
        cls.startup_body = glue[glue.index("void muse_glue_start(void)"):].split("    // An update's ask", 1)[0] + "}\n"
        cls.startup = cls.compile("startup", STARTUP_HEADER + cls.startup_body + STARTUP_CASES)
        cls.detach = cls.compile("detach", DETACH_HEADER + function(TX.read_text(), "muse_audio_detach_tx") + DETACH_CASES)

    @classmethod
    def compile(cls, name, code):
        src, exe = cls.tmp / f"{name}.c", cls.tmp / name
        src.write_text(code)
        subprocess.run([*cls.cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-Wno-unused-parameter", "-g", *sanitizer_flags("-fno-sanitize-recover=undefined"),
                        str(src), "-o", str(exe)], check=True)
        return exe

    def run_case(self, exe, *args):
        result = subprocess.run([str(exe), *args], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result.stdout

    def test_every_audio_initialization_failure_frees_all_partial_resources(self):
        steps = int(self.run_case(self.audio, "0").strip().split("=")[1])
        self.assertGreaterEqual(steps, 16)
        for fail in range(1, steps + 1):
            with self.subTest(step=fail):
                self.run_case(self.audio, str(fail))

    def test_safe_key_reads_preserve_talk_edges(self):
        self.run_case(self.keys, "keys")

    def test_combined_release_press_from_down_preserves_a_sustained_hold(self):
        self.run_case(self.keys, "combined_down")

    def test_a_let_go_and_click_from_down_leaves_no_turn_open(self):
        self.run_case(self.keys, "combined_click")

    def test_separate_watcher_observations_preserve_all_three_edges(self):
        self.run_case(self.keys, "chronology")

    def test_overflow_releases_input_and_requires_a_real_new_press(self):
        self.run_case(self.keys, "overflow")

    def test_a_refused_hold_off_write_is_tried_again_at_later_reads(self):
        self.run_case(self.keys, "hold_off_retry")

    def test_a_release_seen_in_a_stale_batch_ends_the_held_press(self):
        self.run_case(self.keys, "stale_repress")

    def test_normal_initialization_cannot_reenable_shutdown_on_a_held_key(self):
        self.run_case(self.keys, "normal_init_held")

    def test_the_actual_startup_prefix_prepares_the_key_before_arming(self):
        for case in ("prepared", "raw", "failed", "none", "no_key"):
            with self.subTest(case=case):
                self.run_case(self.startup, case)

    def test_a_press_queued_too_long_is_dropped_and_safe_keeps_the_held_level(self):
        self.run_case(self.keys, "stale")

    def test_a_press_late_after_the_read_its_clear_or_the_hold_off_counts_none(self):
        for case in ("slow_hold", "slow_read"):
            with self.subTest(case=case):
                self.run_case(self.keys, case)

    def test_a_key_held_since_start_up_is_not_down_until_pressed_again(self):
        self.run_case(self.keys, "held_at_boot")

    def test_with_no_input_task_the_watcher_queues_nothing_and_follows_the_level(self):
        self.run_case(self.keys, "no_consumer")

    def test_a_release_read_while_the_input_task_is_held_up_still_reaches_it(self):
        self.run_case(self.keys, "input_gone")

    def test_a_stale_latch_reports_no_press_until_a_checked_read_finds_it_empty(self):
        for case in ("stale_fence", "stale_held"):
            with self.subTest(case=case):
                self.run_case(self.keys, case)

    def test_the_first_read_and_a_late_read_count_no_press(self):
        for case in ("first_read", "late_read"):
            with self.subTest(case=case):
                self.run_case(self.keys, case)

    def test_a_release_seen_before_a_failed_clear_still_ends_the_press(self):
        for case in ("clear_fails", "clear_fails_applied"):
            with self.subTest(case=case):
                self.run_case(self.keys, case)

    def test_unknown_key_reads_and_clears_discard_pending_press(self):
        for case in ("failed_read", "failed_clear", "timeout"):
            with self.subTest(case=case):
                self.run_case(self.keys, case)

    def test_safe_early_action_precedes_the_storage_gated_boot_task(self):
        for case in ("early_safe", "early_failure"):
            with self.subTest(case=case):
                self.run_case(self.startup, case)

    def test_base_power_off_retries_transient_read_and_write_failures(self):
        for case in ("base_retry_read", "base_retry_write", "base_retry_probe"):
            with self.subTest(case=case):
                self.run_case(self.keys, case)

    def test_base_power_off_reports_a_failed_readback_instead_of_success(self):
        self.run_case(self.keys, "base_bad_readback")

    def test_the_base_power_cut_is_independent_of_key_initialization(self):
        for case in ("key_fail_base_cut", "mutex_fail_base_cut"):
            with self.subTest(case=case):
                self.run_case(self.keys, case)

    def test_key_initialization_failures_release_the_lock(self):
        self.run_case(self.keys, "init_failure")

    def test_safe_initialization_cuts_only_the_base_motor_power_bit(self):
        self.run_case(self.keys, "base")

    def test_safe_initialization_allows_a_missing_base(self):
        self.run_case(self.keys, "base_missing")

    def test_safe_initialization_never_clobbers_outputs_after_a_failed_read(self):
        self.run_case(self.keys, "base_read_fail")

    def test_failed_initialization_can_release_the_real_tx_clear_ring_twice(self):
        self.run_case(self.detach)


class StackChanBleProfileTest(unittest.TestCase):
    def test_the_profiles_carry_no_token_credentials_hid_or_automation(self):
        for name in ("gadget", "ble"):
            text = (ROOT / f"devices/sdkconfig.muse-m5stack-stackchan-{name}").read_text()
            self.assertNotRegex(text, r"(?m)^CONFIG_(?:GADGET_SDK_TOKEN|HOMEHUB_WIFI_SSID|HOMEHUB_WIFI_PASSWORD)=")
            self.assertNotIn("CONFIG_MUSE_GADGET_AUTOMATION=y", text)
            self.assertNotIn("CONFIG_MUSE_GADGET_BLE_HID=y", text)


if __name__ == "__main__":
    unittest.main()
