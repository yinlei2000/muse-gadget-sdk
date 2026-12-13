# Copyright (c) Meta Platforms, Inc. and affiliates.
# SPDX-License-Identifier: Apache-2.0
"""Stack-Chan speaker TX: the real writers and the BLE player's playback tail; synthetic audio only."""
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_sanitizers import sanitizer_flags  # noqa: E402
from test_mg_ble import MG, compile_and_run


def function(source, name):
    match = re.search(r"^(?:static )?[\w *]+\b" + name + r"\([^;{]*\)\s*\{", source, re.M)
    if not match:
        raise AssertionError(name)
    pos, depth = match.end(), 1
    while depth:
        depth += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[match.start():pos]


HEADER = r'''
#include <assert.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "mg_speaker_energy.h"
#define STACKCHAN_TX 1
#define MUSE_AUDIO_CHUNK 320
#define CHANNELS 2
#define MUSE_AUDIO_RATE 16000
#define MG_PLAY_OUT_RATE 16000
#define TX_PIECE 160
#define pdMS_TO_TICKS(ms) (ms)
#define pdTRUE 1
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_TIMEOUT -2
#define ESP_ERR_INVALID_STATE -3
typedef int esp_err_t;
typedef pthread_mutex_t *SemaphoreHandle_t;
typedef void *TaskHandle_t;
/* Tasks: the BLE player is 1, the voice task 2. */
static _Thread_local intptr_t task_id = 1;
static TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (TaskHandle_t)task_id; }
static pthread_mutex_t tx = PTHREAD_MUTEX_INITIALIZER, audio = PTHREAD_MUTEX_INITIALIZER, gate = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static SemaphoreHandle_t s_tx_lock = &tx;
static int16_t s_out_stereo[MUSE_AUDIO_CHUNK * CHANNELS];
static int16_t s_tx_stereo[TX_PIECE * CHANNELS];
static bool s_open = true, s_ready = true, take_fail, audio_lock_fail, speaker_on = true, quiet;
static _Thread_local bool audio_held;
static bool first_in, second_in, release_first, hold_first;
static int64_t now_us = 1000000;
static int64_t esp_timer_get_time(void) { return now_us; }
static void vTaskDelay(unsigned ticks) { now_us += (int64_t)ticks * 1000; }
static void signal_second(void) { if (task_id == 2) { pthread_mutex_lock(&gate); second_in = true; pthread_cond_broadcast(&cv); pthread_mutex_unlock(&gate); } }
static int xSemaphoreTake(SemaphoreHandle_t h, unsigned ms) { (void)ms; signal_second(); if (take_fail) return 0; return pthread_mutex_lock(h) == 0; }
static void xSemaphoreGive(SemaphoreHandle_t h) { pthread_mutex_unlock(h); }
static bool lock_within(int ms, const char *who) { (void)ms; (void)who; signal_second(); if (audio_lock_fail) return false; pthread_mutex_lock(&audio); audio_held = true; return true; }
static void unlock(void) { audio_held = false; pthread_mutex_unlock(&audio); }
static struct { bool mic_init; } board, *muse_board = &board;
static bool muse_mirror_audio_playback(const int16_t *p, size_t n) { (void)p; (void)n; return false; }
static bool ensure_open(void) { return true; }
static esp_err_t closed_wait(size_t n) { (void)n; return ESP_FAIL; }
static bool muse_settings_speaker_on(void) { return speaker_on; }
static bool muse_motion_quiet(void) { return quiet; }
/* The clear's bookkeeping: what each write says went into the DMA. */
static size_t noted, noted_muted;
static size_t muse_audio_tx_note_begin(size_t n) { assert(n && n <= TX_PIECE); return n; }
static void muse_audio_tx_note_write(const int16_t *p, size_t n, bool mute) { (void)p; noted += n; if (mute) noted_muted += n; }
/* No esp_codec_dev_write here: it drops the driver's count, and these writers can't reach it. */
/* The I2S driver: what it copied into DMA is the truth, a short count included. */
typedef struct { int16_t value; size_t frames; intptr_t task; } submit_t;
static submit_t submits[16];
static unsigned nsubmits;
static long take_bytes = -1;   /* the next submit takes only this much (-1: all) */
static esp_err_t submit_err;
static void (*after_submit)(void);
static esp_err_t muse_audio_tx_submit(const void *stereo, size_t bytes, size_t *written) {
    assert(audio_held && s_open && bytes % 4 == 0 && bytes <= sizeof(s_tx_stereo));
    if (task_id == 1 && hold_first) { pthread_mutex_lock(&gate); first_in = true; pthread_cond_broadcast(&cv); while (!release_first) pthread_cond_wait(&cv, &gate); pthread_mutex_unlock(&gate); hold_first = false; }
    size_t take = take_bytes < 0 ? bytes : (size_t)take_bytes;
    take_bytes = -1;
    const int16_t *p = stereo;
    for (size_t i = 0; i < take / 2; i++) assert(p[i] == p[0]);   /* one writer's samples, never another's */
    submits[nsubmits++] = (submit_t){ p[0], take / 4, task_id };
    *written = take;
    now_us += 10000;
    if (after_submit) { void (*f)(void) = after_submit; after_submit = NULL; f(); }
    esp_err_t e = submit_err;
    submit_err = ESP_OK;
    return e;
}
static int volume = 90;
static int muse_settings_volume(void) { return volume; }
static int speaker_volume(void) { return speaker_on ? volume : 0; }   /* as the glue reports it */
static uint32_t speaker_depth_us(void) { return 30000; }
'''

TAIL = r'''
static bool speaker_write(const int16_t *pcm, size_t n) { return muse_audio_write_chained(pcm, n) == ESP_OK; }   /* as the glue does */
static struct { bool (*speaker_write)(const int16_t *, size_t); int (*speaker_volume)(void); uint32_t (*speaker_depth_us)(void); }
    s_platform = { speaker_write, speaker_volume, speaker_depth_us };
@BLE@
static int16_t loud[320];
static void reset(void) { nsubmits = 0; noted = noted_muted = 0; atomic_store(&s_speaker_until_us, 0); now_us = 1000000; }
static void *player(void *unused) { (void)unused; task_id = 1; hold_first = true; speaker(loud, 320); return NULL; }
static void *diagnostic(void *unused) { (void)unused; task_id = 2; for (int i = 0; i < 640; i++) s_out_stereo[i] = 2222; diag_write(); return NULL; }
static void close_now(void) { s_open = false; }   /* muse_audio_power(false), between pieces */
static void speaker_off_now(void) { speaker_on = false; }   /* Settings, while the piece is in the driver */
static void volume_zero_now(void) { volume = 0; }
static void speaker_on_now(void) { speaker_on = true; }
int main(void) {
    for (int i = 0; i < 320; i++) loud[i] = 1111;
    /* The player and a diagnostic at once: whole turns, each piece its own writer's, both tracked. */
    pthread_t a, b;
    pthread_create(&a, NULL, player, NULL);
    pthread_mutex_lock(&gate); while (!first_in) pthread_cond_wait(&cv, &gate); pthread_mutex_unlock(&gate);
    pthread_create(&b, NULL, diagnostic, NULL);
    pthread_mutex_lock(&gate); while (!second_in) pthread_cond_wait(&cv, &gate);
    release_first = true; pthread_cond_broadcast(&cv); pthread_mutex_unlock(&gate);
    pthread_join(a, NULL); pthread_join(b, NULL);
    assert(nsubmits == 4 && noted == 640 && !noted_muted);
    assert(submits[0].value == 1111 && submits[1].value == 1111 && submits[0].task == 1 && submits[1].task == 1);
    assert(submits[2].value == 2222 && submits[3].value == 2222 && submits[2].task == 2 && submits[3].task == 2);
    assert(mg_ble_speaker_active());   /* the player's speech */

    /* A diagnostic or the device's own sound never extends the BLE playback tail. */
    reset(); task_id = 2;
    assert(muse_audio_write_chained(loud, 320) == ESP_OK && nsubmits == 2 && !mg_ble_speaker_active());
    task_id = 1;

    /* One piece of speech: its tail runs from when it went in (the driver took 10 ms). */
    reset(); speaker(loud, 160);
    assert(nsubmits == 1 && atomic_load(&s_speaker_until_us) == 1010000 + 30000 + 300000);
    /* Silence, then speech the driver takes only part of (ESP_OK with a short count: the channel
     * stopped mid-write). The write fails, but what played holds the tail from when it went in;
     * the rest is never submitted or counted. */
    reset();
    static int16_t mixed[480];
    for (int i = 0; i < 480; i++) mixed[i] = i < 160 ? 0 : 1111;
    speaker(mixed, 160);
    assert(nsubmits == 1 && !mg_ble_speaker_active());
    take_bytes = 400;
    speaker(mixed + 160, 320);
    assert(nsubmits == 2 && submits[1].frames == 100 && noted == 260);
    assert(atomic_load(&s_speaker_until_us) == 1020000 + 330000 && mg_ble_speaker_active());
    take_bytes = 0;                       /* speech the driver took none of */
    reset(); speaker(loud, 160);
    assert(nsubmits == 1 && submits[0].frames == 0 && !noted && !mg_ble_speaker_active());

    /* The speaker turned off (or the volume to 0) after the piece went out unmuted: what played still
     * holds the tail, from the writer's own account, not a setting read afterwards. */
    reset(); after_submit = speaker_off_now;
    speaker(loud, 160);
    assert(nsubmits == 1 && submits[0].value == 1111 && mg_ble_speaker_active());
    speaker_on = true;
    reset(); after_submit = volume_zero_now;
    speaker(loud, 160);
    assert(nsubmits == 1 && mg_ble_speaker_active());
    /* ...and off (or at 0) when it was written: silence or nothing heard, however the setting changes after. */
    reset(); speaker_on = false; after_submit = speaker_on_now;
    speaker(loud, 160);
    assert(nsubmits == 1 && submits[0].value == 0 && !mg_ble_speaker_active());
    reset(); after_submit = NULL;
    speaker(loud, 160);
    assert(!mg_ble_speaker_active());   /* volume still 0: written, but not heard */
    volume = 90;
    /* Muted while it plays (the motion's quiet): silence went in, so no tail. */
    reset(); quiet = true;
    speaker(loud, 320);
    assert(nsubmits == 2 && submits[0].value == 0 && noted_muted == 320 && !mg_ble_speaker_active());
    quiet = false;

    /* Closed between pieces: the first piece's tail stays, the second never reaches the channel. */
    reset(); after_submit = close_now;
    speaker(loud, 320);
    assert(nsubmits == 1 && noted == 160 && mg_ble_speaker_active() && atomic_load(&s_speaker_until_us) == 1340000);
    s_open = true;

    /* No audio lock, or no turn at the speaker: nothing submitted, nothing counted, locks released. */
    reset(); audio_lock_fail = true;
    assert(muse_audio_write_chained(loud, 160) == ESP_FAIL && !nsubmits && !noted);
    audio_lock_fail = false; take_fail = true;
    assert(muse_audio_write_chained(loud, 160) == ESP_ERR_TIMEOUT && !nsubmits);
    take_fail = false; submit_err = ESP_ERR_TIMEOUT; take_bytes = 0;
    assert(muse_audio_write_chained(loud, 320) == ESP_FAIL && nsubmits == 1);
    assert(muse_audio_write_chained(loud, 320) == ESP_OK && nsubmits == 3);

    /* The tail ends, and an old deadline never comes back (a 32-bit ms stamp did after 24.9 days). */
    reset(); speaker(loud, 160);
    now_us = 1340000; assert(!mg_ble_speaker_active());
    now_us = 1000000 + (1LL << 31) * 1000 + 1000; assert(!mg_ble_speaker_active());
    s_ready = false; assert(!mg_ble_speaker_active());
    puts("PASS speaker TX turns, diagnostics, checked partial submission and playback tail");
    return 0;
}
'''


class StackChanSpeakerTx(unittest.TestCase):
    def test_writers_take_turns_and_the_tail_follows_what_the_driver_took(self):
        audio = (MG.parent / "muse/muse_audio.c").read_text()
        ble = (MG / "mg_ble.c").read_text()
        state = ble[ble.index("static _Atomic int64_t s_speaker_until_us;"):ble.index("/* Energetic PCM just went")]
        ble_part = state + "\n".join(function(ble, name) for name in
                                     ("speaker_muted", "speaker_tail", "mg_ble_speaker_active", "mg_ble_speaker_played",
                                      "speaker"))
        audio_part = "\n".join(function(audio, name) for name in ("tx_piece", "diag_write", "muse_audio_write_chained"))
        code = HEADER + "void mg_ble_speaker_played(const int16_t *pcm, size_t frames);\n" + audio_part + \
            TAIL.replace("@BLE@", ble_part)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "test.c"
            p.write_text(code)
            out = compile_and_run(self, [p], [], [MG], extra=[*sanitizer_flags("-fno-sanitize-recover=undefined"), "-pthread"])
        self.assertIn("PASS speaker TX", out)


if __name__ == "__main__":
    unittest.main()
