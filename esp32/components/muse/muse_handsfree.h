/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sdkconfig.h"
#include "muse_handsfree_core.h"

#if CONFIG_MUSE_HANDSFREE_VAD
/* ON requires a real local touch and a proven, PTT-ready BLE owner: `lease`
 * is mg_voice_handsfree_lease() at the touch-down, and only that lease, still
 * current at the lift, takes it. RAM only; OFF is always accepted (lease
 * unused). No remote command, fake physical press or Wi-Fi fallback. */
bool muse_handsfree_set_enabled(bool on, bool real_touch, uint32_t lease);
bool muse_handsfree_enabled(void);
/* Home opt-in and owner-authorized LIVE call capture have separate ownership.
 * A call never needs the home toggle; these reads activate no microphone. */
bool muse_handsfree_capture_enabled(void);
bool muse_handsfree_call_mic(void);
muse_hf_phase_t muse_handsfree_phase(void);
void muse_handsfree_visible(bool visible);
/* Board motion task acknowledges that servo commands have stopped. */
void muse_handsfree_motion_quiet(bool quiet);
/* Existing voice task is the only PCM/ring/encoder owner. */
void muse_handsfree_poll(void);
void muse_handsfree_audio(const int16_t *pcm, size_t frames);
void muse_handsfree_read_failed(void);
/* The board's mic DMA overflow callback (an ISR, IRAM): a buffer no read took
 * was dropped, so the next chunk counts as a gap and what was kept from before
 * it (a take under way, its pre-roll) goes. */
void muse_handsfree_mic_gap(void);
void muse_handsfree_suspend(void);
/* Voice-task-only physical PTT preemption: revoke queued automatic audio,
 * not merely the HOME opt-in or current staging buffer. */
void muse_handsfree_preempt(void);
/* Input task, at a checked physical talk-key press, before its press hook
 * (which may wait for the BLE lock a pump holds) and before its edge is
 * queued: HOME listening goes off and automatic audio not yet sent stops at
 * the sender's next slice. RAM only; the voice task's preempt cleans up. */
void muse_handsfree_pressed(void);
/* Any task, lock-free, when a card takes a call's Mic and End's place
 * (muse_call.c): automatic audio not yet sent stops at the sender's next slice
 * and its drain's next check, as at a press, even if the card goes again
 * before the voice task looks; HOME's opt-in and the call's Mic are unchanged. */
void muse_handsfree_call_covered(void);
bool muse_handsfree_ready(void);
bool muse_handsfree_send(void);
#else
static inline bool muse_handsfree_set_enabled(bool on, bool real, uint32_t lease)
{
    (void)on;
    (void)real;
    (void)lease;
    return false;
}
static inline bool muse_handsfree_enabled(void) { return false; }
static inline bool muse_handsfree_capture_enabled(void) { return false; }
static inline bool muse_handsfree_call_mic(void) { return false; }
static inline muse_hf_phase_t muse_handsfree_phase(void) { return MUSE_HF_OFF; }
static inline void muse_handsfree_visible(bool visible) { (void)visible; }
static inline void muse_handsfree_motion_quiet(bool quiet) { (void)quiet; }
static inline void muse_handsfree_poll(void) {}
static inline void muse_handsfree_audio(const int16_t *p, size_t n) { (void)p; (void)n; }
static inline void muse_handsfree_read_failed(void) {}
static inline void muse_handsfree_mic_gap(void) {}
static inline void muse_handsfree_suspend(void) {}
static inline void muse_handsfree_preempt(void) {}
static inline void muse_handsfree_pressed(void) {}
static inline void muse_handsfree_call_covered(void) {}
static inline bool muse_handsfree_ready(void) { return false; }
static inline bool muse_handsfree_send(void) { return false; }
#endif
