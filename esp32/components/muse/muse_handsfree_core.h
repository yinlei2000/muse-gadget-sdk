/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    MUSE_HF_OFF, MUSE_HF_SUPPRESSED, MUSE_HF_ARMED, MUSE_HF_RECORDING,
    MUSE_HF_READY, MUSE_HF_WAITING,
} muse_hf_phase_t;

/* RESET: continuity was lost and the core started over; whatever the caller
 * kept from before (its pre-roll) goes too. DROP comes with it when a take
 * was recording. */
enum { MUSE_HF_BEGIN = 1, MUSE_HF_END = 2, MUSE_HF_DROP = 4, MUSE_HF_RESET = 8 };
#define MUSE_HF_CHUNK_FRAMES 320
#define MUSE_HF_PREROLL_CHUNKS 20
#define MUSE_HF_MAX_MS 15000
#define MUSE_HF_SETTLE_MS 500

typedef struct {
    muse_hf_phase_t phase;
    int64_t quiet_until_ms, last_ms, start_ms;
    uint64_t floor_energy;
    unsigned attack, silence;
} muse_hf_core_t;

/* Energy gate, not a speech classifier. Fixed 20 ms mono/16 kHz chunks;
 * no allocation, device, transport or model. */
uint64_t muse_hf_energy(const int16_t *pcm, size_t frames);
void muse_hf_core_reset(muse_hf_core_t *core, int64_t now_ms);
unsigned muse_hf_core_step(muse_hf_core_t *core, uint64_t energy, int64_t now_ms, bool blocked);
