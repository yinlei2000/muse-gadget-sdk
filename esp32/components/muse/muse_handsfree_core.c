/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "muse_handsfree_core.h"
#include <limits.h>

uint64_t muse_hf_energy(const int16_t *pcm, size_t frames)
{
    if (!pcm || !frames) return 0;
    uint64_t sum = 0;
    for (size_t i = 0; i < frames; i++) {
        int64_t v = pcm[i];
        sum += (uint64_t)(v * v);
    }
    return sum / frames;
}

void muse_hf_core_reset(muse_hf_core_t *c, int64_t now)
{
    *c = (muse_hf_core_t){ .phase = MUSE_HF_SUPPRESSED, .last_ms = now,
        .quiet_until_ms = now + MUSE_HF_SETTLE_MS, .floor_energy = UINT64_MAX };
}

unsigned muse_hf_core_step(muse_hf_core_t *c, uint64_t energy, int64_t now, bool blocked)
{
    bool recording = c->phase == MUSE_HF_RECORDING;
    if (blocked || now < c->last_ms || now - c->last_ms > 250) {
        muse_hf_core_reset(c, now);
        return MUSE_HF_RESET | (recording ? MUSE_HF_DROP : 0);
    }
    c->last_ms = now;
    if (c->phase == MUSE_HF_READY || c->phase == MUSE_HF_WAITING) return 0;
    if (c->phase == MUSE_HF_SUPPRESSED) {
        if (energy < c->floor_energy) c->floor_energy = energy;
        if (now < c->quiet_until_ms) return 0;
        c->phase = MUSE_HF_ARMED;
    }
    /* Same -36 dBFS / RMS 512 starting reference as SDK energy endpointing,
     * plus a 3x RMS rise above this enable's quiet floor. Not a tuned VAD. */
    uint64_t floor = c->floor_energy == UINT64_MAX ? 0 : c->floor_energy;
    uint64_t threshold = floor > UINT64_MAX / 9 ? UINT64_MAX : floor * 9;
    if (threshold < 512u * 512u) threshold = 512u * 512u;
    if (c->phase == MUSE_HF_ARMED) {
        if (energy < c->floor_energy) c->floor_energy = energy;
        c->attack = energy >= threshold ? c->attack + 1 : 0;
        if (c->attack < 4) return 0;   /* 80 ms, not a single click/transient */
        c->phase = MUSE_HF_RECORDING;
        c->start_ms = now;
        c->silence = 0;
        return MUSE_HF_BEGIN;
    }
    c->silence = energy < threshold / 2 ? c->silence + 1 : 0;
    if (c->silence >= 35 || now - c->start_ms >= MUSE_HF_MAX_MS) {
        c->phase = MUSE_HF_READY;
        return MUSE_HF_END;
    }
    return 0;
}
