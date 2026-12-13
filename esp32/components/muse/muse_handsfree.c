/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "muse_handsfree.h"
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mg_voice.h"
#include "muse_call.h"
#include "muse_mic_ring.h"
#include "muse_passcode.h"
#include "muse_state.h"
#if CONFIG_MUSE_VIDEO
#include "muse_video.h"
#endif

#define STAGE_FRAMES (16u * (MUSE_HF_MAX_MS + 400u))
#define PRE_FRAMES (MUSE_HF_CHUNK_FRAMES * MUSE_HF_PREROLL_CHUNKS)
static atomic_bool s_visible, s_motion_quiet;
/* HOME's opt-in and the capture generation in one word: bit 0 is the opt-in,
 * the rest the generation. An opt-in and a revocation each move the generation
 * in the same store, so a revocation judged on an older word fails instead of
 * switching off a newer opt-in. */
#define CONSENT_ON 1u
#define CONSENT_STEP 2u
static atomic_uint s_consent = CONSENT_STEP;   /* generation 1, HOME off */
static atomic_uint s_lease;
static atomic_uint s_lease_call;
static atomic_uint s_mic_gaps;   /* the mic DMA's overflows (muse_handsfree_mic_gap) */
static atomic_int s_phase, s_capture_mode;
enum {
    CAPTURE_OFF,
    CAPTURE_HOME,
    CAPTURE_CALL,
};
/* Only the existing voice task owns everything below. */
static muse_hf_core_t s_core;
static uint32_t s_seen;
static uint32_t s_sent;   /* the generation the last take was handed over under */
static uint32_t s_gaps_seen;   /* s_mic_gaps as the last chunk saw it */
static int16_t *s_pre, *s_stage;
static size_t s_pre_next, s_pre_fill, s_frames;
static bool s_own_capture, s_ring_owned, s_reply_seen;
static bool s_took_turn;   /* this take's BEGIN set the own turn and LISTENING (HOME's, outside a call) */
static int64_t s_wait_started, s_reply_tail;
/* A call's stage that couldn't be allocated, and for which call and lease:
 * tried again only for another, with one hint per such failure. */
static bool s_stage_failed;
static uint32_t s_failed_call, s_failed_lease;
static const char *TAG = "handsfree";

/* The owner's live call with its Mic on and Mic and End on show: a card in
 * their place pauses capture as sleep does, until the card goes. */
static bool call_wanted(void)
{
    return muse_call_owner_active() && muse_call_mic_enabled() && muse_call_phase(NULL) == MUSE_CALL_LIVE &&
           !muse_call_card_pauses_capture() && !muse_state_asleep() && !muse_passcode_locked() &&
           muse_state_mode(NULL) != MUSE_MODE_OFF;
}

static uint32_t generation(void) { return atomic_load(&s_consent) >> 1; }
static void next_generation(void) { atomic_fetch_add(&s_consent, CONSENT_STEP); }

/* HOME off from the word `seen`, moving the generation if HOME was on: false,
 * with nothing changed, once the word has moved since. */
static bool revoke_from(unsigned seen)
{
    unsigned next = seen & CONSENT_ON ? (seen + CONSENT_STEP) & ~CONSENT_ON : seen;
    return atomic_compare_exchange_strong(&s_consent, &seen, next);
}

/* HOME's own opt-in in `word`, still on show: video drawing past LVGL stops
 * the UI tick that would hide it, so it is read here, at once. */
static bool home_wanted(unsigned word)
{
    bool covered = false;
#if CONFIG_MUSE_VIDEO
    covered = muse_video_is_open();
#endif
    return (word & CONSENT_ON) && atomic_load(&s_visible) && !covered && !muse_call_active();
}

bool muse_handsfree_enabled(void) { return atomic_load(&s_consent) & CONSENT_ON; }
bool muse_handsfree_capture_enabled(void) { return muse_handsfree_enabled() || call_wanted(); }
bool muse_handsfree_call_mic(void) { return atomic_load(&s_capture_mode) == CAPTURE_CALL && call_wanted(); }
muse_hf_phase_t muse_handsfree_phase(void) { return (muse_hf_phase_t)atomic_load(&s_phase); }
void muse_handsfree_motion_quiet(bool quiet) { atomic_store(&s_motion_quiet, quiet); }

bool muse_handsfree_set_enabled(bool on, bool real, uint32_t lease)
{
    if (!on) {
        unsigned seen;
        do {
            seen = atomic_load(&s_consent);
        } while (!revoke_from(seen));
        if (atomic_load(&s_capture_mode) != CAPTURE_CALL) atomic_store(&s_phase, MUSE_HF_OFF);
        return true;
    }
    /* The word at the lift, before the lease look-up (which can wait for the
     * BLE lock): a PWR press from here on moves it. */
    unsigned seen = atomic_load(&s_consent);
    if (muse_call_active()) return false;   /* the home control never owns a call's mic */
    if (!real || !lease || !atomic_load(&s_visible) || muse_state_asleep() || muse_passcode_locked() ||
        muse_state_mode(NULL) == MUSE_MODE_OFF) return false;
    /* Only for the session the touch began in: a contact that spans a new
     * lease (a re-proof, readiness lost and back) opts in for nothing. */
    uint32_t call = muse_call_generation();
    if (mg_voice_handsfree_lease() != lease || muse_call_generation() != call) return false;
    /* The lease first, so a pass that reads the new word reads its lease too
     * (sync_mode). Then ON in one step from the lift's word, never retried: a
     * word that moved since is a press or revocation newer than the lift, and
     * it stands. */
    atomic_store(&s_lease, lease);
    atomic_store(&s_lease_call, call);
    if (!atomic_compare_exchange_strong(&s_consent, &seen, (seen + CONSENT_STEP) | CONSENT_ON)) return false;
    atomic_store(&s_phase, MUSE_HF_SUPPRESSED);
    return true;
}

void muse_handsfree_visible(bool visible)
{
    atomic_store(&s_visible, visible);
    if (!visible) muse_handsfree_set_enabled(false, false, 0);
}

static bool current(uint32_t gen)
{
    unsigned word = atomic_load(&s_consent);
    int mode = atomic_load(&s_capture_mode);
    bool wanted = mode == CAPTURE_CALL ? call_wanted() : mode == CAPTURE_HOME && home_wanted(word);
    return wanted && (word >> 1) == gen &&
           !muse_state_asleep() && !muse_passcode_locked() && muse_state_mode(NULL) != MUSE_MODE_OFF &&
           muse_call_generation() == atomic_load(&s_lease_call);
}

static void clear_audio(void)
{
    if (s_stage) memset(s_stage, 0, s_frames * sizeof(*s_stage));
    if (s_pre) memset(s_pre, 0, PRE_FRAMES * sizeof(*s_pre));
    s_pre_next = s_pre_fill = s_frames = 0;
}

static void end_capture(void)
{
    bool call_ring = muse_handsfree_call_mic() && current(s_seen);
    if (s_ring_owned || call_ring) muse_mic_ring_set(call_ring);
    s_ring_owned = call_ring;
    if (s_own_capture) muse_state_set_level(0);
    /* What BEGIN took goes back, whatever started since: a call that cut a
     * HOME take short doesn't leave HOME in LISTENING with the turn held. */
    if (s_took_turn) {
        muse_state_set_own_turn(false);
        if (muse_state_mode(NULL) == MUSE_MODE_LISTENING) muse_state_set_mode(MUSE_MODE_IDLE);
    }
    s_own_capture = s_took_turn = false;
}

static bool sync_mode(void)
{
    unsigned judged = atomic_load(&s_consent);   /* the opt-in this pass reads; a new one moves it */
    uint32_t call = muse_call_generation();
    bool automatic = call_wanted();
    int mode = automatic ? CAPTURE_CALL : CAPTURE_HOME;
    bool wanted = automatic || home_wanted(judged);
    uint32_t lease = automatic ? mg_voice_call_capture_lease() : mg_voice_handsfree_lease();
    bool safe = wanted && lease && !muse_state_asleep() && !muse_passcode_locked() &&
                muse_state_mode(NULL) != MUSE_MODE_OFF && muse_call_generation() == call;
    if (!safe || (!automatic && (lease != atomic_load(&s_lease) || call != atomic_load(&s_lease_call)))) {
        /* Off from the word this pass read, in one step: a real-touch opt-in
         * (or a revocation) published since moved it, and the next pass
         * judges that, never this stale reading. */
        if (!revoke_from(judged)) return false;
        if (atomic_exchange(&s_capture_mode, CAPTURE_OFF) != CAPTURE_OFF) next_generation();
        clear_audio();
        free(s_pre);
        free(s_stage);
        s_pre = s_stage = NULL;
        end_capture();
        atomic_store(&s_phase, MUSE_HF_OFF);
        s_seen = judged >> 1;   /* never an opt-in's published meanwhile: the pass that takes one starts afresh */
        return false;
    }
    if (automatic && s_stage_failed && call == s_failed_call && lease == s_failed_lease) return false;
    if (automatic && (atomic_load(&s_capture_mode) != mode || lease != atomic_load(&s_lease) ||
                      call != atomic_load(&s_lease_call))) {
        muse_handsfree_set_enabled(false, false, 0);
        atomic_store(&s_capture_mode, CAPTURE_OFF);
        clear_audio();
        end_capture();
        atomic_store(&s_lease, lease);
        atomic_store(&s_lease_call, call);
        next_generation();
    }
    atomic_store(&s_capture_mode, mode);
    uint32_t gen = generation();
    if (s_seen != gen) {
        clear_audio();
        end_capture();
        muse_hf_core_reset(&s_core, esp_timer_get_time() / 1000);
        s_seen = gen;
    }
    if (!s_stage) {
        const size_t stage = STAGE_FRAMES * sizeof(int16_t), pre = PRE_FRAMES * sizeof(int16_t);
        const uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        /* Both with 128 KB to spare, each in one piece: the free total says
         * nothing of how it is split. */
        if (heap_caps_get_free_size(caps) >= stage + pre + 128u * 1024u &&
            heap_caps_get_largest_free_block(caps) >= stage) {
            s_stage = heap_caps_malloc(stage, caps);
            if (s_stage && heap_caps_get_largest_free_block(caps) >= pre) s_pre = heap_caps_malloc(pre, caps);
        }
        if (!s_stage || !s_pre) {
            atomic_store(&s_capture_mode, CAPTURE_OFF);
            muse_handsfree_set_enabled(false, false, 0);
            atomic_store(&s_phase, MUSE_HF_OFF);
            end_capture();
            free(s_stage);
            free(s_pre);
            s_stage = s_pre = NULL;
            s_stage_failed = automatic;   /* HOME is off now: its next tap tries again */
            s_failed_call = call;
            s_failed_lease = lease;
            muse_state_set_hint("Listening unavailable: memory");
            return false;
        }
        s_stage_failed = false;
    }
    return true;
}

void muse_handsfree_poll(void) { (void)sync_mode(); }

static void reset_after_playback(int64_t now)
{
    uint64_t floor = s_core.floor_energy;
    muse_hf_core_reset(&s_core, now);
    /* A call's reply is not a new listening opt-in. Preserve its measured
     * quiet floor so an immediate spoken response isn't calibrated as noise. */
    if (atomic_load(&s_capture_mode) == CAPTURE_CALL && floor != UINT64_MAX) {
        s_core.floor_energy = floor;
        s_core.quiet_until_ms = now;   /* speaker PCM tail already supplied the echo guard */
    }
}

void muse_handsfree_suspend(void)
{
    if (!sync_mode()) return;
    clear_audio();
    end_capture();
    if (s_core.phase == MUSE_HF_WAITING) return;
    reset_after_playback(esp_timer_get_time() / 1000);
    atomic_store(&s_phase, MUSE_HF_SUPPRESSED);
}

void muse_handsfree_preempt(void)
{
    muse_handsfree_set_enabled(false, false, 0);
    next_generation();
    atomic_store(&s_capture_mode, CAPTURE_OFF);
    clear_audio();
    end_capture();
    atomic_store(&s_phase, MUSE_HF_OFF);
    /* The take last handed over, by the generation it went under: the press
     * (muse_handsfree_pressed) moved past it already, so it fails current()
     * at its drain's next check; this ends that drain now, before the press's
     * own turn. Only this task sends a take, so no later one is hit. */
    mg_voice_handsfree_cancel(current, s_sent);
}

/* The press reaches the voice task only once that task is back from a staged
 * take it may be sending: the new generation fails current() at the take's
 * next slice and in its drain, so audio not yet sent stays here. HOME goes off
 * in the same step that moves the generation: an opt-in whose lift read the
 * word before this press fails to publish, and one published before it ends. */
void muse_handsfree_pressed(void)
{
    unsigned w = atomic_load(&s_consent);
    while (!atomic_compare_exchange_weak(&s_consent, &w, (w + CONSENT_STEP) & ~CONSENT_ON)) {
    }
    if (atomic_load(&s_capture_mode) != CAPTURE_CALL) atomic_store(&s_phase, MUSE_HF_OFF);
}

/* A card took Mic and End's place (muse_call.c): the generation moves on as at
 * a press, HOME's opt-in left as it is, so the take under way fails current()
 * at once, staged or handed over, even if the card is gone again by this
 * task's next pass, which then starts afresh. */
void muse_handsfree_call_covered(void)
{
    next_generation();
}

void muse_handsfree_read_failed(void)
{
    if (s_own_capture) {
        ESP_LOGI(TAG, "speech-gated take dropped: failed mic read (mic DMA overflows so far: %u)",
                 (unsigned)atomic_load(&s_mic_gaps));
    }
    muse_handsfree_suspend();
}

void IRAM_ATTR muse_handsfree_mic_gap(void)
{
    atomic_fetch_add(&s_mic_gaps, 1);
}

void muse_handsfree_audio(const int16_t *pcm, size_t frames)
{
    if (!sync_mode()) return;
    int64_t now = esp_timer_get_time() / 1000;
    /* The mic's DMA dropped audio since the last chunk: this one doesn't
     * follow what came before, a gap as a late read is. */
    uint32_t gaps = atomic_load(&s_mic_gaps);
    bool gap = gaps != s_gaps_seen;
    s_gaps_seen = gaps;
    bool automatic = atomic_load(&s_capture_mode) == CAPTURE_CALL;
    bool audible = mg_voice_speaker_active() || (!automatic && muse_state_mode(NULL) == MUSE_MODE_SPEAKING);
    if (s_core.phase == MUSE_HF_WAITING) {
        if (audible) {
            s_reply_seen = true;
            s_reply_tail = now + (automatic ? 0 : MUSE_HF_SETTLE_MS);
        }
        /* 30 s to hear a reply begin (a call's silent or muted one waits that
         * long too); one heard by then plays out to its end and tail. */
        if (!s_reply_seen && now - s_wait_started >= 30000) {
            if (automatic) {
                clear_audio();
                end_capture();
                reset_after_playback(now);
                atomic_store(&s_phase, MUSE_HF_SUPPRESSED);
            } else {
                muse_handsfree_set_enabled(false, false, 0);
                (void)sync_mode();
                muse_state_set_hint("Listening: reply timeout, tap again");
            }
            return;
        }
        bool done = !audible && now >= s_reply_tail &&
                    ((s_reply_seen && (automatic || now - s_wait_started >= MUSE_HF_SETTLE_MS)) ||
                     (!muse_call_active() && muse_state_mode(NULL) == MUSE_MODE_IDLE));
        if (done) {
            reset_after_playback(now);
            atomic_store(&s_phase, MUSE_HF_SUPPRESSED);
            if (!automatic) return;
            /* Reuse this safe mic frame in a calibrated call: do not lose
             * a short follow-up after the actual speaker tail has ended. */
        } else {
            return;
        }
    }
    bool blocked = !pcm || frames != MUSE_HF_CHUNK_FRAMES || !atomic_load(&s_motion_quiet) || audible ||
                   (!s_own_capture && !automatic && muse_state_mode(NULL) != MUSE_MODE_IDLE) ||
                   (muse_call_active() && muse_call_phase(NULL) != MUSE_CALL_LIVE);
    if (blocked) {
        muse_handsfree_suspend();
        return;
    }
    if (s_core.phase == MUSE_HF_READY) return;
    bool was_recording = s_core.phase == MUSE_HF_RECORDING;
    uint64_t energy = muse_hf_energy(pcm, frames);
    unsigned events = muse_hf_core_step(&s_core, energy, now, gap);
    if (events & MUSE_HF_RESET) {   /* a gap: pre-roll from before it never leads a new take */
        if (events & MUSE_HF_DROP) {
            ESP_LOGI(TAG, "speech-gated take dropped: %s (mic DMA overflows so far: %u)",
                     gap ? "mic DMA overflow" : "late mic read", (unsigned)gaps);
        }
        clear_audio();
        end_capture();
    }
    if (s_core.phase == MUSE_HF_ARMED || events & MUSE_HF_BEGIN) {
        memcpy(s_pre + s_pre_next * frames, pcm, frames * sizeof(*pcm));
        s_pre_next = (s_pre_next + 1) % MUSE_HF_PREROLL_CHUNKS;
        if (s_pre_fill < MUSE_HF_PREROLL_CHUNKS) s_pre_fill++;
    }
    if (events & MUSE_HF_BEGIN) {
        for (size_t i = 0; i < s_pre_fill; i++) {
            size_t slot = (s_pre_next + MUSE_HF_PREROLL_CHUNKS - s_pre_fill + i) % MUSE_HF_PREROLL_CHUNKS;
            memcpy(s_stage + s_frames, s_pre + slot * frames, frames * sizeof(*pcm));
            s_frames += frames;
        }
        s_own_capture = true;
        s_took_turn = !muse_call_active();
        if (s_took_turn) {
            muse_state_set_own_turn(true);
            muse_state_set_mode(MUSE_MODE_LISTENING);
        }
    } else if (was_recording && !(events & MUSE_HF_DROP)) {
        if (s_frames + frames <= STAGE_FRAMES) {
            memcpy(s_stage + s_frames, pcm, frames * sizeof(*pcm));
            s_frames += frames;
        } else {
            /* The stage is full (mg_voice_handsfree_send's limit): the take
             * ends here and goes as far as it got. */
            s_core.phase = MUSE_HF_READY;
        }
    }
    if (!current(s_seen)) {
        clear_audio();
        end_capture();
        return;
    }
    atomic_store(&s_phase, s_core.phase);
    bool ring = automatic || s_core.phase == MUSE_HF_ARMED || s_core.phase == MUSE_HF_RECORDING;
    if (ring || s_ring_owned) muse_mic_ring_set(ring);
    s_ring_owned = ring;
    if (s_core.phase == MUSE_HF_RECORDING) muse_state_set_level(energy > 4096u * 4096u ? 1.f :
                                                              (float)energy / (4096u * 4096u));
}

bool muse_handsfree_ready(void) { return atomic_load(&s_capture_mode) != CAPTURE_OFF && s_core.phase == MUSE_HF_READY; }

bool muse_handsfree_send(void)
{
    if (!sync_mode() || s_core.phase != MUSE_HF_READY || !s_frames) return false;
    atomic_store(&s_phase, MUSE_HF_READY);
    uint32_t gen = s_seen, lease = atomic_load(&s_lease);
    /* Playback that began since the last mic frame wins: the take is dropped,
     * as that frame would have dropped it, with no caption. Checked once, here:
     * handed over, the take holds the turn as a press does. */
    bool heard = mg_voice_speaker_active();
    s_sent = gen;
    bool sent = !heard && mg_voice_handsfree_send(s_stage, s_frames, lease, current, gen);
    clear_audio();
    end_capture();
    int64_t now = esp_timer_get_time() / 1000;
    if (sent && current(gen)) {
        s_core.phase = MUSE_HF_WAITING;
        s_wait_started = now;
        s_reply_tail = now + MUSE_HF_SETTLE_MS;
        s_reply_seen = false;
        atomic_store(&s_phase, MUSE_HF_WAITING);
    } else {
        reset_after_playback(now);
        atomic_store(&s_phase, MUSE_HF_SUPPRESSED);
        /* Not for a take a press, a cover, sleep, a call or an ended lease
         * (proof or readiness lost) stopped: nothing failed there. The lease
         * it went under is checked once the send is back (that read can wait
         * for the BLE lock), then its generation. */
        if (!heard && !muse_call_active() && mg_voice_handsfree_lease() == lease && current(gen)) {
            muse_state_set_hint("Listening: couldn't send");
        }
    }
    ESP_LOGI(TAG, "speech-gated utterance %s (no Wi-Fi or clip fallback)", sent ? "sent" : "discarded");
    return sent;
}
