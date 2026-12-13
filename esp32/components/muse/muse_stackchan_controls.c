/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "muse_stackchan_controls.h"
#include <string.h>
#include "esp_log.h"
#include "mg_ble.h"
#include "mg_voice.h"
#include "muse_handsfree.h"
#include "muse_call.h"
#include "muse_icons.h"
#include "muse_input.h"
#include "muse_lang.h"
#include "muse_menu.h"
#include "muse_passcode.h"
#include "muse_passcode_ui.h"
#include "muse_stackchan_video.h"
#include "muse_state.h"
#include "muse_touch.h"
#include "muse_ui.h"
#if CONFIG_MUSE_VIDEO
#include "muse_video.h"
#endif

#define CONTROL_PX 56
#define CONTROL_MARGIN 8
#define CONTROL_ICON_PX 28
enum { CALL_NONE, CALL_START, CALL_END };
static lv_obj_t *s_mic, *s_mic_icon, *s_mic_text, *s_call, *s_call_icon, *s_call_text;
static bool s_shown, s_shown_call, s_shown_on;
static uint32_t s_shown_gen;   /* the call generation the controls were last drawn for */
/* A control counts a contact only once what it means now is on the panel:
 * pending until it is drawn, marked at that drawing (muse_stackchan_panel_mark),
 * armed once that drawing is on the panel (muse_stackchan_panel_seen), at the
 * read count of that observation (muse_touch_contact_fresh). A change of what
 * it means, or a drawing that never reached the panel, starts it over. */
static struct { bool pending, marked, armed; muse_stackchan_panel_mark_t mark; uint32_t at; } s_arm[2];
static struct { bool down, cancelled, on, ask_app; uint8_t call; uint32_t call_generation, lease; } s_press[2];
/* What each control was last styled with ([0] Mic, [1] Call): LVGL redraws an
 * object at every style set, changed or not, so the tick sets only changes. */
static struct { bool set; uint32_t bg, ink; muse_icon_t icon; } s_style[2];

static bool controls_allowed(void)
{
    bool covered = false;
#if CONFIG_MUSE_VIDEO
    covered = muse_video_is_open();   /* video owns the panel past LVGL: HOME is hidden under it */
#endif
    /* Aligned: a swipe hides HOME from its first movement, not once its tile changes. */
    return !covered && muse_ui_face_active() && muse_ui_face_aligned() && !muse_ui_image_shown() &&
           !muse_state_asleep() && !muse_ui_card_shown() && !muse_ui_update_prompt_shown() && !muse_menu_is_open() &&
           !muse_passcode_locked() && !muse_passcode_ui_covering();
}

static void disarm_one(unsigned i)
{
    s_arm[i].pending = s_arm[i].marked = s_arm[i].armed = false;
    s_press[i].down = false;
}

static void disarm(void)
{
    disarm_one(0);
    disarm_one(1);
}

/* Draw control i again for what it means now, and arm it only from there. */
static void rearm(unsigned i)
{
    disarm_one(i);
    s_arm[i].pending = true;
    lv_obj_invalidate(i ? s_call : s_mic);
}

/* Control i's drawing against the panel: armed once on it, drawn again when
 * it never got there. */
static void arm_check(unsigned i)
{
    if (!s_arm[i].marked) return;
    int seen = muse_stackchan_panel_seen(s_arm[i].mark);
    if (seen < 0) {
        rearm(i);
    } else if (seen > 0 && !s_arm[i].armed) {
        s_arm[i].armed = true;
        s_arm[i].at = muse_touch_reads();   /* only a contact that starts after this is for it */
    }
}

/* HOME is covered or hidden, seen by a frame's refresh or by the tick:
 * listening ends, and shown again each control acts only once a new
 * drawing of it reaches the panel. */
static void hidden(void)
{
    muse_handsfree_visible(false);
    s_shown = false;
    disarm();
}

/* Every frame LVGL draws starts here: a cover drawn this frame revokes HOME
 * before it reaches the panel, not at the next tick. */
static void on_refresh(lv_event_t *e)
{
    (void)e;
    if (s_mic && !controls_allowed()) hidden();
}

/* The intended Call/End, bound at the touch-down; checked and done under the
 * call-control lock, so a call that starts or ends between never takes it. */
static void call_action(uint8_t want, uint32_t generation)
{
    bool locked = mg_ble_call_control_lock();
    bool same = generation == muse_call_generation();
    bool active = muse_call_active();
    bool start = same && want == CALL_START && !active && muse_call_supported() && muse_call_available();
    bool end = same && want == CALL_END && active;
    if (start || end) {
        muse_handsfree_set_enabled(false, false, 0);
        if (end) muse_call_end_from("touch: Stack-Chan Call button");
        else muse_call_start_from("touch: Stack-Chan Call button");
    }
    if (locked) mg_ble_call_control_unlock();
    if (same && want == CALL_START && !start && !active) muse_state_set_hint("Open Muse app for calls");
}

/* The capture lease of a contact starting now, without waiting for it: the
 * look-up can wait for the BLE lock, and a lease that ended meanwhile (its
 * epoch moved) isn't the one the contact began under, so it gets none.
 * *held: the epoch held across the look-up, so a 0 is one that found none. */
static uint32_t lease_now(bool *held)
{
    uint32_t epoch = mg_voice_handsfree_epoch();
    uint32_t lease = mg_voice_handsfree_lease();
    *held = mg_voice_handsfree_epoch() == epoch;
    return lease == epoch && *held ? lease : 0;
}

static void on_control(lv_event_t *e)
{
    unsigned id = lv_event_get_user_data(e) ? 1u : 0u;
    switch (lv_event_get_code(e)) {
    case LV_EVENT_DRAW_POST_END:
        if (s_arm[id].pending) {
            s_arm[id].pending = false;
            s_arm[id].marked = true;
            s_arm[id].mark = muse_stackchan_panel_mark();   /* in a buffer still: armed once on the panel */
        }
        break;
    case LV_EVENT_PRESSED: {
        arm_check(id);
        /* The action and generation as drawn, not the live call state: a call
         * that starts or ends since the last drawing makes the touch stale. */
        s_press[id].call_generation = s_shown_gen;
        s_press[id].call = !id ? CALL_NONE : s_shown_call ? CALL_END : CALL_START;
        s_press[id].on = s_shown_on;
        bool held = false;
        s_press[id].lease = id ? 0 : lease_now(&held);   /* turning listening on needs it still current */
        /* No lease, the epoch steady: the app isn't connected or its push-to-talk is off. */
        s_press[id].ask_app = held && !s_press[id].lease;
        s_press[id].down = s_arm[id].armed && controls_allowed() && muse_touch_contact_fresh(s_arm[id].at) &&
                           s_shown_gen == muse_call_generation();
        s_press[id].cancelled = false;
        break;
    }
    case LV_EVENT_PRESSING:
        s_press[id].cancelled |= muse_ui_touch_swiped() || !muse_touch_contact_fresh(s_arm[id].at);
        break;
    case LV_EVENT_PRESS_LOST:
        s_press[id].down = false;
        break;
    case LV_EVENT_CLICKED: {
        /* The lift too must be a checked panel read of the same contact. */
        bool act = s_press[id].down && !s_press[id].cancelled && !muse_ui_touch_swiped() && s_arm[id].armed &&
                   controls_allowed() && muse_touch_contact_fresh(s_arm[id].at) &&
                   s_press[id].call_generation == muse_call_generation();
        s_press[id].down = false;
        if (!act) break;
        if (id) {
            call_action(s_press[id].call, s_press[id].call_generation);
            break;
        }
        /* Listening as drawn: a tap on "On" turns it off, never on again after
         * it was revoked meanwhile. */
        if (muse_call_active() || muse_handsfree_enabled() != s_press[id].on) break;
        bool on = !s_press[id].on;
        /* Only a touch-down whose look-up found no lease, its epoch steady,
         * points at the app; any other refusal (a lease that moved during that
         * look-up or since, a newer press, a changed call) is quiet. */
        if (muse_handsfree_set_enabled(on, true, s_press[id].lease)) {
            muse_state_set_hint(on ? "Listening on" : "Listening off");
        } else if (s_press[id].ask_app) {
            muse_state_set_hint("Muse app: connect, push-to-talk on");
        }
        break;
    }
    default: break;
    }
}

/* HOME's Talk and End are looked up under keys of their own: other screens
 * show those words too, with entries of their own or none. Without one, the
 * English word. */
static const char *label_text(const char *en)
{
    const char *key = !strcmp(en, "Talk") ? "HOME Talk" : !strcmp(en, "End") ? "HOME End" : NULL;
    const char *text = key ? muse_lang_menu(key) : NULL;
    return text && text != key ? text : muse_lang_menu(en);
}

static void set_label(lv_obj_t *label, const char *en)
{
    const char *text = label_text(en);
    if (strcmp(lv_label_get_text(label), text)) {
        lv_label_set_text(label, text);
        lv_obj_set_style_text_font(label, muse_lang_label_font(text, &lv_font_unscii_8), 0);
    }
}

static void style_control(unsigned i, uint32_t bg, muse_icon_t icon, uint32_t ink)
{
    if (!s_style[i].set || s_style[i].bg != bg) {
        lv_obj_set_style_bg_color(i ? s_call : s_mic, lv_color_hex(bg), 0);
    }
    if (!s_style[i].set || s_style[i].icon != icon || s_style[i].ink != ink) {
        muse_icon_set(i ? s_call_icon : s_mic_icon, icon, CONTROL_ICON_PX, ink);
    }
    s_style[i].set = true;
    s_style[i].bg = bg;
    s_style[i].icon = icon;
    s_style[i].ink = ink;
}

static lv_obj_t *control(lv_obj_t *face, bool right, muse_icon_t icon, lv_obj_t **img, lv_obj_t **text)
{
    lv_obj_t *button = lv_obj_create(face);
    lv_obj_remove_style_all(button);
    lv_obj_set_size(button, CONTROL_PX, CONTROL_PX);
    lv_obj_set_style_radius(button, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(button, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x252333), 0);
    lv_obj_remove_flag(button, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(button, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(button, right ? LV_ALIGN_TOP_RIGHT : LV_ALIGN_TOP_LEFT,
                 right ? -CONTROL_MARGIN : CONTROL_MARGIN, CONTROL_MARGIN);
    lv_obj_add_event_cb(button, on_control, LV_EVENT_ALL, right ? (void *)1 : NULL);
    *img = muse_icon_create(button, icon, CONTROL_ICON_PX, 0xaaa5ba);
    *text = lv_label_create(face);
    lv_obj_set_style_text_font(*text, &lv_font_unscii_8, 0);
    lv_obj_set_style_text_color(*text, lv_color_hex(0xaaa5ba), 0);
    lv_obj_set_width(*text, CONTROL_PX);
    lv_obj_set_style_text_align(*text, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_remove_flag(*text, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(*text, right ? LV_ALIGN_TOP_RIGHT : LV_ALIGN_TOP_LEFT,
                 right ? -CONTROL_MARGIN : CONTROL_MARGIN, CONTROL_MARGIN + CONTROL_PX + 3);
    return button;
}

void muse_stackchan_controls_covered(void)
{
    if (s_mic) hidden();
}

void muse_stackchan_controls_build(lv_obj_t *face)
{
    ESP_LOGI("stackchan_controls", "listening at screen start: %s", muse_handsfree_enabled() ? "ON" : "OFF");
    s_mic = control(face, false, MUSE_ICON_MIC, &s_mic_icon, &s_mic_text);
    s_call = control(face, true, MUSE_ICON_CALL, &s_call_icon, &s_call_text);
    s_style[0].set = s_style[1].set = false;   /* new objects: the first tick styles them */
    lv_display_add_event_cb(lv_obj_get_display(face), on_refresh, LV_EVENT_REFR_START, NULL);
    muse_stackchan_controls_tick();
}

void muse_stackchan_controls_tick(void)
{
    if (!s_mic) return;
    bool visible = controls_allowed();
    lv_obj_t *objects[] = { s_mic, s_mic_text, s_call, s_call_text };
    for (unsigned i = 0; i < sizeof(objects) / sizeof(objects[0]); i++)
        lv_obj_set_flag(objects[i], LV_OBJ_FLAG_HIDDEN, !visible);
    if (!visible) {
        hidden();
        return;
    }
    muse_handsfree_visible(true);
    bool call = muse_call_active();
    uint32_t gen = muse_call_generation();
    bool on = !call && muse_handsfree_enabled();
    /* Shown again, or a control now means something else: Mic's listening
     * on or off, Call now End (or back) or for another call. */
    if (!s_shown || call != s_shown_call || on != s_shown_on) rearm(0);
    if (!s_shown || call != s_shown_call || gen != s_shown_gen) rearm(1);
    s_shown = true;
    s_shown_call = call;
    s_shown_gen = gen;
    s_shown_on = on;
    arm_check(0);
    arm_check(1);
    muse_hf_phase_t phase = muse_handsfree_phase();
    lv_obj_set_flag(s_mic, LV_OBJ_FLAG_CLICKABLE, !call);
    /* External power holds the screen in the input power profile. On battery,
     * merely armed listening must not manufacture continuous user activity. */
    uint32_t color = !on ? 0x252333 : phase == MUSE_HF_RECORDING ? 0xb62e45 :
                     phase == MUSE_HF_ARMED ? 0x1d7954 : 0x765524;
    static const char *const LABELS[] = { "Off", "Wait", "On", "Talk", "Send", "Wait" };
    style_control(0, color, MUSE_ICON_MIC, on ? 0xffffff : 0xaaa5ba);
    set_label(s_mic_text, call ? "Call" : on ? LABELS[phase] : "Off");
    bool ready = call || (muse_call_supported() && muse_call_available());
    style_control(1, call ? 0xb62e45 : ready ? 0x6753bc : 0x252333, call ? MUSE_ICON_CALL_END : MUSE_ICON_CALL,
                  ready ? 0xffffff : 0xaaa5ba);
    set_label(s_call_text, call ? "End" : "Call");
}
