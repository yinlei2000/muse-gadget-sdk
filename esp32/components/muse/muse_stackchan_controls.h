/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include "lvgl.h"
void muse_stackchan_controls_build(lv_obj_t *face);
void muse_stackchan_controls_tick(void);
/* LVGL's frames stop reaching the panel (the caller holds the LVGL lock): HOME counts as hidden at once, as for a cover
 * a frame or the tick saw. Each control arms again only from a new drawing on the panel, for a contact after it. */
void muse_stackchan_controls_covered(void);
