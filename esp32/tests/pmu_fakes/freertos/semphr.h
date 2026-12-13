/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

/* muse_pmu.c's lock on the host: one thread, so a take never waits. A take
 * that finds it taken, or a give that finds it free, is a path that didn't
 * give it back (or gave it twice). */
#include <assert.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"

#define portMAX_DELAY ((TickType_t)0xffffffffu)

typedef struct {
    bool taken;
} StaticSemaphore_t;
typedef StaticSemaphore_t *SemaphoreHandle_t;

static inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf)
{
    buf->taken = false;
    return buf;
}

static inline int xSemaphoreTake(SemaphoreHandle_t lock, TickType_t ticks)
{
    (void)ticks;
    assert(lock && !lock->taken);
    lock->taken = true;
    return 1;
}

static inline int xSemaphoreGive(SemaphoreHandle_t lock)
{
    assert(lock && lock->taken);
    lock->taken = false;
    return 1;
}
