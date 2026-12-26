#pragma once

#include "can_interface.h"
#include <stdbool.h>
#include <string.h>

// The steering wheel's frames from batches the phone didn't get (24 Dec 2026).
//
// While the radio is behind, a batch is skipped (ble_server_notify), because the
// car sends each value again many times a second. Not so the right scroll wheel's
// ticks: each is in one VCLEFT_switchStatus frame only, and Xenon counts them to
// work out the cruise MAX. On the 24 Dec drive about 30 % of these frames were
// lost while moving, and with them flicks of 5 mph. So a skipped batch's wheel
// frames wait here and go out ahead of the next batch, in the order they came. The
// frames without ticks are kept too, since they tell one flick from the next, but
// of a run of the same one only the first.

#define WHEEL_FRAME_ID    0x3C2   // VCLEFT_switchStatus
#define WHEEL_HOLD_MAX    32      // ten frames a second at most: over 3 s of steady rolling

typedef struct {
    can_tagged_frame_t frames[WHEEL_HOLD_MAX];
    int count;
} wheel_hold_t;

// Index 1 of the message: the scroll wheels' ticks and the right wheel's tilt.
static inline bool wheel_hold_is_wheel(const can_tagged_frame_t *f)
{
    return f->frame.id == WHEEL_FRAME_ID && !f->frame.extended && f->frame.dlc == 8
        && (f->frame.data[0] & 0x03) == 1;
}

// Bits 16-21 left wheel, 24-29 right wheel.
static inline bool wheel_hold_has_ticks(const can_tagged_frame_t *f)
{
    return (f->frame.data[2] & 0x3F) != 0 || (f->frame.data[3] & 0x3F) != 0;
}

// Keeps the wheel's frames among `frames`, which weren't sent. When full, the
// oldest goes: the link has then been stuck for seconds.
static inline void wheel_hold_keep(wheel_hold_t *hold, const can_tagged_frame_t *frames, int count)
{
    for (int i = 0; i < count; i++) {
        const can_tagged_frame_t *f = &frames[i];
        if (!wheel_hold_is_wheel(f)) continue;
        if (hold->count > 0 && !wheel_hold_has_ticks(f)) {
            const can_tagged_frame_t *last = &hold->frames[hold->count - 1];
            if (last->bus_id == f->bus_id && memcmp(last->frame.data, f->frame.data, 8) == 0) continue;
        }
        if (hold->count == WHEEL_HOLD_MAX) {
            memmove(&hold->frames[0], &hold->frames[1], (WHEEL_HOLD_MAX - 1) * sizeof(hold->frames[0]));
            hold->count--;
        }
        hold->frames[hold->count++] = *f;
    }
}
