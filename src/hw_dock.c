/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Charging Dock Detection & Auto-Standby / Lift-Off Wake FSM.
 */
#include <stddef.h>
#include "hw_dock.h"

void hw_dock_init(hw_dock_t *d, uint32_t now_ms)
{
    if (d == NULL) {
        return;
    }
    d->docked            = 0U;
    d->dock_standby      = 0U;
    d->was_docked_active = 0U;
    d->raw_cand          = 0U;
    d->cand_ms           = now_ms;
    d->enter_cnt         = 0U;
    d->wake_cnt          = 0U;
}

hw_dock_event_t hw_dock_tick(hw_dock_t *d, uint32_t now_ms, const hw_dock_in_t *in)
{
    if (d == NULL || in == NULL) {
        return HW_DOCK_EV_NONE;
    }

    uint8_t raw = (in->vbus_stable && !in->pa0_usb_vbus && !in->usb_active) ? 1U : 0U;

    /* Fast drop when VBUS disappears (already debounced 250ms) or active USB enumerates;
     * 200ms debounce on pogo seating / PA0 changes so contact bounce never double-triggers. */
    if (!in->vbus_stable || in->usb_active) {
        d->docked   = 0U;
        d->raw_cand = 0U;
        d->cand_ms  = now_ms;
    } else if (raw != d->raw_cand) {
        d->raw_cand = raw;
        d->cand_ms  = now_ms;
    } else if (raw != d->docked && (uint32_t)(now_ms - d->cand_ms) >= HW_DOCK_DEBOUNCE_MS) {
        d->docked = raw;
    }

    if (d->docked) {
        if (in->dock_wake_en) {
            if (!d->was_docked_active) {
                d->was_docked_active = 1U;
                d->dock_standby      = 1U;
                d->enter_cnt++;
                return HW_DOCK_EV_ENTER_STANDBY;
            }
            d->dock_standby = 1U;
            return HW_DOCK_EV_NONE;
        }
        /* User disabled dock_wake via Mobapad App (0x84/0x0A) while seated on dock:
         * keep PA8 strip running (docked=1), release standby so wireless resumes cleanly. */
        if (d->dock_standby || d->was_docked_active) {
            d->dock_standby      = 0U;
            d->was_docked_active = 0U;
            if (!in->is_off_switch) {
                d->wake_cnt++;
                return HW_DOCK_EV_LEAVE_WAKE;
            }
        }
        return HW_DOCK_EV_NONE;
    }

    /* Undocked / lifted off pedestal */
    if (d->was_docked_active || d->dock_standby) {
        uint8_t should_wake = (d->was_docked_active && in->dock_wake_en && !in->is_off_switch) ? 1U : 0U;
        d->was_docked_active = 0U;
        d->dock_standby      = 0U;
        if (should_wake) {
            d->wake_cnt++;
            return HW_DOCK_EV_LEAVE_WAKE;
        }
    }
    return HW_DOCK_EV_NONE;
}
