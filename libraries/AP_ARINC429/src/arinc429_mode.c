#include "../arinc429.h"

#include <string.h>

static int a429_float_finite(float v)
{
    union {
        float f;
        uint32_t u;
    } x;
    x.f = v;
    return ((x.u >> 23) & 0xffu) != 0xffu;
}

static int a429_float_positive(float v)
{
    return a429_float_finite(v) && v > 0.0f;
}

int a429_nr_percent(int sample, float rpm, float nr_ref, float *pct)
{
    float value;

    if (pct == 0 || sample == 0 || !a429_float_finite(rpm) || !a429_float_positive(nr_ref)) {
        return 0;
    }
    value = rpm * 100.0f / nr_ref;
    if (!a429_float_finite(value)) {
        return 0;
    }
    *pct = value;
    return 1;
}

static void a429_mode_clear_run(a429_mode_state_t *st)
{
    st->abort_latch = 0;
    st->flight_timing = 0;
    st->nr_reached = 0;
    st->flight_since_ms = 0;
}

static void a429_maint_reset(a429_mode_state_t *st)
{
    st->cold_latched_ch = 0;
    st->cold_seen_low = 0;
    st->cold_pulse = 0;
    st->cold_pulse_ms = 0;
    st->fals_latched_ch = 0;
    st->fals_seen_low = 0;
    st->fals_pulse = 0;
    st->fals_pulse_ms = 0;
}

/*
 * 1 when this sample is a rising edge. A valid low arms the switch.
 * A valid high arms nothing: the first high after boot, after the
 * channel number changes, or while the switch was already high is not
 * a command. Missing, failsafe, or PWM outside (800, 2200) is not a
 * position, does not arm, and drops a pulse so the bit cannot stay 1.
 */
static int a429_sw_rise(uint8_t ch, uint8_t *latched, uint8_t *seen_low,
                        uint8_t *pulse, uint8_t present, uint8_t valid,
                        uint8_t failsafe, uint16_t pwm)
{
    int have;

    if (ch < 1u || ch > A429_ENG_CH_MAX) {
        *latched = 0;
        *seen_low = 0;
        *pulse = 0;
        return 0;
    }
    if (*latched != ch) {
        *latched = ch;
        *seen_low = 0;
        *pulse = 0;
    }
    have = present != 0 && valid != 0 && failsafe == 0 &&
           pwm > A429_PWM_VALID_MIN && pwm < A429_PWM_VALID_MAX;
    if (!have) {
        *pulse = 0;
        return 0;
    }
    if (pwm <= A429_ENG_PWM_HIGH) {
        *seen_low = 1;
        return 0;
    }
    if (*seen_low) {
        *seen_low = 0;
        return 1;
    }
    return 0;
}

static void a429_mode_apply_maint(a429_mode_state_t *st, const a429_mode_in_t *in,
                                  uint8_t mode, a429_pcmd_levels_t *levels)
{
    const int allow = (mode == A429_MODE_STOP && in->on_ground != 0);
    const uint8_t cold_busy = st->cold_pulse;
    const uint8_t fals_busy = st->fals_pulse;
    const int cold_rise = a429_sw_rise(in->cold_ch, &st->cold_latched_ch, &st->cold_seen_low,
                                       &st->cold_pulse, in->cold_present, in->cold_valid,
                                       in->cold_failsafe, in->cold_pwm);
    const int fals_rise = a429_sw_rise(in->fals_ch, &st->fals_latched_ch, &st->fals_seen_low,
                                       &st->fals_pulse, in->fals_present, in->fals_valid,
                                       in->fals_failsafe, in->fals_pwm);

    if (st->cold_pulse && (uint32_t)(in->now_ms - st->cold_pulse_ms) >= A429_MAINT_PULSE_MS) {
        st->cold_pulse = 0;
    }
    if (st->fals_pulse && (uint32_t)(in->now_ms - st->fals_pulse_ms) >= A429_MAINT_PULSE_MS) {
        st->fals_pulse = 0;
    }
    /*
     * Stop plus on-ground is the only window. Idle, flight, and airborne
     * drop a pulse that is already running. A rise outside that window
     * is consumed, so the switch has to go low again before it can fire.
     * The two bits are never set in the same word. A rise while this
     * channel's own pulse is still running is consumed and does not
     * extend it or queue a second pulse.
     */
    if (!allow) {
        st->cold_pulse = 0;
        st->fals_pulse = 0;
    } else if (cold_rise && fals_rise) {
        /* neither */
    } else if (cold_rise && cold_busy == 0 && st->fals_pulse == 0) {
        st->cold_pulse = 1;
        st->cold_pulse_ms = in->now_ms;
    } else if (fals_rise && fals_busy == 0 && st->cold_pulse == 0) {
        st->fals_pulse = 1;
        st->fals_pulse_ms = in->now_ms;
    }
    if (st->cold_pulse && st->fals_pulse) {
        st->cold_pulse = 0;
        st->fals_pulse = 0;
    }
    levels->cold_run = st->cold_pulse ? 1u : 0u;
    levels->false_start = st->fals_pulse ? 1u : 0u;
}

int a429_mode_step(a429_mode_state_t *st, const a429_mode_in_t *in, a429_pcmd_levels_t *levels)
{
    uint8_t engine_run;
    uint8_t want_flight;
    uint8_t mode;
    float pct;

    if (st == 0 || in == 0) {
        return 0;
    }
    if (in->enable == 0 || in->eng_ch < 1u || in->eng_ch > A429_ENG_CH_MAX) {
        a429_maint_reset(st);
        if (st->owned) {
            st->owned = 0;
            a429_mode_clear_run(st);
            return -1;
        }
        return 0;
    }
    if (levels == 0) {
        return 0;
    }

    st->owned = 1;
    engine_run = 0;
    if (in->rc_present && in->rc_valid && in->rc_failsafe == 0 &&
        in->rc_pwm > A429_ENG_PWM_HIGH) {
        engine_run = 1;
    }

    /* A released interlock or a disarm ends the runup latch. An absent
     * RC sample is not a release: the caller leaves both interlock flags
     * clear, and the latch stays until a real release or a disarm. */
    if (in->interlock_released || in->armed == 0) {
        a429_mode_clear_run(st);
    }

    want_flight = 0;
    if (engine_run && in->armed && in->interlock_high && in->interlock_released == 0 &&
        st->abort_latch == 0) {
        want_flight = 1;
    }

    if (want_flight) {
        mode = A429_MODE_FLIGHT;
        if (st->flight_timing == 0) {
            st->flight_timing = 1;
            st->flight_since_ms = in->now_ms;
            st->nr_reached = 0;
        }
        /* The first flight word is sent on this step. Nr is not required
         * before that word. The timer is unsigned time since the command.
         * The percent is the same value label 311 publishes. */
        if (a429_float_positive(in->nr_crit_pct) &&
            in->runup_ms != 0u && st->nr_reached == 0 &&
            a429_nr_percent(in->nr_sample, in->nr_rpm, in->nr_ref, &pct)) {
            if (pct >= in->nr_crit_pct) {
                st->nr_reached = 1;
            } else if ((uint32_t)(in->now_ms - st->flight_since_ms) >= in->runup_ms) {
                st->abort_latch = 1;
                st->flight_timing = 0;
                st->nr_reached = 0;
                mode = A429_MODE_IDLE;
            }
        }
    } else {
        st->flight_timing = 0;
        st->nr_reached = 0;
        mode = engine_run ? A429_MODE_IDLE : A429_MODE_STOP;
    }

    memset(levels, 0, sizeof(*levels));
    levels->mode = mode;
    levels->on_ground = in->on_ground ? 1u : 0u;
    a429_mode_apply_maint(st, in, mode, levels);
    return 1;
}
