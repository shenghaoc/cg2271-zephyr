/*
 * A pwm_dt_spec with typed frequency and duty arguments. The spec is kept
 * by value, so the wrapper is the same size as the raw spec.
 */

#pragma once

#include <cstdint>

#include <zephyr/drivers/pwm.h>

#include "units.h"

namespace zpp {

class PwmChannel {
public:
    constexpr explicit PwmChannel(pwm_dt_spec spec) : spec_(spec) {}

    [[gnu::always_inline]] bool is_ready() const {
        return pwm_is_ready_dt(&spec_);
    }

    // The equivalent of the old modValue(): the number of timer counts in
    // one period, or 0 when the driver cannot report its clock.
    [[gnu::always_inline]] uint32_t period_counts(units::Hertz frequency) const {
        uint64_t cycles_per_sec;

        if (pwm_get_cycles_per_sec(spec_.dev, spec_.channel, &cycles_per_sec) != 0) {
            return 0;
        }
        return (static_cast<uint32_t>(cycles_per_sec) / frequency.value()) - 1;
    }

    [[gnu::always_inline]] int set_duty(units::Hertz frequency, units::DutyPercent duty) const {
        const uint32_t period = period_counts(frequency);

        return set_cycles(period, period * duty.value() / 100);
    }

    [[gnu::always_inline]] int set_cycles(uint32_t period, uint32_t pulse) const {
        return pwm_set_cycles(spec_.dev, spec_.channel, period, pulse, spec_.flags);
    }

private:
    pwm_dt_spec spec_;
};

}  // namespace zpp
