/*
 * Small unit types for the values exchanged with the PWM driver.
 *
 * The constructors are explicit, so a frequency cannot be passed where a
 * duty is expected (or the other way round), and no conversion back to a
 * number happens without naming the unit.
 */

#pragma once

#include <cstdint>

namespace units {

class Hertz {
public:
    constexpr explicit Hertz(uint32_t value) : value_(value) {}

    constexpr uint32_t value() const {
        return value_;
    }

private:
    uint32_t value_;
};

class DutyPercent {
public:
    static constexpr uint32_t kMax = 100;

    constexpr explicit DutyPercent(uint32_t value) : value_(value) {}

    constexpr uint32_t value() const {
        return value_;
    }

private:
    uint32_t value_;
};

constexpr bool duty_percent_is_valid(uint32_t percent) {
    return percent <= DutyPercent::kMax;
}

static_assert(DutyPercent::kMax == 100,
              "a duty is a percentage of the period and cannot exceed 100");
static_assert(duty_percent_is_valid(0) && duty_percent_is_valid(100) &&
                  !duty_percent_is_valid(101),
              "the duty range is 0..100 percent");
static_assert(DutyPercent(DutyPercent::kMax).value() == 100,
              "the maximum DutyPercent keeps its value");

}  // namespace units
