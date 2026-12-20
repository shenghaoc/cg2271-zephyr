/*
 * The drive-axis calculation: the dead zone and |v - 128| / 2. Pure C++:
 * no Zephyr or hardware headers.
 */

#pragma once

#include <cstdint>

#include "../units.h"

namespace logic {

constexpr uint8_t kDeadZoneLow = 0x71;
constexpr uint8_t kDeadZoneHigh = 0x8F;

// The endpoints themselves drive the car; only values strictly inside the
// band are ignored by app_main and keep the previous duty.
constexpr bool in_dead_zone(uint8_t value) {
    return value > kDeadZoneLow && value < kDeadZoneHigh;
}

constexpr units::DutyPercent duty_percent(uint8_t value) {
    const uint32_t numerator = value > 128 ? value - 128 : 128 - value;

    return units::DutyPercent(numerator / 2);
}

struct AxisDrive {
    bool active;
    bool above_midpoint;
    units::DutyPercent duty;
};

constexpr AxisDrive decode_axis(uint8_t value) {
    if (in_dead_zone(value)) {
        return AxisDrive{false, false, units::DutyPercent{0}};
    }
    return AxisDrive{true, value > 128, duty_percent(value)};
}

constexpr bool duty_range_fits() {
    for (uint32_t value = 0; value <= 0xFF; ++value) {
        if (duty_percent(static_cast<uint8_t>(value)).value() >
            units::DutyPercent::kMax) {
            return false;
        }
    }
    return true;
}

static_assert(kDeadZoneLow == 0x71 && kDeadZoneHigh == 0x8F,
              "the dead-zone limits are part of the protocol");
static_assert(kDeadZoneLow < kDeadZoneHigh,
              "the dead-zone limits must be in ascending order");
static_assert(!in_dead_zone(kDeadZoneLow) && in_dead_zone(kDeadZoneLow + 1) &&
                  in_dead_zone(kDeadZoneHigh - 1) && !in_dead_zone(kDeadZoneHigh),
              "the dead zone is strictly inside its two limits");
static_assert(duty_range_fits(),
              "no 8-bit axis value may produce a duty above 100 percent");

}  // namespace logic
