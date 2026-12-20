#include <cstdint>

#include <gtest/gtest.h>

#include "logic/duty.h"

namespace {

TEST(Duty, DeadZoneBoundariesAreExclusive) {
    EXPECT_FALSE(logic::in_dead_zone(0x71));
    EXPECT_TRUE(logic::in_dead_zone(0x72));
    EXPECT_TRUE(logic::in_dead_zone(0x80));
    EXPECT_TRUE(logic::in_dead_zone(0x8E));
    EXPECT_FALSE(logic::in_dead_zone(0x8F));
}

TEST(Duty, MagnitudeIsHalfTheDistanceFrom128ForEveryByte) {
    for (uint32_t value = 0; value <= 0xFF; ++value) {
        const auto byte = static_cast<uint8_t>(value);
        const uint32_t distance = byte > 128 ? byte - 128 : 128 - byte;
        const uint32_t expected = distance / 2;

        EXPECT_EQ(logic::duty_percent(byte).value(), expected)
            << "value=" << value;
        EXPECT_LE(logic::duty_percent(byte).value(), 100U)
            << "value=" << value;
    }
}

TEST(Duty, DeadZoneKeepsTheDutyUnused) {
    for (uint32_t value = 0; value <= 0xFF; ++value) {
        const auto byte = static_cast<uint8_t>(value);
        if (logic::in_dead_zone(byte)) {
            EXPECT_FALSE(logic::decode_axis(byte).active) << "value=" << value;
        } else {
            EXPECT_TRUE(logic::decode_axis(byte).active) << "value=" << value;
        }
    }
}

}  // namespace
