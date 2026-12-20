#include <cstdint>

#include <gtest/gtest.h>

#include "logic/duty.h"
#include "logic/protocol.h"

namespace {

// Transcribed from src/main.c at commit 3c41fa6, lines 501-507:
//     if (x == 0x00) { ... }
//     else if (x == 0x01) { ... }
//     else { ... }
logic::Command reference_command(uint8_t x, uint8_t y) {
    (void)y;
    if (x == 0x00) {
        return logic::Command::Connect;
    }
    if (x == 0x01) {
        return logic::Command::Finish;
    }
    return logic::Command::Drive;
}

struct ReferenceAxis {
    bool active;
    bool above_midpoint;
    uint8_t duty;
};

// Transcribed from src/main.c at commit 3c41fa6, lines 512-548. This is
// the drive branch: lines 512-517 make the dead-zone decision, lines
// 524-535 compute the right/y duty, lines 537-548 the left/x duty.
ReferenceAxis reference_right_axis(uint8_t y) {
    uint8_t r = 1;
    if (y > 0x71 && y < 0x8F) {
        r = 0;
    }
    if (r == 0) {
        return ReferenceAxis{false, false, 0};
    }
    if (y > 128) {
        return ReferenceAxis{true, true, static_cast<uint8_t>((y - 128) / 2)};
    }
    return ReferenceAxis{true, false, static_cast<uint8_t>((128 - y) / 2)};
}

ReferenceAxis reference_left_axis(uint8_t x) {
    uint8_t l = 1;
    if (x > 0x71 && x < 0x8F) {
        l = 0;
    }
    if (l == 0) {
        return ReferenceAxis{false, false, 0};
    }
    if (x > 128) {
        return ReferenceAxis{true, true, static_cast<uint8_t>((x - 128) / 2)};
    }
    return ReferenceAxis{true, false, static_cast<uint8_t>((128 - x) / 2)};
}

TEST(Protocol, DecodeCommandMatchesBaselineForAllPairs) {
    for (uint32_t x = 0; x <= 0xFF; ++x) {
        for (uint32_t y = 0; y <= 0xFF; ++y) {
            const auto bx = static_cast<uint8_t>(x);
            const auto by = static_cast<uint8_t>(y);
            ASSERT_EQ(static_cast<int>(logic::decode_command(bx, by)),
                      static_cast<int>(reference_command(bx, by)))
                << "x=" << x << " y=" << y;
        }
    }
}

TEST(Protocol, DriveAxesMatchBaselineForAllPairs) {
    for (uint32_t x = 0; x <= 0xFF; ++x) {
        for (uint32_t y = 0; y <= 0xFF; ++y) {
            const auto bx = static_cast<uint8_t>(x);
            const auto by = static_cast<uint8_t>(y);

            if (logic::decode_command(bx, by) != logic::Command::Drive) {
                continue;
            }

            const logic::AxisDrive left = logic::decode_axis(bx);
            const logic::AxisDrive right = logic::decode_axis(by);
            const ReferenceAxis reference_left = reference_left_axis(bx);
            const ReferenceAxis reference_right = reference_right_axis(by);

            ASSERT_EQ(left.active, reference_left.active)
                << "x=" << x << " y=" << y;
            ASSERT_EQ(left.above_midpoint, reference_left.above_midpoint)
                << "x=" << x << " y=" << y;
            ASSERT_EQ(left.duty.value(), reference_left.duty)
                << "x=" << x << " y=" << y;

            ASSERT_EQ(right.active, reference_right.active)
                << "x=" << x << " y=" << y;
            ASSERT_EQ(right.above_midpoint, reference_right.above_midpoint)
                << "x=" << x << " y=" << y;
            ASSERT_EQ(right.duty.value(), reference_right.duty)
                << "x=" << x << " y=" << y;
        }
    }
}

}  // namespace
