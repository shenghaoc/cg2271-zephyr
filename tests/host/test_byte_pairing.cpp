#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "logic/byte_pairing.h"

namespace {

TEST(BytePairing, FormsPairsInWireOrder) {
    logic::BytePairing pairing;
    logic::Packet packet{};

    EXPECT_FALSE(pairing.feed(0x12, packet));
    EXPECT_TRUE(pairing.has_prev());

    EXPECT_TRUE(pairing.feed(0x34, packet));
    EXPECT_FALSE(pairing.has_prev());
    EXPECT_EQ(packet.x, 0x12);
    EXPECT_EQ(packet.y, 0x34);

    EXPECT_FALSE(pairing.feed(0x56, packet));
    EXPECT_TRUE(pairing.feed(0x78, packet));
    EXPECT_EQ(packet.x, 0x56);
    EXPECT_EQ(packet.y, 0x78);
}

TEST(BytePairing, LostByteSwapsCoordinatesForGood) {
    // The sender meant (x, y) pairs:
    //   (0x10, 0x20), (0x30, 0x40), (0x50, 0x60), ...
    // but 0x20 is lost. The original has_prev/prev_num code, transcribed
    // from src/main.c at commit 3c41fa6 lines 149-163, pairs the bytes in
    // order and never resynchronises. After the first mispair every later
    // pair is (the previous y, the next x), so x and y stay swapped. That
    // is deliberately kept as the old behaviour, not a bug fixed here.
    constexpr uint8_t kReceived[] = {
        0x10, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90, 0xA0, 0xB0, 0xC0,
    };
    constexpr logic::Packet kExpectedPairs[] = {
        {0x10, 0x30},
        {0x40, 0x50},
        {0x60, 0x70},
        {0x80, 0x90},
        {0xA0, 0xB0},
    };
    constexpr size_t kExpectedPairCount =
        sizeof(kExpectedPairs) / sizeof(kExpectedPairs[0]);

    logic::BytePairing pairing;
    size_t pair_count = 0;

    for (const uint8_t byte : kReceived) {
        logic::Packet packet{};
        if (!pairing.feed(byte, packet)) {
            continue;
        }

        ASSERT_LT(pair_count, kExpectedPairCount);
        EXPECT_EQ(packet.x, kExpectedPairs[pair_count].x);
        EXPECT_EQ(packet.y, kExpectedPairs[pair_count].y);
        ++pair_count;
    }

    EXPECT_EQ(pair_count, kExpectedPairCount);
    EXPECT_TRUE(pairing.has_prev());
}

}  // namespace
