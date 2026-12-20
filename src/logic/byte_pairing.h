/*
 * The receiver's two-byte packet framing, as the original UART1 interrupt
 * implemented it. Pure C++: no Zephyr or hardware headers.
 */

#pragma once

#include <cstdint>

namespace logic {

struct Packet {
    uint8_t x;
    uint8_t y;
};

static_assert(sizeof(Packet) == 2,
              "the receiver sends the two coordinates as two consecutive bytes");

class BytePairing {
public:
    constexpr BytePairing() : has_prev_(false), prev_(0) {}

    // Feed one received byte. Returns true, and fills packet, when this
    // byte completes a pair. A lost byte is not resynchronised: the
    // original behaviour is kept.
    constexpr bool feed(uint8_t byte, Packet &packet) {
        if (has_prev_) {
            has_prev_ = false;
            packet.x = prev_;
            packet.y = byte;
            return true;
        }

        prev_ = byte;
        has_prev_ = true;
        return false;
    }

    constexpr bool has_prev() const {
        return has_prev_;
    }

private:
    bool has_prev_;
    uint8_t prev_;
};

}  // namespace logic
