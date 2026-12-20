/*
 * The RC receiver's top-level command byte. Pure C++: no Zephyr or
 * hardware headers.
 */

#pragma once

#include <cstdint>

namespace logic {

enum class Command {
    Connect,
    Finish,
    Drive,
};

// x is the first byte of the pair. y does not take part in the command
// choice, but is passed in so callers decode the complete pair.
constexpr Command decode_command(uint8_t x, uint8_t y) {
    (void)y;
    if (x == 0x00) {
        return Command::Connect;
    }
    if (x == 0x01) {
        return Command::Finish;
    }
    return Command::Drive;
}

}  // namespace logic
