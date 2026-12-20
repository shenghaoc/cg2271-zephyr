/*
 * A gpio_dt_spec with the three operations the app uses. The spec is kept
 * by value, so the wrapper is the same size as the raw spec.
 */

#pragma once

#include <zephyr/drivers/gpio.h>

namespace zpp {

class Led {
public:
    constexpr explicit Led(gpio_dt_spec spec) : spec_(spec) {}

    [[gnu::always_inline]] bool is_ready() const {
        return gpio_is_ready_dt(&spec_);
    }

    [[gnu::always_inline]] int configure_inactive() const {
        return gpio_pin_configure_dt(&spec_, GPIO_OUTPUT_INACTIVE);
    }

    [[gnu::always_inline]] int set(bool on) const {
        return gpio_pin_set_dt(&spec_, on);
    }

private:
    gpio_dt_spec spec_;
};

}  // namespace zpp
