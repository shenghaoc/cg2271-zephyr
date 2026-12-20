/*
 * A reference to a statically defined K_EVENT_DEFINE object.
 */

#pragma once

#include <zephyr/kernel.h>

namespace zpp {

class Event {
public:
    constexpr explicit Event(k_event &event) : event_(event) {}

    Event(const Event &) = delete;
    Event &operator=(const Event &) = delete;
    Event(Event &&) = delete;
    Event &operator=(Event &&) = delete;

    [[gnu::always_inline]] uint32_t post(uint32_t events) const {
        return k_event_post(&event_, events);
    }

    [[gnu::always_inline]] uint32_t clear(uint32_t events) const {
        return k_event_clear(&event_, events);
    }

    [[gnu::always_inline]] uint32_t test(uint32_t events) const {
        return k_event_test(&event_, events);
    }

    [[gnu::always_inline]] uint32_t wait_safe(uint32_t events, bool reset, k_timeout_t timeout) const {
        return k_event_wait_safe(&event_, events, reset, timeout);
    }

private:
    k_event &event_;
};

}  // namespace zpp
