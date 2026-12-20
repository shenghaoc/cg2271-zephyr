/*
 * A reference to a statically defined K_SEM_DEFINE object.
 */

#pragma once

#include <zephyr/kernel.h>

namespace zpp {

class Semaphore {
public:
    constexpr explicit Semaphore(k_sem &semaphore) : semaphore_(semaphore) {}

    Semaphore(const Semaphore &) = delete;
    Semaphore &operator=(const Semaphore &) = delete;
    Semaphore(Semaphore &&) = delete;
    Semaphore &operator=(Semaphore &&) = delete;

    [[gnu::always_inline]] int take(k_timeout_t timeout) const {
        return k_sem_take(&semaphore_, timeout);
    }

    [[gnu::always_inline]] void give() const {
        k_sem_give(&semaphore_);
    }

private:
    k_sem &semaphore_;
};

}  // namespace zpp
