/*
 * A reference to a statically defined K_MUTEX_DEFINE object, with an
 * RAII lock guard. The wrapper is constexpr-constructible so it can be a
 * constinit global, and it owns no storage of its own.
 */

#pragma once

#include <zephyr/kernel.h>

namespace zpp {

class Mutex {
public:
    constexpr explicit Mutex(k_mutex &mutex) : mutex_(mutex) {}

    Mutex(const Mutex &) = delete;
    Mutex &operator=(const Mutex &) = delete;
    Mutex(Mutex &&) = delete;
    Mutex &operator=(Mutex &&) = delete;

    [[gnu::always_inline]] void lock() const {
        (void)k_mutex_lock(&mutex_, K_FOREVER);
    }

    [[gnu::always_inline]] void unlock() const {
        (void)k_mutex_unlock(&mutex_);
    }

private:
    k_mutex &mutex_;
};

class LockGuard {
public:
    [[gnu::always_inline]] explicit LockGuard(const Mutex &mutex) : mutex_(mutex) {
        mutex_.lock();
    }

    [[gnu::always_inline]] ~LockGuard() {
        mutex_.unlock();
    }

    LockGuard(const LockGuard &) = delete;
    LockGuard &operator=(const LockGuard &) = delete;
    LockGuard(LockGuard &&) = delete;
    LockGuard &operator=(LockGuard &&) = delete;

private:
    const Mutex &mutex_;
};

}  // namespace zpp
