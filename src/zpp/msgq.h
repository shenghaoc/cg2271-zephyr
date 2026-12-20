/*
 * A typed view of a statically defined K_MSGQ_DEFINE object.
 *
 * The queue storage stays in the kernel object and its buffer; this
 * wrapper only gives put/get typed arguments and a compile-time check on
 * the message size.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <zephyr/kernel.h>

namespace zpp {

template <typename T, size_t N>
class MsgQueue {
public:
    static_assert(sizeof(T) > 0, "a queued message must have a non-zero size");
    static_assert(N > 0, "a message queue must hold at least one message");
    static_assert(N > 0 && sizeof(T) <= SIZE_MAX / N,
                  "the queue's message storage must fit in size_t");
    static_assert(std::is_trivially_copyable<T>::value,
                  "k_msgq copies message bytes, so T must be trivially copyable");

    static constexpr size_t kMessageSize = sizeof(T);
    static constexpr size_t kMaxMessages = N;

    constexpr explicit MsgQueue(k_msgq &queue) : queue_(queue) {}

    MsgQueue(const MsgQueue &) = delete;
    MsgQueue &operator=(const MsgQueue &) = delete;
    MsgQueue(MsgQueue &&) = delete;
    MsgQueue &operator=(MsgQueue &&) = delete;

    [[gnu::always_inline]] int try_put(const T &message) const {
        return k_msgq_put(&queue_, &message, K_NO_WAIT);
    }

    [[gnu::always_inline]] int put(const T &message, k_timeout_t timeout) const {
        return k_msgq_put(&queue_, &message, timeout);
    }

    [[gnu::always_inline]] int get(T &message, k_timeout_t timeout) const {
        return k_msgq_get(&queue_, &message, timeout);
    }

private:
    k_msgq &queue_;
};

}  // namespace zpp
