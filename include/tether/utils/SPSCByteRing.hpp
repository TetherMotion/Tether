#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>
#include <vector>

namespace Tether {
namespace Utils {

/**
 * Bounded lock-free single-producer / single-consumer byte ring for
 * variable-length records.
 *
 * Records are length-prefixed byte blobs.  The ring itself is a flat byte
 * array: each record occupies `4 + align4(len)` bytes — a little-endian
 * uint32 payload-length header followed by the contiguous payload, padded
 * to a 4-byte boundary so record positions (and therefore headers) never
 * straddle the end of the buffer.  When a record does not fit contiguously
 * before the end of the buffer the producer writes a wrap sentinel
 * (0xFFFFFFFF) into the remaining bytes and continues at offset 0.
 *
 * Storage comes in two flavours selected by the template parameter:
 *
 *  - `SPSCByteRing<N>`  — static: the backing array is a compile-time
 *    `std::array<uint8_t, N>` member.  No heap at all; suitable for
 *    embedded / realtime targets.
 *  - `SPSCByteRing<0>`  — dynamic: capacity is a constructor argument and
 *    the backing store is a heap-allocated vector.  For server/desktop
 *    processes that want runtime-sized buffers.
 *
 * Both flavours share the entire record/commit/wrap logic — only the
 * backing store differs.
 *
 * Requirements (same threading contract as SPSCRing):
 * - Exactly one producer thread calls produce()/push().
 * - Exactly one consumer thread calls drain().
 * - reset() may only be called while neither side is active.
 *
 * The capacity is rounded down to a multiple of 4 bytes; sizes below
 * 16 bytes are rejected (a ring must hold a header plus at least a few
 * payload bytes).  A record whose length-prefixed padded size can never
 * fit the ring is dropped without invoking the fill callback.
 */
template <size_t StaticCapacityBytes = 0>
class SPSCByteRing {
public:
    static constexpr size_t staticCapacityBytes = StaticCapacityBytes;
    static constexpr bool isStatic = StaticCapacityBytes != 0;
    static constexpr uint32_t kWrapSentinel = 0xFFFFFFFFu;

private:
    static constexpr size_t align4(size_t n) { return (n + 3u) & ~size_t(3u); }

    static size_t adjustCapacity(size_t cap) {
        cap &= ~size_t(3u);
        return cap >= 16 ? cap : 0;
    }

public:
    /** Static storage flavour: compile-time capacity, default construct. */
    SPSCByteRing() requires(isStatic)
        : buf_(staticBuf_.data()), cap_(adjustCapacity(StaticCapacityBytes)) {
        static_assert(StaticCapacityBytes % 4 == 0,
                      "static byte ring capacity must be a multiple of 4");
        static_assert(StaticCapacityBytes >= 16,
                      "static byte ring capacity must be at least 16 bytes");
    }

    /** Dynamic storage flavour: runtime capacity, heap backing store. */
    explicit SPSCByteRing(size_t capacityBytes) requires(!isStatic)
        : dynBuf_(adjustCapacity(capacityBytes)),
          buf_(dynBuf_.empty() ? nullptr : dynBuf_.data()),
          cap_(dynBuf_.size()) {}

    SPSCByteRing(const SPSCByteRing&) = delete;
    SPSCByteRing& operator=(const SPSCByteRing&) = delete;

    /** Usable capacity in bytes (constructor argument rounded down to % 4). */
    size_t capacity() const { return cap_; }

    /**
     * Producer side: reserve a contiguous payload area of up to maxLen
     * bytes, let fill write the record in place, then publish it.
     * @param maxLen maximum payload bytes the fill callback may write.
     * @param fill callable invoked as `size_t fill(uint8_t* payload)`;
     *        returns the actual payload length (must be <= maxLen).
     *        Returning 0 aborts the produce: nothing is committed and the
     *        attempt is counted as dropped (zero-length records are not
     *        supported by this ring).
     * @param actualLen optional out: actual payload length committed.
     * @return false (record dropped) when the ring lacks contiguous space,
     *         the record can never fit, or fill aborted; the fill callback
     *         is not invoked when there is no space for it.
     * Not re-entrant; single producer thread only.
     */
    template <typename F>
    bool produce(size_t maxLen, F&& fill, size_t* actualLen = nullptr) {
        if (!buf_ || maxLen == 0 || 4 + align4(maxLen) > cap_) {
            if (maxLen != 0 && buf_) dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        const uint64_t head = head_.load(std::memory_order_relaxed);
        const uint64_t tail = tail_.load(std::memory_order_acquire);
        const size_t pos = static_cast<size_t>(head % cap_);
        const size_t contiguous = cap_ - pos;  // multiple of 4, >= 4

        // Worst case: wrap padding plus full record.
        const size_t padded = align4(maxLen);
        size_t padLen = contiguous < 4 + padded ? contiguous : 0;
        if (static_cast<size_t>(head - tail) + padLen + 4 + padded > cap_) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }

        size_t writePos = pos;
        if (padLen) {
            uint32_t sentinel = kWrapSentinel;
            std::memcpy(buf_ + pos, &sentinel, 4);
            writePos = 0;
        }

        uint8_t* payload = buf_ + writePos + 4;
        size_t len = static_cast<size_t>(fill(payload));
        if (len == 0) {
            // Aborted (or empty record, which this ring does not support):
            // nothing is published; the uncommitted bytes stay invisible
            // because head never advances.
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        if (len > maxLen) len = maxLen;  // defensive: fill must obey the contract
        std::memcpy(buf_ + writePos, &len, 4);

        head_.store(head + padLen + 4 + align4(len), std::memory_order_release);
        if (actualLen) *actualLen = len;
        return true;
    }

    /**
     * Producer side: copy a record into the ring.
     * @param data payload bytes
     * @param len  payload length
     * @return true when enqueued; false when full (record dropped+counted).
     */
    bool push(const void* data, size_t len) {
        return produce(len, [&](uint8_t* payload) -> size_t {
            std::memcpy(payload, data, len);
            return len;
        });
    }

    /**
     * Consumer side: invoke consume(span) for up to maxRecords published
     * records, oldest first, then release the consumed slots.
     * The span passed to consume points into the ring; it is valid only
     * for the duration of the callback.  Slots are not released until the
     * callback returns, so the producer cannot overwrite the memory while
     * it is being read.
     * @param consume    Callable invoked per record.
     * @param maxRecords Maximum records to consume this call.
     * @return number of records consumed.
     * Single consumer thread only.
     */
    template <typename F>
    size_t drain(F&& consume, size_t maxRecords) {
        const uint64_t head = head_.load(std::memory_order_acquire);
        uint64_t tail = tail_.load(std::memory_order_relaxed);
        size_t n = 0;
        for (;;) {
            if (n >= maxRecords) break;
            const size_t avail = static_cast<size_t>(head - tail);
            if (avail < 4) break;
            const size_t pos = static_cast<size_t>(tail % cap_);
            const size_t contiguous = cap_ - pos;

            uint32_t len = 0;
            std::memcpy(&len, buf_ + pos, 4);  // never straddles: 4-aligned
            if (len == kWrapSentinel) {
                // Padding to the end of the buffer; wrap around.
                tail += contiguous;
                continue;
            }
            const size_t stride = 4 + align4(len);
            if (avail < stride) break;  // cannot happen for a committed record
            consume(std::span<const uint8_t>(buf_ + pos + 4, len));
            tail += stride;
            ++n;
        }
        tail_.store(tail, std::memory_order_release);
        return n;
    }

    /**
     * Consumer side: drain every published record, oldest first.
     * @param consume Callable invoked per record.
     * @return number of records consumed.
     */
    template <typename F>
    size_t drain(F&& consume) {
        return drain(std::forward<F>(consume), UINT64_MAX);
    }

    /** Records dropped because the ring was full (producer side). */
    uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

    /** Ring bytes currently published but not yet consumed. */
    size_t usedBytes() const {
        const uint64_t head = head_.load(std::memory_order_acquire);
        const uint64_t tail = tail_.load(std::memory_order_acquire);
        return static_cast<size_t>(head - tail);
    }

    bool empty() const { return usedBytes() == 0; }

    /** Clear the ring.  Only safe while producer and consumer are idle. */
    void reset() {
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
        dropped_.store(0, std::memory_order_relaxed);
    }

private:
    // Storage: exactly one of the two is used.
    std::array<uint8_t, isStatic ? StaticCapacityBytes : 1> staticBuf_{};
    std::vector<uint8_t> dynBuf_;
    uint8_t* buf_  = nullptr;
    size_t   cap_  = 0;

    alignas(64) std::atomic<uint64_t> head_{0};  // next write byte (producer)
    alignas(64) std::atomic<uint64_t> tail_{0};  // next read byte (consumer)
    std::atomic<uint64_t> dropped_{0};
};

} // namespace Utils
} // namespace Tether
