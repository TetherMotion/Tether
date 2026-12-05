#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

#include "tether/io/Protocol.hpp"
#include "tether/utils/SPSCRing.hpp"
#include "tether/utils/SPSCByteRing.hpp"

namespace tether {
namespace io {

/**
 * A ring-buffered, producer-driven stream source for the IO protocol.
 *
 * A ring stream source owns a fixed-schema, single-producer/single-consumer
 * ring of raw row images.  Each row is a byte image in the same format the
 * session emits on the wire for polled streams:
 *
 *     [ u64 producer timestamp (us) ][ field0 ][ field1 ] ...
 *
 * with the fields in schema order.  Fixed-size fields (schemaFieldSizes()
 * entry != 0) are raw bytes; variable-length fields (size entry 0) are
 * varint-length-prefixed byte blobs — exactly the StreamData wire row
 * layout, so a session can project any subset of the schema fields into a
 * client's configured stream regardless of whether the row is fixed- or
 * variable-sized overall.
 *
 * Purpose: the normal streaming path is pull-based — the session thread
 * calls each entry's read function once per interval and therefore samples
 * at consumer cadence.  A ring source decouples production from the session:
 * a producer (e.g. a cyclic/PDO task) pushes rows whenever data is ready and
 * the session drains them in bulk.  A capacity-1 ring degenerates to
 * "latest sample, best effort"; larger rings buffer bursts.
 *
 * Threading:
 * - start()/stop()/drainRows() are called from the session thread.
 * - The producer calls produce() on the concrete source from its own
 *   (possibly realtime) thread.  produce() is wait-free and never blocks.
 * - A source can be bound to at most one session at a time (tryAcquire()).
 */
class IRingStreamSource {
public:
    virtual ~IRingStreamSource() = default;

    /**
     * Entry IDs covered by this source's rows, in row-field order.
     * @return Registry entry IDs for each row field
     */
    virtual std::span<const uint64_t> schemaEntryIds() const = 0;
    /**
     * Byte size of each field, parallel to schemaEntryIds().  A size of 0
     * marks a variable-length field, which is varint-length-prefixed
     * inside the row image (same encoding as variable entries in polled
     * stream rows).  Non-zero sizes are fixed raw byte fields.
     * @return Per-field byte sizes (0 = variable-length)
     */
    virtual std::span<const uint16_t> schemaFieldSizes() const = 0;
    /**
     * Total bytes per row image including the leading 8-byte timestamp
     * for fixed-stride sources, or 0 when rows are variable-sized.
     * @return Row image stride [bytes], 0 = variable
     */
    virtual size_t rowSize() const = 0;

    /**
     * Sink invoked once per drained row.  The row memory is owned by the
     * source and only guaranteed valid for the duration of the callback;
     * the backing slots are not released until the callback returns.
     */
    using RowSink = std::function<void(const uint8_t* row, size_t rowBytes)>;

    /**
     * Drain up to maxRows oldest pending row images, invoking sink once
     * per row in FIFO order.
     * @param sink Callback receiving each row image
     * @param maxRows Maximum rows to drain
     * @return number of rows drained.
     */
    virtual size_t drainRows(const RowSink& sink, size_t maxRows) = 0;

    /**Enable production.  Clears pending rows and the drop counter. */
    virtual void start() = 0;
    /**Disable production. */
    virtual void stop() = 0;
    /**@return `true` while production is enabled */
    virtual bool active() const = 0;

    /**
     * Producer-side count of rows dropped because the ring was full.
     * @return Rows lost since start()
     */
    virtual uint64_t dropped() const = 0;

    /**
     * Exclusive binding: returns false if another session already holds
     * this source.  Pair with release() when the stream ends.
     * @return `true` when this caller now owns the source
     */
    bool tryAcquire() {
        bool expected = false;
        return inUse_.compare_exchange_strong(expected, true,
                                              std::memory_order_acquire);
    }
    void release() { inUse_.store(false, std::memory_order_release); }
    bool acquired() const { return inUse_.load(std::memory_order_acquire); }

private:
    std::atomic<bool> inUse_{false};
};

/**
 * SPSCRing-backed ring stream source for compile-time fixed-size rows.
 *
 * Row must be a trivially-copyable packed struct whose first 8 bytes are
 * the producer timestamp; the remaining fields must be laid out packed in
 * the same order as the schema field list passed to the constructor.
 * This is the zero-allocation, zero-copy realtime path: rows are drained
 * straight out of the ring slots without an intermediate copy, and the
 * backing store is a compile-time std::array — suitable for embedded and
 * hard-realtime producers (e.g. Simulink-generated fixed C structs).
 *
 * The single producer calls produce(fill) from its own thread; when the
 * source is inactive (no bound session streaming) produce() short-circuits
 * on one atomic load.  When the ring is full the row is dropped and counted
 * — the producer is never stalled.
 */
template <typename Row, size_t Capacity>
class SpscRingStreamSource final : public IRingStreamSource {
    static_assert(std::is_trivially_copyable_v<Row>,
                  "SpscRingStreamSource requires trivially copyable Row");
    static_assert(sizeof(Row) >= 8,
                  "Row must begin with an 8-byte producer timestamp");

public:
    SpscRingStreamSource() = default;
    SpscRingStreamSource(std::vector<uint64_t> entryIds,
                         std::vector<uint16_t> fieldSizes)
        : entryIds_(std::move(entryIds))
        , fieldSizes_(std::move(fieldSizes)) {}

    /**
     * (Re)install the schema.  Not thread-safe: call during setup, before
     * any session can bind this source.
     * @param entryIds Registry IDs per row field
     * @param fieldSizes Byte size per field (parallel to entryIds)
     */
    void setSchema(std::vector<uint64_t> entryIds,
                   std::vector<uint16_t> fieldSizes) {
        entryIds_   = std::move(entryIds);
        fieldSizes_ = std::move(fieldSizes);
    }

    std::span<const uint64_t> schemaEntryIds() const override { return entryIds_; }
    std::span<const uint16_t> schemaFieldSizes() const override { return fieldSizes_; }
    size_t rowSize() const override { return sizeof(Row); }

    size_t drainRows(const RowSink& sink, size_t maxRows) override {
        return ring_.drain([&](const Row& row) {
            sink(reinterpret_cast<const uint8_t*>(&row), sizeof(Row));
        }, maxRows);
    }

    void start() override {
        ring_.reset();
        active_.store(true, std::memory_order_release);
    }
    void stop() override { active_.store(false, std::memory_order_release); }
    bool active() const override { return active_.load(std::memory_order_acquire); }
    uint64_t dropped() const override { return ring_.dropped(); }

    /**
     * Producer side (single producer thread): fill a row in place.
     * @param fill Callable that initializes the pending row
     * @return `false` if the source is inactive or the ring is full
     */
    template <typename F>
    bool produce(F&& fill) {
        if (!active_.load(std::memory_order_acquire)) return false;
        return ring_.produce(std::forward<F>(fill));
    }

    /**
     * Underlying ring (e.g. for reset during shutdown).
     * @return The backing SPSC ring buffer
     */
    Tether::Utils::SPSCRing<Row, Capacity>& ring() { return ring_; }

private:
    std::vector<uint64_t> entryIds_;
    std::vector<uint16_t> fieldSizes_;
    Tether::Utils::SPSCRing<Row, Capacity> ring_;
    std::atomic<bool> active_{false};
};

/**
 * Incremental writer for ring row images in wire row layout.
 *
 * Passed to the fill callback of VarRingStreamSource::produce().  All
 * writes are bounds-checked against the reserved row capacity; once a
 * write would overflow, the writer is poisoned (ok() == false), further
 * writes become no-ops, and the row is dropped instead of committed.
 *
 * Field writes must follow the source's schema order: fixed fields via
 * putFixed() (raw bytes), variable-length fields via putVar() (varint
 * length prefix + bytes).
 */
class RingRowWriter {
public:
    RingRowWriter(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap) {}

    /**Leading producer timestamp — must be the first write of every row. */
    void timestamp(uint64_t tsUs) { write(&tsUs, sizeof(tsUs)); }
    /**Fixed-size field: raw bytes, exactly the schema-declared size. */
    void putFixed(const void* data, size_t len) { write(data, len); }
    /**Variable-length field: varint length prefix followed by the bytes. */
    void putVar(const void* data, size_t len) {
        uint8_t prefix[MAX_VARINT_SIZE];
        const size_t n = encodeVarint(prefix, sizeof(prefix),
                                      static_cast<uint32_t>(len));
        write(prefix, n);
        write(data, len);
    }
    /**Raw bytes at the current position (e.g. pre-encoded fields). */
    void write(const void* data, size_t len) {
        if (!ok_) return;
        if (len > cap_ - pos_) { ok_ = false; return; }
        std::memcpy(buf_ + pos_, data, len);
        pos_ += len;
    }

    /**Bytes written so far. */
    size_t size() const { return pos_; }
    /**false once any write overflowed the reserved capacity. */
    bool ok() const { return ok_; }

private:
    uint8_t* buf_;
    size_t   cap_;
    size_t   pos_ = 0;
    bool     ok_  = true;
};

/**
 * SPSCByteRing-backed ring stream source for variable-sized rows.
 *
 * Rows are byte images in wire row layout (see IRingStreamSource) whose
 * size may differ from row to row — for schemas containing strings,
 * dynamic arrays, or any other variable-length fields.  The backing byte
 * ring stores length-prefixed records; rows are written contiguously and
 * drained zero-copy.
 *
 * Storage flavour is selected by the template parameter, mirroring
 * SPSCByteRing:
 *
 *  - `VarRingStreamSource<N>` — static: backing store is a compile-time
 *    byte array of N bytes.  No heap allocation at runtime; usable on
 *    embedded targets even though the payload sizes vary.
 *  - `VarRingStreamSource<0>` — dynamic: capacity in bytes is a
 *    constructor argument, backing store heap-allocated.
 *
 * The producer calls produce(maxRowBytes, fill); fill receives a
 * RingRowWriter and writes the timestamp followed by the schema fields in
 * order.  produce() is wait-free, short-circuits on one atomic load while
 * inactive, and drops (counted) when the ring lacks space or the writer
 * overflows its declared maximum.
 */
template <size_t StaticCapacityBytes = 0>
class VarRingStreamSource final : public IRingStreamSource {
    using Ring = Tether::Utils::SPSCByteRing<StaticCapacityBytes>;

public:
    /** Static flavour: compile-time byte capacity. */
    VarRingStreamSource() requires(StaticCapacityBytes != 0) = default;
    /** Dynamic flavour: runtime byte capacity (heap backing store). */
    explicit VarRingStreamSource(size_t capacityBytes)
        requires(StaticCapacityBytes == 0)
        : ring_(capacityBytes) {}

    VarRingStreamSource(std::vector<uint64_t> entryIds,
                        std::vector<uint16_t> fieldSizes)
        requires(StaticCapacityBytes != 0)
        : entryIds_(std::move(entryIds))
        , fieldSizes_(std::move(fieldSizes)) {}

    /**
     * (Re)install the schema.  Not thread-safe: call during setup, before
     * any session can bind this source.
     * @param entryIds Registry IDs per row field
     * @param fieldSizes Byte size per field; 0 = variable-length
     *        (varint-prefixed in the row image)
     */
    void setSchema(std::vector<uint64_t> entryIds,
                   std::vector<uint16_t> fieldSizes) {
        entryIds_   = std::move(entryIds);
        fieldSizes_ = std::move(fieldSizes);
    }

    std::span<const uint64_t> schemaEntryIds() const override { return entryIds_; }
    std::span<const uint16_t> schemaFieldSizes() const override { return fieldSizes_; }
    /** Variable rows: no fixed stride. */
    size_t rowSize() const override { return 0; }

    size_t drainRows(const RowSink& sink, size_t maxRows) override {
        return ring_.drain([&](std::span<const uint8_t> rec) {
            sink(rec.data(), rec.size());
        }, maxRows);
    }

    void start() override {
        ring_.reset();
        active_.store(true, std::memory_order_release);
    }
    void stop() override { active_.store(false, std::memory_order_release); }
    bool active() const override { return active_.load(std::memory_order_acquire); }
    uint64_t dropped() const override { return ring_.dropped(); }

    /**
     * Producer side (single producer thread): write a row in place.
     * @param maxRowBytes upper bound on this row's bytes (timestamp +
     *        all fields incl. varint prefixes); the ring reserves this
     *        much contiguous space, so keep it tight.
     * @param fill Callable invoked as fill(RingRowWriter&); must write the
     *        timestamp first, then the schema fields in order.
     * @return `false` if the source is inactive, the ring lacks space,
     *         or the writer overflowed maxRowBytes (row dropped+counted
     *         in the latter two cases).
     */
    template <typename F>
    bool produce(size_t maxRowBytes, F&& fill) {
        if (!active_.load(std::memory_order_acquire)) return false;
        // Writer overflow (or a legitimately empty row — not a valid ring
        // row anyway since the 8-byte timestamp is mandatory) aborts the
        // produce inside SPSCByteRing: nothing is committed and the row
        // is counted as dropped.
        return ring_.produce(maxRowBytes, [&](uint8_t* buf) -> size_t {
            RingRowWriter w(buf, maxRowBytes);
            fill(w);
            return w.ok() ? w.size() : static_cast<size_t>(0);
        });
    }

    /**
     * Underlying byte ring (e.g. for reset during shutdown).
     * @return The backing SPSC byte ring
     */
    Ring& ring() { return ring_; }

private:
    std::vector<uint64_t> entryIds_;
    std::vector<uint16_t> fieldSizes_;
    Ring ring_;
    std::atomic<bool> active_{false};
};

} // namespace io
} // namespace tether
