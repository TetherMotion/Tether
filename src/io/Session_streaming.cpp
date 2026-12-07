/**
 * @file Session_streaming.cpp
 * @brief Session — streaming internals.
 *
 * TU split out of Session.cpp.
 */

#include "tether/io/Session.hpp"
#include "tether/io/SchemaValueCodec.hpp"
#include "SLIPStream/Buffer.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <limits>
#include <random>

#if TETHER_IO_STREAMING_ENABLED
namespace tether { namespace io {

// Streaming internals
// --------------------------------------------------------------------------

void Session::buildCollectPlan() {
    collectPlan_.clear();
    rowSize_ = 0;
    hasVariableEntries_ = false;

    for (uint64_t eid : configuredEntryIds_) {
        EntryView entry = registry_.find(eid);
        if (!entry) continue;
        if (entry.flags() & EntryFlags::NoStream) continue;
        CollectSlot slot;
        slot.paramId    = eid;
        slot.entry      = entry;
        slot.isVariable = entry.isVariableLength();
        slot.maxValueSize = entry.maxValueSize();
        if (slot.isVariable) {
            hasVariableEntries_ = true;
            slot.valueSize = 0;
            rowSize_ += static_cast<uint32_t>(MAX_VARINT_SIZE + slot.maxValueSize);
        } else {
            slot.valueSize = entry.valueSize();
            rowSize_ += slot.valueSize;
        }
        collectPlan_.push_back(std::move(slot));
    }

    fullRowSize_ = 8 + rowSize_;

    size_t chunkBytes = static_cast<size_t>(chunkSize_) * fullRowSize_;
    chunkBuf_.resize(chunkBytes, 0);
    chunkWritePos_ = 0;

    size_t maxRaw = 1 + 4 + 4 + chunkBytes;
    txRawBuf_.reserve(maxRaw);
    txEncBuf_.reserve(maxRaw * 2 + 1);
}

void Session::collectOneRow() {
    std::vector<std::vector<uint8_t>> currentValues;
#if TETHER_IO_STREAM_FILTERS_ENABLED
    if (!streamFilters_.empty()) currentValues.resize(collectPlan_.size());
#endif
    if (hasVariableEntries_) {
        // Ensure buffer has room
        if (chunkWritePos_ + fullRowSize_ > chunkBuf_.size()) {
            chunkBuf_.resize(chunkWritePos_ + fullRowSize_);
        }

        uint8_t* row = chunkBuf_.data() + chunkWritePos_;
        uint8_t* rowStart = row;

        uint64_t ts = nowUs();
        std::memcpy(row, &ts, 8);
        row += 8;

        for (size_t i = 0; i < collectPlan_.size(); ++i) {
            const auto& slot = collectPlan_[i];
            if (slot.isVariable) {
                std::vector<uint8_t> tmp(slot.maxValueSize);
                size_t vlen = slot.entry.readVar(tmp.data(), tmp.size());
                vlen = std::min(vlen, tmp.size());
                if (!currentValues.empty()) {
                    currentValues[i].assign(tmp.begin(), tmp.begin() + vlen);
                }
                size_t vBytes = encodeVarint(row, MAX_VARINT_SIZE, static_cast<uint32_t>(vlen));
                row += vBytes;
                std::memcpy(row, tmp.data(), vlen);
                row += vlen;
            } else {
                slot.entry.read(row);
                if (!currentValues.empty()) {
                    currentValues[i].assign(row, row + slot.valueSize);
                }
                row += slot.valueSize;
            }
        }

#if TETHER_IO_STREAM_FILTERS_ENABLED
        if (!passesStreamFilters(currentValues)) {
            chunkWritePos_ = static_cast<size_t>(rowStart - chunkBuf_.data());
            return;
        }
#endif

        chunkWritePos_ = static_cast<size_t>(row - chunkBuf_.data());
        rowsInChunk_++;
        return;
    }

    size_t offset = static_cast<size_t>(rowsInChunk_) * fullRowSize_;
    uint8_t* row = chunkBuf_.data() + offset;
    uint8_t* rowStart = row;

    uint64_t ts = nowUs();
    std::memcpy(row, &ts, 8);
    row += 8;

    for (size_t i = 0; i < collectPlan_.size(); ++i) {
        const auto& slot = collectPlan_[i];
        slot.entry.read(row);
        if (!currentValues.empty()) {
            currentValues[i].assign(row, row + slot.valueSize);
        }

        // Threshold check
#if TETHER_IO_THRESHOLDS_ENABLED
        if (!lastValues_[i].empty()) {
            if (!thresholdFilter_.passes(slot.paramId, lastValues_[i].data(), row, slot.valueSize)) {
                // Value didn't change enough — copy last value
                std::memcpy(row, lastValues_[i].data(), slot.valueSize);
            }
        }
#endif
        // Update last value
        if (lastValues_[i].size() != slot.valueSize) {
            lastValues_[i].resize(slot.valueSize);
        }
        std::memcpy(lastValues_[i].data(), row, slot.valueSize);

        row += slot.valueSize;
    }

#if TETHER_IO_STREAM_FILTERS_ENABLED
    if (!passesStreamFilters(currentValues)) {
        std::memset(rowStart, 0, fullRowSize_);
        return;
    }
#endif

    rowsInChunk_++;
}

#if TETHER_IO_STREAM_FILTERS_ENABLED
bool Session::passesStreamFilters(const std::vector<std::vector<uint8_t>>& values) const {
    if (streamFilters_.empty()) return true;
    for (const auto& filter : streamFilters_) {
        bool matched = false;
        for (size_t i = 0; i < collectPlan_.size(); ++i) {
            if (collectPlan_[i].entry.name() == filter.name &&
                values.size() > i && values[i] == filter.value.data) {
                matched = true;
                break;
            }
        }
        if (!matched) return false;
    }
    return true;
}
#endif // TETHER_IO_STREAM_FILTERS_ENABLED

bool Session::shouldTrigger() {
    if (triggerMode_ == TriggerMode::Time) return true;

    // OnChange: check if any collected entry changed
    for (size_t i = 0; i < collectPlan_.size(); ++i) {
        const auto& slot = collectPlan_[i];
        std::vector<uint8_t> currentValue;
        uint8_t vs = slot.valueSize;
        if (slot.isVariable) {
            currentValue.resize(slot.maxValueSize);
            const size_t actual = slot.entry.readVar(currentValue.data(), currentValue.size());
            currentValue.resize(actual);
            vs = static_cast<uint8_t>(std::min<size_t>(actual, 255));
        } else {
            currentValue.resize(vs);
            slot.entry.read(currentValue.data());
        }

        if (lastValues_[i].empty()) {
            lastValues_[i] = currentValue;
            return true;
        }

        if (currentValue.size() != lastValues_[i].size() ||
            std::memcmp(currentValue.data(), lastValues_[i].data(), currentValue.size()) != 0) {
            return true;
        }
    }
    return false;
}

void Session::handleStreamingCycle() {
    if (ringSource_) {
        // Ring-backed stream: the producer timestamps and buffers rows; the
        // interval is the drain cadence.  Trigger/skip are evaluated per row
        // inside collectRingRows().
        collectRingRows();
        if (rowsInChunk_ >= chunkSize_) {
            sendStreamData();
        } else if (rowsInChunk_ > 0) {
            // A ring producer may pause mid-chunk; without a flush the pending
            // rows would stall indefinitely.  Flush once they've waited as
            // long as a polled chunk would take to fill (interval x chunk).
            const uint64_t now = nowUs();
            const uint64_t budget =
                static_cast<uint64_t>(intervalUs_) * chunkSize_;
            if (now - lastRingRowUs_ >= budget) sendStreamData();
        }
        return;
    }

    if (!shouldTrigger()) return;

    if (skipCounter_ > 0) {
        skipCounter_--;
        return;
    }
    skipCounter_ = skipCount_;

    collectOneRow();

    if (rowsInChunk_ >= chunkSize_) {
        sendStreamData();
    }
}

void Session::sendStreamData() {
    if (rowsInChunk_ == 0) return;

    size_t payloadLen = hasVariableEntries_ ? chunkWritePos_
                        : static_cast<size_t>(rowsInChunk_) * fullRowSize_;
    size_t headerLen = 1 + 4 + 4;
    size_t totalLen = headerLen + payloadLen;

    if (txRawBuf_.size() < totalLen) txRawBuf_.resize(totalLen);

    BufWriter w(txRawBuf_.data(), totalLen);
    w.putU8(static_cast<uint8_t>(MessageType::StreamData));
    w.putU32(specId_);
    w.putU32(rowsInChunk_);
    w.putBytes(chunkBuf_.data(), payloadLen);

    if (w.ok()) {
        if (logFn_) logFn_("TetherIO", "← TX StreamData: specId=%u, %u rows, %zu bytes",
                            specId_, rowsInChunk_, w.pos);
        if (!sendRaw(txRawBuf_.data(), w.pos)) {
            if (logFn_) logFn_("TetherIO", "sendStreamData: sendRaw failed, stopping stream");
            streaming_ = false;
        }
    } else {
        if (logFn_) logFn_("TetherIO", "sendStreamData: BufWriter failed (totalLen=%zu)", totalLen);
    }
    rowsInChunk_ = 0;
    chunkWritePos_ = 0;
}

// --------------------------------------------------------------------------
// Ring-buffered streaming
// --------------------------------------------------------------------------

#if TETHER_IO_SCHEMA_ENABLED
/**
 * Fixed wire size of a variable-classed entry whose schema is fixed-layout
 * (packed structs, fixed arrays), or 0 when unknown/not fixed.  This is
 * what makes Simulink-style invariant-size struct/array entries ringable
 * with constant-size ring fields even though the flat type system classes
 * them as variable-length.
 */
static size_t schemaFixedWireSize(const SchemaCatalog* catalog,
                                  const EntryView& entry) {
    if (!catalog || !catalog->graph()) return 0;
    if (entry.schemaRef().key == SchemaKey{}) return 0;
    const SchemaNode* node = catalog->graph()->find(entry.schemaRef().key);
    if (!node) return 0;
    const auto size = detail::fixedWireSizeOf(*catalog->graph(), *node);
    if (!size || *size == 0 || *size > UINT16_MAX) return 0;
    return *size;
}
#endif

bool Session::bindRingSource() {
    ringSource_ = nullptr;
    ringProjection_.clear();
    if (!ringSources_ || collectPlan_.empty())
        return true;  // no sources registered / nothing streamable

    bool covered_but_busy = false;
    for (IRingStreamSource* src : *ringSources_) {
        if (!src) continue;
        auto ids   = src->schemaEntryIds();
        auto sizes = src->schemaFieldSizes();

        // The source must cover every configured entry.  Rows are walked
        // field-by-field at drain time, so no constant-offset requirement
        // exists here — but the per-field kind must be compatible:
        //
        //  - fixed entry: the ring field must be fixed with the exact
        //    registry value size (copy-through).
        //  - variable entry, variable ring field: copy the varint-framed
        //    field verbatim (wire format identical to the polled path).
        //  - variable entry, fixed ring field: accepted when the field
        //    size matches the entry's fixed wire size — either derived
        //    from a fixed-layout schema (packed struct / fixed array, the
        //    Simulink-style invariant-size case) or, as a fallback, from
        //    a nonzero maxValueSize.  The session prepends the constant
        //    varint length prefix when emitting, so the wire format stays
        //    identical to the polled path.
        std::vector<RingProjection> projection(collectPlan_.size());
        bool all = true;
        for (size_t i = 0; i < collectPlan_.size() && all; ++i) {
            const auto& slot = collectPlan_[i];
            size_t j = 0;
            for (; j < ids.size(); ++j)
                if (ids[j] == slot.paramId) break;
            if (j >= ids.size()) { all = false; break; }

            RingProjection proj;
            proj.fieldIndex = static_cast<uint32_t>(j);
            if (!slot.isVariable) {
                if (sizes[j] == 0 || sizes[j] != slot.valueSize) {
                    all = false;
                    break;
                }
                proj.kind = RingProjection::FixedCopy;
            } else if (sizes[j] == 0) {
                proj.kind = RingProjection::VarCopy;
            } else {
                size_t fixedSize = 0;
#if TETHER_IO_SCHEMA_ENABLED
                fixedSize = schemaFixedWireSize(schemaCatalog_, slot.entry);
#endif
                if (fixedSize == 0)
                    fixedSize = slot.entry.maxValueSize();
                if (fixedSize == 0 || sizes[j] != fixedSize) {
                    all = false;
                    break;
                }
                proj.kind = RingProjection::FixedToVar;
            }
            projection[i] = proj;
        }
        if (!all) continue;

        // A server may offer a pool of equivalent sources so concurrent
        // sessions can ring-stream the same schema. Skip busy ones and only
        // report ResourceBusy when every covering source is owned.
        if (!src->tryAcquire()) {
            covered_but_busy = true;
            continue;
        }
        ringSource_ = src;
        ringProjection_ = std::move(projection);
        if (logFn_)
            logFn_("TetherIO",
                   "Stream bound to ring source: %zu fields, rowSize=%zu, dropped=%llu",
                   collectPlan_.size(), src->rowSize(),
                   static_cast<unsigned long long>(src->dropped()));
        return true;
    }
    // No available source covers this configuration. When matching sources
    // exist but are all owned by other sessions, report ResourceBusy;
    // otherwise fall back to normal polling.
    return !covered_but_busy;
}

/**
 * Walk one ring row image, locating every schema field.
 * Rows are wire-format images: u64 timestamp, then per field either raw
 * fixed-size bytes or a varint-length-prefixed blob.  For each schema
 * field j, rawOff[j] is the field start (for variable fields: the varint
 * prefix), contentOff[j]/contentLen[j] locate the content bytes.
 * @return false when the row is truncated/malformed.
 */
static bool walkRingRow(const uint8_t* row, size_t rowBytes,
                        std::span<const uint16_t> sizes,
                        std::vector<uint32_t>& rawOff,
                        std::vector<uint32_t>& contentOff,
                        std::vector<uint32_t>& contentLen) {
    if (rowBytes < 8) return false;
    size_t pos = 8;  // leading u64 producer timestamp
    for (size_t j = 0; j < sizes.size(); ++j) {
        if (sizes[j] != 0) {
            if (pos + sizes[j] > rowBytes) return false;
            rawOff[j]     = static_cast<uint32_t>(pos);
            contentOff[j] = static_cast<uint32_t>(pos);
            contentLen[j] = sizes[j];
            pos += sizes[j];
        } else {
            uint32_t vlen = 0;
            const size_t vbytes =
                decodeVarint(row + pos, rowBytes - pos, vlen);
            if (vbytes == 0 || pos + vbytes + vlen > rowBytes) return false;
            rawOff[j]     = static_cast<uint32_t>(pos);
            contentOff[j] = static_cast<uint32_t>(pos + vbytes);
            contentLen[j] = vlen;
            pos += vbytes + vlen;
        }
    }
    return true;
}

void Session::collectRingRows() {
    const size_t space = chunkSize_ - rowsInChunk_;
    if (space == 0) return;

    auto ids   = ringSource_->schemaEntryIds();
    auto sizes = ringSource_->schemaFieldSizes();

    // Per-row field locations, resized once outside the drain callback.
    std::vector<uint32_t> rawOff(ids.size());
    std::vector<uint32_t> contentOff(ids.size());
    std::vector<uint32_t> contentLen(ids.size());

    std::vector<std::vector<uint8_t>> currentValues;
#if TETHER_IO_STREAM_FILTERS_ENABLED
    if (!streamFilters_.empty()) currentValues.resize(collectPlan_.size());
#endif

    const size_t got = ringSource_->drainRows(
        [&](const uint8_t* srow, size_t rowBytes) {
        if (!walkRingRow(srow, rowBytes, sizes, rawOff, contentOff, contentLen))
            return;  // malformed row: drop silently (defensive; local rows
                     // are producer-generated and normally well-formed)

        // OnChange trigger: emit a row only if a field differs from the
        // last emitted values.  Compares content bytes (without the varint
        // framing of variable fields).
        if (triggerMode_ == TriggerMode::OnChange) {
            bool changed = false;
            for (size_t i = 0; i < collectPlan_.size() && !changed; ++i) {
                const uint32_t j = ringProjection_[i].fieldIndex;
                const uint8_t* f = srow + contentOff[j];
                if (lastValues_[i].size() != contentLen[j] ||
                    std::memcmp(f, lastValues_[i].data(), contentLen[j]) != 0)
                    changed = true;
            }
            if (!changed) return;
        }

        if (skipCounter_ > 0) { skipCounter_--; return; }
        skipCounter_ = skipCount_;

#if TETHER_IO_STREAM_FILTERS_ENABLED
        // Stream filters evaluate the producer's raw field values (same
        // inputs as the polled path's currentValues).
        if (!currentValues.empty()) {
            for (size_t i = 0; i < collectPlan_.size(); ++i) {
                const uint32_t j = ringProjection_[i].fieldIndex;
                const uint8_t* f = srow + contentOff[j];
                currentValues[i].assign(f, f + contentLen[j]);
            }
            if (!passesStreamFilters(currentValues)) return;
        }
#endif

        // Append-style emission.  The emitted image never exceeds the
        // drained row plus one varint prefix per projected field (VarCopy
        // is verbatim, FixedCopy shrinks or keeps, FixedToVar adds at
        // most MAX_VARINT_SIZE).  Grow the chunk buffer on demand — for
        // well-behaved producers it is already sized by buildCollectPlan
        // and this is a no-op.
        const size_t emitBound =
            8 + rowBytes + collectPlan_.size() * MAX_VARINT_SIZE;
        if (chunkWritePos_ + emitBound > chunkBuf_.size())
            chunkBuf_.resize(chunkWritePos_ + emitBound);
        uint8_t* row = chunkBuf_.data() + chunkWritePos_;
        std::memcpy(row, srow, 8);  // producer timestamp
        row += 8;

        for (size_t i = 0; i < collectPlan_.size(); ++i) {
            const auto& slot = collectPlan_[i];
            const auto& proj = ringProjection_[i];
            const uint32_t j = proj.fieldIndex;
            const uint8_t* content = srow + contentOff[j];

            if (proj.kind == RingProjection::VarCopy) {
                // Copy the varint-framed field verbatim: identical bytes
                // to the polled variable-length path.
                const uint8_t* raw = srow + rawOff[j];
                const size_t rawLen = (contentOff[j] - rawOff[j]) + contentLen[j];
                std::memcpy(row, raw, rawLen);
                row += rawLen;
                if (contentLen[j] > 0) {
                    if (lastValues_[i].size() != contentLen[j])
                        lastValues_[i].resize(contentLen[j]);
                    std::memcpy(lastValues_[i].data(), content, contentLen[j]);
                } else {
                    lastValues_[i].clear();
                }
                continue;
            }

            size_t emitLen = contentLen[j];
            if (proj.kind == RingProjection::FixedToVar) {
                // Constant-size ring field for a variable-classed entry
                // (fixed-layout schema or maxValueSize-invariant): prepend
                // the varint length prefix so the wire format matches the
                // polled path.
                row += encodeVarint(row, MAX_VARINT_SIZE,
                                    static_cast<uint32_t>(emitLen));
            } else {
                // FixedCopy: threshold compression mirrors collectOneRow()
                // — fields that didn't pass the filter are sent as their
                // last value.
                emitLen = slot.valueSize;
#if TETHER_IO_THRESHOLDS_ENABLED
                if (!lastValues_[i].empty() &&
                    !thresholdFilter_.passes(slot.paramId, lastValues_[i].data(),
                                             content, emitLen)) {
                    std::memcpy(row, lastValues_[i].data(), emitLen);
                    row += emitLen;
                    continue;
                }
#endif
            }
            std::memcpy(row, content, emitLen);
            if (lastValues_[i].size() != emitLen)
                lastValues_[i].resize(emitLen);
            std::memcpy(lastValues_[i].data(), row, emitLen);
            row += emitLen;
        }
        chunkWritePos_ = static_cast<size_t>(row - chunkBuf_.data());
        rowsInChunk_++;
    }, space);
    if (got > 0) lastRingRowUs_ = nowUs();
}

void Session::releaseRingSource() {
    if (!ringSource_) return;
    ringSource_->stop();
    ringSource_->release();
    if (logFn_)
        logFn_("TetherIO", "Ring source released (dropped=%llu)",
               static_cast<unsigned long long>(ringSource_->dropped()));
    ringSource_ = nullptr;
    ringProjection_.clear();
}
}} // namespace tether::io
#endif // TETHER_IO_STREAMING_ENABLED
