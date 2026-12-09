// SPDX-License-Identifier: MIT
/**
 * @file CustomPDOMapping.hpp
 * @brief Canonical representation and builder for custom PDO mapping entries.
 *
 * A PDO mapping object (0x1600-0x17FF or 0x1A00-0x1BFF) is an ordered list
 * of object references encoded on the wire as 0xIIIISSBB (object index,
 * subindex, bit length).  This header is the single place in Tether where
 * those entries are represented, encoded, decoded, laid out, and validated.
 *
 * Prefer constructing entries from the object-dictionary descriptors that
 * already describe a device register.  Raw index/subindex/length triples are
 * still representable for probing and for devices without descriptors, but
 * they are explicitly named as such (`MappingEntry::raw`).
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <span>
#include <string>
#include <vector>

#include "tether/ethercat/ObjectDictionary.hpp"
#include "tether/ethercat/PDOMappingWire.hpp"
#include "tether/ethercat/PDOTypes.hpp"

namespace EtherCAT {
namespace PDO {

// ============================================================================
// Object widths and wire encoding
// ============================================================================

/**
 * Infer the exact wire width of an object-dictionary entry in bits.
 * Returns 0 when the type has no inherent fixed width (strings, domains).
 */
constexpr uint8_t inferBitLength(ObjectDictionary::ObjectDictionaryDataType dt) noexcept {
    using D = ObjectDictionary::ObjectDictionaryDataType;
    switch (dt) {
        case D::Boolean:     return 1;
        case D::Integer8:
        case D::Unsigned8:   return 8;
        case D::Integer16:
        case D::Unsigned16:  return 16;
        case D::Integer24:
        case D::Unsigned24:  return 24;
        case D::Integer32:
        case D::Unsigned32:
        case D::Real32:      return 32;
        case D::Integer40:
        case D::Unsigned40:  return 40;
        case D::Integer48:
        case D::Unsigned48:  return 48;
        case D::Integer56:
        case D::Unsigned56:  return 56;
        case D::Integer64:
        case D::Unsigned64:
        case D::Real64:      return 64;
        default:             return 0;
    }
}

/**
 * Infer the number of bytes spanned by an object of this type when it starts
 * byte-aligned.  Returns 0 for variable-width types.
 */
inline uint8_t inferByteSize(ObjectDictionary::ObjectDictionaryDataType dt) noexcept {
    const uint8_t bits = inferBitLength(dt);
    return static_cast<uint8_t>((bits + 7u) / 8u);
}

// ============================================================================
// MappingEntry — one canonical object reference
// ============================================================================

/**
 * One entry in a PDO mapping.
 *
 * The entry copies the wire-relevant facts (index, subindex and bit length)
 * from its object-dictionary descriptor, so the mapping remains valid even
 * when it was decoded from a device or synthesized dynamically.  The
 * descriptor pointer is retained only as metadata/identity for diagnostics
 * and descriptor-based lookup.
 */
struct MappingEntry {
    const ObjectDictionary::ObjectDictionaryEntry* descriptor = nullptr;
    uint16_t index = 0;
    uint8_t  subindex = 0;
    uint8_t  bit_length = 0;
    const char* label = nullptr;
    ObjectDictionary::ObjectDictionaryDataType data_type =
        ObjectDictionary::ObjectDictionaryDataType::OctetString;

    constexpr MappingEntry() = default;

    /**Create from an object descriptor, inferring the width from its type. */
    constexpr MappingEntry(const ObjectDictionary::ObjectDictionaryEntry& object) noexcept
        : descriptor(&object),
          index(object.index),
          subindex(object.subindex),
          bit_length(inferBitLength(object.data_type)),
          label(object.name),
          data_type(object.data_type) {}

    /**Create from an object descriptor pointer, inferring the width. */
    constexpr MappingEntry(const ObjectDictionary::ObjectDictionaryEntry* object) noexcept
        : descriptor(object),
          index(object ? object->index : 0),
          subindex(object ? object->subindex : 0),
          bit_length(object ? inferBitLength(object->data_type) : 0),
          label(object ? object->name : nullptr),
          data_type(object ? object->data_type
                           : ObjectDictionary::ObjectDictionaryDataType::OctetString) {}

    /**Create an entry with an explicit bit width override. */
    static constexpr MappingEntry withBitLength(
        const ObjectDictionary::ObjectDictionaryEntry& object,
        uint8_t bits) noexcept {
        MappingEntry out(object);
        out.bit_length = bits;
        return out;
    }

    /**Create an entry with an explicit byte width override (1..31 bytes). */
    static constexpr MappingEntry withByteLength(
        const ObjectDictionary::ObjectDictionaryEntry& object,
        uint8_t bytes) noexcept {
        MappingEntry out(object);
        out.bit_length = bytes <= 31 ? static_cast<uint8_t>(bytes * 8u) : 0;
        return out;
    }

    /**Create an entry for an object that has no descriptor table entry. */
    static constexpr MappingEntry raw(uint16_t object_index,
                                      uint8_t object_subindex,
                                      uint8_t bits,
                                      const char* object_label = nullptr) noexcept {
        MappingEntry out;
        out.index = object_index;
        out.subindex = object_subindex;
        out.bit_length = bits;
        out.label = object_label;
        return out;
    }

    /**
     * Backward-compatible byte-sized constructor.  New code should prefer
     * withByteLength()/withBitLength() because the unit is explicit.
     */
    constexpr MappingEntry(const ObjectDictionary::ObjectDictionaryEntry* object,
                           uint8_t byte_size) noexcept
        : MappingEntry(object ? withByteLength(*object, byte_size) : MappingEntry{}) {}
    constexpr MappingEntry(const ObjectDictionary::ObjectDictionaryEntry& object,
                           uint8_t byte_size) noexcept
        : MappingEntry(withByteLength(object, byte_size)) {}

    /**PDO wire value 0xIIIISSBB. */
    constexpr uint32_t wireValue() const noexcept {
        return encodeMappingEntryValue(index, subindex, bit_length);
    }

    /**Construct by decoding one PDO wire value. */
    static constexpr MappingEntry fromWireValue(uint32_t value,
                                                const char* object_label = nullptr) noexcept {
        uint16_t object_index = 0;
        uint8_t object_subindex = 0;
        uint8_t bits = 0;
        decodeMappingEntryValue(value, object_index, object_subindex, bits);
        return raw(object_index, object_subindex, bits, object_label);
    }

    /**Number of bytes spanned when this entry starts byte-aligned. */
    constexpr uint16_t byteLength() const noexcept {
        return static_cast<uint16_t>((bit_length + 7u) / 8u);
    }

    /**Legacy name for byteLength(). */
    constexpr uint16_t resolvedSize() const noexcept { return byteLength(); }

    /**Best available human-readable object name. */
    constexpr const char* name() const noexcept {
        if (label) return label;
        return (descriptor && descriptor->name) ? descriptor->name : nullptr;
    }

    /**True when this entry references the same object index:subindex. */
    constexpr bool sameObject(uint16_t object_index, uint8_t object_subindex) const noexcept {
        return index == object_index && subindex == object_subindex;
    }

    /**True when this entry references the descriptor's object index:subindex. */
    constexpr bool sameObject(const ObjectDictionary::ObjectDictionaryEntry& object) const noexcept {
        return sameObject(object.index, object.subindex);
    }
};

// ============================================================================
// FieldLayout — placement of a mapping entry in process data
// ============================================================================

/**Placement of one entry in the bit-packed PDO process image. */
struct FieldLayout {
    MappingEntry entry;
    uint32_t bit_offset = 0;

    constexpr bool byteAligned() const noexcept {
        return (bit_offset % 8u) == 0u && (entry.bit_length % 8u) == 0u;
    }
    constexpr uint32_t byteOffset() const noexcept { return bit_offset / 8u; }
    constexpr uint16_t byteLength() const noexcept { return entry.byteLength(); }
};

// ============================================================================
// Validation
// ============================================================================

enum class MappingErrorCode : uint8_t {
    Empty,
    TooManyEntries,
    UnsizedEntry,
};

struct MappingError {
    MappingErrorCode code = MappingErrorCode::Empty;
    size_t entry_position = 0; /**< zero-based position in the mapping */
    uint16_t object_index = 0;
    uint8_t object_subindex = 0;

    inline std::string message() const {
        const char* reason = "invalid PDO mapping";
        switch (code) {
            case MappingErrorCode::Empty:
                return "PDO mapping has no entries";
            case MappingErrorCode::TooManyEntries:
                reason = "PDO mapping has more than 255 entries";
                break;
            case MappingErrorCode::UnsizedEntry:
                reason = "PDO mapping entry has no wire width";
                break;
        }
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "%s at entry %zu (object 0x%04X:%02X)",
                      reason, entry_position + 1,
                      static_cast<unsigned>(object_index),
                      static_cast<unsigned>(object_subindex));
        return buf;
    }
};

struct MappingValidation {
    bool ok = false;
    MappingError error{};

    constexpr explicit operator bool() const noexcept { return ok; }
    static constexpr MappingValidation success() noexcept { return {true, {}}; }
    static constexpr MappingValidation failure(MappingError err) noexcept {
        return {false, err};
    }
};

// ============================================================================
// CustomMapping — ordered, mutable mapping object
// ============================================================================

/**
 * Mutable description of one PDO mapping object.
 *
 * The class is intentionally small and value-oriented: build or modify the
 * mapping locally, validate it, then write it atomically through
 * Slave::configureCustomPDO().  CiA 301 requires the complete mapping object
 * to be rewritten while its count is zero, so there is no portable incremental
 * on-wire “modify one subindex” operation.
 */
class CustomMapping {
public:
    static constexpr size_t npos = static_cast<size_t>(-1);

    CustomMapping() = default;
    CustomMapping(uint16_t pdo_index,
                  PDODirection direction,
                  std::initializer_list<MappingEntry> entries = {})
        : pdo_index_(pdo_index), direction_(direction), entries_(entries) {}

    static CustomMapping rx(uint16_t pdo_index,
                            std::initializer_list<MappingEntry> entries = {}) {
        return {pdo_index, PDODirection::RxPDO, entries};
    }
    static CustomMapping tx(uint16_t pdo_index,
                            std::initializer_list<MappingEntry> entries = {}) {
        return {pdo_index, PDODirection::TxPDO, entries};
    }

    uint16_t pdoIndex() const noexcept { return pdo_index_; }
    PDODirection direction() const noexcept { return direction_; }
    void setDirection(PDODirection direction) noexcept { direction_ = direction; }

    const std::vector<MappingEntry>& entries() const noexcept { return entries_; }
    size_t entryCount() const noexcept { return entries_.size(); }
    bool empty() const noexcept { return entries_.empty(); }

    const MappingEntry* entry(size_t position) const noexcept {
        return position < entries_.size() ? &entries_[position] : nullptr;
    }
    MappingEntry* entry(size_t position) noexcept {
        return position < entries_.size() ? &entries_[position] : nullptr;
    }

    // ---- Construction and mutation --------------------------------------

    CustomMapping& add(MappingEntry entry) {
        entries_.push_back(entry);
        return *this;
    }
    CustomMapping& add(const ObjectDictionary::ObjectDictionaryEntry& object) {
        return add(MappingEntry(object));
    }
    CustomMapping& add(const ObjectDictionary::ObjectDictionaryEntry* object) {
        return add(MappingEntry(object));
    }
    CustomMapping& addRaw(uint16_t object_index,
                          uint8_t object_subindex,
                          uint8_t bit_length,
                          const char* object_label = nullptr) {
        return add(MappingEntry::raw(object_index, object_subindex,
                                     bit_length, object_label));
    }
    CustomMapping& addRange(std::span<const MappingEntry> entries) {
        entries_.insert(entries_.end(), entries.begin(), entries.end());
        return *this;
    }

    bool insert(size_t position, MappingEntry entry) {
        if (position > entries_.size()) return false;
        entries_.insert(entries_.begin() + static_cast<std::ptrdiff_t>(position), entry);
        return true;
    }
    bool replace(size_t position, MappingEntry entry) {
        if (position >= entries_.size()) return false;
        entries_[position] = entry;
        return true;
    }
    bool remove(size_t position) {
        if (position >= entries_.size()) return false;
        entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(position));
        return true;
    }
    void clear() noexcept { entries_.clear(); }

    size_t find(uint16_t object_index, uint8_t object_subindex) const noexcept {
        for (size_t i = 0; i < entries_.size(); ++i) {
            if (entries_[i].sameObject(object_index, object_subindex)) return i;
        }
        return npos;
    }
    size_t find(const ObjectDictionary::ObjectDictionaryEntry& object) const noexcept {
        return find(object.index, object.subindex);
    }
    bool replaceObject(uint16_t object_index, uint8_t object_subindex,
                       MappingEntry replacement) {
        const size_t pos = find(object_index, object_subindex);
        return pos != npos && replace(pos, replacement);
    }
    bool removeObject(uint16_t object_index, uint8_t object_subindex) {
        const size_t pos = find(object_index, object_subindex);
        return pos != npos && remove(pos);
    }

    // ---- Validation, layout, and wire conversion -------------------------

    /**Validate the entries themselves. */
    MappingValidation validate() const {
        if (entries_.size() > 255) {
            return MappingValidation::failure({MappingErrorCode::TooManyEntries, 255, 0, 0});
        }
        for (size_t i = 0; i < entries_.size(); ++i) {
            const auto& e = entries_[i];
            if (e.bit_length == 0) {
                return MappingValidation::failure(
                    {MappingErrorCode::UnsizedEntry, i, e.index, e.subindex});
            }
        }
        return MappingValidation::success();
    }

    /**Validate the mapping for an SDO write (must contain at least one entry). */
    MappingValidation validateForWrite() const {
        if (entries_.empty()) {
            return MappingValidation::failure({MappingErrorCode::Empty, 0, 0, 0});
        }
        return validate();
    }

    /**Total mapped width in bits, packed in entry order. */
    uint32_t totalBits() const noexcept {
        uint32_t total = 0;
        for (const auto& e : entries_) total += e.bit_length;
        return total;
    }

    /**Bytes occupied by the bit-packed process data (rounded up). */
    uint16_t byteLength() const noexcept {
        return static_cast<uint16_t>((totalBits() + 7u) / 8u);
    }

    /**True when every field can be addressed as whole bytes. */
    bool byteAddressable() const noexcept {
        uint32_t bit_offset = 0;
        for (const auto& e : entries_) {
            if ((bit_offset % 8u) != 0u || (e.bit_length % 8u) != 0u) return false;
            bit_offset += e.bit_length;
        }
        return true;
    }

    /**Compute bit-packed field placement in process-data order. */
    std::vector<FieldLayout> layout() const {
        std::vector<FieldLayout> out;
        out.reserve(entries_.size());
        uint32_t bit_offset = 0;
        for (const auto& e : entries_) {
            out.push_back({e, bit_offset});
            bit_offset += e.bit_length;
        }
        return out;
    }

    /**Encode all entries as CiA 301 mapping values in write order. */
    std::vector<uint32_t> wireValues() const {
        std::vector<uint32_t> out;
        out.reserve(entries_.size());
        for (const auto& e : entries_) out.push_back(e.wireValue());
        return out;
    }

private:
    uint16_t pdo_index_ = 0;
    PDODirection direction_ = PDODirection::TxPDO;
    std::vector<MappingEntry> entries_;
};

} // namespace PDO

// ============================================================================
// Backward-compatible names
// ============================================================================

using CustomPDOMappingEntry = PDO::MappingEntry;
using CustomPDOFieldLayout = PDO::FieldLayout;

using PDO::inferBitLength;
using PDO::inferByteSize;

/**Backward-compatible encoder taking a byte size rather than a bit length. */
inline uint32_t encodePDOMappingValue(const ObjectDictionary::ObjectDictionaryEntry* entry,
                                      uint8_t byte_size) noexcept {
    if (!entry) return 0;
    return PDO::encodeMappingEntryValue(
        entry->index, entry->subindex,
        byte_size <= 31 ? static_cast<uint8_t>(byte_size * 8u) : 0);
}

} // namespace EtherCAT
