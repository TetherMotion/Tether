#pragma once

/**
 * @file TaggedWire.hpp
 * @brief Shared tagged-struct wire codec for schema-backed IO payloads.
 *
 * Canonical encoding for StructEncoding::Tagged schema nodes:
 *
 *   struct  := field-count varint, then per field [key varint][len varint][bytes]
 *   array   := element-count varint, then per element [len varint][bytes]
 *   string  := NUL-terminated UTF-8 bytes
 *   bytes   := varint length prefix + raw bytes (SchemaValueWire layout)
 *   scalar  := fixed-width little-endian (bool = single 0/1 byte,
 *              double = IEEE-754 bit pattern as u64)
 *
 * Used by MachineService (machine.cia402.*), ServoTestService
 * (machine.servo.*), and IO tests. Hand-rolled per service convention —
 * schemas declare the contract; this codec is the encoding.
 */

#include <bit>
#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace tether::io::detail {

inline uint64_t nowUs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

inline void putVarint(std::vector<uint8_t>& bytes, uint64_t value) {
    while (value >= 0x80) {
        bytes.push_back(static_cast<uint8_t>(value) | 0x80U);
        value >>= 7;
    }
    bytes.push_back(static_cast<uint8_t>(value));
}

using FieldList = std::vector<std::pair<uint32_t, std::vector<uint8_t>>>;

template <typename T>
inline std::vector<uint8_t> fieldScalar(T value) {
    using Unsigned = std::make_unsigned_t<T>;
    const Unsigned bits = static_cast<Unsigned>(value);
    std::vector<uint8_t> bytes(sizeof(T));
    for (size_t index = 0; index < sizeof(T); ++index)
        bytes[index] = static_cast<uint8_t>(bits >> (index * 8U));
    return bytes;
}

inline std::vector<uint8_t> fieldScalar(bool value) {
    return {static_cast<uint8_t>(value ? 1 : 0)};
}

inline std::vector<uint8_t> fieldScalar(double value) {
    const uint64_t bits = std::bit_cast<uint64_t>(value);
    return fieldScalar(bits);
}

inline std::vector<uint8_t> fieldString(std::string_view value) {
    std::vector<uint8_t> bytes(value.begin(), value.end());
    bytes.push_back(0);
    return bytes;
}

inline std::vector<uint8_t> fieldBytes(const std::vector<uint8_t>& value) {
    std::vector<uint8_t> bytes;
    putVarint(bytes, value.size());
    bytes.insert(bytes.end(), value.begin(), value.end());
    return bytes;
}

/**
 * Encode a tagged struct: field-count varint then [key varint][len varint][bytes].
 * @param fields Key/value byte fields in emission order.
 * @return Wire encoding of the tagged struct.
 */
inline std::vector<uint8_t> encodeTagged(const FieldList& fields) {
    std::vector<uint8_t> encoded;
    putVarint(encoded, fields.size());
    for (const auto& [key, value] : fields) {
        putVarint(encoded, key);
        putVarint(encoded, value.size());
        encoded.insert(encoded.end(), value.begin(), value.end());
    }
    return encoded;
}

/**
 * Encode a dynamic array of already-encoded elements.
 * @param elements Pre-encoded element payloads.
 * @return Length-prefixed array encoding.
 */
inline std::vector<uint8_t> encodeArray(const std::vector<std::vector<uint8_t>>& elements) {
    std::vector<uint8_t> encoded;
    putVarint(encoded, elements.size());
    for (const auto& element : elements) {
        putVarint(encoded, element.size());
        encoded.insert(encoded.end(), element.begin(), element.end());
    }
    return encoded;
}

/**
 * Parse a tagged struct into key → bytes. Returns false on malformed input.
 * @param bytes Wire bytes to decode.
 * @param fields Receives the decoded key/value pairs.
 * @return false when the input is truncated or malformed.
 */
inline bool parseTagged(const std::vector<uint8_t>& bytes,
                        std::map<uint32_t, std::vector<uint8_t>>& fields) {
    size_t position = 0;
    const auto varint = [&bytes, &position](uint64_t& value) {
        value = 0;
        for (unsigned index = 0; index < 10; ++index) {
            if (position >= bytes.size()) return false;
            const uint8_t byte = bytes[position++];
            if (index == 9 && byte > 1) return false;
            value |= static_cast<uint64_t>(byte & 0x7F) << (index * 7U);
            if ((byte & 0x80) == 0) return true;
        }
        return false;
    };
    uint64_t count = 0;
    if (!varint(count) || count > 1024) return false;
    uint64_t previous = 0;
    for (uint64_t index = 0; index < count; ++index) {
        uint64_t key = 0, length = 0;
        if (!varint(key) || !varint(length) || key <= previous || key > UINT32_MAX ||
            length > bytes.size() - position) return false;
        previous = key;
        fields.emplace(static_cast<uint32_t>(key),
            std::vector<uint8_t>(bytes.begin() + static_cast<ptrdiff_t>(position),
                                 bytes.begin() + static_cast<ptrdiff_t>(position + length)));
        position += static_cast<size_t>(length);
    }
    return position == bytes.size();
}

template <typename T>
inline bool getScalar(const std::vector<uint8_t>& bytes, T& value) {
    if (bytes.size() != sizeof(T)) return false;
    using Unsigned = std::make_unsigned_t<T>;
    Unsigned bits = 0;
    for (size_t index = 0; index < sizeof(T); ++index)
        bits |= static_cast<Unsigned>(bytes[index]) << (index * 8U);
    value = static_cast<T>(bits);
    return true;
}

inline bool getBool(const std::vector<uint8_t>& bytes, bool& value) {
    if (bytes.size() != 1 || bytes[0] > 1) return false;
    value = bytes[0] != 0;
    return true;
}

inline bool getString(const std::vector<uint8_t>& bytes, std::string& value,
                      size_t maxLength = 512) {
    if (bytes.empty() || bytes.back() != 0) return false;
    const size_t length = bytes.size() - 1;
    if (length > maxLength) return false;
    value.assign(reinterpret_cast<const char*>(bytes.data()), length);
    return value.find('\0') == std::string::npos;
}

} // namespace tether::io::detail
