#include "tether/ethercat/utils/PDO.hpp"

#include <cinttypes>
#include <cstdarg>
#include <cstdio>
#include <vector>
#include <algorithm>
#include "tether/ethercat/CoEManager.hpp"
#include "logging/Logger.hpp"  // for TETHER_LOGI/W

namespace EtherCAT {
namespace Utils {
namespace {

void appendf(std::string& out, const char* fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }

    if (static_cast<size_t>(n) < sizeof(buf)) {
        out.append(buf, static_cast<size_t>(n));
        return;
    }

    // Rare: message didn't fit; allocate exact size.
    std::string tmp;
    tmp.resize(static_cast<size_t>(n) + 1);
    va_start(ap, fmt);
    std::vsnprintf(tmp.data(), tmp.size(), fmt, ap);
    va_end(ap);
    out.append(tmp.c_str(), static_cast<size_t>(n));
}

uint64_t readLe(const uint8_t* p, uint8_t size)
{
    uint64_t v = 0;
    for (uint8_t i = 0; i < size && i < 8; ++i) {
        v |= (static_cast<uint64_t>(p[i]) << (8u * i));
    }
    return v;
}

int64_t signExtend(uint64_t v, uint8_t size)
{
    if (size == 0 || size >= 8) {
        return static_cast<int64_t>(v);
    }
    const uint64_t mask = 1ull << (static_cast<uint64_t>(size) * 8ull - 1ull);
    const uint64_t full = (1ull << (static_cast<uint64_t>(size) * 8ull)) - 1ull;
    const uint64_t clipped = v & full;
    if (clipped & mask) {
        return static_cast<int64_t>(clipped | ~full);
    }
    return static_cast<int64_t>(clipped);
}

void appendHexdump(std::string& out, const uint8_t* buffer, size_t buffer_size)
{
    if (!buffer || buffer_size == 0) {
        out += "    <empty>\n";
        return;
    }

    for (size_t i = 0; i < buffer_size; i += 16) {
        appendf(out, "    %04" PRIX64 ":", static_cast<uint64_t>(i));
        const size_t line_end = (i + 16 < buffer_size) ? (i + 16) : buffer_size;
        for (size_t j = i; j < line_end; ++j) {
            appendf(out, " %02X", buffer[j]);
        }
        out += "\n";
    }
}

} // namespace

std::string pdoToString(bool is_tx,
                        uint16_t pdo_index,
                        const uint8_t* buffer,
                        size_t buffer_size,
                        const PDOFieldDescriptor* fields,
                        size_t field_count)
{
    std::string out;
    out.reserve(512);

    appendf(out, "  %sPDO 0x%04X (%zu bytes):\n", is_tx ? "Tx" : "Rx", pdo_index, buffer_size);

    if (!fields || field_count == 0) {
        appendHexdump(out, buffer, buffer_size);
        return out;
    }

    for (size_t i = 0; i < field_count; ++i) {
        const auto& f = fields[i];
        const char* desc = f.description ? f.description : "<unnamed>";

        if (!buffer || buffer_size == 0) {
            appendf(out, "    %s (0x%04X:%u, off=%u, sz=%u): <no buffer>\n",
                    desc, f.index, static_cast<unsigned>(f.subindex),
                    static_cast<unsigned>(f.offset), static_cast<unsigned>(f.size));
            continue;
        }

        const size_t end = static_cast<size_t>(f.offset) + static_cast<size_t>(f.size);
        if (end > buffer_size) {
            appendf(out, "    %s (0x%04X:%u, off=%u, sz=%u): <out of range>\n",
                    desc, f.index, static_cast<unsigned>(f.subindex),
                    static_cast<unsigned>(f.offset), static_cast<unsigned>(f.size));
            continue;
        }

        const uint64_t raw = readLe(buffer + f.offset, f.size);
        const int width = static_cast<int>(f.size) * 2;

        if (f.size == 1 || f.size == 2 || f.size == 4 || f.size == 8) {
            const int64_t sval = signExtend(raw, f.size);
            appendf(out, "    %s (0x%04X:%u, off=%u, sz=%u): 0x%0*" PRIX64 " (%" PRId64 ")\n",
                    desc, f.index, static_cast<unsigned>(f.subindex),
                    static_cast<unsigned>(f.offset), static_cast<unsigned>(f.size),
                    width, raw, sval);
        } else {
            appendf(out, "    %s (0x%04X:%u, off=%u, sz=%u): 0x%0*" PRIX64 "\n",
                    desc, f.index, static_cast<unsigned>(f.subindex),
                    static_cast<unsigned>(f.offset), static_cast<unsigned>(f.size),
                    width, raw);
        }
    }

    return out;
}

// ---------------------------------------------------------------------------
// Canonical mapping helpers
// ---------------------------------------------------------------------------

namespace {

PDO::PDODirection directionForMappingIndex(uint16_t pdo_index) {
    return (pdo_index >= 0x1600 && pdo_index <= 0x17FF)
               ? PDO::PDODirection::RxPDO
               : PDO::PDODirection::TxPDO;
}

} // namespace

bool readPDOMapping(CoE::CoEManager& coe,
                    uint16_t pdo_index,
                    PDO::CustomMapping& out_mapping,
                    uint32_t timeout_ms)
{
    out_mapping = PDO::CustomMapping(pdo_index, directionForMappingIndex(pdo_index));

    auto count_res = coe.readU8(pdo_index, 0, {.timeout_ms = timeout_ms});
    if (!count_res.has_value()) {
        return false;
    }
    const uint8_t count = count_res.value();

    for (uint32_t si = 1; si <= count; ++si) {
        auto entry_res = coe.readU32(pdo_index, static_cast<uint8_t>(si),
                                     {.timeout_ms = timeout_ms});
        if (!entry_res.has_value()) {
            break;
        }
        out_mapping.add(PDO::MappingEntry::fromWireValue(entry_res.value()));
    }

    return true;
}

bool writePDOMapping(CoE::CoEManager& coe,
                     const PDO::CustomMapping& mapping,
                     uint32_t timeout_ms)
{
    // Validate before touching the device.  An empty mapping is valid here:
    // it is the legitimate unmapped state and is written as count=0 below.
    if (!mapping.empty() && !mapping.validateForWrite()) {
        return false;
    }

    const uint16_t pdo_index = mapping.pdoIndex();
    if (!coe.writeU8(pdo_index, 0, 0, {.timeout_ms = timeout_ms}).has_value()) {
        return false;
    }
    if (mapping.empty()) {
        return true;
    }
    const auto& entries = mapping.entries();
    for (size_t i = 0; i < entries.size(); ++i) {
        if (!coe.writeU32(pdo_index, static_cast<uint8_t>(i + 1),
                          entries[i].wireValue(), {.timeout_ms = timeout_ms}).has_value()) {
            return false;
        }
    }
    return coe.writeU8(pdo_index, 0, static_cast<uint8_t>(entries.size()),
                       {.timeout_ms = timeout_ms}).has_value();
}

std::string pdoMappingToString(const PDO::CustomMapping& mapping)
{
    std::string out;
    out.reserve(256);

    const bool is_tx = mapping.direction() == PDO::PDODirection::TxPDO;
    appendf(out, "  %sPDO 0x%04X Mapping Entries:\n",
            is_tx ? "Tx" : "Rx", mapping.pdoIndex());

    const auto layout = mapping.layout();
    for (size_t i = 0; i < layout.size(); ++i) {
        const auto& field = layout[i];
        const auto& entry = field.entry;
        const char* name = entry.name();
        appendf(out,
                "    0x%04X:%02zu → obj 0x%04X:%02u, %u bits (bit offset %u)%s%s\n",
                mapping.pdoIndex(), static_cast<unsigned>(i + 1),
                entry.index, static_cast<unsigned>(entry.subindex),
                static_cast<unsigned>(entry.bit_length),
                static_cast<unsigned>(field.bit_offset),
                name ? " — " : "", name ? name : "");
    }
    appendf(out, "  Total mapped: %u bits (%u bytes)\n",
            static_cast<unsigned>(mapping.totalBits()),
            static_cast<unsigned>(mapping.byteLength()));
    return out;
}

void printPDOMapping(CoE::CoEManager& coe,
                     uint16_t pdo_index,
                     const char* tag,
                     uint32_t timeout_ms)
{
    PDO::CustomMapping mapping;
    if (readPDOMapping(coe, pdo_index, mapping, timeout_ms)) {
        TETHER_LOGI(tag, "{}", pdoMappingToString(mapping).c_str());
    } else {
        TETHER_LOGW(tag, "PDO 0x{:04X} mapping read FAILED", pdo_index);
    }
}

} // namespace Utils
} // namespace EtherCAT
