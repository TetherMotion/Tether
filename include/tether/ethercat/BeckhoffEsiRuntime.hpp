// SPDX-License-Identifier: MIT
#pragma once

/**
 * @file BeckhoffEsiRuntime.hpp
 * @brief Runtime helpers for the generated Beckhoff ESI catalog.
 *
 * Builds deterministic SII EEPROM images and physical process-data
 * placements from a DeviceDef.  The generated catalog intentionally
 * carries ESI facts only; the ESC RAM placement is assigned here using
 * Beckhoff's conventional layout (mailboxes from 0x1000, process data
 * after them, or process data from 0x1000 on mailbox-less terminals).
 */

#include "tether/ethercat/BeckhoffEsiCatalog.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace EtherCAT::Beckhoff::Esi {

struct RuntimeSm {
    uint8_t channel = 0;
    uint8_t type = 0;
    uint8_t ctrl = 0;
    uint8_t enable = 0;
    uint16_t phys = 0;
    uint16_t length = 0;
};

inline std::vector<RuntimeSm> runtimeSms(const DeviceDef& d) {
    std::vector<RuntimeSm> out;
    uint16_t next = 0x1000;
    for (uint8_t ch = 0; ch < d.sm_count && ch < 8; ++ch) {
        const SmDef& src = d.sm[ch];
        RuntimeSm sm;
        sm.channel = ch;
        sm.type = src.type;
        sm.ctrl = src.ctrl;
        sm.enable = src.enable;
        sm.length = src.length;
        if (src.length) {
            /* Keep the conventional 0x80-byte slot alignment for mailboxed
               terminals.  Mailbox-less compact terminals pack process-data
               regions densely from 0x1000. */
            if (d.mailbox && ch >= 2 && next < 0x1100) next = 0x1100;
            sm.phys = next;
            next = static_cast<uint16_t>(next + src.length);
            if (d.mailbox) next = static_cast<uint16_t>((next + 0x7f) & ~0x7f);
        }
        out.push_back(sm);
    }
    return out;
}

inline void put16(std::vector<uint8_t>& v, size_t byte, uint16_t x) {
    if (byte + 1 >= v.size()) return;
    v[byte] = static_cast<uint8_t>(x & 0xff);
    v[byte + 1] = static_cast<uint8_t>(x >> 8);
}

inline void put32(std::vector<uint8_t>& v, size_t byte, uint32_t x) {
    put16(v, byte, static_cast<uint16_t>(x & 0xffff));
    put16(v, byte + 2, static_cast<uint16_t>(x >> 16));
}

inline uint8_t siiCrc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0xff;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                               : static_cast<uint8_t>(crc << 1);
    }
    return crc;
}

inline void appendCategory(std::vector<uint8_t>& img, size_t& bytePos,
                           uint16_t type, const std::vector<uint8_t>& payload) {
    const size_t need = bytePos + 4 + payload.size() + (payload.size() & 1) + 4;
    if (img.size() < need) img.resize(need, 0xff);
    put16(img, bytePos, type);
    put16(img, bytePos + 2, static_cast<uint16_t>((payload.size() + 1) / 2));
    bytePos += 4;
    std::copy(payload.begin(), payload.end(), img.begin() + bytePos);
    bytePos += payload.size();
    if (payload.size() & 1) img[bytePos++] = 0;
}

inline void appendU16(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back(static_cast<uint8_t>(x & 0xff));
    v.push_back(static_cast<uint8_t>(x >> 8));
}

inline std::vector<uint8_t> buildPdoCategory(const DeviceDef& d, bool tx) {
    std::vector<uint8_t> payload;
    bool open = false;
    uint16_t openPdo = 0;
    uint8_t openSm = 0;
    uint8_t count = 0;
    size_t countPos = 0;

    auto closePdo = [&]() {
        if (open) payload[countPos] = count;
        open = false;
    };

    for (uint16_t i = 0; i < d.entry_count; ++i) {
        const EntryDef& e = kEntries[d.first_entry + i];
        if ((e.tx != 0) != tx) continue;   // e.tx is 1 for TxPDO
        if (!open || openPdo != e.pdo || openSm != e.sm) {
            closePdo();
            appendU16(payload, e.pdo);
            countPos = payload.size();
            payload.push_back(0);       // entry count, patched on close
            payload.push_back(e.sm);
            payload.push_back(0);       // dc_sync
            payload.push_back(0);       // name_idx
            appendU16(payload, 0);      // flags
            open = true;
            openPdo = e.pdo;
            openSm = e.sm;
            count = 0;
        }
        appendU16(payload, e.index);
        payload.push_back(e.subindex);
        payload.push_back(0);           // entry name_idx
        payload.push_back(e.data_type);
        payload.push_back(e.bit_length);
        appendU16(payload, 0);          // flags
        ++count;
    }
    closePdo();
    return payload;
}

/** Build a parser-complete SII image for one catalog device. */
inline std::vector<uint8_t> buildSiiImage(const DeviceDef& d,
                                          uint32_t vendor,
                                          uint32_t serial,
                                          const char* deviceName = nullptr) {
    /* 16 KiBit is enough for the generated fixed layouts and gives the
       demand parser a realistic size boundary. */
    std::vector<uint8_t> img(4096, 0xff);

    /* Configuration area, words 0..7.  PDI control/config values are not
       semantically used by the emulated ESC, but the checksum is real. */
    put16(img, 0, 0x0000);  // PDI control
    put16(img, 2, 0x0000);  // PDI config
    put16(img, 4, 0x0000);  // sync impulse length
    put16(img, 6, 0x0000);  // PDI config 2
    put16(img, 8, 0x0000);  // station alias
    put16(img, 10, 0x0000);
    put16(img, 12, 0x0000);
    img[14] = siiCrc8(img.data(), 14);
    img[15] = 0;

    put32(img, 16, vendor);
    put32(img, 20, d.product_code);
    put32(img, 24, d.revision);
    put32(img, 28, serial);

    const auto sms = runtimeSms(d);
    const RuntimeSm* m0 = nullptr;
    const RuntimeSm* m1 = nullptr;
    for (const auto& sm : sms) {
        if (sm.type == 1) m0 = &sm;
        if (sm.type == 2) m1 = &sm;
    }
    if (d.mailbox && m0 && m1) {
        put16(img, 0x28, m0->phys);  put16(img, 0x2a, m0->length);
        put16(img, 0x2c, m1->phys);  put16(img, 0x2e, m1->length);
        put16(img, 0x30, m0->phys);  put16(img, 0x32, m0->length);
        put16(img, 0x34, m1->phys);  put16(img, 0x36, m1->length);
        put16(img, 0x38, 0x0004);    // CoE
    } else {
        /* A mailbox-less terminal must advertise zeroed mailbox words;
           leaving erased-EEPROM 0xFFFF values looks like a bogus but
           present mailbox to the discovery parser. */
        for (size_t a = 0x28; a <= 0x39; ++a) img[a] = 0;
    }
    put16(img, 0x5c, 16);           // EEPROM size, KiBit
    put16(img, 0x5e, 1);            // SII version

    size_t pos = 0x80;              // category area starts at word 0x40

    /* Strings: index 1 is the device name/part.  Entry names are not
       referenced (name_idx 0), but keeping the device string makes the
       discovery name match the ESI identity. */
    std::vector<uint8_t> strings;
    const std::string nm = deviceName && *deviceName ? deviceName : d.part;
    strings.push_back(1);
    strings.push_back(static_cast<uint8_t>(std::min<size_t>(nm.size(), 255)));
    strings.insert(strings.end(), nm.begin(), nm.begin() + strings.back());
    appendCategory(img, pos, 10, strings);

    std::vector<uint8_t> general(16, 0);
    general[3] = 1;                 // name_idx -> strings[1]
    general[5] = d.mailbox ? 0x01 : 0x00;  // CoE details: enable SDO
    appendCategory(img, pos, 30, general);

    std::vector<uint8_t> fmmu;
    bool hasOut = false, hasIn = false;
    for (const auto& sm : sms) {
        hasOut = hasOut || (sm.type == 3 && sm.length);
        hasIn  = hasIn  || (sm.type == 4 && sm.length);
    }
    if (hasOut) fmmu.push_back(1);
    if (hasIn)  fmmu.push_back(2);
    appendCategory(img, pos, 40, fmmu);

    std::vector<uint8_t> smcat;
    for (const auto& sm : sms) {
        appendU16(smcat, sm.phys);
        appendU16(smcat, sm.length);
        smcat.push_back(sm.ctrl);
        smcat.push_back(0);          // status
        smcat.push_back(sm.enable);
        smcat.push_back(sm.type);
    }
    appendCategory(img, pos, 41, smcat);

    if (const auto tx = buildPdoCategory(d, true); !tx.empty())
        appendCategory(img, pos, 50, tx);
    if (const auto rx = buildPdoCategory(d, false); !rx.empty())
        appendCategory(img, pos, 51, rx);

    put16(img, pos, 0xffff);
    put16(img, pos + 2, 0);
    return img;
}

} // namespace EtherCAT::Beckhoff::Esi
