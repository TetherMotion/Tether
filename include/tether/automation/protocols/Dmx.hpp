/**DMX512 frame helpers. SPDX-License-Identifier: Apache-2.0 OR MPL-2.0*/
#pragma once
#include <array>
#include <cstdint>
#include <span>

namespace tether::automation::dmx {
inline constexpr size_t kChannels = 512;
struct Frame {
    uint8_t start_code = 0;
    std::array<uint8_t, kChannels> channels{};
};
inline std::array<uint8_t, 1 + kChannels> encodeFrame(const Frame& frame) {
    std::array<uint8_t, 1 + kChannels> out{};
    out[0] = frame.start_code;
    for (size_t i = 0; i < kChannels; ++i) out[i + 1] = frame.channels[i];
    return out;
}
inline void writeChannels(Frame& frame, size_t start_channel,
                          std::span<const uint8_t> values) {
    for (size_t i = 0; i < values.size() && start_channel + i < kChannels; ++i)
        frame.channels[start_channel + i] = values[i];
}
} // namespace tether::automation::dmx
