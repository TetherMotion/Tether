/**
 * @file MotionIRCodec.cpp
 * @brief Binary and JSON-debug TMIR codecs.
 */

#include "tether/export/MotionIRCodec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iomanip>
#include <sstream>

namespace GCodeExport {

// ============================================================================
// Binary encoding
// ============================================================================

namespace {

void putU32(std::vector<std::uint8_t>& out, std::uint32_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xff));
    out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xff));
    out.push_back(static_cast<std::uint8_t>((v >> 16) & 0xff));
    out.push_back(static_cast<std::uint8_t>((v >> 24) & 0xff));
}

void putF64(std::vector<std::uint8_t>& out, double v) {
    static_assert(sizeof(double) == 8);
    std::uint8_t bytes[8];
    std::memcpy(bytes, &v, 8);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    for (std::uint8_t b : bytes) out.push_back(b);
#else
    for (int i = 7; i >= 0; --i) out.push_back(bytes[i]);
#endif
}

void putF32(std::vector<std::uint8_t>& out, float v) {
    static_assert(sizeof(float) == 4);
    std::uint8_t bytes[4];
    std::memcpy(bytes, &v, 4);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    for (std::uint8_t b : bytes) out.push_back(b);
#else
    for (int i = 3; i >= 0; --i) out.push_back(bytes[i]);
#endif
}

class Reader {
public:
    explicit Reader(std::span<const std::uint8_t> data) : data_(data) {}

    bool u32(std::uint32_t& v) {
        if (pos_ + 4 > data_.size()) return false;
        v = static_cast<std::uint32_t>(data_[pos_])
          | (static_cast<std::uint32_t>(data_[pos_ + 1]) << 8)
          | (static_cast<std::uint32_t>(data_[pos_ + 2]) << 16)
          | (static_cast<std::uint32_t>(data_[pos_ + 3]) << 24);
        pos_ += 4;
        return true;
    }

    bool u8(std::uint8_t& v) {
        if (pos_ + 1 > data_.size()) return false;
        v = data_[pos_++];
        return true;
    }

    bool f64(double& v) {
        if (pos_ + 8 > data_.size()) return false;
        std::uint8_t bytes[8];
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        for (int i = 0; i < 8; ++i) bytes[i] = data_[pos_ + i];
#else
        for (int i = 0; i < 8; ++i) bytes[i] = data_[pos_ + 7 - i];
#endif
        std::memcpy(&v, bytes, 8);
        pos_ += 8;
        return true;
    }

    bool f32(float& v) {
        if (pos_ + 4 > data_.size()) return false;
        std::uint8_t bytes[4];
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        for (int i = 0; i < 4; ++i) bytes[i] = data_[pos_ + i];
#else
        for (int i = 0; i < 4; ++i) bytes[i] = data_[pos_ + 3 - i];
#endif
        std::memcpy(&v, bytes, 4);
        pos_ += 4;
        return true;
    }

    bool bytes(std::uint8_t* dst, std::size_t n) {
        if (pos_ + n > data_.size()) return false;
        std::memcpy(dst, data_.data() + pos_, n);
        pos_ += n;
        return true;
    }

    std::size_t remaining() const { return data_.size() - pos_; }

private:
    std::span<const std::uint8_t> data_;
    std::size_t pos_ = 0;
};

} // namespace

std::vector<std::uint8_t> irEncodeBinary(const IrDocument& doc) {
    std::vector<std::uint8_t> out;
    out.insert(out.end(), std::begin(kIrMagic), std::end(kIrMagic));
    std::uint32_t flags = 0;
    if (doc.extrusionCompensated)
        flags |= kIrFlagExtrusionCompensated;
    const bool hasCert = doc.certification.size() == doc.channels.size()
                      && !doc.channels.empty();
    if (hasCert)
        flags |= kIrFlagHasCertification;
    putU32(out, kIrVersion);
    putU32(out, flags);
    putU32(out, static_cast<std::uint32_t>(doc.channels.size()));
    putU32(out, static_cast<std::uint32_t>(doc.blocks.size()));

    for (const auto& ch : doc.channels) {
        char name[8] = {};
        std::strncpy(name, ch.name.c_str(), 7);
        for (char c : name) out.push_back(static_cast<std::uint8_t>(c));
        out.push_back(static_cast<std::uint8_t>(ch.kind));
        for (int i = 0; i < 7; ++i) out.push_back(0);
    }

    if (hasCert) {
        for (const auto& cert : doc.certification) {
            putF64(out, cert.maxPositionDeviation);
            putF64(out, cert.maxVelocityDeviation);
            putU32(out, cert.knotCount);
            putU32(out, cert.hitMinStep ? 1u : 0u);
        }
    }

    for (const auto& block : doc.blocks) {
        putU32(out, block.id);
        putU32(out, doc.blockChannelMask(block));
        putF64(out, block.duration);
        for (const auto& stream : block.streams) {
            putU32(out, static_cast<std::uint32_t>(stream.knots.size()));
            // Feedback delta encoding: every delta is taken against the
            // *quantized* running position, so the reconstruction error
            // stays bounded by one step's f32 quantization instead of
            // accumulating as a random walk over the stream.
            const double startPos = stream.knots.empty() ? 0.0
                                                         : stream.knots.front().pos;
            putF64(out, startPos);
            double recon = startPos;
            bool first = true;
            for (const auto& knot : stream.knots) {
                const float dt = static_cast<float>(knot.dt);
                float dpos = 0.0f;
                if (!first) {
                    dpos = static_cast<float>(knot.pos - recon);
                    recon += static_cast<double>(dpos);
                }
                const float vel = static_cast<float>(knot.vel);
                putF32(out, dt);
                putF32(out, dpos);
                putF32(out, vel);
                first = false;
            }
        }
    }
    return out;
}

IrDecodeResult irDecodeBinary(std::span<const std::uint8_t> data) {
    IrDecodeResult result;
    auto fail = [&result](const std::string& msg) {
        result.ok = false;
        result.error = msg;
        return result;
    };

    Reader r(data);
    char magic[4] = {};
    if (!r.bytes(reinterpret_cast<std::uint8_t*>(magic), 4)
        || std::memcmp(magic, kIrMagic, 4) != 0)
        return fail("bad magic");

    std::uint32_t version = 0, flags = 0, channelCount = 0, blockCount = 0;
    if (!r.u32(version) || !r.u32(flags) || !r.u32(channelCount) || !r.u32(blockCount))
        return fail("truncated header");
    if (version != kIrVersion && version != kIrVersionLegacyF64)
        return fail("unsupported version " + std::to_string(version));
    if (channelCount == 0 || channelCount > kIrMaxChannels)
        return fail("invalid channel count");

    IrDocument doc;
    doc.extrusionCompensated = (flags & kIrFlagExtrusionCompensated) != 0;
    const bool hasCert = (flags & kIrFlagHasCertification) != 0;

    for (std::uint32_t c = 0; c < channelCount; ++c) {
        char name[8] = {};
        std::uint8_t kind = 0;
        if (!r.bytes(reinterpret_cast<std::uint8_t*>(name), 8))
            return fail("truncated channel table");
        if (!r.u8(kind))
            return fail("truncated channel table");
        std::uint8_t ignored = 0;
        for (int i = 0; i < 7; ++i)
            if (!r.u8(ignored))
                return fail("truncated channel table");
        IrChannelInfo info;
        info.name = std::string(name, strnlen(name, 8));
        info.kind = static_cast<IrChannelKind>(kind);
        doc.channels.push_back(info);
    }

    if (hasCert) {
        doc.certification.resize(channelCount);
        for (auto& cert : doc.certification) {
            std::uint32_t hitMin = 0;
            if (!r.f64(cert.maxPositionDeviation)
                || !r.f64(cert.maxVelocityDeviation)
                || !r.u32(cert.knotCount) || !r.u32(hitMin))
                return fail("truncated certification");
            cert.hitMinStep = hitMin != 0;
        }
    }

    for (std::uint32_t b = 0; b < blockCount; ++b) {
        IrBlock block;
        std::uint32_t mask = 0;
        if (!r.u32(block.id) || !r.u32(mask) || !r.f64(block.duration))
            return fail("truncated block header");
        if (!(block.duration >= 0.0) || !std::isfinite(block.duration))
            return fail("invalid block duration");
        std::uint32_t seen = 0;
        for (std::uint32_t bit = 0; bit < 32; ++bit) {
            if (!(mask & (1u << bit)))
                continue;
            if (bit >= channelCount)
                return fail("channel mask exceeds channel count");
            if (seen & (1u << bit))
                return fail("duplicate channel stream in block");
            seen |= (1u << bit);
            IrChannelStream stream;
            stream.channelIndex = bit;
            std::uint32_t knotCount = 0;
            if (!r.u32(knotCount))
                return fail("truncated stream");
            if (knotCount < 2)
                return fail("stream with fewer than 2 knots");
            stream.knots.resize(knotCount);
            if (version == kIrVersionLegacyF64) {
                for (auto& knot : stream.knots) {
                    if (!r.f64(knot.dt) || !r.f64(knot.pos) || !r.f64(knot.vel))
                        return fail("truncated knots");
                }
            } else {
                double pos = 0.0;
                if (!r.f64(pos))
                    return fail("truncated stream start position");
                bool first = true;
                for (auto& knot : stream.knots) {
                    float dt = 0.0f, dpos = 0.0f, vel = 0.0f;
                    if (!r.f32(dt) || !r.f32(dpos) || !r.f32(vel))
                        return fail("truncated knots");
                    knot.dt = static_cast<double>(dt);
                    knot.vel = static_cast<double>(vel);
                    if (first) {
                        knot.pos = pos;
                        first = false;
                    } else {
                        pos += static_cast<double>(dpos);
                        knot.pos = pos;
                    }
                }
            }
            for (const auto& knot : stream.knots) {
                if (!std::isfinite(knot.dt) || !std::isfinite(knot.pos)
                    || !std::isfinite(knot.vel))
                    return fail("non-finite knot value");
            }
            if (stream.knots.front().dt != 0.0)
                return fail("first knot dt nonzero");
            // f32 dt quantization noise accumulates over long streams;
            // the tolerance scales with duration accordingly. Systematic
            // rounding is bounded by duration times the f32 epsilon.
            const double spanTol = version == kIrVersionLegacyF64
                ? 1e-9 : 1e-9 + block.duration * 1e-7;
            double acc = 0.0;
            for (const auto& knot : stream.knots) {
                acc += knot.dt;
                if (acc > block.duration + spanTol)
                    return fail("knot times exceed block duration");
            }
            if (std::fabs(acc - block.duration) >
                std::max(1e-6, spanTol))
                return fail("knot times do not span block duration");
            block.streams.push_back(std::move(stream));
        }
        doc.blocks.push_back(std::move(block));
    }

    if (r.remaining() != 0)
        return fail("trailing garbage after document");

    result.ok = true;
    result.document = std::move(doc);
    return result;
}

// ============================================================================
// JSON debug encoding
// ============================================================================

namespace {

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 2);
    for (char c : s) {
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (static_cast<unsigned char>(c) < 0x20) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                out += buf;
            } else {
                out += c;
            }
        }
    }
    return out;
}

const char* kindName(IrChannelKind kind) {
    switch (kind) {
    case IrChannelKind::Cartesian: return "cartesian";
    case IrChannelKind::Extruder: return "extruder";
    case IrChannelKind::Aux: return "aux";
    }
    return "cartesian";
}

IrChannelKind kindFromName(const std::string& s, bool& ok) {
    if (s == "cartesian") return IrChannelKind::Cartesian;
    if (s == "extruder") return IrChannelKind::Extruder;
    if (s == "aux") return IrChannelKind::Aux;
    ok = false;
    return IrChannelKind::Cartesian;
}

void writeF64(std::ostream& out, double v, int precision) {
    if (!std::isfinite(v)) {
        out << "null";
        return;
    }
    std::ostringstream ss;
    ss << std::setprecision(precision) << v;
    std::string s = ss.str();
    // Ensure the value re-parses as a double, not an int.
    if (s.find('.') == std::string::npos && s.find('e') == std::string::npos
        && s.find("inf") == std::string::npos && s.find("nan") == std::string::npos)
        s += ".0";
    out << s;
}

} // namespace

void irWriteJson(const IrDocument& doc, std::ostream& out, int precision) {
    out << "{\n  \"format\": \"TMIR-JSON\",\n  \"version\": " << kIrVersion << ",\n";
    out << "  \"extrusion_compensated\": "
        << (doc.extrusionCompensated ? "true" : "false") << ",\n";

    out << "  \"channels\": [\n";
    for (std::size_t i = 0; i < doc.channels.size(); ++i) {
        const auto& ch = doc.channels[i];
        out << "    {\"name\": \"" << jsonEscape(ch.name) << "\", \"kind\": \""
            << kindName(ch.kind) << "\"}";
        out << (i + 1 < doc.channels.size() ? ",\n" : "\n");
    }
    out << "  ],\n";

    if (!doc.certification.empty()) {
        out << "  \"certification\": [\n";
        for (std::size_t i = 0; i < doc.certification.size(); ++i) {
            const auto& cert = doc.certification[i];
            out << "    {\"max_position_deviation\": ";
            writeF64(out, cert.maxPositionDeviation, precision);
            out << ", \"max_velocity_deviation\": ";
            writeF64(out, cert.maxVelocityDeviation, precision);
            out << ", \"knot_count\": " << cert.knotCount
                << ", \"hit_min_step\": " << (cert.hitMinStep ? "true" : "false") << "}";
            out << (i + 1 < doc.certification.size() ? ",\n" : "\n");
        }
        out << "  ],\n";
    }

    out << "  \"blocks\": [\n";
    for (std::size_t b = 0; b < doc.blocks.size(); ++b) {
        const auto& block = doc.blocks[b];
        out << "    {\"id\": " << block.id << ", \"duration\": ";
        writeF64(out, block.duration, precision);
        out << ", \"streams\": [";
        for (std::size_t s = 0; s < block.streams.size(); ++s) {
            const auto& stream = block.streams[s];
            out << (s == 0 ? "" : " ");
            out << "{\"channel\": " << stream.channelIndex << ", \"knots\": [";
            for (std::size_t k = 0; k < stream.knots.size(); ++k) {
                const auto& knot = stream.knots[k];
                out << (k == 0 ? "" : " ");
                out << "[";
                writeF64(out, knot.dt, precision);
                out << ", ";
                writeF64(out, knot.pos, precision);
                out << ", ";
                writeF64(out, knot.vel, precision);
                out << "]";
                if (k + 1 < stream.knots.size()) out << ",";
            }
            out << "]}";
            if (s + 1 < block.streams.size()) out << ",";
        }
        out << "]}";
        out << (b + 1 < doc.blocks.size() ? ",\n" : "\n");
    }
    out << "  ]\n}\n";
}

// ============================================================================
// JSON parsing (strict minimal parser for the format written above)
// ============================================================================

namespace {

class JsonParser {
public:
    explicit JsonParser(const std::string& text) : text_(text) {}

    bool parse(IrDocument& doc, std::string& error) {
        try {
            skipWs();
            expect('{');
            bool sawChannels = false, sawBlocks = false;
            for (;;) {
                skipWs();
                std::string key = parseString();
                skipWs();
                expect(':');
                skipWs();
                if (key == "format") {
                    std::string f = parseString();
                    if (f != "TMIR-JSON") {
                        error = "bad format tag";
                        return false;
                    }
                } else if (key == "version") {
                    double v = parseNumber();
                    if (static_cast<std::uint32_t>(v) != kIrVersion) {
                        error = "unsupported version";
                        return false;
                    }
                } else if (key == "extrusion_compensated") {
                    doc.extrusionCompensated = parseBool();
                } else if (key == "channels") {
                    parseChannels(doc);
                    sawChannels = true;
                } else if (key == "certification") {
                    parseCertification(doc);
                } else if (key == "blocks") {
                    parseBlocks(doc);
                    sawBlocks = true;
                } else {
                    error = "unknown key: " + key;
                    return false;
                }
                skipWs();
                if (peek() == ',') {
                    ++pos_;
                    skipWs();
                    continue;
                }
                expect('}');
                break;
            }
            skipWs();
            if (pos_ != text_.size()) {
                error = "trailing garbage";
                return false;
            }
            if (!sawChannels || !sawBlocks) {
                error = "missing channels or blocks";
                return false;
            }
            return true;
        } catch (const ParseError& e) {
            error = e.what();
            return false;
        }
    }

private:
    struct ParseError : std::exception {
        explicit ParseError(std::string msg) : msg_(std::move(msg)) {}
        const char* what() const noexcept override { return msg_.c_str(); }
        std::string msg_;
    };

    char peek() {
        if (pos_ >= text_.size()) throw ParseError("unexpected end");
        return text_[pos_];
    }

    void skipWs() {
        while (pos_ < text_.size()
               && (text_[pos_] == ' ' || text_[pos_] == '\n'
                   || text_[pos_] == '\t' || text_[pos_] == '\r'))
            ++pos_;
    }

    void expect(char c) {
        skipWs();
        if (peek() != c)
            throw ParseError(std::string("expected '") + c + "'");
        ++pos_;
    }

    std::string parseString() {
        skipWs();
        expect('"');
        std::string out;
        while (pos_ < text_.size() && text_[pos_] != '"') {
            if (text_[pos_] == '\\') {
                ++pos_;
                if (pos_ >= text_.size()) break;
                char esc = text_[pos_];
                switch (esc) {
                case 'n': out += '\n'; break;
                case 'r': out += '\r'; break;
                case 't': out += '\t'; break;
                case 'u':
                    // Only ascii-range escapes are emitted by the writer.
                    if (pos_ + 4 >= text_.size())
                        throw ParseError("bad unicode escape");
                    out += static_cast<char>(std::stoi(text_.substr(pos_ + 1, 4), nullptr, 16));
                    pos_ += 4;
                    break;
                default: out += esc;
                }
                ++pos_;
            } else {
                out += text_[pos_++];
            }
        }
        expect('"');
        return out;
    }

    double parseNumber() {
        skipWs();
        const char* start = text_.c_str() + pos_;
        char* end = nullptr;
        double v = std::strtod(start, &end);
        if (end == start)
            throw ParseError("expected number");
        pos_ += static_cast<std::size_t>(end - start);
        return v;
    }

    bool parseBool() {
        skipWs();
        if (text_.compare(pos_, 4, "true") == 0) {
            pos_ += 4;
            return true;
        }
        if (text_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            return false;
        }
        throw ParseError("expected bool");
    }

    void parseChannels(IrDocument& doc) {
        expect('[');
        skipWs();
        if (peek() == ']') { ++pos_; return; }
        for (;;) {
            expect('{');
            IrChannelInfo info;
            bool haveName = false, haveKind = false;
            for (;;) {
                skipWs();
                std::string key = parseString();
                skipWs();
                expect(':');
                if (key == "name") {
                    info.name = parseString();
                    haveName = true;
                } else if (key == "kind") {
                    bool ok = true;
                    info.kind = kindFromName(parseString(), ok);
                    if (!ok)
                        throw ParseError("unknown channel kind");
                    haveKind = true;
                } else {
                    throw ParseError("unknown channel key: " + key);
                }
                skipWs();
                if (peek() == ',') { ++pos_; continue; }
                expect('}');
                break;
            }
            if (!haveName || !haveKind)
                throw ParseError("incomplete channel record");
            doc.channels.push_back(info);
            skipWs();
            if (peek() == ',') { ++pos_; continue; }
            expect(']');
            break;
        }
    }

    void parseCertification(IrDocument& doc) {
        expect('[');
        skipWs();
        if (peek() == ']') { ++pos_; return; }
        for (;;) {
            expect('{');
            IrChannelCertification cert;
            for (;;) {
                skipWs();
                std::string key = parseString();
                skipWs();
                expect(':');
                if (key == "max_position_deviation")
                    cert.maxPositionDeviation = parseNumber();
                else if (key == "max_velocity_deviation")
                    cert.maxVelocityDeviation = parseNumber();
                else if (key == "knot_count")
                    cert.knotCount = static_cast<std::uint32_t>(parseNumber());
                else if (key == "hit_min_step")
                    cert.hitMinStep = parseBool();
                else
                    throw ParseError("unknown certification key: " + key);
                skipWs();
                if (peek() == ',') { ++pos_; continue; }
                expect('}');
                break;
            }
            doc.certification.push_back(cert);
            skipWs();
            if (peek() == ',') { ++pos_; continue; }
            expect(']');
            break;
        }
    }

    void parseBlocks(IrDocument& doc) {
        expect('[');
        skipWs();
        if (peek() == ']') { ++pos_; return; }
        for (;;) {
            expect('{');
            IrBlock block;
            bool haveDuration = false;
            for (;;) {
                skipWs();
                std::string key = parseString();
                skipWs();
                expect(':');
                if (key == "id") {
                    block.id = static_cast<std::uint32_t>(parseNumber());
                } else if (key == "duration") {
                    block.duration = parseNumber();
                    haveDuration = true;
                } else if (key == "streams") {
                    parseStreams(block);
                } else {
                    throw ParseError("unknown block key: " + key);
                }
                skipWs();
                if (peek() == ',') { ++pos_; continue; }
                expect('}');
                break;
            }
            if (!haveDuration)
                throw ParseError("block missing duration");
            doc.blocks.push_back(std::move(block));
            skipWs();
            if (peek() == ',') { ++pos_; continue; }
            expect(']');
            break;
        }
    }

    void parseStreams(IrBlock& block) {
        expect('[');
        skipWs();
        if (peek() == ']') { ++pos_; return; }
        for (;;) {
            expect('{');
            IrChannelStream stream;
            bool haveChannel = false;
            for (;;) {
                skipWs();
                std::string key = parseString();
                skipWs();
                expect(':');
                if (key == "channel") {
                    stream.channelIndex =
                        static_cast<std::uint32_t>(parseNumber());
                    haveChannel = true;
                } else if (key == "knots") {
                    parseKnots(stream);
                } else {
                    throw ParseError("unknown stream key: " + key);
                }
                skipWs();
                if (peek() == ',') { ++pos_; continue; }
                expect('}');
                break;
            }
            if (!haveChannel)
                throw ParseError("stream missing channel");
            block.streams.push_back(std::move(stream));
            skipWs();
            if (peek() == ',') { ++pos_; continue; }
            expect(']');
            break;
        }
    }

    void parseKnots(IrChannelStream& stream) {
        expect('[');
        skipWs();
        if (peek() == ']') { ++pos_; return; }
        for (;;) {
            expect('[');
            IrKnot knot;
            knot.dt = parseNumber();
            expect(',');
            knot.pos = parseNumber();
            expect(',');
            knot.vel = parseNumber();
            expect(']');
            stream.knots.push_back(knot);
            skipWs();
            if (peek() == ',') { ++pos_; continue; }
            expect(']');
            break;
        }
    }

    const std::string& text_;
    std::size_t pos_ = 0;
};

} // namespace

IrDecodeResult irParseJson(const std::string& text) {
    IrDecodeResult result;
    JsonParser parser(text);
    if (!parser.parse(result.document, result.error)) {
        result.ok = false;
        result.document = IrDocument{};
        return result;
    }
    result.ok = true;
    return result;
}

} // namespace GCodeExport
