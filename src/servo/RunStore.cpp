/**
 * @file RunStore.cpp — see RunStore.hpp.
 *
 * On-disk layout under <dataDir>/servo-runs/:
 *   run-<id>.hdr — JSON header/events/metrics (atomic temp+rename writes)
 *   run-<id>.bin — magic + version + rowCount + fixed-stride RunSample rows
 *
 * The .bin payload is byte-identical to machine.servo.run.export chunks.
 * A writer thread flushes pending samples ~2x/s so tick() never does I/O.
 */

#include "tether/servo/RunStore.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <thread>

namespace fs = std::filesystem;

namespace {

// ---------------------------------------------------------------------------
// Minimal JSON (self-contained; the IO wire codec is schema-binary, this is
// only for the human-inspectable .hdr file).
// ---------------------------------------------------------------------------

struct JVal {
    enum Type : uint8_t { Null, Bool, Num, Str, Arr, Obj } type = Null;
    bool boolean = false;
    double num = 0.0;
    std::string str;
    std::vector<JVal> arr;
    std::map<std::string, JVal> obj;

    /// Never returns nullptr: missing keys yield a shared Null value so
    /// chained ->numOr/->strOr/->arr access is always safe.
    const JVal* find(const std::string& k) const {
        static const JVal kNull;
        if (type != Obj) return &kNull;
        auto it = obj.find(k);
        return it == obj.end() ? &kNull : &it->second;
    }
    double numOr(double d) const { return type == Num ? num : d; }
    std::string strOr(const std::string& d) const {
        return type == Str ? str : d;
    }
    bool boolOr(bool d) const { return type == Bool ? boolean : d; }
};

struct JParser {
    const char* p;
    const char* end;
    bool ok = true;

    void ws() { while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) ++p; }
    bool eat(char c) { ws(); if (p < end && *p == c) { ++p; return true; } ok = false; return false; }
    /// Lookahead literal match — does NOT set ok=false on mismatch
    /// (callers try several literals in sequence).
    bool lit(const char* s) {
        ws();
        size_t n = std::strlen(s);
        if (size_t(end - p) >= n && std::memcmp(p, s, n) == 0) { p += n; return true; }
        return false;
    }
    std::string parseString() {
        std::string out;
        if (!eat('"')) return out;
        while (p < end && *p != '"') {
            char c = *p++;
            if (c == '\\' && p < end) {
                char e = *p++;
                switch (e) {
                    case 'n': out += '\n'; break;
                    case 't': out += '\t'; break;
                    case 'r': out += '\r'; break;
                    case 'b': out += '\b'; break;
                    case 'f': out += '\f'; break;
                    case 'u': p += 4; out += '?'; break;  // BMP-only, lossy
                    default: out += e; break;
                }
            } else out += c;
        }
        if (p < end) ++p;  // closing quote
        return out;
    }
    JVal parse() {
        JVal v;
        ws();
        if (p >= end) { ok = false; return v; }
        char c = *p;
        if (c == '{') {
            v.type = JVal::Obj; ++p;
            ws();
            if (p < end && *p == '}') { ++p; return v; }
            while (ok) {
                std::string key = parseString();
                if (!eat(':')) break;
                v.obj[key] = parse();
                ws();
                if (p < end && *p == ',') { ++p; continue; }
                if (p < end && *p == '}') { ++p; break; }
                ok = false; break;
            }
        } else if (c == '[') {
            v.type = JVal::Arr; ++p;
            ws();
            if (p < end && *p == ']') { ++p; return v; }
            while (ok) {
                v.arr.push_back(parse());
                ws();
                if (p < end && *p == ',') { ++p; continue; }
                if (p < end && *p == ']') { ++p; break; }
                ok = false; break;
            }
        } else if (c == '"') {
            v.type = JVal::Str; v.str = parseString();
        } else if (lit("true")) { v.type = JVal::Bool; v.boolean = true; }
        else if (lit("false")) { v.type = JVal::Bool; v.boolean = false; }
        else if (lit("null")) { v.type = JVal::Null; }
        else {
            v.type = JVal::Num;
            char* e = nullptr;
            v.num = std::strtod(p, &e);
            if (e == p) { ok = false; return v; }
            p = e;
        }
        return v;
    }
};

std::string jsonEscape(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\t': o += "\\t"; break;
            case '\r': o += "\\r"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof buf, "\\u%04x", c);
                    o += buf;
                } else o += c;
        }
    }
    return o;
}

void jNum(std::string& o, double v) {
    if (std::isnan(v)) o += "null";
    else {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.17g", v);
        o += buf;
    }
}
void jStrVal(std::string& o, const std::string& s) {
    o += '"'; o += jsonEscape(s); o += '"';
}

// ---------------------------------------------------------------------------
// .bin layout
// ---------------------------------------------------------------------------

constexpr char kBinMagic[8] = {'T', 'S', 'R', 'U', 'N', '0', '0', '1'};
constexpr uint32_t kBinVersion = 1;
// Field order chosen so the struct is padding-free: magic[8] @0,
// rowCount @8, version @16, reserved @20 → 24 bytes total.
constexpr size_t kBinHeaderBytes = 24;
static_assert(std::is_trivially_copyable_v<tether::servo::RunSample>);

struct BinHeader {
    char magic[8];
    uint64_t rowCount;
    uint32_t version;
    uint32_t reserved;
};
static_assert(sizeof(BinHeader) == kBinHeaderBytes);

// ---------------------------------------------------------------------------
// Store internals
// ---------------------------------------------------------------------------

} // namespace (JSON/bin helpers)

namespace tether::servo {

struct RunStore::Impl {
    fs::path dataDir;
    fs::path dir;
    tether::servo::StoragePolicy policy;
    int writerIntervalMs = 500;

    struct Entry {
        tether::servo::RunRecord meta;          // header+events+metrics; samples on disk
        std::vector<tether::servo::RunSample> pending;  // unflushed rows
        uint64_t flushedRows = 0;               // rows already in .bin
        bool dirtyHdr = false;
        uint64_t fileBytes = 0;                 // hdr+bin sizes for retention
    };
    std::map<uint64_t, Entry> runs;
    uint64_t nextId = 1;
    mutable std::mutex mtx;

    std::thread writer;
    std::condition_variable cv;
    bool stop = false;

    fs::path hdrPath(uint64_t id) const { return dir / ("run-" + std::to_string(id) + ".hdr"); }
    fs::path binPath(uint64_t id) const { return dir / ("run-" + std::to_string(id) + ".bin"); }
};

namespace {
namespace motion = ::tether::motion;

// ---- JSON <-> record -------------------------------------------------------

std::string headerToJson(const RunRecord& r, uint64_t sampleCount) {
    std::string o = "{";
    bool first = true;
    auto key = [&](const char* k) { if (!first) o += ','; first = false; o += '"'; o += k; o += "\":"; };
    auto num = [&](const char* k, double v) { key(k); jNum(o, v); };
    auto str = [&](const char* k, const std::string& v) { key(k); jStrVal(o, v); };
    auto boolean = [&](const char* k, bool v) { key(k); o += v ? "true" : "false"; };

    const auto& h = r.header;
    num("runId", double(h.runId));
    num("startedUs", double(h.startedUs));
    num("endedUs", double(h.endedUs));
    num("endState", double(h.endState));
    str("endReason", h.endReason);
    boolean("pinned", h.pinned);
    boolean("partial", h.partial);
    boolean("sealed", r.sealed);
    num("speedOverrideFinal", h.speedOverrideFinal);
    num("sampleCount", double(sampleCount));

    // config
    key("config"); o += '{';
    {
        bool f2 = true;
        auto k2 = [&](const char* k) { if (!f2) o += ','; f2 = false; o += '"'; o += k; o += "\":"; };
        k2("kind"); jNum(o, double(h.config.kind));
        k2("durationSec"); jNum(o, h.config.durationSec);
        k2("sampleRateHz"); jNum(o, h.config.sampleRateHz);
        k2("centerMm"); o += '[';
        for (int i = 0; i < 3; ++i) { if (i) o += ','; jNum(o, h.config.centerMm[i]); }
        o += ']';
        k2("axes"); o += '[';
        for (size_t i = 0; i < h.config.axes.size(); ++i) { if (i) o += ','; jNum(o, h.config.axes[i]); }
        o += ']';
        k2("observeAxes"); o += '[';
        for (size_t i = 0; i < h.config.observeAxes.size(); ++i) { if (i) o += ','; jNum(o, h.config.observeAxes[i]); }
        o += ']';
        k2("params"); o += '{';
        bool f3 = true;
        for (const auto& [pk, pv] : h.config.params) {
            if (!f3) o += ','; f3 = false;
            jStrVal(o, pk); o += ':'; jNum(o, pv);
        }
        o += '}';
    }
    o += '}';

    // scaling
    key("scaling"); o += '[';
    for (size_t i = 0; i < h.scaling.size(); ++i) {
        if (i) o += ',';
        const auto& s = h.scaling[i];
        o += '{';
        o += "\"mmPerRevolution\":"; jNum(o, s.mmPerRevolution);
        o += ",\"countsPerRevolution\":"; jNum(o, s.countsPerRevolution);
        o += ",\"gearRatio\":"; jNum(o, s.gearRatio);
        o += ",\"direction\":"; jNum(o, s.direction);
        o += '}';
    }
    o += ']';

    // limits
    key("limits"); o += '[';
    for (size_t i = 0; i < h.limits.size(); ++i) {
        if (i) o += ',';
        const auto& l = h.limits[i];
        o += '{';
        o += "\"minPositionMm\":"; jNum(o, l.minPositionMm);
        o += ",\"maxPositionMm\":"; jNum(o, l.maxPositionMm);
        o += ",\"maxVelocityMmPerSec\":"; jNum(o, l.maxVelocityMmPerSec);
        o += ",\"maxAccelerationMmPerSec2\":"; jNum(o, l.maxAccelerationMmPerSec2);
        o += ",\"maxTorquePercent\":"; jNum(o, l.maxTorquePercent);
        o += ",\"followingErrorAbortMm\":"; jNum(o, l.followingErrorAbortMm);
        o += ",\"stallTorqueFraction\":"; jNum(o, l.stallTorqueFraction);
        o += ",\"stallVelocityEpsMmPerSec\":"; jNum(o, l.stallVelocityEpsMmPerSec);
        o += ",\"stallPauseAfterMs\":"; jNum(o, l.stallPauseAfterMs);
        o += ",\"stallAbortAfterMs\":"; jNum(o, l.stallAbortAfterMs);
        o += '}';
    }
    o += ']';

    // torque limits per axis
    key("torqueLimitPercentPerAxis"); o += '[';
    for (int i = 0; i < 3; ++i) { if (i) o += ','; jNum(o, h.torqueLimitPercentPerAxis[i]); }
    o += ']';

    // metrics
    key("metrics"); o += '{';
    {
        bool f4 = true;
        auto k4 = [&](const char* k) { if (!f4) o += ','; f4 = false; o += '"'; o += k; o += "\":"; };
        k4("partial"); o += r.metrics.partial ? "true" : "false";
        k4("scalars"); o += '{';
        bool f5 = true;
        for (const auto& [mk, mv] : r.metrics.scalars) {
            if (!f5) o += ','; f5 = false;
            jStrVal(o, mk); o += ':'; jNum(o, mv);
        }
        o += '}';
        k4("texts"); o += '{';
        bool f6 = true;
        for (const auto& [mk, mv] : r.metrics.texts) {
            if (!f6) o += ','; f6 = false;
            jStrVal(o, mk); o += ':'; jStrVal(o, mv);
        }
        o += '}';
    }
    o += '}';

    // events
    key("events"); o += '[';
    for (size_t i = 0; i < r.events.size(); ++i) {
        if (i) o += ',';
        o += '{';
        o += "\"timestampUs\":"; jNum(o, double(r.events[i].timestampUs));
        o += ",\"kind\":"; jStrVal(o, r.events[i].kind);
        o += ",\"detail\":"; jStrVal(o, r.events[i].detail);
        o += '}';
    }
    o += ']';

    o += '}';
    return o;
}

bool writeFileAtomic(const fs::path& path, const std::string& data) {
    fs::path tmp = path;
    tmp += ".tmp";
    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f.write(data.data(), std::streamsize(data.size()));
        if (!f) return false;
    }
    std::error_code ec;
    fs::rename(tmp, path, ec);
    if (ec) {
        fs::remove(tmp);
        return false;
    }
    return true;
}

bool writeFileAtomic(const fs::path& path, const void* data, size_t size) {
    fs::path tmp = path;
    tmp += ".tmp";
    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f.write(static_cast<const char*>(data), std::streamsize(size));
        if (!f) return false;
    }
    std::error_code ec;
    fs::rename(tmp, path, ec);
    if (ec) { fs::remove(tmp); return false; }
    return true;
}

// Parse .hdr back into a RunRecord (+ sampleCount out-param).
bool parseHeader(const std::string& text, RunRecord& r, uint64_t& sampleCount) {
    JParser p{text.data(), text.data() + text.size(), true};
    JVal root = p.parse();
    p.ws();
    if (!p.ok || p.p != p.end || root.type != JVal::Obj) return false;

    auto& h = r.header;
    h.runId = uint64_t(root.find("runId")->numOr(0));
    h.startedUs = uint64_t(root.find("startedUs")->numOr(0));
    h.endedUs = uint64_t(root.find("endedUs")->numOr(0));
    h.endState = ExecEndState(uint8_t(root.find("endState")->numOr(0)));
    if (auto* v = root.find("endReason")) h.endReason = v->strOr("");
    if (auto* v = root.find("pinned")) h.pinned = v->boolOr(false);
    if (auto* v = root.find("partial")) h.partial = v->boolOr(false);
    r.sealed = root.find("sealed")->boolOr(false);
    h.speedOverrideFinal = root.find("speedOverrideFinal")->numOr(1.0);
    sampleCount = uint64_t(root.find("sampleCount")->numOr(0));

    if (auto* c = root.find("config")) {
        h.config.kind = LiveTune::TestKind(uint8_t(c->find("kind")->numOr(0)));
        h.config.durationSec = c->find("durationSec")->numOr(0);
        h.config.sampleRateHz = c->find("sampleRateHz")->numOr(0);
        if (auto* cm = c->find("centerMm"))
            for (int i = 0; i < 3 && i < int(cm->arr.size()); ++i)
                h.config.centerMm[i] = cm->arr[i].numOr(0);
        if (auto* ax = c->find("axes"))
            for (auto& v : ax->arr) h.config.axes.push_back(uint8_t(v.numOr(0)));
        if (auto* ox = c->find("observeAxes"))
            for (auto& v : ox->arr) h.config.observeAxes.push_back(uint8_t(v.numOr(0)));
        if (auto* pm = c->find("params"))
            for (auto& [k, v] : pm->obj) h.config.params[k] = v.numOr(0);
    }
    if (auto* sc = root.find("scaling"))
        for (auto& v : sc->arr) {
            motion::AxisScalingConfig s;
            s.mmPerRevolution = v.find("mmPerRevolution")->numOr(5.0);
            s.countsPerRevolution = v.find("countsPerRevolution")->numOr(8192.0);
            s.gearRatio = v.find("gearRatio")->numOr(1.0);
            s.direction = int(v.find("direction")->numOr(1));
            h.scaling.push_back(s);
        }
    if (auto* li = root.find("limits"))
        for (auto& v : li->arr) {
            motion::AxisLimits l;
            l.minPositionMm = v.find("minPositionMm")->numOr(-1e9);
            l.maxPositionMm = v.find("maxPositionMm")->numOr(1e9);
            l.maxVelocityMmPerSec = v.find("maxVelocityMmPerSec")->numOr(500);
            l.maxAccelerationMmPerSec2 = v.find("maxAccelerationMmPerSec2")->numOr(5000);
            l.maxTorquePercent = v.find("maxTorquePercent")->numOr(100);
            l.followingErrorAbortMm = v.find("followingErrorAbortMm")->numOr(5);
            l.stallTorqueFraction = v.find("stallTorqueFraction")->numOr(0.9);
            l.stallVelocityEpsMmPerSec = v.find("stallVelocityEpsMmPerSec")->numOr(0.5);
            l.stallPauseAfterMs = v.find("stallPauseAfterMs")->numOr(100);
            l.stallAbortAfterMs = v.find("stallAbortAfterMs")->numOr(5000);
            h.limits.push_back(l);
        }
    if (auto* tl = root.find("torqueLimitPercentPerAxis"))
        for (int i = 0; i < 3 && i < int(tl->arr.size()); ++i)
            h.torqueLimitPercentPerAxis[i] = tl->arr[i].numOr(100);
    if (auto* m = root.find("metrics")) {
        r.metrics.partial = m->find("partial")->boolOr(false);
        if (auto* sc = m->find("scalars"))
            for (auto& [k, v] : sc->obj) r.metrics.scalars[k] = v.numOr(0);
        if (auto* tx = m->find("texts"))
            for (auto& [k, v] : tx->obj) r.metrics.texts[k] = v.strOr("");
    }
    if (auto* ev = root.find("events"))
        for (auto& v : ev->arr) {
            RunEvent e;
            e.timestampUs = uint64_t(v.find("timestampUs")->numOr(0));
            if (auto* k = v.find("kind")) e.kind = k->strOr("");
            if (auto* d = v.find("detail")) e.detail = d->strOr("");
            r.events.push_back(std::move(e));
        }
    return true;
}

// ---- .bin helpers ----------------------------------------------------------

uint64_t binRowCount(const fs::path& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return 0;
    BinHeader bh{};
    f.read(reinterpret_cast<char*>(&bh), sizeof bh);
    if (!f || std::memcmp(bh.magic, kBinMagic, 8) != 0 ||
        bh.version != kBinVersion)
        return 0;
    return bh.rowCount;
}

uint64_t fileSize(const fs::path& path) {
    std::error_code ec;
    auto sz = fs::file_size(path, ec);
    return ec ? 0 : uint64_t(sz);
}

bool ensureBinFile(const fs::path& path) {
    if (fs::exists(path)) return true;
    BinHeader bh{};
    std::memcpy(bh.magic, kBinMagic, 8);
    bh.version = kBinVersion;
    bh.rowCount = 0;
    bh.reserved = 0;
    return writeFileAtomic(path, &bh, sizeof bh);
}

// Append rows to .bin and update the rowCount header field.
bool appendRows(const fs::path& path, const RunSample* rows, size_t count,
                uint64_t& newTotal) {
    std::fstream f(path, std::ios::binary | std::ios::in | std::ios::out);
    if (!f) return false;
    f.seekg(0, std::ios::end);
    auto endPos = f.tellg();
    if (endPos < std::streampos(kBinHeaderBytes)) return false;
    BinHeader bh{};
    f.seekg(0);
    f.read(reinterpret_cast<char*>(&bh), sizeof bh);
    if (!f || std::memcmp(bh.magic, kBinMagic, 8) != 0) return false;
    // Rows start at kBinHeaderBytes; endPos should equal header + rows*stride.
    if (count) {
        f.seekp(std::streampos(endPos));
        f.write(reinterpret_cast<const char*>(rows),
                std::streamsize(count * sizeof(RunSample)));
        if (!f) return false;
    }
    bh.rowCount += count;
    newTotal = bh.rowCount;
    f.seekp(8);  // rowCount field offset (see BinHeader layout)
    f.write(reinterpret_cast<const char*>(&bh.rowCount), sizeof bh.rowCount);
    f.flush();
    return bool(f);
}

// ---------------------------------------------------------------------------
// RunStore
// ---------------------------------------------------------------------------

} // namespace (helpers)

RunStore::RunStore(fs::path dataDir, StoragePolicy policy)
    : impl_(std::make_unique<Impl>()) {
    impl_->dataDir = dataDir;
    impl_->dir = dataDir / "servo-runs";
    impl_->policy = policy;
    std::error_code ec;
    fs::create_directories(impl_->dir, ec);

    recoverFromDisk();
    enforceRetention();

    impl_->writer = std::thread([this] {
        std::unique_lock<std::mutex> lk(impl_->mtx);
        while (true) {
            impl_->cv.wait_for(lk, std::chrono::milliseconds(impl_->writerIntervalMs),
                               [&] { return impl_->stop; });
            if (impl_->stop) return;
            flushPendingLocked();
        }
    });
}

RunStore::~RunStore() {
    {
        std::lock_guard<std::mutex> lk(impl_->mtx);
        impl_->stop = true;
    }
    impl_->cv.notify_all();
    if (impl_->writer.joinable()) impl_->writer.join();
    // Final flush of anything pending.
    std::lock_guard<std::mutex> lk(impl_->mtx);
    flushPendingLocked();
}

void RunStore::setWriterIntervalMs(int ms) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    impl_->writerIntervalMs = std::max(50, ms);
    impl_->cv.notify_all();
}

void RunStore::setPolicy(const StoragePolicy& p) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    impl_->policy = p;
}

const StoragePolicy& RunStore::policy() const { return impl_->policy; }

const fs::path& RunStore::dataDir() const { return impl_->dataDir; }

// ---- internal flush (caller holds mtx) ----
void RunStore::flushPendingLocked() {
    for (auto& [id, e] : impl_->runs) {
        if (e.pending.empty() && !e.dirtyHdr) continue;
        auto bp = impl_->binPath(id);
        auto hp = impl_->hdrPath(id);
        uint64_t rows = e.flushedRows;
        if (!e.pending.empty()) {
            // Self-heal a .bin that ensureBinFile failed to create at
            // createRun (its result is ignored there): safe only while
            // no rows have been flushed — recreating later would drop
            // already-flushed rows.
            if (e.flushedRows == 0 && !fs::exists(bp))
                ensureBinFile(bp);
            if (!appendRows(bp, e.pending.data(), e.pending.size(), rows))
                continue;  // disk error — retry next interval
            e.flushedRows = rows;
            e.pending.clear();
            e.pending.shrink_to_fit();
        }
        if (e.dirtyHdr) {
            uint64_t total = e.flushedRows;
            auto js = headerToJson(e.meta, total);
            if (!writeFileAtomic(hp, js)) continue;
            e.dirtyHdr = false;
        }
        e.fileBytes = fileSize(hp) + fileSize(bp);
    }
    enforceRetention();
}

// ---- create / append --------------------------------------------------------

uint64_t RunStore::createRun(const RunHeader& header) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    uint64_t id = impl_->nextId++;
    Impl::Entry e;
    e.meta.header = header;
    e.meta.header.runId = id;
    e.meta.header.startedUs =
        uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
                     std::chrono::system_clock::now().time_since_epoch())
                     .count());
    e.meta.sealed = false;
    e.dirtyHdr = true;
    ensureBinFile(impl_->binPath(id));
    impl_->runs[id] = std::move(e);
    impl_->cv.notify_one();
    return id;
}

void RunStore::reserveSamples(uint64_t runId, size_t count) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return;
    it->second.pending.reserve(count);
}

void RunStore::appendSample(uint64_t runId, const RunSample& sample) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return;
    it->second.pending.push_back(sample);
}

void RunStore::addEvent(uint64_t runId, RunEvent event) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return;
    it->second.meta.events.push_back(std::move(event));
    it->second.dirtyHdr = true;
}

void RunStore::sealRun(uint64_t runId, MetricsResult metrics,
                       ExecEndState endState, const std::string& reason) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return;
    auto& e = it->second;
    if (e.meta.sealed) return;

    // Flush pending rows first so sampleCount in the header is exact.
    auto bp = impl_->binPath(runId);
    auto hp = impl_->hdrPath(runId);
    uint64_t rows = e.flushedRows;
    if (!e.pending.empty()) {
        if (e.flushedRows == 0 && !fs::exists(bp))
            ensureBinFile(bp);
        if (appendRows(bp, e.pending.data(), e.pending.size(), rows)) {
            e.flushedRows = rows;
            e.pending.clear();
            e.pending.shrink_to_fit();
        }
    }

    e.meta.metrics = std::move(metrics);
    e.meta.header.endState = endState;
    e.meta.header.endReason = reason;
    e.meta.header.endedUs =
        uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
                     std::chrono::system_clock::now().time_since_epoch())
                     .count());
    e.meta.sealed = true;
    e.dirtyHdr = true;

    auto js = headerToJson(e.meta, e.flushedRows);
    writeFileAtomic(hp, js);
    e.dirtyHdr = false;
    e.fileBytes = fileSize(hp) + fileSize(bp);
    enforceRetention();
    impl_->cv.notify_one();
}

// ---- queries -----------------------------------------------------------------

size_t RunStore::sampleCount(uint64_t runId) const {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return 0;
    return it->second.flushedRows + it->second.pending.size();
}

std::vector<RunListEntry> RunStore::list() const {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    std::vector<RunListEntry> out;
    out.reserve(impl_->runs.size());
    for (const auto& [id, e] : impl_->runs) {
        RunListEntry le;
        le.runId = id;
        le.startedUs = e.meta.header.startedUs;
        le.endedUs = e.meta.header.endedUs;
        le.endState = e.meta.header.endState;
        const auto* spec = LiveTune::findTestSpec(e.meta.header.config.kind);
        le.testName = spec ? spec->name : "unknown";
        le.axisCount = uint8_t(e.meta.header.config.axes.size());
        le.sampleCount = e.flushedRows + e.pending.size();
        le.totalBytes = e.fileBytes ? e.fileBytes
                                    : fileSize(impl_->hdrPath(id)) +
                                          fileSize(impl_->binPath(id));
        le.pinned = e.meta.header.pinned;
        le.partial = e.meta.header.partial || e.meta.metrics.partial;
        out.push_back(std::move(le));
    }
    std::sort(out.begin(), out.end(),
              [](const RunListEntry& a, const RunListEntry& b) {
                  return a.startedUs > b.startedUs;
              });
    return out;
}

std::optional<RunRecord> RunStore::get(uint64_t runId) const {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return std::nullopt;
    const auto& e = it->second;
    RunRecord r = e.meta;  // copies header/events/metrics
    r.samples.reserve(e.flushedRows + e.pending.size());
    // Read flushed rows from .bin (retried — see exportSamples).
    {
        const fs::path bp = impl_->binPath(runId);
        std::ifstream f;
        BinHeader bh{};
        bool binOk = false;
        for (int attempt = 0; attempt < 4 && !binOk; ++attempt) {
            if (attempt)
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            if (f.is_open()) f.close();
            f.clear();
            f.open(bp, std::ios::binary);
            if (!f) continue;
            f.read(reinterpret_cast<char*>(&bh), sizeof bh);
            binOk = bool(f) && std::memcmp(bh.magic, kBinMagic, 8) == 0 &&
                    bh.version == kBinVersion;
        }
        if (binOk) {
            // Runs are capped ~512 MiB of rows (~3.3M); 4M is a
            // corruption guard, not a working limit.
            uint64_t rows = std::min<uint64_t>(bh.rowCount, 4'000'000);
            r.samples.resize(size_t(rows));
            f.read(reinterpret_cast<char*>(r.samples.data()),
                   std::streamsize(rows * sizeof(RunSample)));
            if (!f) r.samples.clear();
        }
    }
    r.samples.insert(r.samples.end(), e.pending.begin(), e.pending.end());
    return r;
}

bool RunStore::exportSamples(uint64_t runId, size_t offset, size_t maxRows,
                             std::vector<RunSample>& out, size_t& totalRows) const {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    out.clear();
    totalRows = 0;
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return false;

    // The .bin read is retried a few times: under sanitizer builds the
    // test suite runs many binaries in parallel and a transient open or
    // short read (fd/fs pressure) must not fail an otherwise valid
    // export — run.info's tolerant path masks exactly this flake.
    const fs::path bp = impl_->binPath(runId);
    std::ifstream f;
    BinHeader bh{};
    bool binOk = false;
    for (int attempt = 0; attempt < 4 && !binOk; ++attempt) {
        if (attempt)
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        if (f.is_open()) f.close();
        f.clear();
        f.open(bp, std::ios::binary);
        if (!f) continue;
        f.read(reinterpret_cast<char*>(&bh), sizeof bh);
        binOk = bool(f) && std::memcmp(bh.magic, kBinMagic, 8) == 0 &&
                bh.version == kBinVersion;
    }
    uint64_t rows = 0;
    if (binOk)
        rows = bh.rowCount;
    else {
        // A missing/unreadable .bin only loses data once rows have been
        // flushed; with flushedRows == 0 every sample still lives in
        // pending, so export can proceed without the file. (createRun
        // ignores ensureBinFile's result — a transient failure there
        // must not wedge exports for the run's whole lifetime.)
        if (it->second.flushedRows != 0) return false;
        rows = 0;
    }
    // Include pending (unflushed) rows in the logical row count.
    uint64_t pending = it->second.pending.size();
    totalRows = size_t(rows + pending);

    if (offset >= totalRows) return true;
    size_t want = std::min<size_t>(maxRows, totalRows - offset);
    out.resize(want);

    size_t diskAvail = offset < rows ? std::min<size_t>(want, size_t(rows - offset)) : 0;
    if (diskAvail) {
        f.seekg(std::streamoff(kBinHeaderBytes) +
                std::streamoff(offset) * std::streamoff(sizeof(RunSample)));
        f.read(reinterpret_cast<char*>(out.data()),
               std::streamsize(diskAvail * sizeof(RunSample)));
        if (!f) { out.clear(); return false; }
    }
    if (diskAvail < want) {
        // Tail rows live in the pending buffer.
        size_t pendStart = offset + diskAvail;
        size_t pendIdx = pendStart >= rows ? pendStart - rows : 0;
        size_t n = want - diskAvail;
        for (size_t i = 0; i < n && pendIdx + i < it->second.pending.size(); ++i)
            out[diskAvail + i] = it->second.pending[pendIdx + i];
        out.resize(diskAvail + std::min(n, it->second.pending.size() - pendIdx));
    }
    return true;
}

bool RunStore::remove(uint64_t runId) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return false;
    std::error_code ec;
    fs::remove(impl_->hdrPath(runId), ec);
    fs::remove(impl_->binPath(runId), ec);
    impl_->runs.erase(it);
    return true;
}

bool RunStore::setPinned(uint64_t runId, bool pinned) {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    auto it = impl_->runs.find(runId);
    if (it == impl_->runs.end()) return false;
    it->second.meta.header.pinned = pinned;
    it->second.dirtyHdr = true;
    impl_->cv.notify_one();
    return true;
}

// ---- recovery + retention ---------------------------------------------------

void RunStore::recoverFromDisk() {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    std::error_code ec;
    if (!fs::exists(impl_->dir, ec)) return;

    uint64_t nowUs = uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());

    for (const auto& de : fs::directory_iterator(impl_->dir, ec)) {
        if (!de.is_regular_file()) continue;
        auto name = de.path().filename().string();
        if (name.size() < 9 || name.rfind("run-", 0) != 0 ||
            name.substr(name.size() - 4) != ".hdr")
            continue;
        uint64_t id = 0;
        try { id = std::stoull(name.substr(4, name.size() - 8)); }
        catch (...) { continue; }

        // Read + parse header.
        std::ifstream f(de.path(), std::ios::binary);
        std::string text((std::istreambuf_iterator<char>(f)),
                         std::istreambuf_iterator<char>());
        RunRecord rec;
        uint64_t sampleCount = 0;
        if (!parseHeader(text, rec, sampleCount) || rec.header.runId != id) {
            // Corrupt fileset — quarantine, never drop silently.
            fs::rename(de.path(), de.path().string() + ".corrupt", ec);
            fs::path bp = impl_->binPath(id);
            if (fs::exists(bp)) fs::rename(bp, bp.string() + ".corrupt", ec);
            continue;
        }

        auto bp = impl_->binPath(id);
        uint64_t binRows = binRowCount(bp);
        uint64_t binBytes = fileSize(bp);
        uint64_t expectedBytes =
            kBinHeaderBytes + binRows * sizeof(RunSample);
        // Truncate torn trailing rows (crash mid-append).
        if (binBytes > expectedBytes) {
            fs::resize_file(bp, expectedBytes, ec);
            binRows = binRowCount(bp);
        }

        Impl::Entry e;
        e.meta = std::move(rec);
        e.flushedRows = binRows;
        e.pending.clear();
        e.dirtyHdr = false;
        e.fileBytes = fileSize(de.path()) + binBytes;

        if (!e.meta.sealed || e.meta.header.endState == ExecEndState::None) {
            // Incomplete run → Interrupted.
            e.meta.sealed = true;
            e.meta.header.endState = ExecEndState::Interrupted;
            e.meta.header.endReason = "server restarted during run";
            e.meta.header.endedUs = nowUs;
            e.meta.header.partial = true;
            e.meta.metrics.partial = true;
            e.meta.metrics.texts["endReason"] = e.meta.header.endReason;
            e.dirtyHdr = true;
        }

        impl_->nextId = std::max(impl_->nextId, id + 1);
        impl_->runs[id] = std::move(e);
    }

    // Rewrite headers for recovered Interrupted runs.
    for (auto& [id, e] : impl_->runs) {
        if (e.dirtyHdr) {
            auto js = headerToJson(e.meta, e.flushedRows);
            writeFileAtomic(impl_->hdrPath(id), js);
            e.dirtyHdr = false;
        }
    }
}

void RunStore::enforceRetention() {
    // Age eviction first (unpinned only).
    auto now = std::chrono::system_clock::now();
    for (auto it = impl_->runs.begin(); it != impl_->runs.end();) {
        auto& e = it->second;
        if (!e.meta.header.pinned && e.meta.header.startedUs) {
            auto started = std::chrono::system_clock::time_point(
                std::chrono::microseconds(e.meta.header.startedUs));
            // startedUs was written from system_clock — consistent epoch.
            auto age = std::chrono::duration_cast<std::chrono::hours>(
                           now - started)
                           .count();
            if (age > int64_t(impl_->policy.maxAgeDays) * 24) {
                fs::remove(impl_->hdrPath(it->first));
                fs::remove(impl_->binPath(it->first));
                it = impl_->runs.erase(it);
                continue;
            }
        }
        ++it;
    }
    // Count/bytes eviction: oldest unpinned first.
    std::vector<uint64_t> order;
    for (auto& [id, e] : impl_->runs) order.push_back(id);
    std::sort(order.begin(), order.end(), [&](uint64_t a, uint64_t b) {
        return impl_->runs[a].meta.header.startedUs <
               impl_->runs[b].meta.header.startedUs;
    });
    auto totalBytes = [&] {
        uint64_t t = 0;
        for (auto& [id, e] : impl_->runs) t += e.fileBytes;
        return t;
    };
    for (uint64_t id : order) {
        if (impl_->runs.size() <= impl_->policy.maxRuns &&
            totalBytes() <= impl_->policy.maxTotalBytes)
            break;
        auto& e = impl_->runs[id];
        if (e.meta.header.pinned) continue;
        fs::remove(impl_->hdrPath(id));
        fs::remove(impl_->binPath(id));
        impl_->runs.erase(id);
    }
}

} // namespace tether::servo
