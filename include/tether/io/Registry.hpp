/**
 * @file Registry.hpp
 * @brief Thread-safe registry of parameters and signals for the IO protocol.
 *
 * The Registry holds the catalog of all exposed parameters and signals.
 * Entries are registered during initialization, then the registry is used
 * read-only by sessions.  The registry supports both heap-allocated entries
 * (ParamEntry / SignalEntry) and static (ROM-friendly) entries.
 *
 * ## Parameters vs Signals
 *
 * - **Parameter**: A named value that can be read and (optionally) written.
 *   Examples: PID gains, motion limits, configuration flags.
 * - **Signal**: A named value that can only be read (observed).
 *   Examples: actual position, measured force, error integrator state.
 *
 * Both share the same numeric ID space (uint64_t).  The registry enforces
 * uniqueness across both parameters and signals.
 *
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#pragma once

#include "tether/io/Protocol.hpp"
#include "tether/io/Schema.hpp"
#if TETHER_IO_FUNCTIONS_ENABLED
#include "tether/io/Function.hpp"
#endif
#include <cstdint>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>
#include <deque>
#include <map>
#include <functional>
#include <mutex>
#if TETHER_IO_CATALOG_NOTIFY_ENABLED
#include <condition_variable>
#endif

namespace tether { namespace io {

// ---------------------------------------------------------------------------
// Entry ids
// ---------------------------------------------------------------------------

/**
 * Canonical entry-id derivation: FNV-1a 64 over the dotted entry name
 * (e.g. "state.frame", "cmd.vx"). Servers that derive ids from names
 * (instead of numbering manually) should use this so producers and
 * clients agree on the id↔name mapping by construction. Ids are
 * negotiated through the entry listing, so the convention only needs to
 * be consistent, not universal.
 * @param name dotted entry name.
 * @return the 64-bit FNV-1a hash.
 */
inline constexpr uint64_t entryId(std::string_view name) {
    uint64_t h = 14695981039346656037ull;   // FNV offset basis
    for (char c : name) {
        h ^= static_cast<uint8_t>(c);
        h *= 1099511628211ull;              // FNV prime
    }
    return h;
}

// ---------------------------------------------------------------------------
// Callback types
// ---------------------------------------------------------------------------

/**Reads a fixed-size value into dest (exactly valueTypeSize bytes). */
using ReadFn  = std::function<void(void* dest)>;
/**Writes a fixed-size value from src (exactly valueTypeSize bytes). */
using WriteFn = std::function<void(const void* src)>;
/**Reads a variable-length value. Returns actual bytes written (≤ maxLen). */
using VarReadFn  = std::function<size_t(void* dest, size_t maxLen)>;
/**Writes a variable-length value. */
using VarWriteFn = std::function<void(const void* src, size_t len)>;

// ---------------------------------------------------------------------------
// Parameter entry
// ---------------------------------------------------------------------------

/**A single parameter definition. */
/**Largest maxValueSize of a flat (non-schema) entry: its descriptor carries
 * max_value_size as U16 on the wire. Schema-typed entries have no such cap. */
inline constexpr uint32_t MAX_FLAT_VALUE_SIZE = 0xFFFF;

struct ParamEntry {
    uint64_t    id;
    std::string name;
    std::string description;
    std::string group; /**< Logical group (e.g. "pid.axis0", "ethercat.slave1") */
    ValueType   valueType;
    ReadFn      readFn;
    WriteFn     writeFn; /**< nullptr = read-only parameter */
    VarReadFn   varReadFn; /**< For String/Binary */
    VarWriteFn  varWriteFn; /**< For String/Binary */
    /**0 for fixed-size; max bytes for variable-length. 32-bit so schema-typed
     * values (e.g. camera images) can exceed 64 KiB; flat (non-schema)
     * entries announce it as U16 on the wire and stay <= MAX_FLAT_VALUE_SIZE
     * (Registry::addParam rejects larger ones). */
    uint32_t    maxValueSize = 0;
#if TETHER_IO_METADATA_ENABLED
    std::map<std::string, std::string> metadata;
#endif
    uint8_t     extraFlags = 0; /**< Additional EntryFlags bits (e.g. NoStream) */
#if TETHER_IO_SCHEMA_ENABLED
    SchemaRef   schema;
    uint32_t    schemaSlot = 0;
#endif
    /**Element type when valueType == Array (None otherwise). Trailing so
     * positional aggregate initializers stay valid. */
    ValueType   elementType = ValueType::None;

    uint8_t valueSize() const { return valueTypeSize(valueType); }
    bool isVariableLength() const { return tether::io::isVariableLength(valueType) || valueType == ValueType::Struct; }
    bool writable() const { return static_cast<bool>(writeFn) || static_cast<bool>(varWriteFn); }

    uint8_t flags() const {
        uint8_t f = EntryFlags::Readable | extraFlags;
        if (writable()) f |= EntryFlags::Writable;
        if (isVariableLength()) f |= EntryFlags::VariableLen;
        return f;
    }
};

// ---------------------------------------------------------------------------
// Signal entry
// ---------------------------------------------------------------------------

/**A single signal definition (read-only). */
struct SignalEntry {
    uint64_t    id;
    std::string name;
    std::string description;
    std::string group;
    ValueType   valueType;
    ReadFn      readFn;
    VarReadFn   varReadFn;
    /**Max bytes for variable-length values; same rules as ParamEntry. */
    uint32_t    maxValueSize = 0;
#if TETHER_IO_METADATA_ENABLED
    std::map<std::string, std::string> metadata;
#endif
    uint8_t     extraFlags = 0; /**< Additional EntryFlags bits (e.g. NoStream) */
#if TETHER_IO_SCHEMA_ENABLED
    SchemaRef   schema;
    uint32_t    schemaSlot = 0;
#endif
    /**Element type when valueType == Array (None otherwise). Trailing so
     * positional aggregate initializers stay valid. */
    ValueType   elementType = ValueType::None;

    uint8_t valueSize() const { return valueTypeSize(valueType); }
    bool isVariableLength() const { return tether::io::isVariableLength(valueType) || valueType == ValueType::Struct; }

    uint8_t flags() const {
        uint8_t f = EntryFlags::Readable | extraFlags;
        if (isVariableLength()) f |= EntryFlags::VariableLen;
        return f;
    }
};

// ---------------------------------------------------------------------------
// Unified entry view (can reference either a ParamEntry or SignalEntry)
// ---------------------------------------------------------------------------

class EntryView {
public:
    EntryView() = default;
    explicit EntryView(const ParamEntry* p) : param_(p) {}
    explicit EntryView(const SignalEntry* s) : signal_(s) {}

    explicit operator bool() const { return param_ || signal_; }

    EntryKind kind() const { return param_ ? EntryKind::Parameter : EntryKind::Signal; }
    uint64_t id() const { return param_ ? param_->id : signal_->id; }
    ValueType valueType() const { return param_ ? param_->valueType : signal_->valueType; }
    ValueType elementType() const { return param_ ? param_->elementType : signal_->elementType; }
    uint8_t valueSize() const { return param_ ? param_->valueSize() : signal_->valueSize(); }
    const SchemaRef& schemaRef() const {
#if TETHER_IO_SCHEMA_ENABLED
        return param_ ? param_->schema : signal_->schema;
#else
        static const SchemaRef empty{};
        return empty;
#endif
    }
    uint32_t schemaSlot() const {
#if TETHER_IO_SCHEMA_ENABLED
        return param_ ? param_->schemaSlot : signal_->schemaSlot;
#else
        return 0;
#endif
    }
    bool writable() const { return param_ ? param_->writable() : false; }
    uint8_t flags() const { return param_ ? param_->flags() : signal_->flags(); }
    bool isVariableLength() const { return param_ ? param_->isVariableLength() : signal_->isVariableLength(); }
    uint32_t maxValueSize() const { return param_ ? param_->maxValueSize : signal_->maxValueSize; }

    std::string_view name() const {
        return param_ ? std::string_view(param_->name) : std::string_view(signal_->name);
    }
    std::string_view description() const {
        return param_ ? std::string_view(param_->description) : std::string_view(signal_->description);
    }
    std::string_view group() const {
        return param_ ? std::string_view(param_->group) : std::string_view(signal_->group);
    }

    void read(void* dest) const {
        if (param_) param_->readFn(dest);
        else signal_->readFn(dest);
    }

    void write(const void* src) const {
        if (param_ && param_->writeFn) param_->writeFn(src);
    }

    size_t readVar(void* dest, size_t maxLen) const {
        if (param_ && param_->varReadFn) return param_->varReadFn(dest, maxLen);
        if (signal_ && signal_->varReadFn) return signal_->varReadFn(dest, maxLen);
        return 0;
    }

    void writeVar(const void* src, size_t len) const {
        if (param_ && param_->varWriteFn) param_->varWriteFn(src, len);
    }

    size_t metadataCount() const {
#if TETHER_IO_METADATA_ENABLED
        return param_ ? param_->metadata.size() : signal_->metadata.size();
#else
        return 0;
#endif
    }

    template<typename Fn>
    void forEachMetadata(Fn&& fn) const {
#if TETHER_IO_METADATA_ENABLED
        const auto& md = param_ ? param_->metadata : signal_->metadata;
        for (const auto& [k, v] : md) {
            fn(std::string_view(k), std::string_view(v));
        }
#else
        (void)fn;
#endif
    }

    const ParamEntry* asParam() const { return param_; }
    const SignalEntry* asSignal() const { return signal_; }

private:
    const ParamEntry*  param_  = nullptr;
    const SignalEntry* signal_ = nullptr;
};

// ---------------------------------------------------------------------------
// Catalog change listener
// ---------------------------------------------------------------------------

#if TETHER_IO_CATALOG_NOTIFY_ENABLED
/**Callback invoked when the catalog changes (entries added/removed). */
using CatalogChangeListener = std::function<void()>;
#endif

// ---------------------------------------------------------------------------
// Registry
// ---------------------------------------------------------------------------

/**
 * @class Registry
 * @brief Holds the catalog of parameters and signals.
 *
 * Thread safety:
 *  - addParam() / addSignal() are mutex-protected and can be called
 *    from any thread.  They also notify any registered catalog change listeners.
 *  - All read methods are safe for concurrent use after initialization.
 *  - If entries are added dynamically (rare), reads use a shared lock
 *    internally.
 */
class Registry {
public:
    /**
     * Register a parameter. Returns true on success, false if ID is duplicate.
     * @param entry Parameter descriptor to add; must have a unique ID
     * @return `true` if registered, `false` if the ID already exists
     */
    bool addParam(ParamEntry entry);

    /**
     * Register a signal. Returns true on success, false if ID is duplicate.
     * @param entry Signal descriptor to add; must have a unique ID
     * @return `true` if registered, `false` if the ID already exists
     */
    bool addSignal(SignalEntry entry);

    /**
     * Total parameter count.
     * @return Number of registered parameters
     */
    uint32_t paramCount() const;

    /**
     * Total signal count.
     * @return Number of registered signals
     */
    uint32_t signalCount() const;

    /**
     * Total entry count (params + signals).
     * @return paramCount() + signalCount()
     */
    uint32_t totalCount() const;

    /**
     * Get a page of parameter views.
     * @param offset Index of the first parameter to include
     * @param maxCount Maximum number of entries to return
     * @return Up to `maxCount` views starting at `offset`; empty if
     *         `offset` is past the end
     */
    std::vector<EntryView> paramPage(uint32_t offset, uint32_t maxCount) const;

    /**
     * Get a page of signal views.
     * @param offset Index of the first signal to include
     * @param maxCount Maximum number of entries to return
     * @return Up to `maxCount` views starting at `offset`; empty if
     *         `offset` is past the end
     */
    std::vector<EntryView> signalPage(uint32_t offset, uint32_t maxCount) const;

    /**
     * Find any entry (param or signal) by ID.
     * @param id Entry ID to look up
     * @return View of the entry; converts to `false` when `id` is unknown
     */
    EntryView find(uint64_t id) const;

    /**
     * Find a parameter by ID.
     * @param id Parameter ID to look up
     * @return View of the parameter; converts to `false` when `id` is
     *         unknown or names a signal/function
     */
    EntryView findParam(uint64_t id) const;

    /**
     * Find a signal by ID.
     * @param id Signal ID to look up
     * @return View of the signal; converts to `false` when `id` is
     *         unknown or names a param/function
     */
    EntryView findSignal(uint64_t id) const;

#if TETHER_IO_FUNCTIONS_ENABLED
    /**
     * Register a fully annotated function. IDs are unique across all catalogs.
     * @param entry Function descriptor to add; must have a unique ID
     * @return `true` if registered, `false` if the ID already exists
     */
    bool addFunction(FunctionEntry entry);

    /**
     * Total registered function count.
     * @return Number of registered functions
     */
    uint32_t functionCount() const;

    /**
     * Get a page of function descriptors.
     * @param offset Index of the first function to include
     * @param maxCount Maximum number of entries to return
     * @return Up to `maxCount` views starting at `offset`; empty if
     *         `offset` is past the end
     */
    std::vector<FunctionView> functionPage(uint32_t offset, uint32_t maxCount) const;

    /**
     * Find a function by ID.
     * @param id Function ID to look up
     * @return View of the function; converts to `false` when `id` is
     *         unknown or names a param/signal
     */
    FunctionView findFunction(uint64_t id) const;
#endif // TETHER_IO_FUNCTIONS_ENABLED

#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    /**
     * Register a catalog change listener. Returns a handle for removal.
     * @param listener Callback invoked whenever the catalog changes
     * @return Opaque handle to pass to removeChangeListener()
     */
    size_t addChangeListener(CatalogChangeListener listener);

    /**
     * Remove a catalog change listener by handle.
     * @param handle Handle returned by addChangeListener(); unknown
     *        handles are ignored. Blocks until any in-flight invocation
     *        of this listener completes.
     */
    void removeChangeListener(size_t handle);
#endif // TETHER_IO_CATALOG_NOTIFY_ENABLED

    /**
     * Get a monotonically increasing revision counter (incremented on each add).
     * @return Current catalog revision; clients can poll this to detect changes
     */
    uint32_t revision() const { return revision_; }

    /**
     * Remove all params, signals, and functions and notify listeners.
     *
     * WARNING: callers must guarantee no session is executing an entry
     * callback (e.g. stop the io::Server first) — clear() does not wait for
     * in-flight entry reads/writes.
     */
    void clear();

#if TETHER_IO_STREAM_FILTERS_ENABLED
    /**
     * Configure the declarative stream-filter properties supported by this registry.
     * @param definition Filter property to declare; subsequent
     *        validateStreamFilter() calls accept properties matching it
     */
    void defineStreamFilterProperty(FilterPropertyDef definition);
    StreamFilterSchema::Result validateStreamFilter(const FilterProperty& property) const;
#endif
    /**
     * Whether the registry accepts schema-typed stream filters.
     * @return true when stream filter properties may be registered; always
     *         false when the feature is compiled out.
     */
    bool supportsStreamFilters() const;

private:
#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    void notifyChange();
#endif

    mutable std::mutex mutex_;
    // EntryView intentionally contains non-owning pointers. Deque storage
    // keeps those pointers valid when entries are appended dynamically.
    std::deque<ParamEntry>  params_;
    std::deque<SignalEntry> signals_;
#if TETHER_IO_FUNCTIONS_ENABLED
    std::deque<FunctionEntry> functions_;
#endif
    std::map<uint64_t, EntryKind> idMap_; /**< id → kind for fast lookup */
#if TETHER_IO_STREAM_FILTERS_ENABLED
    StreamFilterSchema filterSchema_;
#endif
    uint32_t revision_ = 0;

#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    std::map<size_t, CatalogChangeListener> listeners_;
    size_t nextListenerHandle_ = 1;

    /**
     * In-flight callback counter. `notifyChange` increments this under
     * `mutex_` before invoking listeners outside the lock; `removeChangeListener`
     * waits for it to reach zero before returning, guaranteeing that no
     * in-flight callback can outlive a removed (and potentially destroyed)
     * listener. This prevents use-after-free when a listener captures `this`
     * and the owner is destroyed during `removeChangeListener`.
     */
    mutable std::condition_variable notifyCv_;
    uint32_t notifyInFlight_ = 0;
#endif // TETHER_IO_CATALOG_NOTIFY_ENABLED
};

}} // namespace tether::io
