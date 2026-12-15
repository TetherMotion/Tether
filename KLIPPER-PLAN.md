# Tether klippy parity remediation plan

**Status:** audit-corrected remediation plan; implementation is partial
**Audience:** a junior developer implementing the work without needing to rediscover the architecture  
**Scope:** the `tether_klipper` host-side klippy compatibility layer, its interaction with the Klipper MCU wire-protocol layer, and the boundary to the optional Moonraker-compatible facade

## Contents

1. [Purpose and hard requirements](#1-purpose-and-hard-requirements)
2. [Reference baseline and sources of truth](#2-reference-baseline-and-non-negotiable-sources-of-truth)
3. [Definition of parity](#3-definition-of-100-parity)
4. [Target architecture](#4-architectural-decision-build-host2-then-replace-the-facade)
5. [Dependencies and build system](#5-dependency-plan)
6. [Phased implementation plan](#7-phase-0--parity-inventory-and-executable-acceptance-matrix)
7. [Module coverage and universal implementation recipe](#21-universal-module-implementation-recipe)
8. [Objects, UDS API, migration, testing, and documentation](#22-printer-objects-and-uds-api-parity)
9. [Final acceptance checklist](#28-final-acceptance-checklist)
10. [Appendix A: complete upstream module file index](#appendix-a--complete-upstream-module-file-index)
11. [Appendix B: detailed core implementation notes](#appendix-b--detailed-core-implementation-notes)
12. [Appendix C: initial parity fixtures](#appendix-c--initial-concrete-parity-fixtures)
13. [Appendix D: audited remediation backlog](#appendix-d--audited-remediation-backlog)
14. [Appendix E: false-compatibility traps](#appendix-e--implementation-traps-that-previously-caused-false-compatibility)

---

## 0. Audit correction

This document was originally written as a forward implementation plan. A subsequent audit found substantial host2 code, but also found that the junior developer's `DONE` annotations in the old ticket appendix were unreliable. The authoritative remaining-work list is now Appendix D. Earlier sections are retained as architectural/behavioral guidance, not as evidence that their phases are complete. Do not remove an item from Appendix D unless it has production integration, targeted regression tests, and parity-fixture evidence.

## 1. Purpose and hard requirements

The goal is to make `tether_klipper` a real host-side replacement for native Klipper `klippy`, not merely a parser/status facade. At completion:

1. A valid upstream Klipper `printer.cfg` must either:
   - load and create the same objects/commands/status surface as upstream klippy, or
   - fail at startup with the same kind of explicit configuration error.
2. Unknown config sections/options must never be silently ignored.
3. Unknown G-code commands must never be silently acknowledged as success.
4. Macros must execute real Jinja-style templates with Klipper's `printer`, `params`, `rawparams`, variables, actions, recursion protection, and command renaming semantics.
5. Homing/probing must be driven by MCU-endstop trigger state machines, not software position simulation.
6. Virtual-SD printing must autonomously feed the G-code dispatcher, with correct pause/resume/cancel/error semantics.
7. Toolhead motion must implement Klipper-style move objects, lookahead, junction velocity propagation, print-time buffering, kinematic checks, extruder checks, and step-generation flushing.
8. Printer objects must exist only because corresponding configuration/modules exist, use native names, and expose native-compatible status keys/types.
9. There must be no command that is documented or registered as implemented but is actually a text-only placeholder.
10. No Python interpreter, embedded Python, or runtime Python dependency may be used in `tether_klipper`.

External C/C++ libraries are allowed **only** as dependencies of `tether_klipper`. They must not become dependencies of unrelated Tether components.

---

## 2. Reference baseline and non-negotiable sources of truth

The upstream baseline used for this plan is the clean Klipper checkout at:

```text
/home/uli/dev/Metexon/MetexonKlipperAdapter/klipper
```

Current baseline commit: `ce7002bed` (upstream `master` at the time of analysis).

Before starting, copy or submodule that exact commit to a stable location. Do not track a moving branch while implementing. Recommended:

```text
dependencies/reference/klipper-upstream/   # optional reference checkout, not linked
```

If adding a git submodule is undesirable, document the exact commit and archive checksum in `dependencies/reference/klipper-upstream.VERSION`.

### 2.1 Upstream files that define the behavioral contract

These are the files a developer must read while implementing. The documentation is useful, but the source is authoritative.

| Domain | Upstream files |
|---|---|
| Host lifecycle/object registry | `klippy/klippy.py` |
| Reactor/cooperative scheduling | `klippy/reactor.py` |
| Config parsing/autosave/validation | `klippy/configfile.py` |
| G-code tokenization/dispatch/errors | `klippy/gcode.py` |
| Pin parsing/aliases/chips | `klippy/pins.py` |
| MCU objects/commands/clock/error handling | `klippy/mcu.py`, `klippy/serialhdl.py`, `klippy/clocksync.py`, `klippy/msgproto.py` |
| Host webhooks/UDS API | `klippy/webhooks.py` |
| Toolhead/lookahead/moves | `klippy/toolhead.py` |
| MCU step generation | `klippy/stepper.py`, `klippy/extras/motion_queuing.py`, `klippy/chelper/stepcompress.c`, `klippy/chelper/steppersync.c`, `klippy/chelper/itersolve.c`, `klippy/chelper/trapq.c` |
| Endstop homing | `klippy/extras/homing.py` |
| Probing | `klippy/extras/probe.py`, `klippy/extras/manual_probe.py` |
| Kinematics | `klippy/kinematics/*.py` plus `klippy/chelper/kin_*.c` |
| Macros | `klippy/extras/gcode_macro.py` |
| Virtual SD | `klippy/extras/virtual_sdcard.py` |
| Config documentation | `docs/Config_Reference.md` |
| Command documentation | `docs/G-Codes.md` |
| Status object documentation | `docs/Status_Reference.md` |
| API documentation | `docs/API_Server.md` |

### 2.2 Important legal/licensing decision

Upstream Klipper is GPL-licensed. Tether is dual Apache-2.0/MPL-2.0. A line-by-line translation of upstream Python/C into C++ may legally be a derivative work even if rewritten in another language. Before implementation starts, the project owner must decide and document one of these approaches:

1. **Behavioral reimplementation:** implement from the public documentation and observed behavior, using upstream source only as a semantic reference. Keep copyright/license hygiene notes in the files.
2. **Direct derivative port:** explicitly accept the GPL consequences for the ported portions and combined artifact, add correct copyright/license notices, and do not claim those files are Apache/MPL-only.

This plan intentionally describes **what** must be implemented and points to upstream files. It does not authorize copying upstream code wholesale. Do not skip this decision.

---

## 3. Definition of “100% parity”

“100% parity” must be measurable. For this project it means:

### 3.1 Included

- all upstream core host behavior listed in section 2.1;
- all upstream kinematics modules listed in Appendix A;
- all upstream `extras` modules listed in Appendix A, including prefix/instantiated modules;
- all config sections/options documented in upstream `Config_Reference.md` at the pinned commit;
- all commands those modules can register, including dynamically registered commands and mux commands;
- native object names, object presence, status keys, value types, and update behavior;
- command acceptance, validation, output, error, shutdown, and not-ready behavior;
- virtual-SD lifecycle and print statistics;
- host-generated MCU command sequences and timing semantics to the extent observable in loopback/mock-MCU tests;
- multi-MCU clock synchronization semantics;
- native UDS JSON-RPC endpoints exposed by klippy itself.

### 3.2 Not required for klippy parity

These can remain optional Tether extensions, but must not be represented as native parity:

- bit-for-bit identical floating-point output in every optimized trajectory on every platform;
- Moonraker's full HTTP server, authentication, update manager, power-device control, webcam database, job history, or systemd integration;
- CNC/RS274 commands that upstream Klipper deliberately rejects;
- Tether-specific non-Newtonian extrusion, Pareto planning, posdrive, and autotuning behavior;
- behavior of physical MCU firmware beyond the host-visible wire protocol;
- Python-runtime implementation internals that have no printer-visible meaning in C++ (for example, literally invoking Python's cyclic garbage collector). Config/object/command/status surfaces must still match. Where upstream uses Python asyncio or GC as an implementation detail, provide the equivalent cooperative execution/resource-maintenance behavior in C++ and document the mapping honestly rather than registering a fake Python-specific behavior.

Tether extensions may remain, but they must live behind explicit extension names/configuration and must not change native behavior when native compatibility mode is enabled.

### 3.3 Motion parity tolerance

Exact wall-clock timing is hardware-dependent. Motion parity is therefore defined as:

- identical commanded positions and move segmentation;
- identical constraint decisions and error cases;
- junction/cruise/start/end velocities equal within numerical tolerance (`1e-9` for deterministic unit tests, `1e-6` for integration tests);
- equivalent trapezoid queue contents before step compression;
- generated step times within MCU-clock quantization tolerance;
- no violation of configured velocity/acceleration/kinematic/extruder limits.

Do not use Tether's Pareto planner as the default native Klipper path. It can be an opt-in extension after parity exists.

### 3.4 Extension isolation rules

Tether-specific features may survive, but only behind explicit extension boundaries:

- Pareto/time-energy planning may be an alternate experimental backend, never the implementation used to satisfy native parity tests.
- Tether's non-Newtonian/flow/thermal compensation may expose additional objects, commands, or opt-in hooks, but must not alter native pressure-advance/extruder behavior when those extensions are disabled.
- Posdrive/direct-position-drive commands must be namespaced or documented as extensions and omitted from the native command parity count.
- CNC/RS274 commands that upstream rejects must either be disabled in native-compatibility mode or produce upstream-native errors for native profiles.
- Extension status keys may be added only under Tether-specific objects or clearly namespaced keys; native object schemas used for parity comparisons must not depend on them.

A useful implementation pattern is `NativeKlipperCore` plus composable extension adapters. Do not implement extensions by adding conditionals throughout homing, lookahead, macros, or command parsing.

---

## 4. Architectural decision: build `host2`, then replace the facade

The current implementation is centered on `KlippyInstance`, a large facade/god object in:

```text
include/tether/klipper/klippy/KlippyInstance.hpp
include/tether/klipper/klippy/KlippyInstanceCallbacks.ipp
include/tether/klipper/klippy/KlippyInstanceConfigProcessing.ipp
include/tether/klipper/klippy/KlippyInstanceExtendedCommands.ipp
```

Incremental patching will not scale to 134 upstream modules, correct object lifecycles, and a real toolhead. Implement a new host architecture in parallel, migrate the server endpoints to it, and only then remove or reduce the old facade.

### 4.1 New directory layout

Create:

```text
include/tether/klipper/host/
  Errors.hpp
  Reactor.hpp
  ReactorTask.hpp
  Printer.hpp
  PrinterObject.hpp
  Module.hpp
  ModuleRegistry.hpp
  ConfigFile.hpp
  ConfigWrapper.hpp
  PythonLiteral.hpp
  Pins.hpp
  Mcu.hpp
  McuStepper.hpp
  Endstop.hpp
  Trsync.hpp
  MotionQueuing.hpp
  TrapQ.hpp
  StepCompress.hpp
  IterSolve.hpp
  Move.hpp
  LookaheadQueue.hpp
  Toolhead.hpp
  Kinematics.hpp
  kinematics/*.hpp
  GcodeCommand.hpp
  GcodeDispatch.hpp
  Shlex.hpp
  TemplateEngine.hpp
  GcodeMacro.hpp
  VirtualSdcard.hpp
  StatusTypes.hpp
  modules/*.hpp
src/klipper/host/
  *.cpp
  kinematics/*.cpp
  modules/*.cpp
tests/klipper/host2/
  test_*.cpp
tests/klipper/parity/
  fixtures/
  expected/
```

Do not put these files under `include/tether/klipper/klippy/`; that directory already contains the legacy facade and would make migration ambiguous.

### 4.2 Layering

```text
UDS/HTTP transports
        |
        v
KlippyServer endpoint adapter           (thin translation only)
        |
        v
host::Printer / object registry / event bus
        |
        +--> host::GcodeDispatch
        +--> host::Toolhead
        +--> host modules (extras)
        |
        v
host::MCU / pin / endstop / motion queue abstractions
        |
        v
existing low-level tether::klipper protocol/transports/reliability
```

Rules:

- Only the reactor thread mutates printer/module/toolhead state.
- Implement the native klippy Unix socket with reactor fd callbacks, mirroring upstream `webhooks.py`; do not create a second socket event loop that directly touches printer state.
- HTTP/WebSocket frameworks that already own worker threads (such as Drogon) must marshal work into the reactor with `Reactor::post()`/async completion and must never mutate printer state directly.
- Endpoint handlers translate JSON to host calls and results back to JSON; they do not implement printer behavior themselves.
- Module objects implement both behavior and status. Do not create parallel fake status objects.
- Existing `objects::Stepper` in `include/tether/klipper/objects/Stepper.hpp` is primarily a device-side simulation primitive. Do not use it as the host-side `MCU_stepper` abstraction.

---

## 5. Dependency plan

### 5.1 Jinja-compatible template engine

Use **Jinja2Cpp**, pinned to release `1.3.2` unless a newer stable release has been explicitly reviewed. It is MPL-2.0 licensed. It is much closer to Jinja2 than `pantor/inja`.

Integration requirements:

1. Add it only to the Klipper component build.
2. Prefer an external/system package if present; otherwise use `FetchContent` or a pinned submodule under `dependencies/jinja2cpp`.
3. Disable its tests/examples/install rules when embedded.
4. Link privately to `tether_klipper` variants in `cmake/components/klipper.cmake`.
5. Ensure its bundled/private fmt does not collide with Tether's fmt shim. If necessary, build it as a static private dependency with hidden visibility.
6. Add license notice to the dependency documentation.
7. Before building the macro module, write a small dependency-conformance test binary that verifies the exact Jinja features Klipper users rely on: `{% if %}`/`{% elif %}`/`{% else %}`, `{% for %}` with `loop` variables, nested object lookup, dict/list indexing, slicing such as `printer.toolhead.position[:3]`, arithmetic/comparison/boolean operators, `in` tests, `is defined`, common numeric/string filters, whitespace control, and callable action functions. If any are missing or incompatible, patch/fork Jinja2Cpp before continuing rather than weakening macro compatibility.

Fallback if Jinja2Cpp cannot satisfy Klipper macros even after patching: implement a dedicated small Jinja2-compatible expression/template engine in host2. Do not downgrade to simple string replacement and do not embed Python.

### 5.2 Other dependencies

No additional large dependencies are required. Implement these in-project:

- Python-literal parser for macro variables (`PythonLiteral.hpp`);
- POSIX-shlex-like lexer for extended command parameters (`Shlex.hpp`);
- INI parser matching Python `RawConfigParser` semantics (`ConfigFile.hpp`).

Use existing Glaze only for JSON at the UDS boundary. Do not expose Glaze types inside core modules.

---

## 6. Build-system work

Modify `cmake/components/klipper.cmake`:

1. Keep the existing recursive glob for `src/klipper/host/*.cpp`; the current recursive glob already includes new `.cpp` files under `src/klipper/klippy` only, so explicitly add:

```cmake
"${TETHER_ROOT}/src/klipper/host/*.cpp"
"${TETHER_ROOT}/src/klipper/host/*/*.cpp"
```

2. Add Jinja2Cpp privately to both shared and static variants.
3. Add compile definition `TETHER_KLIPPER_HOST2=1` once the migration starts.
4. Keep legacy code compiling until host2 reaches phase 12. Add option:

```cmake
option(TETHER_KLIPPER_LEGACY_FACADE "Build legacy klippy facade" ON)
```

5. When host2 becomes default, turn the legacy facade off in CI builds but keep it temporarily for migration comparison.

Modify `tests/CMakeLists.txt` so tests in `tests/klipper/host2/*.cpp` are included in `tether_klipper_tests`. They will be picked up automatically only if under `tests/klipper/*.cpp`; because they are in a subdirectory, add an explicit glob or move them flat as `test_klipper_host2_*.cpp`.

Build verification after every phase:

```bash
cmake --build build --target tether_klipper_tests -j8
./build/bin/tests/tether_klipper_tests --gtest_filter='*Host2*:*Parity*'
```

Never use more than `-j8`.

---

## 7. Phase 0 — parity inventory and executable acceptance matrix

Before writing production code, create the compatibility matrix.

### 7.1 Files to create

```text
tests/klipper/parity/README.md
tests/klipper/parity/fixtures/minimal_cartesian.cfg
tests/klipper/parity/fixtures/corexy.cfg
tests/klipper/parity/fixtures/delta.cfg
tests/klipper/parity/fixtures/bed_mesh_probe.cfg
tests/klipper/parity/fixtures/macros.cfg
tests/klipper/parity/fixtures/multi_extruder.cfg
tests/klipper/parity/fixtures/input_shaper_adxl.cfg
tests/klipper/parity/fixtures/full_featured.cfg
tools/klipper_parity/generate_inventory.cpp   # or a C++ test helper
docs/KlipperParityMatrix.md
```

A development-time Python script may optionally regenerate expected data from upstream, but it must not be a runtime dependency and CI must be able to run without it. Prefer committing static expected files.

### 7.2 Matrix rows

For every fixture record:

- config parse result;
- startup error text category if invalid;
- loaded object names;
- registered command names;
- command help keys;
- mux registrations;
- status keys/types for every object;
- output lines for a scripted scenario;
- error lines for invalid commands;
- motion constraint decisions for scripted moves.

### 7.3 Acceptance gate

No phase is complete unless its new matrix rows are marked `PASS`. A row may not be marked pass because a command exists; it must pass behavior/output/status criteria.

---

## 8. Phase 1 — core errors, reactor, printer object model, and threading

### 8.1 Create `include/tether/klipper/host/Errors.hpp`

Implement distinct exception types:

```cpp
class CommandError : public std::runtime_error {};
class ConfigError : public std::runtime_error {};
class PinError : public ConfigError {};
class McuError : public std::runtime_error {};
class ShutdownRequested : public std::runtime_error {};
```

Do not use `std::expected` across module boundaries; native semantics are exception-like and module code will be much clearer if validation errors throw `CommandError`/`ConfigError`.

### 8.2 Create `Reactor` and cooperative tasks

Files:

```text
include/tether/klipper/host/Reactor.hpp
include/tether/klipper/host/ReactorTask.hpp
src/klipper/host/Reactor.cpp
src/klipper/host/ReactorTask.cpp
```

Required API:

```cpp
class Reactor {
public:
    static constexpr double NOW = 0.0;
    static constexpr double NEVER = 9999999999999999.0;

    using TimerCallback = std::function<double(double eventtime)>;

    double monotonic() const;
    TimerHandle registerTimer(TimerCallback cb, double waketime = NEVER);
    void updateTimer(TimerHandle, double waketime);
    void unregisterTimer(TimerHandle);

    void post(std::function<void()>);       // cross-thread safe
    CallbackHandle registerCallback(std::function<void(double)>); // reactor-thread callback
    CallbackHandle registerAsyncCallback(std::function<void(double)>); // cross-thread safe
    FdHandle registerFd(int fd, std::function<void(double)> readCb,
                        std::function<void(double)> writeCb = {});
    void unregisterFd(FdHandle);
    void setFdWake(FdHandle, bool readWake, bool writeWake);
    void pause(double waketime);            // synchronous test helper only
    int run();
    void stop();

    ReactorMutex mutex();
    ReactorPreventPause assertNoPause();
};
```

Implement C++20 coroutine support:

```cpp
template<typename T>
class Completion {
public:
    bool test() const;
    void complete(T value);
    // Awaitable; resumes the waiting coroutine on the reactor thread.
};

template<typename T>
struct Task {
    // standard coroutine promise; captures exceptions and propagates to caller
};

Task<void> runScript(std::string script);
```

Required semantics modeled on upstream `reactor.py`:

- timers execute in waketime order;
- a timer callback returning `NEVER` is one-shot;
- returning a time reschedules it;
- `post()`/async callbacks wake the event loop through a pipe/eventfd;
- file-descriptor readers/writers are integrated into the same poll/select loop as timers, with edge/level behavior chosen so partial writes and repeated reads are not lost;
- `ReactorMutex` is cooperative and FIFO;
- `assertNoPause()` prevents coroutine yields in critical sections;
- exceptions in reactor callbacks invoke printer shutdown, not process termination.

Junior implementation guidance: implement timers and `post()` first with plain callbacks. Add coroutines second. Do not try to implement all module logic while designing coroutines.

### 8.3 Tests

Create `tests/klipper/test_klipper_host2_reactor.cpp` covering:

- timer ordering;
- timer cancellation;
- cross-thread `post()` and async callback ordering;
- pipe fd read/write wake handling, partial-write rearm, and fd unregistration;
- completion wait/wakeup;
- FIFO mutex behavior;
- noPause violation detection in debug builds;
- exception propagation into a recorded shutdown state.

### 8.4 Create `Printer`

Files:

```text
include/tether/klipper/host/Printer.hpp
include/tether/klipper/host/PrinterObject.hpp
include/tether/klipper/host/ModuleRegistry.hpp
src/klipper/host/Printer.cpp
src/klipper/host/ModuleRegistry.cpp
```

Mirror upstream `klippy.py`:

```cpp
class Printer {
public:
    void addObject(const std::string& name, std::shared_ptr<PrinterObject>);
    std::shared_ptr<PrinterObject> lookupObject(const std::string& name); // throws
    std::shared_ptr<PrinterObject> lookupObject(const std::string& name, std::nullptr_t) noexcept;
    std::vector<std::pair<std::string,std::shared_ptr<PrinterObject>>> lookupObjects(std::string_view modulePrefix = {});

    std::shared_ptr<PrinterObject> loadObject(ConfigWrapper& config, const std::string& section);
    void registerEventHandler(std::string event, EventCallback);
    void sendEvent(std::string event, EventArgs args = {});

    void invokeShutdown(std::string msg, StatusMap details = {});
    void invokeAsyncShutdown(std::string msg, StatusMap details = {});
    void requestExit(ExitReason);
    void setRolloverInfo(std::string name, std::optional<std::string> info, bool log = true);
    std::pair<std::string,std::string> stateMessage() const; // message, category
    bool isShutdown() const;
    const StartArgs& startArgs() const;
    Reactor& reactor();
};
```

Exact object-name rules from upstream:

- objects are keyed by full section names such as `output_pin my_pin`, not generic names;
- `lookup_objects(module='mcu')` returns `mcu` plus all keys beginning `mcu `;
- duplicate object names are config errors;
- missing required objects are config errors.

`ModuleRegistry` replaces Python dynamic imports. Register factories by module kind:

```cpp
registerModule("output_pin", ModuleKind::PrefixRequired, factory);
registerModule("bed_mesh", ModuleKind::Singleton, factory);
registerModule("homing", ModuleKind::Support, factory); // loadable support object
```

`Printer::loadObject(config, section, default)` must behave like upstream:

1. Return the existing object if the full section name is already registered.
2. Split the section at whitespace. The first word is the module name.
3. If the section has an instance suffix, use the module's `load_config_prefix` equivalent; if it has no suffix, use its `load_config` equivalent.
4. If the appropriate factory does not exist, return the supplied default when one was supplied; otherwise throw `ConfigError("Unable to load module '<section>'")`-equivalent.
5. Store the newly created object under the full section name before or exactly as upstream semantics require. Be careful with recursive object loading; infinite recursion must produce a controlled error, not stack overflow.
6. A module factory may create auxiliary internal objects but must not register extra printer objects under names upstream would not create.

Some upstream files are support implementation units rather than independently configured modules. Preserve those distinctions instead of exposing everything as a config module.

`PrinterObject` must expose:

```cpp
virtual StatusMap getStatus(double eventtime);
virtual std::pair<bool,std::string> stats(double eventtime);
```

Modules must implement behavior in the same object; delete the old pattern of behavior-less status holders.

---

## 9. Phase 2 — config parser and validation parity

The current parser in `include/tether/klipper/config/ConfigParser.hpp` is not close enough: it drops malformed input, treats unknown sections as warnings, does not implement Python configparser continuation behavior correctly, and does not implement autosave semantics. Leave it for legacy users, but do not use it in host2.

### 9.1 Create `ConfigFile` and `ConfigWrapper`

Files:

```text
include/tether/klipper/host/ConfigFile.hpp
include/tether/klipper/host/ConfigWrapper.hpp
src/klipper/host/ConfigFile.cpp
```

Implement these exact upstream features from `configfile.py`:

1. `RawConfigParser(strict=False, inline_comment_prefixes=(';', '#'))` behavior.
2. Section parsing with duplicate sections/options resolved according to `strict=False` semantics (later definitions win; verify exact behavior with tests).
3. Python configparser multi-line continuation: continuation lines begin with whitespace and become part of the prior option. Preserve newlines in macro bodies exactly as Python configparser exposes them.
4. Inline comments and the upstream pre-strip of `#` comments. Be careful: upstream strips from the first `#` in a line before parsing.
5. `[include spec]` support:
   - resolve relative to including file;
   - support globs;
   - sort glob results;
   - direct missing file is an error;
   - empty wildcard expansion is okay;
   - recursive includes are errors;
   - parse buffered chunks linearly so override ordering matches upstream.
6. CRLF normalization to LF.
7. Preserve section insertion order and option insertion/order semantics needed by `sections()`, `options()`, `get_prefix_sections()`, and deterministic module loading. A plain unordered `std::map` is insufficient unless paired with insertion-order vectors.
8. Autosave block extraction using the exact `SAVE_CONFIG` header.
9. Duplicate stripping between regular config and autosave config.
10. Include-conflict detection for autosave values.
11. `SAVE_CONFIG` atomic write behavior:
    - write temporary file;
    - rename existing config to timestamped backup;
    - rename temporary into place;
    - request restart.

### 9.2 Typed access with use tracking

`ConfigWrapper` must implement upstream methods:

```cpp
get(option, default/sentinel)
getInt(..., minval/maxval)
getFloat(..., minval/maxval/above/below)
getBool(...)
getChoice(...)
getList(...)
getIntList(...)
getFloatList(...)
getPrefixOptions(prefix)
getPrefixSections(prefix)
deprecate(option, optionalValue)
```

Every successful access records `(lowercase_section, lowercase_option) -> typed value` in access tracking unless `note_valid=false`. A default that is actually used is recorded **only when it is not `None`**, matching upstream `_get_wrapper`. This tracking drives both unused validation and `configfile.settings` status.

Implement exact error forms, at least semantically:

- missing required option;
- unparsable option;
- min/max/above/below violation;
- invalid choice;
- invalid list count.

### 9.3 Strict validation

After all modules load, replicate upstream `ConfigValidate::check_unused`:

- every section must correspond to a loaded/valid object or accessed section;
- every option must have been consumed or be an autosave option;
- unknown sections/options throw `ConfigError` and prevent ready state.

### 9.4 Tests

Create `tests/klipper/test_klipper_host2_config.cpp` with cases for:

- comments and inline comments;
- quoted `#` behavior (match upstream even if surprising);
- indented multi-line macro bodies;
- duplicate options;
- include ordering and recursive include errors;
- glob include ordering;
- autosave parse/write round trip;
- unused section and unused option errors;
- min/max/above/below and list parsing errors;
- `configfile.settings` content/type fidelity.

---

## 10. Phase 3 — native G-code command representation and dispatcher

The current `GCodeExecutor` in `include/tether/klipper/klippy/GCodeExecutor.hpp` mixes CNC behavior, callbacks, and silent fallback. Do not extend it for host2. Implement a native dispatcher.

### 10.1 Create `GcodeCommand`

File: `include/tether/klipper/host/GcodeCommand.hpp`

Mirror upstream `GCodeCommand`:

```cpp
class GcodeCommand {
public:
    std::string command() const;
    std::string commandline() const;
    const ParamMap& params() const;
    std::string rawParams() const;
    bool ack(std::optional<std::string> msg = std::nullopt);

    std::string get(std::string name);                    // required
    std::string get(std::string name, std::string def);
    int getInt(... minval/maxval ...);
    double getFloat(... minval/maxval/above/below ...);
};
```

Behavior requirements:

- params remain strings until typed access;
- missing required parameter throws `CommandError` with command line context;
- numeric conversion failure throws;
- range failures throw;
- `ack()` emits exactly one `ok`/`ok msg` only when `need_ack` is true;
- `rawParams` handles leading line numbers and trailing `*checksum` exactly like upstream.

### 10.2 Implement upstream lexical parsing

File: `src/klipper/host/GcodeDispatch.cpp`

Replicate the upstream regex behavior:

```python
args_r = re.compile('([A-Z_]+|[A-Z*])')
parts = args_r.split(line.upper())
```

Implement this exact algorithm:

1. `origline = trim_ascii_whitespace(input_line)`; preserve it as the command line exactly, including lowercase letters and comments.
2. Make a parse copy of `origline`, truncate it at the first `;`, uppercase it, then split it with the equivalent of the capturing regex above. Because the regex captures, Python-style `re.split` yields alternating non-token/token fragments. Return the same alternating vector from the C++ implementation so golden tests can compare it directly.
3. If `join(parts[0:2]) == "N"`, the command is `trim(join(parts[3:5]))`; otherwise it is `trim(join(parts[0:3]))`.
4. Build traditional params from odd/even pairs exactly as upstream: for `i = 1, 3, 5...`, key `parts[i]`, value `trim(parts[i+1])` when present. Do not reject unusual keys at this layer.
5. If no alphabetic parameter text follows commands such as `M117`, the command string can legitimately contain a space (for example `M117 123`). Preserve upstream's special re-dispatch logic for `M117`, `M118`, and `M23` in `cmd_default`.
6. Native Klipper does not validate checksums. A trailing `*digits` is only ignored when extracting raw extended parameters; it is not a CRC acceptance check.

`getRawCommandParameters()` must reproduce upstream exactly:

```cpp
param_start = command.size();
param_end = origline.size();
if uppercase(origline.prefix(command.size())) != command:
    param_start += uppercase(origline).find(command);
    star = origline.rfind('*');
    if star != npos and suffix_after_star_is_all_digits:
        param_end = star;
if origline[param_start] is whitespace:
    ++param_start;
return origline.substr(param_start, param_end - param_start);
```

This preservation of case/spacing is what makes `M117`, `M118`, `M23`, macro `rawparams`, and shlex parsing behave correctly.

Do not use the RS274 lexer. Implement the split manually and add golden tests for:

- `G1 X1 Y2`;
- lowercase input;
- `N123 G1 X1*45`;
- extended commands with underscores;
- `M117 text with spaces and numbers`;
- `M118 text`;
- `M23 filename with spaces`;
- empty/comment-only lines;
- malformed lines.

### 10.3 Implement POSIX shlex subset for extended commands

File: `include/tether/klipper/host/Shlex.hpp`

Required behavior:

- whitespace splitting;
- single and double quotes;
- backslash escaping compatible with POSIX shlex;
- comments `#` and `;`;
- malformed quoting -> `CommandError("Malformed command ...")`;
- split each token at the first `=`;
- uppercase parameter names.

### 10.4 Implement `GcodeDispatch`

Required state and behavior:

- `ready_handlers`, `base_handlers`, active `handlers`;
- pre-ready commands: `M110`, `M112`, `M115`, `RESTART`, `FIRMWARE_RESTART`, `ECHO`, `STATUS`, `HELP`;
- command registration validation from upstream `register_command`;
- unregister/rename support used by macros;
- mux command registration, duplicate validation, and detailed invalid-value errors;
- command help/status map;
- output handlers;
- `run_script` under the cooperative G-code mutex;
- `run_script_from_command` without acks;
- command errors emit `//` context when multiline and `!! firstline`;
- unknown commands emit `// Unknown command:"..."` when ready and errors when not ready;
- upstream special cases for unavailable `M105`, `M21`, heater-off and fan-off commands;
- `M112` invokes shutdown;
- `M115` returns native firmware identification shape;
- `STATUS`, `HELP`, `RESTART`, `FIRMWARE_RESTART` behavior.

### 10.5 Implement `gcode_io`

Native klippy always has a `gcode_io` object even though embedders often interact through webhooks. Implement the equivalent behavior:

- register the configured input file descriptor/PTY with the reactor when one is supplied;
- buffer partial bytes and dispatch complete newline-terminated commands;
- decode input using the same byte/error handling behavior as upstream;
- write response lines to the same output pipe while it is active;
- track `bytes_read` in `stats()`;
- do not block the reactor while waiting for input;
- cleanly deactivate output on write errors.

In embedded use there may be no PTY, in which case the object exists but no fd reader is active. The UDS `gcode/script` path is not a replacement for this object because upstream tests and integrations can exercise both independently.

### 10.6 Remove silent failure

Acceptance tests must prove:

- `executeGcode("DOES_NOT_EXIST")` produces an unknown-command response/error;
- missing required extended parameters produce `!!` errors;
- malformed extended params produce errors;
- invalid mux values produce upstream-style suggestions/options.

---

## 11. Phase 4 — real Jinja macro system

Replace `include/tether/klipper/klippy/GCodeMacro.hpp` for host2. Keep it only for legacy compilation.

### 11.1 Implement Python literal parser

File: `include/tether/klipper/host/PythonLiteral.hpp`

Support the `ast.literal_eval` subset used by Klipper macro variables:

- strings with Python quoting/escapes;
- integers/floats;
- booleans `True`/`False`;
- `None`;
- lists;
- tuples;
- dictionaries;
- nested combinations.

Represent values in a `VariantValue` type that can serialize to JSON/status. Reject non-literals and non-JSON-serializable values exactly as upstream does via `json.dumps`.

### 11.2 Template context

File: `include/tether/klipper/host/TemplateEngine.hpp`

Construct context containing:

- macro `variable_*` values;
- `params`: named command parameters as strings;
- `rawparams`: exact raw suffix;
- `printer`: object status materialization;
- `action_emergency_stop`;
- `action_respond_info`;
- `action_raise_error`;
- `action_call_remote_method`.

For `printer`, implement the upstream `GetStatusWrapper` semantics, not a static snapshot unless the engine integration can prove semantic equivalence:

- lookup is lazy by object name and cached per wrapper;
- the first lookup fixes one event time for the whole render;
- object status is queried under a no-pause guard;
- returned status is deep-copied so template mutation cannot mutate live module state;
- missing/non-status objects raise a template-visible key error;
- `in` and iteration operate over objects that provide `get_status`.

If stock Jinja2Cpp cannot bind such a dynamic object faithfully, patch/fork it or implement the template engine adapter needed for this behavior. Do not silently downgrade to pre-materializing every object if that changes observable behavior; it can invoke expensive or erroneous status methods that a native macro never touches and can alter `in`/iteration behavior.

Implement a central `PrinterGCodeMacro` support object registered as `gcode_macro` when first loaded. It owns the template environment with upstream delimiters (`{%`, `%}`, `{`, `}`), implements `load_template(config, option, default)`, creates the common action/printer context, and is reused by modules outside `[gcode_macro]` — including `virtual_sdcard`, `homing_override`, `gcode_button`, filament sensors, probe activation templates, `delayed_gcode`, `idle_timeout`, and display/menu templates. `load_template` errors must include template name, line number, source line, and upstream-style diagnostic information.

### 11.3 Macro object behavior

Implement upstream `GCodeMacro` semantics:

- object name `[gcode_macro name]` becomes command `NAME` uppercase;
- macro section names with extra whitespace-separated words are config errors;
- `description` controls help text;
- `rename_existing` validation and delayed rename at `klippy:connect`;
- command type mismatch (`traditional` vs extended) is a config error;
- if the command being renamed does not exist at connect time, startup/connect fails with a config error;
- `SET_GCODE_VARIABLE` mux registration with `MACRO=name` where `name` preserves the config spelling used by upstream;
- every `variable_*` option is parsed at config load with Python-literal semantics, stripped of the prefix, deep-copied into the macro's variables, and rejected if not JSON-serializable;
- macro object `get_status()` returns those variables;
- variables copied into template context before action/printer context is added;
- `params` is the traditional command parameter dictionary and `rawparams` is the raw suffix;
- recursion protection using per-macro `in_script` with reliable reset through RAII/finally semantics;
- template syntax errors are config errors with line information;
- render/evaluation errors become command errors;
- rendered output is executed through `run_script_from_command`;
- `action_call_remote_method` logs/consumes webhooks command errors as upstream does rather than accidentally aborting unrelated template evaluation.

### 11.4 Tests

Create fixture `tests/klipper/parity/fixtures/macros.cfg` covering at least:

- `{% if %}`, `{% elif %}`, `{% else %}`;
- `{% for %}` over arrays and printer object fields;
- filters such as `default`, `round`, `int`, `float`, `length`;
- printer object lookup;
- missing object behavior;
- variables and `SET_GCODE_VARIABLE`;
- recursion error;
- macro overriding `M104` or another builtin using `rename_existing`;
- actions;
- multiline output execution ordering.

---

## 12. Phase 5 — pins, MCU, and host-side step generation substrate

### 12.1 Implement pins

File: `include/tether/klipper/host/Pins.hpp`

Mirror upstream `pins.py`:

- chip lookup (`mcu` and named MCUs);
- pin inversion/pullup syntax (`!`, `^`, `~` as upstream specifies);
- pin aliases from `[board_pins]`;
- `duplicate_pin_override`;
- endstop/analog/digital/pwm pin parameter objects;
- exact duplicate-pin errors;
- pin reservation/sharing rules.

### 12.2 Refactor existing low-level MCU protocol into host MCU objects

Reuse but do not blindly keep unchanged:

```text
include/tether/klipper/klippy/KlippyHost.hpp
src/klipper/klippy/KlippyHost.cpp
include/tether/klipper/protocol/*
include/tether/klipper/reliability/*
include/tether/klipper/transport/*
```

Create `host::MCU` in `host/Mcu.hpp` implementing upstream `mcu.py` semantics:

- identify/data dictionary download;
- dynamic command lookup and command tags;
- OID allocation;
- config command accumulation and restart config transmission;
- clock conversion and clock-sync estimation;
- `estimated_print_time`;
- restart methods (`command`, `rpi_usb`, `cheetah` where applicable);
- MCU constants exposure;
- connect/start/stop/error states;
- stats (`bytes_read`, `bytes_write`, retransmits, awake time);
- multi-MCU clock calibration.

The existing zlib-compatible dictionary work must remain mandatory for interoperability.

Use this disposition map for existing code:

| Existing Tether component | Required disposition |
|---|---|
| `protocol/DataDictionary.*`, `CommandTable.*`, `ParameterFormat.*`, `Vlq.hpp`, `MessageBlock.hpp`, `BlockParser.*` | Adapt into host-side message parsing/encoding. Audit every type/tag/encoding rule against `msgproto.py`; do not assume current behavior is complete. |
| `reliability/SerialQueue.*`, `AckMessage.hpp`, `RtoEstimator.hpp`, `SequenceCounter.hpp` | Adapt into the equivalent of `serialhdl.py`. Add exact scheduling, ack wait, retransmission, block parsing, shutdown, and statistics semantics. |
| `transport/*` | Keep as byte-stream implementations. Add a loopback URI/factory needed by tests, but keep transport independent from host state. |
| `clock/ClockSync.hpp`, `McuClock.hpp`, `MultiMcuSync.hpp` | Audit against `clocksync.py` and `mcu.py`. Replace if they do not implement clock-estimation/filtering behavior exactly enough for homing and multi-MCU timing. |
| `klippy/KlippyHost.*` | Split into `host::MCU`, connection/config helper, command wrappers, and serial handler. Do not keep it as one monolithic host/protocol object. |
| `motion/MotionTranslator.hpp`, `MotionDispatcher.hpp` | Do not use as the native Klipper production path. They may remain as opt-in Tether motion research adapters or golden-comparison helpers, but native motion must go through toolhead/trapq/itersolve/stepcompress. |
| `objects/Stepper.*`, `objects/Endstop.hpp`, `objects/Sync.hpp` | Treat primarily as device-side MCU simulation/test infrastructure. Host-side stepper/endstop abstractions need different responsibilities. |
| `klippy/MultiMcuManager.hpp` | Replace with native per-MCU object ownership and primary/secondary clock synchronization. |

### 12.3 Implement trsync/endstop triggering

Files:

```text
host/Endstop.hpp
host/Trsync.hpp
```

Implement:

- MCU endstop registration;
- `home_start`, `home_wait`, `query_endstop`;
- trigger completion objects;
- multi-endstop completion composition;
- timeout/error behavior;
- trigger-time-to-position conversion using stepper history.

### 12.4 Port the motion queue substrate

Implement in C++ the semantics of upstream:

```text
klippy/extras/motion_queuing.py
klippy/chelper/trapq.c
klippy/chelper/stepcompress.c
klippy/chelper/steppersync.c
klippy/chelper/itersolve.c
```

Recommended classes:

```cpp
class TrapQ;             // trapezoid queue/history
class StepCompress;      // compresses step times to queue_step messages
class StepperSync;       // per-MCU synchronization
class SyncEmitter;       // per-stepper emitter
class IterSolve;         // inverse kinematics step-time generation
class MotionQueuing;     // flush policy and drip-mode handling
```

Required exact constants from upstream:

- `BUFFER_TIME_HIGH = 1.0`
- `BUFFER_TIME_START = 0.250`
- `PRIMING_CMD_TIME = 0.100`
- `LOOKAHEAD_FLUSH_TIME = 0.150`
- `BGFLUSH_LOW_TIME = 0.200`
- `BGFLUSH_HIGH_TIME = 0.400`
- `BGFLUSH_SG_LOW_TIME = 0.450`
- `BGFLUSH_SG_HIGH_TIME = 0.700`
- `BGFLUSH_EXTRA_TIME = 0.250`
- `MOVE_HISTORY_EXPIRE = 30.`
- `MIN_KIN_TIME = 0.100`
- `STEPCOMPRESS_FLUSH_TIME = 0.050`
- `SDS_CHECK_TIME = 0.001`
- `DRIP_SEGMENT_TIME = 0.050`
- `DRIP_TIME = 0.100`

Do not approximate the flush logic. It controls whether motion can be streamed without underruns and is central to homing/probing.

### 12.5 Implement host `MCUStepper`

File: `host/McuStepper.hpp`

Mirror upstream `MCU_stepper`:

- rotation distance/steps per rotation/step distance;
- same-MCU validation for step/dir;
- invert direction and step pulse duration;
- step-on-both-edges feature negotiation based on MCU constants;
- `config_stepper`, `reset_step_clock`, `queue_step`, `set_next_step_dir` commands;
- commanded position/mcu position conversion;
- past position lookup through compressed history;
- active callback checks.

### 12.6 Implement config-level steppers and rails

Files:

```text
host/PrinterStepper.hpp
host/Rail.hpp
src/klipper/host/PrinterStepper.cpp
src/klipper/host/Rail.cpp
```

Implement upstream helpers from `klippy/stepper.py`:

1. `PrinterStepper(config, units_in_radians)`:
   - parse `step_pin`/`dir_pin` through `Pins` with inversion support;
   - enforce same-MCU step/dir placement through `MCUStepper`;
   - implement `step_pulse_duration` validation;
   - register the stepper with `stepper_enable`, `force_move`, and `motion_report` support modules exactly as upstream.
2. `parse_step_distance` semantics:
   - `rotation_distance` vs angular/radian mode inference;
   - `microsteps` and `full_steps_per_rotation` validation, including the divisible-by-four rule;
   - nested `gear_ratio` parsing using `:` and `,` separators and multiplication of numerator/denominator pairs;
   - returned steps-per-rotation includes gearing.
3. `GenericPrinterRail` semantics:
   - one or more steppers/endstops per rail;
   - endstop pin lookup including virtual probe endstops;
   - `position_endstop`, `position_min`, `position_max` validation;
   - `homing_speed`, `homing_retract_speed`, `homing_retract_dist`, `second_homing_speed`;
   - inference of `homing_positive_dir` using the upstream quarter-axis rule and explicit error when it cannot infer safe direction;
   - invalid direction/endstop combinations must be config errors.
4. Multi-stepper rail support for additional sections formed by appending digits to the primary section name (for example `[stepper_x1]`, `[stepper_x2]` when the primary is `[stepper_x]`), including shared endstop mapping and multi-endstop homing consistency. Implement upstream `LookupRail` and `LookupMultiRail` behavior distinctly.
5. Rails own configuration and motion-constraint metadata; they do not perform homing directly. Homing remains in the homing state machine.

Add unit tests for every invalid combination upstream rejects. This is an area where silent acceptance creates physically dangerous machine configurations.

---

## 13. Phase 6 — native kinematics and toolhead

### 13.1 Implement kinematic interfaces

Files:

```text
host/Kinematics.hpp
host/kinematics/*.hpp
src/klipper/host/kinematics/*.cpp
```

Interface requirements:

```cpp
class Kinematics {
public:
    virtual std::vector<Rail*> rails() = 0;
    virtual void checkMove(Move&) = 0;
    virtual Coord calcPosition() = 0;
    virtual void setPosition(Coord newpos, std::string homingAxes) = 0;
    virtual void noteZNotHomed() = 0;
    virtual void clearHomingState() = 0;
    virtual StatusMap getStatus(double eventtime) = 0;
};
```

Implement all upstream kinematics:

- `cartesian`
- `corexy`
- `corexz`
- `delta`
- `deltesian`
- `generic_cartesian` including `SET_STEPPER_CARRIAGES`
- `hybrid_corexy`
- `hybrid_corexz`
- `idex_modes` and dual-carriage state save/restore
- `kinematic_stepper`
- `none`
- `polar`
- `rotary_delta`
- `winch`
- `extruder` as an extra-axis implementation, not XYZ kinematics

Each one must implement homed-axis logic, rail limits, `check_move`, inverse position calculation, and stepper kinematics generation. Do not use the simplified `tether::kinematics::KinematicsTransform` as the source of truth; it is mathematically incomplete for parity.

Implement a separate `KinematicsRegistry` mapping the `[printer] kinematics` string to a `load_kinematics(toolhead, config)` factory. Unknown kinematics must produce the upstream-style config error. Do not silently fall back to Cartesian. Kinematics factories are distinct from extras-module factories because upstream loads them through `klippy/kinematics/<name>.py`, not `extras/<name>.py`.

### 13.2 Implement `Move` exactly

File: `host/Move.hpp`

Implement the fields and formulas in upstream `toolhead.py`:

- `axes_d`, `axes_r`, `move_d`, `min_move_t`;
- extrude-only behavior (`is_kinematic_move=false`, high accel);
- `max_start_v2`, `max_cruise_v2`, `delta_v2`, `next_junction_v2`;
- minimum-cruise-ratio pseudo-acceleration fields;
- `limit_speed`, `limit_next_junction_speed`;
- `calc_junction` including approximated centripetal velocity and junction deviation;
- `set_junction` calculating accel/cruise/decel distances and times.

Write algebra tests independent of motion hardware. These are deterministic and should match hand-computed/upstream-generated vectors.

### 13.3 Implement `LookaheadQueue`

Port the backward/forward algorithms exactly:

- backward pass computes reachable start velocities;
- minimum-cruise-ratio logic;
- lazy flushing;
- forward pass propagates cruise velocities;
- queue flush count and `junction_flush` timing.

### 13.4 Implement `Toolhead`

File: `host/Toolhead.hpp`

Required behavior:

- commanded position of arbitrary dimensionality (`x,y,z,e,...` extra axes);
- print-time tracking;
- priming states (`NeedPrime`, `Priming`, main);
- pause/backpressure behavior based on estimated print time;
- `move`, `manual_move`, `dwell`, `wait_moves`;
- `set_position` with trapq position reset and event;
- extra axes add/remove/status;
- drip moves for homing/probing;
- shutdown behavior;
- native status keys: `print_time`, `stalls`, `estimated_print_time`, `extruder`, `position`, `max_velocity`, `max_accel`, `minimum_cruise_ratio`, `square_corner_velocity`, `extra_axes`, plus kinematics-provided keys.

Implement `ToolHeadCommandHelper` exactly. It registers:

- `G4` — dwell in milliseconds from parameter `P`;
- `M400` — wait for current moves to finish;
- `SET_VELOCITY_LIMIT` — update/report `VELOCITY`, `ACCEL`, `SQUARE_CORNER_VELOCITY`, `MINIMUM_CRUISE_RATIO` with upstream validation and six-decimal response formatting;
- `M204` — upstream acceleration compatibility behavior using `S` or minimum of `P` and `T`, including the upstream informational error when neither form is valid.

### 13.5 Extruder object and motion constraints

Implement `klippy/kinematics/extruder.py` semantics:

- pressure advance and smooth time;
- extrude-only velocity/acceleration limits;
- filament cross-section checks;
- minimum extrude temperature;
- max extrude-only ratio errors;
- motion queue synchronization (`SYNC_EXTRUDER_MOTION`);
- `ACTIVATE_EXTRUDER` mux behavior and extruder position handoff/events. Do not implement built-in `T0`/`T1` tool-change commands as native behavior merely because other firmware uses them; upstream uses `ACTIVATE_EXTRUDER` unless a user macro defines `T0`/`T1`;
- past position calculation;
- `SET_PRESSURE_ADVANCE` as both a normal command and an `EXTRUDER` mux;
- `SET_E_ROTATION_DISTANCE` with the exact pinned-upstream name, including mux behavior where upstream provides it;
- correct status keys (`pressure_advance`, `smooth_time`, `motion_queue`).

---

## 14. Phase 7 — `gcode_move` and correct basic motion semantics

Implement upstream `extras/gcode_move.py` rather than the current executor logic.

Required state:

- `last_position`;
- `base_position`;
- `homing_position`;
- absolute/relative XYZ and E modes;
- speed, speed factor, extrude factor;
- coordinate transform hooks used by bed mesh/skew/etc.

Required commands registered directly by `gcode_move`:

- `G0`, `G1`, `G20`, `G21`, `G90`, `G91`, `G92`;
- `M82`, `M83`, `M114`, `M220`, `M221`;
- `SET_GCODE_OFFSET`;
- `SAVE_GCODE_STATE`, `RESTORE_GCODE_STATE`;
- `GET_POSITION`.

Do not register `G4` here: upstream `G4` belongs to `ToolHeadCommandHelper`. Do not register `G2`/`G3` here: upstream arc commands belong to `gcode_arcs`. `G28` belongs to the homing support module; `gcode_move` must nevertheless interact correctly with homing events and position resets.

Critical corrections relative to current Tether behavior:

1. `M221` must actually scale E deltas.
2. `G20` must follow upstream behavior exactly; upstream currently rejects it with “Machine does not support G20 (inches) command.”
3. `G92` changes logical position through base/homing position bookkeeping; it must not redefine physical machine position.
4. `M114` output must use native rounding/formatting.
5. `GET_POSITION` must report mcu, stepper, kinematic, toolhead, gcode, base, and homing positions as upstream does.
6. Only one authority may transform coordinates. Remove the current executor/callback double-transform pattern.

---

## 15. Phase 8 — homing and probing

### 15.1 Homing

Implement `extras/homing.py` semantics:

- rails and multi-stepper endstop coordination;
- `position_endstop`, `position_min`, `position_max` validation;
- positive/negative homing directions;
- retract distance and second homing speed;
- drip-mode motion;
- endstop trigger-time capture;
- stepper-position-at-trigger reconstruction;
- multi-endstop consistency checks;
- probe virtual-endstop support;
- `homing_override`;
- `endstop_phase` support.

The existing `objects/Homing.hpp` and `HomingAxisSimulator` are not sufficient. They may remain for simulation tests, but production homing must use `host::Toolhead::dripMove()` and `host::MCU_endstop` trigger completion.

### 15.2 Probe/manual probe

Implement all behavior in:

```text
extras/probe.py
extras/manual_probe.py
```

Required commands include:

- `PROBE`;
- `QUERY_PROBE`;
- `PROBE_CALIBRATE`;
- `PROBE_ACCURACY`;
- `Z_ENDSTOP_CALIBRATE`;
- `TESTZ`, `ACCEPT`, `ABORT`, `NEXT` as applicable;
- `Z_OFFSET_APPLY_PROBE` and `Z_OFFSET_APPLY_ENDSTOP`. Note that upstream does **not** expose a command literally named `Z_OFFSET_APPLY_DELTA_ENDSTOPS`; on delta printers the same `Z_OFFSET_APPLY_ENDSTOP` command is bound to delta-endstop adjustment logic.

Required behavior:

- multi-probe sampling, median/average selection, retries, lift speed, sample retract distance;
- probe offsets;
- probe-as-endstop through `probe:z_virtual_endstop`;
- session state for manual probe;
- correct abort/cleanup;
- correct `save_config` integration.

No fake probe accuracy data. If there is no physical/virtual probe event source, command startup must fail.

---

## 16. Phase 9 — virtual SD, print lifecycle, pause/resume, and print stats

Implement upstream `extras/virtual_sdcard.py`, `pause_resume.py`, and `print_stats.py` as reactor-native modules.

### 16.1 Virtual SD requirements

- file root handling and path safety;
- file size, position, progress, active/paused state;
- `M20`, `M21`, `M23`, `M24`, `M25`, `M26`, `M27`;
- `SDCARD_PRINT_FILE`, `SDCARD_RESET_FILE`;
- autonomous work handler streaming lines into `GcodeDispatch::runScript`;
- gcode mutex contention behavior;
- error handling and configured `on_error_gcode`;
- correct EOF completion;
- pause state must stop further dispatch;
- cancel/reset must safely interrupt streaming;
- file-position tracking must account for bytes, not line count.

### 16.2 Pause/resume requirements

Implement commands:

- `PAUSE`;
- `RESUME`;
- `CANCEL_PRINT`;
- `CLEAR_PAUSE`.

Integrate with virtual SD, `print_stats`, and user macros. M24/M25 are not substitutes for these commands.

### 16.3 Print stats/display status/exclude object

Implement:

- `print_stats` state (`standby`, `printing`, `paused`, `complete`, `cancelled`, `error` as upstream), durations, filament used, filename;
- `SET_PRINT_STATS_INFO`;
- `display_status` progress/message behavior and `M117`/`M73`;
- `exclude_object` object tracking/commands/status/UDS endpoint where upstream provides it.

Acceptance test: starting a print through `printer/print/start` must execute lines without example-application pumping. The current manual pump in `examples/klipper_http.cpp` must be removed after migration.

---

## 17. Phase 10 — core bed leveling and printer operation modules

Implement these modules before long-tail hardware modules because many real configs depend on them:

```text
bed_mesh, bed_tilt, bed_screws, screws_tilt_adjust, z_tilt,
quad_gantry_level, skew_correction, z_thermal_adjust,
axis_twist_compensation, delta_calibrate,
safe_z_home, idle_timeout, firmware_retraction, gcode_arcs,
manual_stepper, force_move, stepper_enable, extruder_stepper,
tuning_tower, delayed_gcode, save_variables, sdcard_loop
```

For each module, port behavior from the exact upstream file listed in Appendix A. Important non-negotiables:

- no hard-coded Z-tilt/gantry positions; use config;
- bed mesh must perform real probe sequencing and mesh interpolation;
- `BED_MESH_PROFILE` save/load/remove semantics and `SAVE_CONFIG` integration;
- skew correction must integrate with `gcode_move` transform hooks;
- `force_move` uses manual stepper control and correct `SET_KINEMATIC_POSITION`;
- `firmware_retraction` implements `G10/G11`, `SET_RETRACTION`, `GET_RETRACTION` behavior;
- `gcode_arcs` implements real `G2/G3` segmentation and `M73`/pause integration as upstream;
- `delayed_gcode` uses reactor timers;
- `save_variables` persists in the native format/location semantics.

---

## 18. Phase 11 — heaters, fans, sensors, output pins, and safety

Implement thermal and IO semantics in dependency order.

### 18.1 Heater core

Modules:

```text
heaters, heater_bed, heater_generic, verify_heater, homing_heaters,
temperature_sensor, temperature_mcu, temperature_host,
temperature_combined, temperature_probe, thermistor,
adc_temperature, spi_temperature
```

Required behavior:

- sensor polling cadence and conversion;
- heater PWM control loop using MCU clock/time semantics;
- PID/profile behavior;
- minimum/maximum temperature shutdown behavior;
- `can_extrude` state;
- `SET_HEATER_TEMPERATURE`;
- `TEMPERATURE_WAIT` mux behavior and timeout/cancellation semantics;
- `TURN_OFF_HEATERS`;
- `M104/M109/M140/M190` behavior including temperature reports and wait semantics;
- `PID_CALIBRATE` behavior.

The current `objects::Heater` may be reused internally only if its control behavior is adapted to Klipper timing/status; it must not remain a fixed-temperature status stub.

### 18.2 Fans

Modules:

```text
fan, fan_generic, heater_fan, controller_fan, temperature_fan
```

Implement native commands including exact upstream names such as `SET_TEMPERATURE_FAN_TARGET`; do not expose incorrect aliases as native commands.

### 18.3 Sensor families

Implement all modules in the sensor wave listed in Appendix A. Hardware-independent parts must be implemented fully; hardware-dependent parts must generate correct MCU commands and parse real responses. If a physical backend is absent in loopback, use mock MCU responses rather than returning constant values.

### 18.4 Pins/output/servo/buttons/LED

Implement:

```text
output_pin, servo, gcode_button, buttons, multi_pin,
static_digital_output, static_pwm_clock, pwm_tool, pwm_cycle_time,
led, neopixel, dotstar, pca9533, pca9632
```

Commands must affect MCU pin objects or produce explicit startup errors if hardware support is unavailable. No map-only success behavior.

---

## 19. Phase 12 — input shaping, resonance testing, motion report

Implement:

```text
input_shaper, shaper_calibrate, shaper_defs, resonance_tester,
motion_report, motion_queuing, statistics,
adxl345, icm20948, lis2dw, lis3dh, bmi160, mpu9250
```

Requirements:

- correct `SET_INPUT_SHAPER` parameter names (`SHAPER_TYPE_X`, `DAMPING_RATIO_X`, `SHAPER_FREQ_X`, etc.) and validation;
- shaper kinematics wrappers in the step generation path, not just stored parameters;
- accelerometer command muxing and raw data capture;
- resonance test motion sequencing using real toolhead motion;
- measured axes noise and shaper calibration behavior;
- `motion_report` live position/velocity/status fields;
- shutdown on sensor communication errors consistent with upstream.

---

## 20. Phase 13 — TMC drivers, current control, filament sensors, advanced probes, displays, long-tail modules

Implement every remaining upstream module. Do not ship partial command registration.

### 20.1 TMC/current-control wave

```text
tmc, tmc2130, tmc2208, tmc2209, tmc2240, tmc2660, tmc5160, tmc_uart,
ad5206, dac084S085, mcp4018, mcp4451, mcp4728
```

Requirements:

- register decoding/encoding;
- UART/SPI command generation;
- `DUMP_TMC` real register contents;
- `SET_TMC_CURRENT`;
- `SET_TMC_FIELD`;
- initialization error behavior;
- correct per-driver config validation.

### 20.2 Filament wave

```text
filament_switch_sensor, filament_motion_sensor,
tsl1401cl_filament_width_sensor, hall_filament_width_sensor,
palette2
```

Implement runout events, enable/disable, query status, width measurement conversion, logging commands, and all Palette2 commands or explicitly fail startup until complete. Do not leave half-connected command handlers.

### 20.3 Advanced probe wave

```text
bltouch, smart_effector, probe_eddy_current,
load_cell, load_cell_probe, ldc1612, angle
```

Implement probe deployment, debug/store commands, tap calibration, load-cell calibration/tare/read diagnostics, angle calibration/debug access, and virtual endstop integration.

### 20.4 Display/menu wave

Implement upstream display stack:

```text
klippy/extras/display/display.py      # core display support, including
                                      # [display_data], [display_template],
                                      # and [display_glyph] handling
klippy/extras/display/font8x14.py     # font/glyph data support
klippy/extras/display/hd44780.py
klippy/extras/display/hd44780_spi.py
klippy/extras/display/st7920.py
klippy/extras/display/uc1701.py
klippy/extras/display/aip31068_spi.py
klippy/extras/display/menu.py
klippy/extras/display/menu_keys.py
klippy/extras/display/display.cfg     # upstream default display config data
klippy/extras/display_status.py       # separate status/progress module
```

`display_data`, `display_template`, and `display_glyph` are **not** separate upstream Python modules at this baseline; they are config-section families implemented inside `display.py`. Do not invent a different module structure, but do implement those section families fully. Even though many users do not use displays, parity requires them. Template rendering in display modules must use the same template engine/context rules as macros, including the display-specific `render()` behavior described in upstream `Config_Reference.md`.

### 20.5 Remaining utility/hardware modules

Implement:

```text
board_pins, duplicate_pin_override, bus, canbus_ids, canbus_stats,
error_mcu, garbage_collection, aio_executor,
adc_scaled, ads1220, ads131m0x, ads1x1x, aht10, bme280, htu21d,
sht3x, lm75, ds18b20, bulk_sensor, pulse_counter, query_adc,
trigger_analog, sx1509, replicape, samd_sercom,
cs1237, hx71x, ldc1612, temperature_host
```

Some of these are support modules rather than config modules. They still must exist because other modules depend on them.

---

## 21. Universal module implementation recipe

Use this exact recipe for every module. Do not improvise a different pattern.

1. Open the upstream file listed in Appendix A.
2. Identify whether it exports `load_config` or `load_config_prefix`.
3. Register a factory in `ModuleRegistry` under the first word of the section name.
4. Parse every documented config option through `ConfigWrapper`; do not pre-copy raw values into a parallel settings struct.
5. Verify validation by deliberately leaving one unknown option in a fixture; startup must fail.
6. Register the object under the exact full section name.
7. Register commands in the constructor/config connect path exactly as upstream.
8. Register mux commands using exact key/value names.
9. Implement event handlers in the same lifecycle order (`klippy:connect`, `klippy:ready`, shutdown events) as upstream.
10. Implement `get_status()` directly on the module object.
11. Implement `stats()` if upstream defines it.
12. Write at least one positive behavior test and one error/validation test.
13. Add the module to `docs/KlipperParityMatrix.md` only after behavior tests pass.
14. Search the implementation for words like “stub”, “would be”, “simulate”, and “not implemented”. None may remain in production paths.
15. If full implementation depends on another unfinished subsystem, the module factory must throw `ConfigError` rather than register misleading commands.

---

## 22. Printer objects and UDS API parity

### 22.1 Object lifecycle correction

The legacy `setupObjects()` pattern in `KlippyInstance.hpp` must not be carried forward. In host2:

- core objects always present: `configfile`, `gcode`, `gcode_io`, `webhooks`, `pins`, primary `mcu`, and `toolhead` after config processing;
- upstream default modules are always present even without explicit sections: `gcode_move`, `homing`, `idle_timeout`, `statistics`, `manual_probe`, `tuning_tower`, `garbage_collection`, plus default extruder infrastructure created by the toolhead layer. The upstream `statistics` module also creates the `system_stats` object and starts the once-per-second stats fanout timer after ready; implement that behavior rather than merely registering a `statistics` name;
- configured modules create their own objects;
- prefix objects use exact full names;
- no unconfigured probe/fan/LED/TMC/load-cell/menu/palette objects appear merely because the object type exists in the binary.

### 22.2 Status shape tests

For every fixture, compare the object list and status keys against upstream `docs/Status_Reference.md` and the pinned source. Check JSON types exactly:

- arrays must be arrays, not strings;
- floats must remain numeric;
- optional `rpm: null` must be representable;
- object-specific keys must not be replaced by generic placeholders;
- `configfile.settings` must reflect consumed typed config values.

### 22.3 Native klippy UDS endpoints

Implement upstream endpoints only in the klippy core:

- `list_endpoints`
- `info`
- `emergency_stop`
- `register_remote_method`
- `gcode/help`
- `gcode/script`
- `gcode/restart`
- `gcode/firmware_restart`
- `gcode/subscribe_output`
- `objects/list`
- `objects/query`
- `objects/subscribe`
- `pause_resume/cancel`, `pause_resume/pause`, `pause_resume/resume` when module loaded
- `bed_mesh/dump_mesh` when module loaded
- `query_endstops/status` when module loaded

Match upstream framing (`\x03`-delimited JSON messages), request ids, error object shape, notifications, and subscription behavior.

### 22.4 Moonraker separation

Keep Moonraker-compatible endpoints as a separate adapter layer. Do not conflate their semantics with klippy parity. Recommended structure:

```text
src/klipper/klippy/KlippyServer*.cpp       # native klippy UDS adapter
src/klipper/moonraker/*.cpp                # optional compatibility facade
```

Moonraker endpoints may translate to the native core, but fake machine/update/systemd behavior must be explicitly documented as emulation. Klippy parity tests must exercise only the native API.

---

## 23. Migration plan from legacy facade

### Step 1 — isolate

- Treat the following as legacy-only:
  - `GCodeExecutor.hpp` host dispatch parts;
  - `GCodeMacro.hpp`;
  - `VirtualSdcard.hpp`;
  - `KlippyInstance*.ipp`;
  - most `PrinterObjects*.hpp` behavior-less objects.
- Do not delete them immediately; examples/tests still depend on them.

### Step 2 — introduce host2 composition root

Create `include/tether/klipper/host/HostInstance.hpp`:

```cpp
class HostInstance {
public:
    bool loadConfigFile(const std::string& path);
    bool start();
    void stop();
    Reactor& reactor();
    Printer& printer();
    GcodeDispatch& gcode();
};
```

This is the replacement for `KlippyInstance` as a composition root, but it contains almost no behavior itself.

### Step 3 — endpoint migration

Move endpoint behavior in this order:

1. `objects/list`, `objects/query`, `objects/subscribe`;
2. `gcode/script`, `gcode/subscribe_output`;
3. restart/emergency-stop/info;
4. print start/pause/resume/cancel;
5. Moonraker file facade.

At each step, maintain old tests where meaningful but rewrite tests that asserted fake state.

### Step 4 — remove manual virtual-SD pumping

Delete the application-loop pumping logic in `examples/klipper_http.cpp` after virtual SD is reactor-native. The example should only select/start through the API.

### Step 5 — retire legacy facade

When host2 matrix passes:

- set `TETHER_KLIPPER_LEGACY_FACADE=OFF` by default;
- remove unused legacy tests;
- rewrite remaining examples;
- keep only reusable low-level protocol/device/motion primitives.

---

## 24. Immediate bug fixes required during migration

These bugs are small enough that they should be fixed in legacy code only if users depend on it before migration; otherwise they are explicit regression tests in host2:

1. `M221` extrusion scaling ignored.
2. `G20` accepted but not consistently scaled; native rejects it.
3. unknown commands return success.
4. `PROBE` and `QUERY_PROBE` documented but absent.
5. print-start does not select/stream files.
6. coordinate transform appears applied in both executor and callback.
7. `SET_INPUT_SHAPER` reads damping-ratio parameters where shaper-type parameters are expected.
8. object registry contains unconfigured placeholder objects.
9. config parser does not support normal Klipper macro bodies.
10. `M400` does not actually wait for physical motion completion.

Add one regression test per item in host2 regardless of whether legacy is patched.

---

## 25. Testing strategy

### 25.1 Unit tests

Every foundational class needs direct tests:

- config parser;
- Python literal parser;
- shlex parser;
- G-code lexer/parser;
- command dispatch/mux;
- macro render;
- move/junction algebra;
- lookahead;
- trapq/stepcompress;
- clock conversion;
- pin parsing.

### 25.2 Module tests

Every module gets at minimum:

- valid config startup test;
- missing/invalid config test;
- command behavior test;
- status shape test;
- shutdown/error path where upstream defines one.

### 25.3 Loopback/integration tests

Use existing loopback transport and device implementations, but upgrade mocks so they emulate MCU responses/endstop events/timing. Add scenarios:

- startup minimal Cartesian printer;
- CoreXY homing;
- delta config validation;
- bed mesh probe sequence;
- virtual-SD start/pause/resume/cancel;
- input shaping;
- multi-extruder activation;
- multi-MCU clock synchronization.

### 25.4 Differential/golden tests

Create expected outputs from native klippy where practical and commit them. Do not require Python at test runtime.

Suggested golden classes:

1. Config acceptance/rejection corpus.
2. Macro render corpus.
3. Command response corpus.
4. Move algebra vectors.
5. Object status schemas.

### 25.5 Fuzz/property tests

Extend existing fuzz tests:

- malformed config must fail cleanly, never crash;
- malformed G-code must never leave dispatcher in a bad state;
- random macros must not escape recursion/action constraints;
- random move sequences must never produce negative times/NaNs/infs;
- queue_step messages must remain monotonic in MCU clock ordering.

### 25.6 Quality gates in CI

Add checks that fail CI if production host2 code contains:

- `not implemented` in a command path;
- `would be displayed here`;
- `TODO(parity)`;
- unconditional creation of hardware objects absent from config;
- docs claiming a command that is not registered in the matching fixture.

### 25.7 Hardware validation campaign

Loopback tests are necessary but insufficient. Before declaring parity, run a documented hardware campaign:

1. **Upstream MCU firmware control test:** connect host2 to a real board running pinned-version Klipper MCU firmware over serial/USB. Verify identify, config, clock sync, stepping, endstop triggering, ADC input, PWM output, shutdown, and restart recovery.
2. **Tether device backend test:** repeat the same scenarios against `KlipperDevice`/Tether motion backends. Differences must be device-backend bugs or explicitly documented backend limitations, not hidden host emulation.
3. **Homing/probing validation:** use real or electrically simulated endstop inputs. Verify trigger time conversion, retract, second homing, probe accuracy, and timeout behavior.
4. **Multi-MCU validation:** use at least two MCU endpoints with independent clocks. Verify secondary clock synchronization and cross-MCU motion/endstop behavior.
5. **Motion soak:** run representative print files for extended periods and monitor buffer time, retransmits, missed deadlines, step positions, and shutdowns.
6. **I/O validation:** exercise heater PWM, fan PWM, ADC temperature inputs, servos, output pins, and at least one SPI/UART peripheral if available.
7. **Fault injection:** unplug/reset an MCU, corrupt/drop loopback packets, delay responses, force endstop timeout, and verify correct shutdown/error behavior.

Hardware tests need not run in ordinary CI, but their scripts, board configuration, wiring notes, expected results, and last-run results must live under `tests/klipper/hardware/` with an opt-in runner.

---

## 26. Documentation updates

After implementation, update these files:

- `docs/KlipperGcodeCommands.md` — generated from actual registry, not manually inflated;
- `docs/KlipperPrinterObjects.md` — generated/verified object schema reference;
- `docs/KlipperArchitecture.md` — document host2 layering and Moonraker split;
- `docs/KlipperMoonrakerApi.md` — clearly label Moonraker emulation vs klippy parity;
- `AGENTS.md` — update build/test commands if new host2 targets or fixtures are added.

No command may appear in docs unless the parity matrix says it is implemented for at least one fixture configuration.

---

## 27. Recommended implementation order summary

The strict order is important because later systems depend on earlier semantics:

1. legal/licensing decision and pinned reference checkout;
2. parity matrix and fixture skeleton;
3. build scaffolding/dependencies;
4. reactor/task/threading;
5. printer object/event/lifecycle core;
6. config parser/access tracking/autosave/validation;
7. G-code command representation/dispatch/mux/output/errors;
8. Jinja macro engine;
9. pins/MCU/endstop/clock infrastructure;
10. trapq/stepcompress/motion queuing;
11. kinematics/toolhead/extruder/gcode_move;
12. homing/probing;
13. `aio_executor`, then virtual SD/pause/print stats;
14. heaters/fans/basic IO;
15. bed leveling/homing customization;
16. input shaping/resonance;
17. TMC/current control;
18. sensors;
19. advanced probes/filament;
20. displays/menu;
21. all remaining long-tail modules;
22. UDS/object API hardening;
23. legacy migration/removal;
24. documentation generation and final parity audit.

Do not implement long-tail hardware modules before the core substrate exists; doing so will recreate the current placeholder problem.

---

## 28. Final acceptance checklist

The port may be called feature-complete only when every item below is true:

- [ ] All fixture configs either load or fail with matching error categories.
- [ ] Unknown config sections/options always fail startup.
- [ ] Object lists are config-driven and match upstream fixture expectations.
- [ ] Command lists are config-driven and match upstream fixture expectations.
- [ ] No documented command is absent.
- [ ] No registered command is a placeholder.
- [ ] Macro corpus passes without Python.
- [ ] Virtual-SD print executes autonomously through the reactor.
- [ ] `PAUSE`, `RESUME`, `CANCEL_PRINT`, `CLEAR_PAUSE` work.
- [ ] `PROBE` and `QUERY_PROBE` exist and perform real state-machine operations.
- [ ] Homing uses MCU endstop triggers.
- [ ] `M400`/wait moves waits for actual queued motion completion.
- [ ] Lookahead/velocity/junction tests pass.
- [ ] Input shaping affects step generation.
- [ ] TMC dump/current commands use real register state/commands.
- [ ] Native UDS framing/endpoints/subscriptions pass conformance tests.
- [ ] Moonraker emulation is separated and clearly documented.
- [ ] Legacy facade is no longer required for examples or tests.
- [ ] Hardware validation campaign has been executed and results committed.
- [ ] Full `tether_klipper_tests` and `tether_klipper_http_tests` pass after explicit rebuild with `-j8`.

---

## Appendix A — complete upstream module file index

The table below intentionally lists files rather than copying possibly stale command inventories. Command availability is often config- and mux-dependent; use the linked source file and upstream `docs/G-Codes.md` at the pinned commit as the implementation contract.
| Module | Upstream implementation | Prefix instances |
|---|---|---:|
| `ad5206` | `klippy/extras/ad5206.py` | yes |
| `adc_scaled` | `klippy/extras/adc_scaled.py` | yes |
| `adc_temperature` | `klippy/extras/adc_temperature.py` | yes |
| `ads1220` | `klippy/extras/ads1220.py` | no |
| `ads131m0x` | `klippy/extras/ads131m0x.py` | no |
| `ads1x1x` | `klippy/extras/ads1x1x.py` | yes |
| `adxl345` | `klippy/extras/adxl345.py` | yes |
| `aht10` | `klippy/extras/aht10.py` | no |
| `aio_executor` | `klippy/extras/aio_executor.py` | no |
| `angle` | `klippy/extras/angle.py` | yes |
| `axis_twist_compensation` | `klippy/extras/axis_twist_compensation.py` | no |
| `bed_mesh` | `klippy/extras/bed_mesh.py` | no |
| `bed_screws` | `klippy/extras/bed_screws.py` | no |
| `bed_tilt` | `klippy/extras/bed_tilt.py` | no |
| `bltouch` | `klippy/extras/bltouch.py` | no |
| `bme280` | `klippy/extras/bme280.py` | no |
| `bmi160` | `klippy/extras/bmi160.py` | yes |
| `board_pins` | `klippy/extras/board_pins.py` | yes |
| `bulk_sensor` | `klippy/extras/bulk_sensor.py` | no |
| `bus` | `klippy/extras/bus.py` | no |
| `buttons` | `klippy/extras/buttons.py` | no |
| `canbus_ids` | `klippy/extras/canbus_ids.py` | no |
| `canbus_stats` | `klippy/extras/canbus_stats.py` | yes |
| `controller_fan` | `klippy/extras/controller_fan.py` | yes |
| `cs1237` | `klippy/extras/cs1237.py` | no |
| `dac084S085` | `klippy/extras/dac084S085.py` | yes |
| `delayed_gcode` | `klippy/extras/delayed_gcode.py` | yes |
| `delta_calibrate` | `klippy/extras/delta_calibrate.py` | no |
| `display_status` | `klippy/extras/display_status.py` | no |
| `dotstar` | `klippy/extras/dotstar.py` | yes |
| `ds18b20` | `klippy/extras/ds18b20.py` | no |
| `duplicate_pin_override` | `klippy/extras/duplicate_pin_override.py` | no |
| `endstop_phase` | `klippy/extras/endstop_phase.py` | yes |
| `error_mcu` | `klippy/extras/error_mcu.py` | no |
| `exclude_object` | `klippy/extras/exclude_object.py` | no |
| `extruder_stepper` | `klippy/extras/extruder_stepper.py` | yes |
| `fan` | `klippy/extras/fan.py` | no |
| `fan_generic` | `klippy/extras/fan_generic.py` | yes |
| `filament_motion_sensor` | `klippy/extras/filament_motion_sensor.py` | yes |
| `filament_switch_sensor` | `klippy/extras/filament_switch_sensor.py` | yes |
| `firmware_retraction` | `klippy/extras/firmware_retraction.py` | yes |
| `force_move` | `klippy/extras/force_move.py` | no |
| `garbage_collection` | `klippy/extras/garbage_collection.py` | no |
| `gcode_arcs` | `klippy/extras/gcode_arcs.py` | no |
| `gcode_button` | `klippy/extras/gcode_button.py` | yes |
| `gcode_macro` | `klippy/extras/gcode_macro.py` | yes |
| `gcode_move` | `klippy/extras/gcode_move.py` | no |
| `hall_filament_width_sensor` | `klippy/extras/hall_filament_width_sensor.py` | no |
| `heater_bed` | `klippy/extras/heater_bed.py` | no |
| `heater_fan` | `klippy/extras/heater_fan.py` | yes |
| `heater_generic` | `klippy/extras/heater_generic.py` | yes |
| `heaters` | `klippy/extras/heaters.py` | no |
| `homing` | `klippy/extras/homing.py` | no |
| `homing_heaters` | `klippy/extras/homing_heaters.py` | no |
| `homing_override` | `klippy/extras/homing_override.py` | no |
| `htu21d` | `klippy/extras/htu21d.py` | no |
| `hx71x` | `klippy/extras/hx71x.py` | no |
| `icm20948` | `klippy/extras/icm20948.py` | yes |
| `idle_timeout` | `klippy/extras/idle_timeout.py` | no |
| `input_shaper` | `klippy/extras/input_shaper.py` | no |
| `ldc1612` | `klippy/extras/ldc1612.py` | no |
| `led` | `klippy/extras/led.py` | yes |
| `lis2dw` | `klippy/extras/lis2dw.py` | yes |
| `lis3dh` | `klippy/extras/lis3dh.py` | yes |
| `lm75` | `klippy/extras/lm75.py` | no |
| `load_cell` | `klippy/extras/load_cell.py` | yes |
| `load_cell_probe` | `klippy/extras/load_cell_probe.py` | no |
| `manual_probe` | `klippy/extras/manual_probe.py` | no |
| `manual_stepper` | `klippy/extras/manual_stepper.py` | yes |
| `mcp4018` | `klippy/extras/mcp4018.py` | yes |
| `mcp4451` | `klippy/extras/mcp4451.py` | yes |
| `mcp4728` | `klippy/extras/mcp4728.py` | yes |
| `motion_queuing` | `klippy/extras/motion_queuing.py` | no |
| `motion_report` | `klippy/extras/motion_report.py` | no |
| `mpu9250` | `klippy/extras/mpu9250.py` | yes |
| `multi_pin` | `klippy/extras/multi_pin.py` | yes |
| `neopixel` | `klippy/extras/neopixel.py` | yes |
| `output_pin` | `klippy/extras/output_pin.py` | yes |
| `palette2` | `klippy/extras/palette2.py` | no |
| `pause_resume` | `klippy/extras/pause_resume.py` | no |
| `pca9533` | `klippy/extras/pca9533.py` | yes |
| `pca9632` | `klippy/extras/pca9632.py` | yes |
| `pid_calibrate` | `klippy/extras/pid_calibrate.py` | no |
| `print_stats` | `klippy/extras/print_stats.py` | no |
| `probe` | `klippy/extras/probe.py` | no |
| `probe_eddy_current` | `klippy/extras/probe_eddy_current.py` | yes |
| `pulse_counter` | `klippy/extras/pulse_counter.py` | no |
| `pwm_cycle_time` | `klippy/extras/pwm_cycle_time.py` | yes |
| `pwm_tool` | `klippy/extras/pwm_tool.py` | yes |
| `quad_gantry_level` | `klippy/extras/quad_gantry_level.py` | no |
| `query_adc` | `klippy/extras/query_adc.py` | no |
| `query_endstops` | `klippy/extras/query_endstops.py` | no |
| `replicape` | `klippy/extras/replicape.py` | no |
| `resonance_tester` | `klippy/extras/resonance_tester.py` | no |
| `respond` | `klippy/extras/respond.py` | no |
| `safe_z_home` | `klippy/extras/safe_z_home.py` | no |
| `samd_sercom` | `klippy/extras/samd_sercom.py` | yes |
| `save_variables` | `klippy/extras/save_variables.py` | no |
| `screws_tilt_adjust` | `klippy/extras/screws_tilt_adjust.py` | no |
| `sdcard_loop` | `klippy/extras/sdcard_loop.py` | no |
| `servo` | `klippy/extras/servo.py` | yes |
| `shaper_calibrate` | `klippy/extras/shaper_calibrate.py` | no |
| `shaper_defs` | `klippy/extras/shaper_defs.py` | no |
| `sht3x` | `klippy/extras/sht3x.py` | no |
| `skew_correction` | `klippy/extras/skew_correction.py` | no |
| `smart_effector` | `klippy/extras/smart_effector.py` | no |
| `spi_temperature` | `klippy/extras/spi_temperature.py` | no |
| `static_digital_output` | `klippy/extras/static_digital_output.py` | yes |
| `static_pwm_clock` | `klippy/extras/static_pwm_clock.py` | yes |
| `statistics` | `klippy/extras/statistics.py` | no |
| `stepper_enable` | `klippy/extras/stepper_enable.py` | no |
| `sx1509` | `klippy/extras/sx1509.py` | yes |
| `temperature_combined` | `klippy/extras/temperature_combined.py` | no |
| `temperature_fan` | `klippy/extras/temperature_fan.py` | yes |
| `temperature_host` | `klippy/extras/temperature_host.py` | no |
| `temperature_mcu` | `klippy/extras/temperature_mcu.py` | no |
| `temperature_probe` | `klippy/extras/temperature_probe.py` | yes |
| `temperature_sensor` | `klippy/extras/temperature_sensor.py` | yes |
| `thermistor` | `klippy/extras/thermistor.py` | yes |
| `tmc` | `klippy/extras/tmc.py` | no |
| `tmc2130` | `klippy/extras/tmc2130.py` | yes |
| `tmc2208` | `klippy/extras/tmc2208.py` | yes |
| `tmc2209` | `klippy/extras/tmc2209.py` | yes |
| `tmc2240` | `klippy/extras/tmc2240.py` | yes |
| `tmc2660` | `klippy/extras/tmc2660.py` | yes |
| `tmc5160` | `klippy/extras/tmc5160.py` | yes |
| `tmc_uart` | `klippy/extras/tmc_uart.py` | no |
| `trigger_analog` | `klippy/extras/trigger_analog.py` | no |
| `tsl1401cl_filament_width_sensor` | `klippy/extras/tsl1401cl_filament_width_sensor.py` | no |
| `tuning_tower` | `klippy/extras/tuning_tower.py` | no |
| `verify_heater` | `klippy/extras/verify_heater.py` | yes |
| `virtual_sdcard` | `klippy/extras/virtual_sdcard.py` | no |
| `z_thermal_adjust` | `klippy/extras/z_thermal_adjust.py` | no |
| `z_tilt` | `klippy/extras/z_tilt.py` | no |

| Kinematics | Upstream implementation |
|---|---|
| `cartesian` | `klippy/kinematics/cartesian.py` |
| `corexy` | `klippy/kinematics/corexy.py` |
| `corexz` | `klippy/kinematics/corexz.py` |
| `delta` | `klippy/kinematics/delta.py` |
| `deltesian` | `klippy/kinematics/deltesian.py` |
| `extruder` | `klippy/kinematics/extruder.py` |
| `generic_cartesian` | `klippy/kinematics/generic_cartesian.py` |
| `hybrid_corexy` | `klippy/kinematics/hybrid_corexy.py` |
| `hybrid_corexz` | `klippy/kinematics/hybrid_corexz.py` |
| `idex_modes` | `klippy/kinematics/idex_modes.py` |
| `kinematic_stepper` | `klippy/kinematics/kinematic_stepper.py` |
| `none` | `klippy/kinematics/none.py` |
| `polar` | `klippy/kinematics/polar.py` |
| `rotary_delta` | `klippy/kinematics/rotary_delta.py` |
| `winch` | `klippy/kinematics/winch.py` |

| Display module | Upstream implementation |
|---|---|
| `aip31068_spi` | `klippy/extras/display/aip31068_spi.py` |
| `display` | `klippy/extras/display/display.py` |
| `font8x14` | `klippy/extras/display/font8x14.py` |
| `hd44780` | `klippy/extras/display/hd44780.py` |
| `hd44780_spi` | `klippy/extras/display/hd44780_spi.py` |
| `menu` | `klippy/extras/display/menu.py` |
| `menu_keys` | `klippy/extras/display/menu_keys.py` |
| `st7920` | `klippy/extras/display/st7920.py` |
| `uc1701` | `klippy/extras/display/uc1701.py` |

---

## Appendix B — detailed core implementation notes

This appendix expands the phases above into implementation-level checklists. When this document and upstream source disagree, the pinned upstream source wins.

### B.1 Exact klippy lifecycle to reproduce

Implement this sequence in `host::HostInstance`:

1. Create reactor.
2. Create `Printer` with start args containing at least config path, API socket path, start reason, and optional debug input/output settings.
3. Add early objects in upstream order:
   - `gcode`
   - `gcode_io`
   - `webhooks`
4. At reactor startup, call the equivalent of `_connect()`.
5. In `_connect()`:
   1. create/register `configfile`;
   2. parse main config and all includes/autosave state;
   3. call the equivalent of `pins.add_printer_objects(config)`;
   4. call the equivalent of `mcu.add_printer_objects(config)` — this must create `[mcu]` and `[mcu name]` objects before other modules can resolve pins;
   5. iterate `config.get_prefix_sections('')` **in configuration order** and call `loadObject(section, default=nullptr)` for each section. Match upstream exactly here: absence of an extras module during this first pass is not immediately fatal because sections such as `[printer]` are consumed by core objects rather than loaded as extras; unused-section validation below is what rejects truly unknown sections. An explicit dependency lookup without a default must throw `ConfigError` when the module/object is missing;
   6. call the equivalent of `toolhead.add_printer_objects(config)` only after the config-section pass. This must create `toolhead`, register its command helper, create default extruder objects, and load the upstream default modules `gcode_move`, `homing`, `idle_timeout`, `statistics`, `manual_probe`, `tuning_tower`, and `garbage_collection` even when they have no explicit config section;
   7. validate unused sections/options;
   8. send `klippy:mcu_identify`;
   9. invoke every `klippy:connect` callback in registration order unless state changed;
   10. set state to `Ready` only after successful connect;
   11. invoke every `klippy:ready` callback under a no-pause guard.
6. Config errors must produce a restart-required error state, not a crash.
7. Protocol/MCU errors must produce MCU error state and `klippy:notify_mcu_error` notification details.
8. `invoke_shutdown` must:
   - be idempotent;
   - set shutdown state/message;
   - invoke `klippy:shutdown` handlers while catching/logging individual failures;
   - invoke `klippy:analyze_shutdown` handlers with message/details.
9. On reactor exit:
   - if result is `firmware_restart`, send `klippy:firmware_restart`;
   - always send `klippy:disconnect`.

`RESTART` and `FIRMWARE_RESTART` are lifecycle operations, not formatted responses. Implement enough host process/session management for them to cause the same logical exit/reload behavior. In an embedded library this can mean stopping the current `HostInstance` and asking the owning application to recreate it; expose that explicitly through a restart callback rather than pretending success internally.

### B.2 MCU command infrastructure checklist

Implement these upstream concepts in `host::MCU` instead of exposing raw protocol calls directly:

1. **Message parser and dynamic dictionary**
   - Parse identify response and compressed/uncompressed dictionary exactly as `msgproto.py` does.
   - Build command/response IDs, field types, parameter encoders, output tags.
   - Validate protocol version/constants.
   - Treat malformed dictionary/protocol mismatch as protocol error.

2. **Serial queue semantics**
   - Reliable ordered message transmission.
   - sequence numbers, acks, retransmission, negative-ack recovery.
   - clock-scheduled commands use `minclock`/`reqclock` rules.
   - shutdown/reset messages have upstream priority behavior.
   - A dedicated serial I/O/threading layer is acceptable and often necessary for latency, but every parsed response/callback that touches printer state must be marshaled onto the reactor thread. Locking shared printer state from the serial thread is prohibited.

3. **Command wrappers**
   - `CommandWrapper::send()` / `send_wait_ack()`.
   - `CommandQueryWrapper` with retry and timeout behavior.
   - async long-lived response subscriptions with OID filtering.
   - dummy responses only in debug/file-output mode.

4. **Clock conversion**
   - Implement clock synchronization estimation from `clocksync.py`.
   - Implement `clock_to_print_time`, `print_time_to_clock`, `estimated_print_time`, `seconds_to_clock`, `clock_to_seconds`.
   - Multi-MCU time conversion uses each MCU's own calibration.

5. **Configuration lifecycle**
   - config callbacks append commands before connection finalization;
   - `add_config_cmd(cmd, is_init=False, on_restart=False)` ordering semantics;
   - `finalize_config` sends correct `finalize_config` command/crc;
   - restart config commands are retransmitted on MCU restart;
   - MCU reset during active use triggers host shutdown/error behavior.

6. **MCU status/stats**
   - expose upstream keys for version, build versions, constants, frequency, task count, stats counters.
   - implement `mcu` prefix objects for multiple MCUs.

7. **Pin and bus objects**
   - digital output setup/write scheduling/cycle-time/max-duration semantics;
   - ADC setup/sample callback and query command behavior;
   - PWM setup/write scheduling;
   - endstop query registration;
   - MCU SPI objects with shared-bus configuration, chip-select handling, transfer commands, response parsing, and error propagation;
   - MCU I2C objects with address/speed/bus configuration, write/read commands, response parsing, and error propagation;
   - exact error when a pin is used in incompatible modes or when multiple consumers require incompatible bus configuration.

### B.3 Endstop/trsync implementation checklist

Use upstream `mcu.py` `MCU_trsync`/`MCU_endstop` and `chelper/trdispatch.c` as the semantic contract.

Required state machine:

1. Allocate one trsync OID per logical trigger group.
2. Configure `config_trsync` and restart-time `trsync_start`.
3. Register steppers that must stop when trigger fires.
4. On `home_start`:
   - compute home end clock;
   - configure trigger timeout/reporting;
   - send `stepper_stop_on_trigger` for each stepper;
   - re-arm trigger.
5. On endstop state response:
   - decode trigger reason/end clock;
   - complete homing waiters;
   - distinguish endstop hit, host request, past end time, communications timeout.
6. `home_wait` returns whether all relevant trsyncs triggered and enforces timeout.
7. Convert trigger clock to print time and then to commanded stepper position using past step history.

A purely simulated implementation is acceptable only behind `MockMCU` in tests. Production host paths must send the same protocol commands.

### B.4 TrapQ/step-generation implementation notes

Implement these as deterministic data structures first, before wiring to hardware.

#### TrapQ

A move contributes up to three trapezoid entries:

1. acceleration from start velocity to cruise velocity;
2. constant cruise;
3. deceleration from cruise velocity to end velocity.

Each entry must carry start time, duration, acceleration, start position/velocity, and the move coordinate payload needed by inverse kinematics. Preserve history entries because homing, past-position queries, input shaping, and extruder calculations depend on them.

#### IterSolve

For each stepper, inverse kinematics is a scalar function:

```text
position(t) = f(move coordinates at time t)
```

Generate step times by solving for the next half-step boundary. Upstream uses carefully bounded iterative bracketing/Newton-like methods in `itersolve.c` and per-kinematics functions in `kin_*.c`. Port the mathematical behavior exactly; do not approximate positions by fixed time sampling.

#### StepCompress

Compress exact step times into MCU `queue_step` runs represented by:

```text
interval, count, add
```

Respect MCU max scheduling duration, minimum step durations, direction-change filtering, step-on-both-edges behavior, and maximum compression error (`MAX_STEPCOMPRESS_ERROR = 0.000025`). Maintain history sufficient for `find_past_position`.

#### Flush policy

Implement both normal background flushing and homing/probing drip mode. The drip mode behavior in `motion_queuing.py` is not optional: without it, endstop triggering can race ahead of actual motion.

### B.5 Toolhead/lookahead implementation notes

The developer should first implement pure algebraic tests before connecting MCU output.

1. Construct moves from `(start_pos, end_pos, speed, accel)` using upstream `Move` formulas.
2. Validate junction velocity equations with independently calculated examples.
3. Verify backward lookahead propagation over chains of zero-end-velocity moves.
4. Verify minimum-cruise-ratio behavior.
5. Verify lazy flush behavior and `junction_flush` timing.
6. Verify forward cruise propagation after backward processing.
7. Verify zero-distance and zero-time move filtering.
8. Verify extrude-only high-accel behavior.
9. Verify kinematic `check_move` errors are raised before queue mutation.
10. Verify toolhead positions only mutate after the move is accepted.

Do not couple these tests to wall-clock time. Use virtual print times.

### B.6 Homing sequence pseudocode

The implementation should structurally match upstream `PrinterHoming`/`Homing`/`HomingMove`:

```cpp
Task<void> homeRails(rails, forcepos, homingAxes) {
    // Perform all setup/cleanup with RAII guards so the homing notification
    // and toolhead state are restored correctly on every error path.
    notifyHomingStart(forcepos, homingAxes);
    for (rail : rails) rail.verifyNoProbeHoming();

    for each rail:
        validate endstop positions and directions;
    if any Z unhomed: kinematics.noteZNotHomed();

    auto homingMove = makeHomingMove(forcepos, rails);
    co_await homingMove.homeNoDripMode(forcepos, speed, probePos=true, verify=false);
    co_await homingMove.homeNoDripMode(retractpos, retractSpeed, probePos=false, verify=false);
    if secondHomingSpeed > 0:
        co_await homingMove.homeNoDripMode(forcepos, secondSpeed, probePos=true, verify=true);

    setHomedPosition(kinematics.calcPosition(), homingAxes);
}
```

Individual `homingMove` logic must use `toolhead.dripMove`, endstop trigger completion, trigger-time-to-position conversion, multi-endstop verification, and retract cleanup. Do not implement this as “set simulated axis to endstop over time”.

### B.7 Virtual-SD state-machine notes

Implement the upstream work handler as a coroutine:

```cpp
Task<void> workHandler() {
    while (active()) {
        co_await dispatcher.mutex();
        auto line = nextLine();
        if (!line) {
            if eof: finishPrint();
            continue;
        }
        try {
            co_await dispatcher.runScript(*line, /*fromCommand=*/false);
        } catch (CommandError& e) {
            cancelPrint();
            runErrorGcode(e);
        }
    }
}
```

Important upstream details that the simplified pseudocode must not obscure:

- open the file in binary/unbuffered mode through `aio_executor` so filesystem latency does not block the reactor; wrapped blocking file methods must complete back on the reactor;
- read chunks of 8192 bytes, split on `\n`, prepend any partial line from the prior chunk, retain the trailing partial line for the next chunk, and use the completed lines as a stack in file order;
- before dispatching a line, check whether another user of the cooperative G-code mutex is pending and pause briefly rather than starving host-issued commands;
- set `cmd_from_sd` around each dispatch so commands such as `SDCARD_RESET_FILE` can reject recursive/unsafe use exactly as upstream;
- update byte positions from encoded line length plus upstream's newline accounting, and support intentional position override through `set_file_position`/seek logic;
- at EOF close the file, emit `Done printing file`, and notify print-stats completion;
- on command error, render/run `on_error_gcode` and notify print-stats error with the command error message;
- pause/resume/cancel must stop or restart the reactor work timer safely, including when the work handler is currently paused inside the dispatcher;
- print start validates file presence/size/extension rules as upstream, opens the selected file, notes print start, and schedules the work handler — no external pump;
- implement `M28`/`M29`/`M30` as upstream command errors rather than omitting them or silently accepting them;
- stats and debuginput-exit behavior must match upstream because batch tests depend on them.

### B.8 Macro implementation traps

1. Klipper passes command parameters as strings. `params.X|int` conversion happens inside Jinja, not before.
2. `rawparams` must preserve capitalization/spacing exactly after command extraction.
3. A macro variable can be a list/dict/number/bool/null; do not stringify it.
4. Macro rendering happens per invocation, so changing variables/printer status affects the next invocation.
5. `action_raise_error` aborts rendering and command processing.
6. Recursion is per macro object, not global.
7. Macro body lines are executed as a single script after rendering; they are not streamed one line at a time with independent acks.
8. Jinja whitespace behavior matters for whether blank lines are emitted, but blank lines are harmless to the dispatcher; still preserve them in golden tests.
9. Missing object lookup must produce a template error, not silently empty status.
10. `printer` status values must be snapshots at a consistent event time during a render.

### B.9 Pin/config traps

1. Object names are case-sensitive section names; option names are normalized consistently with Python configparser.
2. `[output_pin my_pin]` object key is exactly `output_pin my_pin`; do not strip the module prefix.
3. MCU aliases can be named (`mcu z`) and affect pin lookup.
4. Endstop pin inversion affects both digital state interpretation and homing direction errors.
5. `position_endstop` is in rail coordinate space, not arbitrary Cartesian coordinates.
6. `homing_positive_dir` defaults are derived from endstop position/min/max relationships, not always false.
7. Config options can be deprecated rather than invalid. Implement `ConfigWrapper::deprecate` so old upstream configs behave correctly.

### B.10 Exact toolhead state machine notes

The following is an implementation-oriented restatement of upstream `toolhead.py`. Use it together with the pinned source; do not substitute a simpler “queue and dispatch immediately” design.

#### Move construction

For start position `sp`, end position `ep`, and requested speed:

1. `axes_d[i] = ep[i] - sp[i]`.
2. Cartesian move distance is the Euclidean norm of `axes_d[0:3]`.
3. If that norm is below `1e-9`, treat the move as extrude/extra-axis-only:
   - X/Y/Z end positions are forced equal to start positions;
   - move distance is the largest absolute extra-axis delta;
   - acceleration is effectively unlimited (`99999999.9`);
   - velocity is not clamped by XYZ `max_velocity` in the same way;
   - `is_kinematic_move = false`.
4. Otherwise clamp speed to `max_velocity` and compute `axes_r = axes_d / move_d`.
5. `min_move_t = move_d / velocity`.
6. Track squared velocities. `delta_v2 = 2 * move_d * accel` is the maximum squared-velocity change possible over the move.
7. `limit_speed(speed, accel)` lowers cruise speed/acceleration and recomputes `min_move_t`, `delta_v2`, and minimum-cruise pseudo-acceleration distance.

#### Junction calculation

For adjacent kinematic moves:

1. Candidate junction speed is limited by both moves' cruise speeds, the previous move's `next_junction_v2`, acceleration reachable within the previous move, and every active extra-axis constraint.
2. Compute the cosine of the negative direction change from XYZ unit direction vectors.
3. Compute half-angle sine/cosine terms. When nonzero, derive the junction-deviation radius ratio `sin(half)/(1-sin(half))`.
4. Limit junction speed by both moves' junction-deviation allowances and by centripetal caps proportional to quarter tangent and available acceleration distance.
5. Store both the normal max start velocity and the minimum-cruise-ratio-constrained start velocity.
6. Non-kinematic moves adjacent to kinematic moves do not get smoothed junction velocity.

`set_junction(start_v2, cruise_v2, end_v2)` must derive acceleration/cruise/deceleration distances from trapezoid kinematics, then derive segment times using average velocities. Protect numerically degenerate cases exactly as upstream behavior does; do not emit negative durations or NaNs.

#### Lookahead flushing

Maintain a queue of unprocessed moves. When adding a move:

1. Calculate its junction relative to the previous queued move.
2. Subtract its minimum move time from `junction_flush`.
3. Request lazy processing once enough future motion is queued.

The backward pass starts with zero end velocity after the final move and walks toward the first move. At each move it computes:

- the start velocity reachable from the following move plus current acceleration distance;
- the minimum-cruise-ratio start velocity;
- whether the move can accelerate, decelerate, or both;
- a peak cruise velocity candidate;
- how many moves can be flushed lazily without preventing later junction optimization.

The forward pass propagates cruise velocity through moves that cannot accelerate and finalizes `(start, cruise, end)` velocities. Do not simplify this to independent trapezoids per move.

#### Print-time and buffering

Important state transitions:

- `NeedPrime`: no synchronized print-time pipeline is active.
- `Priming`: lookahead exists but the host is waiting until enough buffer/time is available.
- empty string/main: moves are being committed to trapq and step generation.

When first committing moves after priming, calculate print time as the maximum of estimated MCU print time plus `BUFFER_TIME_START` and the motion queue's step-generation restart time. Emit `toolhead:sync_print_time` when advancing the synchronized time.

Commit each finalized move at `next_move_time`, incrementing by `accel_t + cruise_t + decel_t`. Invoke move timing callbacks with the move end time. Then advance toolhead print time and notify motion queuing so background step generation flushes.

`_check_pause()` must pause the cooperative script execution when the host is further than `BUFFER_TIME_HIGH` ahead of the MCU, clamping pauses to the upstream range. It must also yield in some non-paused cases to avoid starving other reactor work. This is why a coroutine-capable dispatcher is mandatory.

#### Waiting and dwell

- `dwell(delay)` flushes lookahead, extends print time, and participates in pause/backpressure.
- `wait_moves()` flushes lookahead and cooperatively waits until the MCU estimated print time catches up with queued print time or shutdown/file-output mode prevents waiting.
- `M400` maps directly to `wait_moves()`. A depth-counter reset is not an implementation.
- `flush_step_generation()` must flush lookahead and all queued step generation before operations that mutate position, rotation distance, shaper state, or similar time-dependent kinematic state.

#### Drip moves

Drip mode exists because homing/probing must stop as soon as an endstop triggers. Implement the upstream sequence:

1. Validate move kinematics.
2. Dwell for the maximum kinematic flush delay so movement cannot begin before the nominal start.
3. Flush existing lookahead.
4. Load only the drip move into trapq.
5. Ask motion queuing to stream step generation in small time segments until the trigger completion fires.
6. Wipe unexecuted trapq remnants after completion.

Do not implement drip moves by pre-uploading an entire homing move.

### B.11 Minimum move/lookahead test vectors

Implement these deterministic tests before any MCU integration. Values here are algebraic expectations, not hardware timings:

1. **Single trapezoid:** one Cartesian move from rest to rest with enough distance to reach cruise. Verify positive accel/cruise/decel times and total distance conservation.
2. **Triangular move:** short move from rest to rest that cannot reach configured cruise. Verify cruise velocity is the triangular peak and cruise time is zero within tolerance.
3. **Collinear chain:** several same-direction moves should retain nonzero junction speeds consistent with acceleration constraints rather than stopping at every segment.
4. **Right angle:** junction speed must be limited by junction deviation/square-corner behavior.
5. **Reversal/degenerate angle:** verify the exact upstream junction calculation for opposite-direction and near-opposite-direction moves, including half-angle numerical edge cases; do not substitute what seems physically intuitive if upstream differs.
6. **Extrude-only move:** X/Y/Z positions unchanged, high pseudo-acceleration behavior active, and extruder constraints enforced.
7. **Lazy flush:** verify flushing a prefix does not destroy the ability of the following queued move to accelerate correctly.
8. **Extra-axis constraint:** an extruder or additional axis must reduce junction velocity when its instantaneous-corner/constraint calculation requires it.
9. **Dwell:** no motion is appended, but print time advances by exactly the requested delay after prior moves complete.
10. **Invalid move:** kinematic/extruder rejection must leave commanded position and lookahead unchanged.

Use independent math or pinned upstream-generated vectors for expected values. Do not assert only that “a move was dispatched”.

### B.12 Native webhooks/UDS protocol details

Implement these wire details exactly; do not infer them from the existing broad Tether endpoint layer.

1. **Framing:** each request/response/notification is one compact JSON object followed by byte `0x03`. Received data may contain partial frames and multiple frames per read. Preserve partial data across reads.
2. **Request shape:** top-level object with optional `id`, required string `method`, and object `params` defaulting to `{}`. Non-object/mistyped requests are logged and ignored, not fatal.
3. **Response shape:** if `id` is absent, no response is sent. Otherwise send `{"id": id, "result": ...}` or `{"id": id, "error": {"error":"WebRequestError","message":"..."}}`. A handler that never calls `send` defaults to `{}`.
4. **Socket lifecycle:** Unix-domain stream socket, nonblocking accept/read/write, remove stale socket path before bind, close clients on `klippy:disconnect`, and close unresponsive clients after the upstream blocking-count interval.
5. **Write backpressure:** if a send would block, retain the remainder, wake the fd for write, and resume read wake when drained. Do not spin or drop data.
6. **Endpoint registration:** duplicate endpoint registration is an error. Implement mux endpoints with one fixed key, duplicate-value validation, default mux value support, and upstream invalid-value errors.
7. **`list_endpoints`:** returns the currently registered endpoint names. This is dynamic, so the list grows as modules load.
8. **`info`:** preserve the upstream key set as closely as possible. `python_path` is inherently Python-specific in upstream; because this implementation must not embed Python, report a deliberate documented value (preferably empty string or host executable path) while preserving the key for client compatibility. Do not claim it is a real Python interpreter path.
9. **`register_remote_method`:** store per-client response templates; `call_remote_method` sends merged template plus `params`, prunes closed clients, and raises command errors when no active connection exists.
10. **`gcode/subscribe_output`:** forward every output line to subscribed clients using their response templates under `params.response`.
11. **Object query/subscription:** validate object names and optional string-list field filters. `objects/query` returns one complete snapshot. `objects/subscribe` immediately returns a snapshot and then sends diffs every `0.25` seconds. If a field list is `null`, infer and retain all currently present keys. Missing objects/fields serialize as empty maps or JSON null exactly as upstream logic produces.
12. **No pause during status fanout:** collect statuses for all subscribers at one event time under a no-pause guard so subscribers observe consistent state.

Add conformance tests with raw socket bytes, including two frames in one read, a frame split across reads, absent `id`, malformed JSON/type errors, backpressure, close cleanup, and subscription diffs.


### B.13 Batch/debug input-output modes

Native klippy has noninteractive modes that are useful both for compatibility and for deterministic parity testing. Implement them rather than treating interactive serial/UDS operation as the only mode:

1. `debuginput` reads newline-delimited G-code input from a file/fd instead of a terminal input source. In this mode command errors request `error_exit`, and the webhooks server is not enabled just as upstream disables it for file input.
2. `debugoutput` writes encoded MCU commands to an output stream/file rather than transmitting to a live serial device. This mode uses supplied MCU dictionaries and affects behavior throughout the host:
   - MCU query wrappers produce dummy responses;
   - pause behavior is disabled;
   - alternate flush handling is used;
   - clock estimates are deterministic/file-output-specific as upstream implements.
3. Expose these modes through `HostInstance` start args, not hard-coded global state.
4. Use debug output extensively for golden tests, but do not mistake “file output mode passes” for real hardware validation.


---

## Appendix C — initial concrete parity fixtures

These fixtures are intentionally small. Add larger upstream-derived fixtures after the core passes.

### C.1 `minimal_cartesian.cfg`

```ini
[stepper_x]
step_pin: xstep
dir_pin: xdir
enable_pin: !xenable
microsteps: 16
rotation_distance: 40
endstop_pin: xmin
position_endstop: 0
position_min: 0
position_max: 200
homing_speed: 20

[stepper_y]
step_pin: ystep
dir_pin: ydir
enable_pin: !yenable
microsteps: 16
rotation_distance: 40
endstop_pin: ymin
position_endstop: 0
position_min: 0
position_max: 200
homing_speed: 20

[stepper_z]
step_pin: zstep
dir_pin: zdir
enable_pin: !zenable
microsteps: 16
rotation_distance: 8
endstop_pin: zmin
position_endstop: 0
position_min: 0
position_max: 200
homing_speed: 5

[extruder]
step_pin: estep
dir_pin: edir
enable_pin: !eenable
microsteps: 16
rotation_distance: 33.5
nozzle_diameter: 0.4
filament_diameter: 1.75
heater_pin: eheat
sensor_type: EPCOS 100K B57560G104F
sensor_pin: etemp
control: pid
pid_Kp: 22.2
pid_Ki: 1.08
pid_Kd: 114
min_temp: 0
max_temp: 250
max_extrude_only_distance: 100

[heater_bed]
heater_pin: bedheat
sensor_type: EPCOS 100K B57560G104F
sensor_pin: bedtemp
control: pid
pid_Kp: 71.0
pid_Ki: 1.0
pid_Kd: 130.0
min_temp: 0
max_temp: 120

[fan]
pin: fan0

[printer]
kinematics: cartesian
max_velocity: 300
max_accel: 3000
max_z_velocity: 5
max_z_accel: 100

[mcu]
serial: loopback://mock0

[virtual_sdcard]
path: ./sdcard

[pause_resume]

[display_status]
```

`loopback://mock0` is a Tether test transport. It must implement enough of the MCU identify/dictionary/endstop behavior to satisfy host startup. Do not relax config validation merely because the transport is loopback.

### C.2 `macros.cfg`

Start from `minimal_cartesian.cfg` and append:

```ini
[gcode_macro TEST_SIMPLE]
gcode:
    M118 hello

[gcode_macro TEST_VARS]
variable_count: 0
gcode:
    {% if params.AMOUNT is defined %}
        M118 amount={{ params.AMOUNT }}
    {% else %}
        M118 count={{ count }}
    {% endif %}

[gcode_macro TEST_LOOP]
gcode:
    {% for x in printer.toolhead.position[:3] %}
        M118 axis={{ x }}
    {% endfor %}

[gcode_macro M900]
rename_existing: M900.1
gcode:
    M118 wrapped M900
```

Expected fixture checks:

- `TEST_SIMPLE` emits `hello`;
- `TEST_VARS` default uses numeric `0`, not string `"0"`;
- `SET_GCODE_VARIABLE MACRO=TEST_VARS VARIABLE=count VALUE=2` changes subsequent output;
- macro recursion produces a command error;
- object list contains exactly `gcode_macro test_simple`, etc., not a generic macro object.

### C.3 Scripted smoke scenario for minimal fixture

After startup:

```text
G21
G90
G28 X Y
G1 X10 Y10 F6000
M114
G92 X0 Y0
M114
M104 S200
TEMPERATURE_WAIT HEATER=extruder MINIMUM=10
M400
GET_POSITION
```

Expected checks:

- commands are accepted/rejected exactly as upstream for the same homed state;
- positions use logical/base semantics correctly;
- no motion occurs before required homing;
- `M400` waits for queue completion;
- object subscription notifications include changed positions/status.

---

## Appendix D — audited remediation backlog

This appendix is the authoritative work list. It replaces the junior developer's earlier self-assessment. “Substrate complete” below means only that a standalone unit exists and its unit tests pass; it does **not** mean the feature is reachable from a real printer configuration or conforms to upstream end-to-end behavior.

Audit evidence used here: `19495de9` source inspection, direct comparison against pinned upstream `ce7002bed`, and targeted runs of `tether_klipper_tests` (186 of 187 foundational tests passed, with the duplicate-pin failure described below; 128/128 motion-substrate tests passed; 151/151 homing/heater/virtual-SD/input-shaper unit tests passed). Those passing tests are necessary evidence, but most were written by the same implementation author and are not upstream differential fixtures. `docs/KlipperParityMatrix.md` still contains only `PENDING` rows, so no module may be treated as accepted parity yet.

### Verified fixes landed since the audit

The following audit findings now have implementation plus regression tests. They are removed from the open bullets below where noted; they still do not by themselves close the parent ticket.

- Reactor completions/callbacks now support multiple independent waiters: `Completion<T>`/`Completion<void>` copies share result state, each `co_await` owns a frame-scoped waiter slot, waiters resume through `reactor.post`, `await_suspend` respects `pausePrevented`, and destroyed waiters/tasks are skipped. Covered by `ReactorHost2Test.CompletionMultipleWaitersAllResume`, `CompletionWaiterDestroyedBeforeResumeIsSkipped`, `CallbackCompletionMultipleWaitersAllResume`, and `DestroyingSuspendedTaskReleasesHeldMutex` (partial R1).
- G-code dispatch now has coroutine handlers (`registerAsyncCommand`/`registerAsyncMuxCommand`) and `processCommands()` returns a `Completion<void>` while preserving synchronous completion for non-suspending commands; `GCodeIO` holds the gcode mutex across the pending-command drain. Covered by `GcodeDispatch.AsyncCommandSuspendsRemainderOfBatch` (supports R3/R8 but does not close them).
- Config autosave now follows upstream `configfile.py`: header-to-EOF autosave extraction with corruption rules, duplicate/continuation stripping, `*AUTOSAVE*` append, include-conflict rejection, upstream backup/temp naming, and `SAVE_CONFIG` command registration with the upstream restart request. Covered by `PrinterConfig.*` autosave tests including `SaveConfigCommandWritesFileAndRequestsRestart` (R2 core deviations fixed).
- `TEMPERATURE_WAIT`, `M109`, and `M190` now use cooperative async handlers that block until the sensor threshold and emit upstream-style temperature reports. Covered by `PrinterHeatersTemperatureWait.*` and `PrinterExtruder.M109BlocksUntilSensorReachesTarget` (R9 `KLIPPY-040` temperature-wait bullet fixed).
- The duplicate-pin fixture failure is fixed by registering a fake `mcu` pin chip in the test fixture; `DuplicatePinOverride.RequiresPinsAndPinList` passes (R5 first bullet fixed).
- Three LED tests were corrected to upstream semantics: `need_ack=False` rethrows after the `!!` response, and neopixel `send_data` emits only changed framebuffer bytes. These are test-expectation fixes, not new LED parity evidence.

### Completed and removed from the implementation backlog

The following narrow tickets are complete enough that they no longer need implementation tickets. Their behavior still participates in the integration and fixture-acceptance tickets below.

- `KLIPPY-001` — pinned upstream reference/version metadata exists.
- `KLIPPY-002` — Jinja2Cpp is privately integrated and basic/extended rendering paths compile and run.
- `KLIPPY-011` — Python literal parsing/JSON conversion exists with broad scalar/container/error tests.
- `KLIPPY-025` through `KLIPPY-031` — standalone motion substrate exists and passes targeted tests: trapq/history, Cartesian itersolve, stepcompress, steppersync/motion-queue flushing, Move algebra, lookahead queue, Cartesian/None rails and kinematics. Do not reimplement these files. The remaining work is integration, upstream differential validation, and hardware validation, not another copy of the same algorithms.

Everything not explicitly listed above remains open, including items the old appendix marked `DONE`.

### R0. Create the missing host2 composition root before accepting any module ticket — CORE DONE, residuals tracked below

`host::HostInstance` now exists (`include/tether/klipper/host/HostInstance.hpp`, `src/klipper/host/HostInstance.cpp`) and implements the upstream `klippy.py` lifecycle:

- Owns `Reactor` + `Printer`; `registerAllKlipperModules` fills the module registry; `addEarlyPrinterObjects` (`gcode`, `gcode_io`) and `addEarlyPrinterObjectsWebhooks` (`webhooks` + `GCodeHelper`/`QueryStatusHelper` endpoints) run at `Printer.__init__` time; phase-0 provider runs `addPrinterObjectsPins` + `addPrinterObjectsMcu` (with injectable `McuTransportFactory` for tests/loopback), phase-1 provider runs `addPrinterObjectsToolhead` + upstream default modules.
- Connect is staged because host2 serial I/O is reactor-driven while upstream `_connect` blocks: `connect()` does `readConfig` + `klippy:mcu_identify`, a reactor poll waits for every MCU's data dictionary (`Mcu::isSerialConnected`), fires `klippy:connect` once, waits for every MCU's `get_config` exchange (`Mcu::isConfigDone`), then does `_set_state(message_ready)` + `klippy:ready` under `assert_no_pause`.
- Connect-phase exceptions (sync or async MCU config replies) map through the shared `reportConnectFailure()` port of the upstream `_connect` except-chain (`ConfigError`→state+restart text, `McuCommandError`/`EnumerationError`→protocol error, `McuError`→MCU error, generic→internal error) instead of falling into the reactor fatal handler.
- Reactor fatal errors become `Printer::invokeShutdown()` via `setErrorHandler`; `run()` performs the post-run `klippy:firmware_restart`/`klippy:disconnect` events and returns the upstream `run_result` string.
- Tests: `HostInstance.*` (early objects, missing-config error path, disconnect-on-error, and a full cartesian E2E through `LoopbackTransport`+`KlipperDevice` reaching `Printer is ready` with `finalize_config` confirmed device-side) and `Webhooks*` (22 tests: endpoint/mux registry, error envelopes, remote methods, objects list/query/subscribe diffs, gcode helpers). The `objects/subscribe` snapshot-`response_template` move bug found by these tests is fixed.

Residual work deliberately left to later items:

- The UDS/HTTP-facing API surface (webhooks socket server, JSON framing, thread-safe request submission) is R11/R12 — `WebhookClient` is the transport seam but no production server drives it yet.
- `examples/klipper_http.cpp` still boots the legacy `KlippyInstance` facade; rewiring it (and removing facade fallbacks) is R14. The R0 acceptance example therefore remains open until R14 lands.

### R1. Reactor/coroutine conformance (`KLIPPY-003`, `KLIPPY-004`, `KLIPPY-005`) — CORE DONE

Audited against pinned `reactor.py`; all bullets resolved:

- `Completion.wait(waketime, waketime_result)`: deliberate C++ mapping documented on `Completion` in `ReactorTask.hpp`. Upstream's only two timeout consumers are covered by dedicated mechanisms — MCU retry deadlines live in `McuSerial`'s `ResponseWaiter` retry timer (upstream `mcu.py` `completion.wait(query_time + RETRY_TIME)`), and the serial identify deadline is `kIdentifyTimeout` in `McuSerial.cpp` (upstream `serialhdl.py` `completion.wait(now + 5.)`).
- Timer dispatch ordering verified against `reactor.py` `_check_timers`: host2 `dispatchCycle` iterates timers in registration order, fires every timer with `eventtime >= waketime`, resets `waketime = NEVER` before invoking the callback, and tracks `nextTimer` as the min of returned waketimes. Encoded by `ReactorHost2Test.TimerOrderingAndRegistrationOrder` / `TimerRescheduleAndCancellation`.
- Fatal reactor errors → printer shutdown proven end-to-end: `HostInstance.ReactorFatalErrorShutsDownPrinter` posts a throwing callback through `HostInstance::run()` and asserts `klippy:shutdown`, `klippy:disconnect`, `kErrorExit`, and the "Unhandled exception during run" state via the production error-handler → `invokeShutdown` path.
- Task destruction/cancellation audited: suspended-task destruction releases held mutexes and skips dead waiter slots (`DestroyingSuspendedTaskReleasesHeldMutex`, `CompletionWaiterDestroyedBeforeResumeIsSkipped`). NEW: uncaught exceptions escaping `Task` coroutines now reach the reactor error path — `ReactorTask.hpp` promises report via `Reactor::reportTaskError` when the task has no awaiter (`detail::t_currentReactor` TLS marks dispatch context; deferred through the async queue to avoid reentrant shutdown mid-unwind). Awaited tasks propagate to their awaiter instead, preserving `co_await` try/catch. Covered by `DetachedTaskExceptionStopsReactorWithError`, `SuspendedDetachedTaskExceptionStopsReactor`, `AwaitedTaskExceptionCaughtByAwaiterKeepsReactorAlive`. This closes a real gap: fire-and-forget tasks (e.g. `GCodeHelper::runScript` `scriptTasks_`) previously swallowed exceptions silently.
- Printer lifecycle: `HostInstance` tests cover early objects, full connect (identify → connect → ready with `isConfigFinalized`), missing-config halt, fatal-error shutdown, and disconnect delivery. `assertNoPause` guards the ready transition.

Residual (non-blocking): upstream `reactor.pause(waketime)` inside `Completion.wait` has no coroutine equivalent; if a future module needs "wait X or timeout Y" it must race a `Completion` against `reactorSleep` per the documented mapping.

### R2. Config/autosave production validation (`KLIPPY-006` through `KLIPPY-008`) — CORE DONE

The concrete autosave deviations are fixed and covered by `PrinterConfig.*` tests: upstream header-to-EOF extraction and corruption rules, duplicate/continuation stripping, `*AUTOSAVE*` append, include-conflict rejection, upstream backup/temp naming, `SAVE_CONFIG` registration, and the restart request.

- Strict unused-section/option validation runs inside `Printer::readConfig` → `ConfigValidator::checkUnused`; proven end-to-end by `HostInstance.UnknownConfigSectionFailsAtStartup` (a `[bogus_section]` halts startup with the upstream "Printer is halted" state).
- Differential coverage added: `ConfigFileReader.DuplicateIncludeMergesLinearly` pins upstream's linear include ordering (buffered lines between includes, same-file-twice allowed via per-path visited set), `DefaultSectionSuppliesFallback` + autosave DEFAULT-option merging cover `DEFAULT` interaction, `ConfigFile.SetAddRemoveSection`/`AutosaveSetAndPendingStatus` cover `remove_section`/`save_config_pending_items`. Systematic per-module fixtures remain under R13.
- SAVE_CONFIG failure cleanup verified against upstream `cmd_SAVE_CONFIG`'s temp→rename→rename sequence: `PrinterConfig.SaveConfigTempPathBlockedLeavesEverythingUntouched` (temp path blocked → error, original untouched, no backup, no restart) and `PrinterConfig.SaveConfigMissingOriginalFailsCleanly` (unreadable original → error before any filesystem mutation). The mid-sequence rename-failure window (backup exists, original moved) intentionally mirrors upstream.

Residual: the R13 parity-matrix fixtures are the systematic version of the "differential fixtures" bullet; R2's named cases are covered.

### R3. G-code lexer/dispatch edge behavior (`KLIPPY-009`, `KLIPPY-010`) — CORE DONE

Audited line-by-line against pinned `ce7002bed` `gcode.py`; all bullets resolved:

- `cmd_default` verified branch-by-branch (M105 `ok T:0`, M21 silent, not-ready state error, `M117`/`M118`/`M23` spaced-command re-dispatch, `M140`/`M104 S0` and `M107`/`M106` off-compat, spaced non-special → verbatim Unknown). Fixed one deviation: `Unknown command` now file-logs via `respond_info` default `log=True`. Covered by `GcodeDispatch.CmdDefaultSpecialCases`, `CmdDefaultM117Redispatch`, `CmdDefaultNotReadyError`.
- `get_raw_command_parameters` goldens added from Python ground truth (`RawParamsUpstreamEdges`): non-digit `*` suffix kept verbatim, ` * 42` not a checksum, tab whitespace skip, `N`-line + `*NN` checksum, comment-only line. The quirky upstream `*` param token is replicated by `splitCommandParts`.
- Registration/unregistration verified: duplicate → `ConfigError`, invalid extended names, unregister returns previous handler and frees the name, mux single-key/duplicate-value/duplicate-None rejection. Fixed mux key-mismatch message arg order to upstream `(cmd, key, value, prev_key)`. `rename_existing` lives in `GcodeMacro` — tracked under R4.
- `HELP` ordering fixed: host2 keeps sync/async handler maps separate; `cmdHelp` now merge-sorts both maps so output matches upstream `sorted(gcode_handlers)` interleaving (`HelpOutputGloballySorted`).
- Cooperative G-code mutex: implemented — `runScript` locks `mutex_`, `GCodeIO::processPendingCommands` holds `gcodeMutex_` across the whole pending drain including async waits; `runScriptFromCommand` correctly stays unlocked (runs inline inside an already-held mutex, upstream parity).
- `GcodeIO` debuginput EOF: the 10ms self-rescheduling `doDebuginputExit` timer is the tested equivalent of upstream's blocking `reactor.pause` loop (synchronous pause is illegal inside dispatch); `GcodeIO.DebuginputEofRequestsExit` proves EOF → `gcode:debuginput_exit` → `request_restart('exit')` end-to-end over a real pipe fd.
- shlex POSIX edges differentially tested against `python3 shlex` (`Shlex.PythonPosixDifferential`): mid-token `#`/`;` commenters, quoted comment chars, empty quotes, `==` values, incomplete-quote error.

### R4. Validate macro/Jinja semantic parity (`KLIPPY-012`) — DONE

Verified against pinned `ce7002bed` `gcode_macro.py` so far:

- `rename_existing` flow matches upstream exactly: delayed `klippy:connect` rename, `register_command(alias, None)` returns the previous handler (error "Existing command '%s' not found in gcode_macro rename" when absent), rename registered under `rename_existing` with desc `"Renamed builtin of '<alias>'"`, alias re-registered with `self.cmd` + `description`. Traditional/extended type-mismatch is a config error. Covered by `GcodeMacro.RenameExistingAtConnect`, `RenameMissingCommandFailsAtConnect`, `RenameTypeMismatchIsConfigError`.
- Mux value uses the raw config-section name (not the uppercased alias), matching upstream `register_mux_command(..., name, ...)`.
- `action_call_remote_method`: host2 looks up `webhooks`, calls `callRemoteMethod(method, kwargs)`, consumes `CommandError` with a "Remote Call Error" log — matches upstream `_action_call_remote_method` (which uses bare `lookup_object('webhooks')` and catches `printer.command_error`).
- `GetStatusWrapper` semantics are implemented in `TemplateEngine` (lazy per-name lookup, one fixed eventtime per render, `assert_no_pause` status query, deep-copied status, `printer[name]`/`in`/iteration). Covered by `GcodeMacro.PrinterObjectLookup`, `PrinterBracketLookupAndIteration`, `MissingPrinterObjectIsCommandError`.
- Existing coverage: 28 `GcodeMacro.*` + 12 `*Jinja*` tests pass.

Differential matrix status (`TemplateEngineTest.DifferentialMatrix`, expectations generated with real Jinja2 3.1.6 `Environment('{%','%}','{','}')` — upstream delimiters):

- **14 cases verified identical**: `elif`, loop vars (`index`/`index0`/`first`/`last`/`length`, nested loops), `{% set %}` block capture, string escapes, `{# #}` comments, `{% with %}`, `for/else`, `sum`/`min`/`max`, attr-vs-item lookup incl. missing→empty, `join`, macro defs with kwargs/defaults, `abs`, undefined-chain attribute/subscript raising a render error (upstream `UndefinedError` parity).
- **All 23 divergences fixed** by patching the `jinja2cpp` fork (TetherMotion/Jinja2Cpp submodule): `DifferentialKnownGaps` is enabled and all 25 cases render byte-identical to upstream Jinja2 3.1.6. Fixes landed in the fork: `NoneValue` distinct from `EmptyValue` (Undefined) across `value.h`/`internal_value`/visitors/testers; `none` literal + `is [not] test` + `not in` + comparison chaining + `~` precedence + dict literals in the expression parser; Python-repr float rendering and `True`/`False`/`None` output; Python floor-`//`/`%`, `int**int` typing, banker's `round`, `range()` step count, `and`/`or` operand semantics; new testers (`none`, `sameas`, `divisibleby`, `boolean`, `float`, `integer`, `callable`, `filter`); new/alias filters (`string`, `e`, `safe`, `escape`, `urlencode`, printf-style `format`); `int`/`float`/`round`/`length` filter semantics; Python `str` methods on string values and `dict.get` on maps; `{% %}` whitespace control (`StripBlockRight` total strip). `TemplateEngine` maps status-null ↔ `NoneValue` both ways.
- `renderMacroTemplate` consumer audit: `includeMacroParams` defaults true and is only disabled by non-macro renderers (OutputPin, UtilityModules, Menu, DisplayLcd), matching upstream context presence; params are command-parameter strings and `rawparams` the raw command tail, matching `get_command_parameters()`/`gcmd.rawParams()`.

### R5. Finish pins/MCU/clock/endstop integration (`KLIPPY-020` through `KLIPPY-024`)

The unit substrate exists, but integration and hardware behavior are incomplete.

- CAN MCU support **ASSESSED (R5f), still unimplemented**: `Mcu` throws `McuError` on `canbus_uuid` config — upstream has no such failure path, so this remains a hard parity gap. What exists: `canbus_ids`/`canbus_stats` printer objects (registered + unit-tested in `test_klipper_misc_modules.cpp`), `CANBUS_BRIDGE` constant → `isMcuBridge_` firmware-restart bridging (works — that path is the USB-CAN *bridge* firmware, not raw CAN MCU), and `transport::CanTransport` — a generic byte-stream tunnel over `hal::ICan` with fixed 11-bit tx/rx IDs. What upstream requires (`serialhdl.connect_canbus`, `mcu.py:779-786,864-868`): (1) parse `canbus_uuid`/`canbus_interface`, load `canbus_ids` (`add_uuid`) + `canbus_stats`; (2) open SocketCAN via `can.interface.Bus`; (3) Klipper CAN framing — 29-bit extended IDs, `txid = nodeid*2 + 256`, `rxid = nodeid*2 + 257`, RTR flag on data frames; (4) nodeid handshake — `CMD_SET_NODEID` frame carrying the 16-byte uuid + assigned nodeid, then `get_canbus_id` query to verify the uuid→nodeid mapping (retry loop upstream); (5) nodeid allocation/reuse through `canbus_ids` across reconnects; (6) `canbus_stats` rx/tx error counters. `CanTransport` needs a Klipper-mode (EFF IDs, nodeid-derived CAN IDs, RTR) or a dedicated `KlipperCanTransport`; `LinuxCanHal.VcanLoopbackTest` is env-skipped (needs a vcan interface). **Effort**: medium-large — transport framing + handshake + Mcu wiring + tests; schedule as its own work item before R16 hardware validation if CAN MCUs are in scope.
- ~~Implement the missing reset paths~~ **DONE (R5b)**: `SerialLineControl` (`src/klipper/host/SerialLineControl.cpp`) ports `serialhdl.stk500v2_leave`/`arduino_reset`/`cheetah_reset` onto transient POSIX termios handles with upstream baud/timing steps; `stk500v2_leave` runs in `McuSerial::connect()` for UART transports via the new `IByteStreamTransport::serialDevicePath()`/`serialBaud()` seam; `restartArduino`/`restartCheetah` dispatch to it; `restartRpiUsb` uses `HubPowerControl::setUsbHubPortPower()` — a libusb-1.0 port of `hub-ctrl.c` (`TETHER_HAVE_LIBUSB`, optional dep). `restartViaCommand` gained upstream's missing 15 ms pauses. Connect-time RTS handling is also wired: `PipeTransportConfig::deassertRts` applies `TIOCMSET` clearing `TIOCM_RTS` right after open, driven by `Mcu::lookupAttachUartRts()` (false for `cheetah`, matching upstream `connect_uart(serialport, baud, rts)`). Deviations (documented in code): `reactor.pause` → `sleep_for` (same wall-clock timing, blocks reactor during the ~0.3–2 s sequence); pty-based tests cannot observe DTR/RTS state (ENOTTY) — real-UART verification deferred to R16.
- Clock synchronization audit vs upstream `clocksync.py` **DONE (R5c, core)**: fixed three real deviations — (1) `min_half_rtt` now updates for every valid `sent_time` sample *before* the outlier filter (upstream `clocksync.py:76-80`), not only after accepted regressions; (2) the connect chain is now reactor-timer paced with upstream's `reactor.pause(+0.050)` before each of the 8 `get_clock` exchanges (was back-to-back, seeding the regression on a ~0 ms window); (3) `SecondarySync`/`clock_adj` calibration moved after the full synchronous connect (`connectFinished()` accessor added) instead of running on unseeded estimates mid-chain. Test fixtures (`test_klipper_host2_mcu.cpp`, `test_klipper_host2_mcu_cmds.cpp`, `test_klipper_homing.cpp`) were updated to dispatch the reactor during connect and advance `KlipperDevice`'s manual clock with real elapsed time; a post-connect drain consumes the immediate `get_clock` so it cannot overwrite manual `setClockEst` pins mid-test. **Still open**: dedicated scenario tests for multi-MCU clock drift, clock64 overflow, `printTimeToClock`/`clockToPrintTime` round trips, restart clocks, and step generation near overflow boundaries.
- MCU command/query wrapper validation **DONE (R5d, core)**: audited `McuSerial`/`McuCommands` against upstream `serialhdl.py`/`mcu.py`/`serialqueue.c` and fixed four real deviations — (1) response dispatch is now strict upstream exact-key `(name, params['oid'])`: oid-carrying responses no longer satisfy oid-less waiters/handlers and vice versa (was lenient both directions); (2) implemented `raw_send_wait_ack` semantics — `OutboundMessage` carries waiter owner/seq tags so `flushOutgoing` marks the attempt tail transmitted, and retries are deferred until then (previously a clock-gated query could be duplicate-enqueued by retries); (3) `#sent_time` and the retry backoff are now anchored at transmission time like upstream's wait_ack return, not enqueue; exhaustion completes immediately after the last attempt's transmission like upstream's raise; (4) fixed a dangling-`this` bug in `McuQueryCommand::send`/`sendWithPreface` — the coroutine outlives the temporary wrapper, so `responseName_` is now copied before `co_await` (previously the error path read freed memory → `bad_alloc`). New tests in `test_klipper_host2_mcu_cmds.cpp`: oid mismatch/miss cases, retry exhaustion (`Unable to obtain '...' response`, exactly 6 sends), unmatched-name rejection, wait_ack gating (exactly 1 transmission for a +0.5 s req_clock query), and VLQ wire-byte goldens. **Still open**: `is_async` queries still share the sync retry cadence — upstream `RetryAsyncCommand` uses TIMEOUT_TIME=5.0 s / RETRY_TIME=0.5 s with `Timeout on wait for '%s' response` instead of 5× exponential retries; upstream-derived wire transcripts deferred to R16 hardware validation.
- Endstop/trsync MCU-timestamp audit **DONE (R5e, core)**: `McuEndstop.cpp`/`TrDispatch` verified line-faithful against upstream `trdispatch.c`/`mcu.py` — `handle_trsync_state` min/next-min status-time selection, expire-extension (`expire - expire_clock >= min_extend_ticks`), trigger fan-out on first `can_trigger=0`, `TRSYNC_TIMEOUT=0.025`/`TRSYNC_SINGLE_MCU_TIMEOUT=0.250`, reason codes, `report_offset` staggering, multi-MCU shared-axis `stepper_*` prefix guard, `home_wait`'s `next_clock - rest_ticks` → print-time formula, `query_endstop`'s `pin_value ^ invert`, and `"Communication timeout during homing"` on `reason >= COMMS_TIMEOUT` all match. Existing coverage: `TrDispatchUnit.*`, `McuEndstopE2E.*`, `SerialGating.*`, `HomingRails.*`. **Still open** (deferred to R7): multi-MCU trdispatch scenarios, shared endstops across steppers, retrigger/timeout error injection, and `QUERY_ENDSTOPS`/`M119` output formatting against upstream transcripts.
- ~~Pin strings on the MCU wire must be alias-expanded exactly once~~ **DONE**: `McuConnectFlow.BoardAliasesExpandExactlyOnceOnWire` proves exactly-once expansion via config-CRC over the expected expanded command text.

### R6. Integrate and differentially validate ToolHead/extruder/gcode_move (`KLIPPY-032` through `KLIPPY-034`)

Move algebra, lookahead, trapq, step compression, Cartesian/None kinematics, and rails are substrate-complete and were removed above. The production motion system is still open.

- ~~Wire `ToolHead`, `MotionQueuing`, kinematics, extruders, MCU steppers, and `gcode_move` into `HostInstance`~~ **DONE (R6)**: `HostInstance` phase-1 provider `addPrinterObjectsToolhead` was missing the upstream `kinematics.extruder.add_printer_objects(config)` call — `[extruder]`/`[extruderN]` sections never produced `PrinterExtruder` objects in production (only tests called `addPrinterObjectsExtruder` manually). Now called between `registerToolHeadCommands` and the default-modules loop, matching upstream `toolhead.add_printer_objects` order exactly. `gcode_move`/`homing`/`idle_timeout`/`statistics`/etc. already loaded as upstream default modules; `motion_queuing` is a Support module bound to the printer's primary MCU.
- ToolHead pause/priming/stall audit **DONE (R6, core)**: `PRIMING_CMD_TIME=0.100`, `BUFFER_TIME_HIGH=1.0`, `BUFFER_TIME_START=0.250` match upstream `toolhead.py:195-197`; `_check_priming_state`/`_priming_handler`/`_check_pause`/`_flush_lookahead`/`_handle_step_flush`/`stats`/`check_busy` verified line-faithful including `check_stall_time` runout counting and `can_pause=false` on fileoutput/shutdown.
- **M400 fixed (R6)**: upstream `cmd_M400` blocks the g-code thread inside `wait_moves` (reactor.pause loop until MCU est print time passes `print_time`). Host2 fired `waitMovesTask` fire-and-forget and acked immediately. Now registered via `registerAsyncCommand` → `processCommandsAsync` co_awaits `waitMovesTask()` — identical observable semantics (command stream stalls). Proven by `ToolHeadCommands.M400BlocksCommandStreamUntilMovesFinish` (trailing ECHO cannot run until the wait completes). Note the fixture needed no `debugoutput` since `can_pause=false` under fileoutput makes upstream return immediately too.
- **gcode_move line-by-line audit vs `extras/gcode_move.py` DONE (R6, core)**: verified G90/G91/M82/M83, G92 offsets (+E `extrude_factor` scaling, no-arg copy), SET_GCODE_OFFSET/`_ADJUST`/MOVE/MOVE_SPEED (`above=0` enforced via getFloat), SAVE/RESTORE_GCODE_STATE (incl. relative-E `e_diff` fixup and MOVE `last_position[:3]`), M114 `%.3f`, GET_POSITION all seven lines, status keys (`speed_factor`=override×60, `speed`=gcode speed, `axis_map`), `homing:home_rails_end`/`extruder:activate_extruder`/`gcode:command_error` event handlers, error strings. **Fixed**: `updateExtraAxes` did `basePosition_.resize(extraAxes.size())` — truncated the 4-element base_position to 1 for single-extruder printers → OOB in cmdG1; now `resize(max(4, extraAxes.size()))` with `[4:]` zeroed, matching upstream slice-assign semantics. `getGcodePosition` now pads to 4 defensively (upstream IndexErrors below 4; unreachable in valid configs).
- **Still open**: lookahead flush driven by real command streams (lazy lookahead, junction propagation across reversals, extrude-only moves, extra axes, pressure advance, M204/SET_VELOCITY_LIMIT mid-stream) — substrate tests exist (`test_klipper_move_algebra`, steppers/rails, `ToolHeadDrip`) but no end-to-end stream transcript yet; Appendix C transcript fixtures; deeper position/time verification against a consuming mock MCU (M400 proof above uses FakeSync est=monotonic, not real step consumption — loopback `KlipperDevice` scenario deferred to R7/R16).

### R7. Homing/probing (`KLIPPY-035`, `KLIPPY-036`)

Homing/probe tests pass in isolation, but acceptance remains open because physical behavior must come from MCU endstop trigger state machines.

- **Core audit DONE (R7)**: `HomingMove::homingMove` verified line-faithful to upstream `homing.py:homing_move` — `homing:homing_move_begin/end` events, `StepperPosition` halt/trig math (`note_home_end`, `calc_toolhead_pos` with `over_steps`/`trig_steps`), `probe_pos` kinematic-position + `verify_no_probe_skew`, error strings `"Error during homing move: %s"` / `"Error during homing %s: %s"` / `"No trigger on %s after full movement"` all match. `doHomeRails` matches: probe-vs-endstop dispatch (`"Can't home to mix of probe:z_virtual_endstop rails"`), retract+second-home at `second_homing_speed`, `"Endstop %s still triggered after retract"` via `checkNoMovement`, `trigger_mcu_pos`/`adjust_pos` + `homing:home_rails_end` (args[0]=changed-axes status array consumed by `GCodeMove::handleHomeRailsEnd`), and the `Cannot determine position of toolhead on axis %s` path is documented-unreachable (host2 `calcPosition` Coord has no null entries — cartesian always produces all axes; kinematics returning partial positions would need a sentinel revisit). `doHomeZViaProbe`/`probingHome`/`createProbeGcmd` match upstream `_do_home_z_via_probe`/`_probing_home`/`_create_probe_gcmd`.
- **New E2E error-path test**: `G28.NoTriggerAfterFullMovementReportsError` drives a real `KlipperDevice`+`TrsyncEmu` loopback with `defaultTriggerSteps=INT64_MAX` — the full move completes, trsync expires without a trigger, and the `!! No trigger on ... after full movement` error surfaces through `respondRaw`+`gcode:command_error` exactly like upstream.
- Existing E2E coverage: `HomingRails.*` (retract+events, stepper adjustment), `G28.*`, `HomingMove.*` (trigger position, kinematic probe pos, zero-length), `MultiComplete.*`, `PrinterHomingAPI.*`.
- **Still open**: emu knobs for "endstop still triggered after retract" (needs a sticky-pin model — current emu releases pinLevel at each `endstop_home` arm and models the switch via `hitPos` crossings), "timeout during retract/second pass" injection, shared endstops across steppers, multi-MCU rails; dedicated `Probe.cpp` host2 tests (SampleAveragingHelper median/average, ProbePointsHelper lift/retract/sample tolerance, `QUERY_PROBE`/`PROBE_ACCURACY`, G30) — module is ported (1226 lines) but has zero dedicated tests; `ManualProbe.cpp` ACCEPT/NEXT/ABORT lifecycle verified by audit (serialized NEXT→ACCEPT via `runScriptFromCommand`, error consumption matches upstream) but untested — needs a session fixture with a real probe move; QUERY_ENDSTOPS/M119 transcript formatting.

### R8. Virtual SD, print lifecycle, pause/resume, and print stats (`KLIPPY-037`)

The module is real, but its comments document semantic compromises that must be resolved or consciously accepted with tests.

- **DONE (cooperative pause/cancel)**: `VirtualSdcard::pauseTask()`/`cancelTask()` now implement upstream's blocking `do_pause()`/`do_cancel()` as cooperative suspensions — `M25`, `PAUSE`, `CANCEL_PRINT`, and `SDCARD_RESET_FILE` are async commands that wait for the work handler to actually exit (upstream `while work_timer is not None and not cmd_from_sd` busy-wait), preserving upstream's `note_pause -> note_cancel` ordering with no epoch hack, including the mid-dispatch `cmd_from_sd` escape where the handler tail records `note_complete` after `note_cancel` (upstream quirk, replicated). `is_active()` now covers the resume-requested-but-not-yet-dispatched window (`work_timer is not None` equivalent). Verified by `SdcardPause.*` (7 tests): batch suspension proof, pause-during-stream, resume-to-complete, cancel ordering, in-file PAUSE deadlock escape, reset-during-print, pause-during-yield. Remaining compromise: event/timer callers of `sendPauseCommand()` (filament sensors, palette2) still use the flag-only `doPause()` since those contexts cannot co_await; `processCommands` callers bypass the gcode mutex that upstream serial input holds (ordering equivalent in practice).
- Manual virtual-SD pumping exists only in the **legacy facade** (`examples/klipper_http.cpp` print-simulation loop calling `sdcard.readChunk`/`inst.executeGcode` on `KlippyServerCore` objects) — host2 `VirtualSdcard` streams autonomously via `workHandler`. This is R14 scope (legacy facade removal), not an R8 host2 gap.
- Pause-during-yield verified: `SdcardPause.PauseDuringSuspendedSdCommand` pins the exact upstream `cmd_from_sd` semantics — a serial PAUSE while the SD handler is suspended inside a yielding command (GATEWAIT standing in for M400/heater-wait/macro) completes *immediately* (`is_paused` set, stats still `printing`) because upstream's do_pause wait exits as soon as `cmd_from_sd` is true; the handler exits at its loop check once the command finishes. Still open: same scenario against real M400/M109/probe moves (needs toolhead+MCU fixtures), motion-queue saturation, and macro-expansion pause points.
- **DONE (audit)**: file handling verified against upstream — `readChunk` ≡ `data.split('\n')`+`partial_input` carry-over (incl. empty-tail piece), byte-exact `next_file_position = file_position + len(line) + 1`, `set_file_position` skip-around seek, M26 required-S/minval=0, `get_file_list` recursive walk + case-insensitive fallback + extension filter, `_reset_file`/`_load_file`/`do_cancel`/`do_resume` ordering. CRLF handled (`trimAscii` strips `\r`), `*checksum` suffix and `N`-line-number skipping ported in `parseGcodeLine`/`rawParams`, `;` comment truncation matches. Duplicate start → "SD busy" via `isActive()`; duplicate stop → no-op. Still open: transcript-level fixtures for these (Appendix C / R13).
- **DONE (audit)**: `PrintStats.cpp` verified line-faithful to upstream `print_stats.py` — filament/duration math, `note_start/pause/finish`, `SET_PRINT_STATS_INFO` semantics all match. State transitions now exercised end-to-end by `SdcardPause.*` (printing→paused→complete/cancelled/standby via reset). Still open: reset/restart ordering edge cases and object subscription update tests.
- **DONE (audit)**: `aio_executor` — upstream `work_handler` itself does synchronous `current_file.read(8192)` on the reactor thread with `reactor.pause(NOW)` yields; aio is only used for the file open in `_load_file`. Host2's inline `AioExecutor` + identical 8 KiB reads/yields is behaviorally equivalent (bounded local I/O, documented in `AioExecutor.hpp`). No action needed unless network-filesystem SD paths become a requirement.

### R9. Core bed leveling and printer operation modules (`KLIPPY-040` through `KLIPPY-050`)

Tests exist for many of these modules, but several explicit deviations and missing integrations remain. Treat all of these tickets as open until parity fixtures pass.

- `KLIPPY-040`: partially audited — `query_adc`/`error_mcu` ARE implemented (`TemperatureModules.cpp`; plan module table "no" entries are stale, regenerate in R13/R15). `cmdM105`/`getTempReport` verified line-faithful (`Tn:%.1f /%.1f`, `has_started` gate, `T:0` empty case, ack→respond_raw). `MCUAdc` port verified vs `mcu.py` AdcPin (config_analog_in/query_analog_in both formats, batch_num clamp, min/max_sample, inv_max_adc, old-vs-batched response handlers, sample-time math); fixed LE-u16 unpack to match upstream `struct.Struct('<H')` explicitly. PID/bang-bang control algos verified line-faithful (`ControlPID::temperatureUpdate` deriv smoothing + integ clamp + bounded_co + conditional integ store + `check_busy` settle delta/slope; `ControlBangBang` hysteresis; `PID_PARAM_BASE=255.` scaling at config parse). Sensor min/max + diagnostics infra verified ported (`setupMinMax`→`setup_adc_sample(minval,maxval,range_check_count=4)`+`setupDiagMinmax`, `measured_min/max_temp` status keys, `ADC out of range` clarify registration, per-MCU-type slope/base tables incl. samd21/e51 async calibration). Default sensor modules mostly covered (adc_temperature+tables, thermistor prefix modules, temperature_sensor/host/combined/mcu, spi_temperature, probe_eddy_current, adc_scaled, ads1x1x/1220/131m0x, temperature_fan/controller_fan). `[temperature_probe]` PORTED (`TemperatureProbe.cpp/.hpp`): TemperatureProbe sensor (setup_sensor/register_sensor, inv_smooth_time triple measurement, mux TEMPERATURE_PROBE_CALIBRATE/ENABLE), ProbeDriftCompensation (upstream EddyDriftCompensation: Polynomial2d+fit via solveLinearEquations, drift_calibration getlists parsing, _check_calibration overlap detection, adjust/unadjust_freq interpolation, calibration_temp persistence via configfile.set, 9-sample collect_sample with add_client move_times drain as coroutine), CALIBRATE/NEXT as async commands (tap method co_awaits probe session = upstream blocking _auto_probe), manual method via ManualProbeHelper + detached collectAndFinalize task, IEddyDriftProbe interface implemented by PrinterEddyProbe (interface moved to shared EddyDriftCompensation.hpp). Tests: Polynomial2d fit + module registration. Still open: end-to-end over-temp shutdown timing vs upstream heater fault path, range_check_count MCU-error propagation depth, drift-calibration E2E fixture (needs eddy probe + MCU bulk data).
- `KLIPPY-041`: audited line-faithful — `GCodeRequestQueue` is an exact port of `output_pin.py` (flush-notification skip-override loop, discard/reschedule/repeat actions, `send_async_request` retry loop, `queue_gcode_request` via lookahead callback); `Fan`/`FanTachometer`/`PrinterFan` (kick_start, enable_pin edges, off_below/max_power/cycle_time bounds, M106/M107); `fan_generic` (SPEED/TEMPLATE XOR, template_eval); `heater_fan`/`controller_fan` timers; `temperature_fan` watermark+PID algos (all constants `MAX_FAN_TIME=5`, `AMBIENT_TEMP=25`, `PID_PARAM_BASE=255`). Fixed: `controller_fan` unknown-stepper error now reports the full requested list like upstream (was bad-names-only). Still open: motion-queue-time E2E fixtures (fan changes vs queued moves on real MCU).
- `KLIPPY-042`/`043`/`044`: bed mesh, tilt/screws/Z tilt/QGL, safe Z homing, homing override, and endstop phase must execute real probe moves and state transitions. `bed_mesh/dump_mesh` webhooks endpoint ported (KLIPPY-042): `BedMesh::handleDumpRequest` replicates upstream `_handle_dump_request` — current_mesh/profiles/calibration/probe_offsets/axis_minimum/axis_maximum keys, `mesh_args` -> `createGcodeCommand` + `dumpCalibration(gcmd)` under `ReactorMutex::tryLock()` (new non-suspending acquire; upstream's greenlet-queue wait is impossible inside a synchronous endpoint callback — contention now raises CommandError instead of blocking; revisit when R11 wires real UDS dispatch). mesh_args StatusValues serialize strings verbatim / numbers via JSON repr / containers as JSON (upstream passes raw objects; coordinate getters reject non-scalars in both). 2 HostInstance E2E tests cover plain + mesh_args paths. DONE (d2cf5053): real-MCU loopback E2E via extracted `tests/klipper/host2_mcu_fixture.hpp` (TrsyncEmu+HomingFixture shared by test_klipper_homing.cpp) — ProbeE2E (6: query/state, descend+contact z, XY offset, multi-sample tolerance, deactivate-during-move), LevelingE2E (10: bed_tilt plane fit + adjust, bed_screws guide/abort, screws_tilt per-screw turns, z_tilt dual-stepper adjust + mismatch reject, quad_gantry_level 4×4 probes, skew set/clear, bed_mesh 3×3 calibrate + BED_MESH_OUTPUT + inverted-bounds reject), SafeZHoming (4: full-G28 safe XY, Z-requires-XY, XY-only, move_to_previous), HomingOverride (5: bare/explicit/recursive G28, outside-axis, XY-together), EndstopPhase (5: learn/calibrate/rehome/accuracy-reject/opposite-phase). Multi-z configs use `[stepper_zN]` suffixed sections (LookupMultiRail). Host fix: `IHomingMoveTarget::flushStepGenerationTask()` coroutine — homingMove/doHomeRails/ManualStepper now `co_await` it so trigpos/kinSpos snapshots see completed step generation (fire-and-forget ordering reported stale probe XY). Emulator parity fixes vs upstream `src/stepper.c`: `stepper_stop` now DRAINS the whole MCU move queue on trigger (was letting descend-tail steps execute post-reset → ~12mm/probe Z drift → late-probe "No trigger"); motion-start detection keys on the enqueue boundary (`enqPos` at `endstop_home`) not "any position change", immune to in-flight prior-move steps. Still open: adaptive-mesh/zero-reference/horizontal-move-Z examples.
- `KLIPPY-045`: audited line-faithful — `PrinterOutputPin` matches upstream `output_pin.py` (pwm/digital_out pin setup, `max_nominal_duration`/`cycle_time` bounds, `hardware_pwm`, `scale`, `setup_max_duration(0.)`, value/shutdown_value `/scale`, `setup_start_value`, `SET_PIN` mux XOR validation, `{value}` status); `PrinterTemplateEvaluator` render loop (RENDER_TIME=0.5, uid render-cache, flush callbacks, PARAM_* literal_eval validation, unknown-template errors). Fixed: `setTemplate` used `get("TEMPLATE","")` — silently deactivated on a missing param where upstream `gcode.get("TEMPLATE")` raises (breaks `SET_LED_TEMPLATE` parity). Noted edges: `parseTemplateFloat` rejects ERANGE where Python `float()` returns inf; flush-callback dedup is per-entry not per-callback-object (upstream dict keys dedup identical callables). Still open: functional E2E fixture for output_pin/servo/pwm_tool/multi_pin (needs pins+mcu+toolhead graph — same gap as KLIPPY-041 fans), multi-MCU ordering, max-duration safety under real motion queue.
- `KLIPPY-046`: `firmware_retraction` ported to host2 (`FirmwareRetraction.cpp/.hpp`, registered in AllModules) — was legacy-facade-only. Line-faithful: config bounds (retract_length minval=0, speeds minval=1), `unretract_length = retract + extra`, 4-key status (no unretract_length), SET_RETRACTION param updates + is_retracted reset, GET_RETRACTION `%.5f` respond_info format, G10/G11 SAVE_GCODE_STATE+G91+G1 E∓+RESTORE scripts via runScriptFromCommand with `%d`-style feed truncation. 4 GmFixture tests verify E-position deltas through the real extruder path. Still open: PA/extruder-switch/filament-change interaction scenarios.
- `KLIPPY-047`: audited line-faithful — upstream `gcode_arcs.py` itself approximates arcs by generating G1 commands via `create_gcode_command`+`cmd_G1` (no native trapq planner exists upstream), so host2's port is exact: angular_travel normalization, full-circle case, `floor(mm/resolution)` segment count, helical axis, plane remap (G17/18/19), E base/absolute handling, float→string param formatting, ready-gated registration. 8 new GmFixture tests: CW/CCW quadrant, full circle, helical Z, XZ-plane IK, relative-mode/missing-offset/R-param rejections.
- `KLIPPY-048`: DONE — all four modules audited line-faithful to upstream and converted to awaited step-generation ordering; 12 position-level tests in `tests/klipper/test_klipper_host2_stepper_motion.cpp` verify trapq move contents, MCU step history (800 steps for FORCE_MOVE DISTANCE=10 @ 80 steps/mm), enable semantics, and mux errors. Changes: (1) **ordering fix** — `ForceMove::manualMove`, `cmdForceMove`, `cmdStepperBuzz` and `ManualStepper` SET_POSITION are now coroutines that `co_await ToolHead::flushStepGenerationTask()` (new) before trapq/kinematics swaps and position resets; upstream `flush_step_generation` blocks via `reactor.pause`, and the previous fire-and-forget `pendingFlush_` could generate steps against the wrong trapq or drop them at `wipeTrapq`. `ProbeAngle`'s 11 `manualMove` call sites updated to `co_await` (already in coroutines). Residual documented deviation: the `IHomingMoveTarget::setPosition` path (homing machinery, synchronous) keeps deferred flushing — safe because homing moves drain via `dripUpdateTime` before position resets. (2) **error parity** — `lookupObject`/`ConfigError` throughout: ForceMove toolhead/stepper_enable lookups, `VELOCITY must be above 0.0` message, `registerStepper` gcode-absent config_error; ManualStepper toolhead lookups, `STOP_ON_ENDSTOP` wrong-type ConfigError, whitespace-general `stepper_name` split, `calcPosition` missing-key ConfigError; StepperEnable `setMotorsEnable` unknown-stepper ConfigError + `registerStepper` gcode lookup_object parity; Extruder helper lookups type-checked, DummyExtruder PA path -> internal error, whitespace-general name parse. (3) **motion_report** — `ManualStepper` now implements `TrapqProvider::getTrapq()` (upstream API) and `PrinterMotionReport::onConnect` registers manual_stepper trapqs in `dtrapqs()` (was "none registered yet"). (4) Tests: `FmFixture` wires motion_queuing+toolhead+gcode_move+homing over unconnected LoopbackTransport with injected MCU dict (180 MHz CLOCK_FREQ), `setupMcuMovequeue(32)` + `stats()` calibration so stepcompress/step-history queries work; FakeSync freezes `estimatedPrintTime` at 0 (upstream fileoutput behavior) keeping print_time deterministic at the `kBufferTimeStart=0.25` baseline. Timing assertions allow the upstream-faithful `last_step_gen_time + kin_flush_delay` ratchet. Verified: mux commands reject unregistered STEPPER values with clean CommandError before handler (upstream `cmd_mux` parity — the `enable_lines` KeyError is unreachable via the command).
- `KLIPPY-049`: DONE — `InputShaper.cpp/.hpp`, `InputShaperKinematics.cpp` (kin_shaper.c port), `ShaperDefs.cpp` (all upstream shaper types + `name(args)` parsing) and `ResonanceTester.cpp` audited line-faithful to upstream `input_shaper.py`/`kin_shaper.c`/`shaper_defs.py`/`resonance_tester.py`. The "skips enabled check" note was stale — `ResonanceTester` already calls `disableShaping()`/`enableShaping()` around tests. Fixes: (1) `AxisInputShaper::report()` emitted alphabetical `StatusMap` order — now emits upstream OrderedDict order `shaper_type, shaper_freq, damping_ratio` via explicit key order; (2) `InputShaper::connect()` toolhead lookup now `ConfigError` (upstream `lookup_object` config_error) instead of deferred `CommandError`; `updateInputShaping` null-toolhead guard likewise `ConfigError` (upstream AttributeError → internal error); (3) `ResonanceTester` strictness — `std::stod` replaced with `ConfigFile::parseFloat` for AXIS/POINT/`probe_points` (Python `float()` rejects trailing garbage `stod` accepts), axis error messages use the lowercased string like upstream, empty AXIS produces upstream's "Invalid format of axis ''" command error instead of internal error, missing `configfile.settings.printer` Z-limit lookup throws `ConfigError` (internal-error class) not `CommandError`. Verified: per-axis `shaper_freq_<axis>`/`damping_ratio_<axis>` have NO global fallback upstream (test configs corrected — port was already faithful). New `InputShaperHost2.*` suite (7 tests, `tests/klipper/test_klipper_host2_input_shaper.cpp`): stepper-kinematics wrapping on `klippy:connect` (origSk preserved, 3 mzv pulses on own axis only, nonzero gen-steps scan windows), none-shaper passthrough, report key order + z-skip-when-disabled, `SET_INPUT_SHAPER SHAPER_FREQ_X` pulse-time rescale (50→40 Hz = ×1.25), disable/enable restore, command-error paths. Existing `ResonanceTesterTest.*`/`ShaperCalibrateTest.*` coverage retained. Still open: end-to-end resonance run against a real accel chip + MCU (needs IAccelChip fixture — R16), dual_carriage interaction (no such module in host2).
- `KLIPPY-050`: DONE — `BatchBulkHelper` gained upstream's bulk-client surface (`addMuxEndpoint(path, key, value, webhooksStartResp)` + `addApiClient`): looks up the `webhooks` object (`ConfigError` "webhooks object has unexpected type" when absent — upstream `lookup_object` config_error), registers the mux endpoint, and delivers each client `{**response_template, 'params': msg}` notifications (closed clients dropped). `DumpStepper`/`DumpTrapQ` now own a `BatchBulkHelper` each and register `motion_report/dump_stepper` (key `name` = stepper name, header `(interval, count, add)`) and `motion_report/dump_trapq` (key `name` = trapq name, header `(time, duration, start_velocity, acceleration, start_position, direction)`) with upstream `api_resp` shapes; their batch callbacks wrap the existing `getStepQueue`/`extractTrapq` extraction in `Task<StatusMap>` coroutines. Bug fix found by the new tests: `DumpTrapQ::lastBatchMsg_` was default-constructed empty but `processBatch` indexes `[0]`/`[1]` — upstream inits `last_batch_msg = [0., 0.] + [0.]*8`; now `std::vector<double>(10, 0.0)`. Fixture note: the 7 host2 test fixtures that build ToolHead+steppers now add a `webhooks` object after `gcode` (matching production `addEarlyPrinterObjectsWebhooks`). New `MotionReportBulk.*` suite (4 tests in `tests/klipper/test_klipper_host2_stepper_motion.cpp`): mux endpoint registration timing (dump_stepper at register_stepper, dump_trapq at klippy:connect), stepper batch delivery driven through `reactor.pause` past the 0.5s batch interval after FORCE_MOVE (verified `(interval,count,add)` row shape + first/last_clock/start_position/step_distance keys), toolhead trapq batch after `SET_KINEMATIC_POSITION`+`manualMove` (6-field rows with start_position[3]/direction[3]), and unknown mux value → `WebRequestError`. Still open: shutdown dump timing details, `motion_report` status keys conformance vs upstream `get_status` (partially covered), history-expiration edge cases under long idle.

### R10. Long-tail modules (`KLIPPY-060` through `KLIPPY-068`)

Do not accept these tickets based on file count or module registration. `AllModules.cpp` registering a name proves only that a factory exists. Split each ticket into per-module review items and use the universal module recipe.

Required cross-cutting fixes already visible in source:

- Implement host2 webhooks mux endpoints. Source comments explicitly omit `bed_mesh/dump_mesh`, `angle/dump_angle`, `ldc1612/dump_ldc1612`, load-cell dump/client endpoints, TMC bulk endpoints, accelerometer bulk endpoints, and `pause_resume/{pause,resume,cancel}` because the host2 webhooks object does not exist. This is a large behavioral hole across `KLIPPY-061` through `KLIPPY-067` and blocks native UDS parity. **DONE (host2 webhooks mux endpoints)** — every upstream `add_mux_endpoint`/`register_endpoint` site now registers through the host2 `webhooks` object: `pause_resume/{pause,resume,cancel}` (`PauseResume.cpp`, each spawns the upstream `run_script` under the gcode mutex — 5 tests in `test_klipper_host2_sdcard.cpp` cover registration, script execution for all three, and mutex serialization against an in-flight SD command), `angle/dump_angle` (`ProbeAngle.cpp`, header `(time, angle)`, mux key `sensor`), `ldc1612/dump_ldc1612` (`Ldc1612.cpp`, header `(time, frequency, z)`), `load_cell/dump_force` + `load_cell_probe/dump_taps` (`Hx71xLoadCell.cpp` — `LcClientHelper` grew upstream `ApiClientHelper::add_mux_endpoint`/`_add_webhooks_client`: `response_template` merge, `{**template,'params':msg}` sends, closed-client eviction), `tmc/stallguard_dump` (`TmcDriver.cpp`, header `(time, sg_result, cs_actual)`, mux key `name`), and the five accelerometer dumps `adxl345|bmi160|icm20948|lis2dw|mpu9250/dump_*` (`AccelSensors.cpp` shared `addAccelDumpEndpoint`, header `(time, x/y/z_acceleration)`). All are upstream-faithful (`ConfigError` when the `webhooks` object is absent, matching `lookup_object`). Tests: `TmcStallguardDumpTest` (2 — endpoint present only when `DRV_STATUS.sg_result` exists; unknown mux value → `WebRequestError` envelope), plus the `pause_resume` suite. The accelerometer/LDC/angle registrations have no unit fixture yet (they need SPI/I2C bulk-sensor emulation — deferred to the R16 hardware campaign); the `BatchBulkHelper::addMuxEndpoint` machinery itself is covered by `MotionReportBulk.*`. Also fixed a stray ungated debug `fprintf` in `Homing.cpp::noteHomeEnd` (the `off=/stepdist=` line escaped its `HOMING_DEBUG` guard).
- Implement all remaining kinematics, not just registration: CoreXY/CoreXZ, delta, rotary delta, deltesian, polar, winch, hybrid corexy/corexz, generic cartesian, IDEX modes, and their C-style itersolve equivalents. Each needs forward/inverse kinematics, limits, homing, stepper ratio, and step-generation fixtures. **PARTIAL (forward/inverse/limits covered)** — all 12 host2 kinematics classes exist and are now exercised end-to-end over the loopback MCU fixture in `tests/klipper/test_klipper_host2_kinematics.cpp` (`KinematicsHost2`, 15 tests): cartesian identity + homed-axis tracking (`set_position`/`clear_homing_state`/`get_status`), corexy `0.5*(a±b)` forward with inverse round-trip through commanded stepper positions, corexz `0.5*(a±b)` XZ diagonals, hybrid corexy `[pos0+pos1, pos1, pos2]`, hybrid corexz `[pos0+pos2, pos1, pos2]`, none (no steppers, zero position), generic_cartesian (`[carriage <axis>]` + `[stepper <name>] carriages = ...`, pseudo-inverse transform), delta (`delta_radius`/`arm_length` tower geometry, center solution), polar (`cos/sin(bed)*arm`, radians bed stepper via `gear_ratio`), winch (anchor trilateration), rotary_delta (`elbow_coord` + lower-arm solve, radians tower steppers), deltesian (pillar arms + cartesian Y), and `check_move` limits (unhomed axis and out-of-range rejection). Still open: per-kinematics homing sequences (delta/rotary-delta homing_state `set_axes`, winch `set_homed_position`, deltesian/polar home ordering), IDEX/`dual_carriage` mode switching (`idex_modes` parity beyond `update_limits`), and step-generation (queue_step) assertions per kinematics. **UPDATE**: homing sequences and IDEX are now covered too — `DeltaHomeHomesAllTowersTogether` (delta homes all three towers in one `home_rails` with the forced Z push; the retract needs `minimum_z_position` below 0), `WinchHomeSetsHomedPositionWithoutMoving` (upstream's unimplemented winch `home()` marks xyz homed at (0,0,0) via `set_homed_position` and moves nothing), `PolarHomeHomesXyAndZTogether` (XY as one unit, Z separately, all reported homed), and the `Idex*` suite (4): dual rail registration + `carriages` status map with `carriage_<n>` aliases only when two dc rails exist, `SET_DUAL_CARRIAGE CARRIAGE=1` mode swap, `COPY`/`MIRROR` transform scales (+1/−1) with upstream `activate()` offsets, and `SAVE`/`RESTORE_DUAL_CARRIAGE_STATE` round trip. IDEX quirks the tests pinned down: `SET_DUAL_CARRIAGE` resets the toolhead axis position to the new primary carriage's position, and `COPY`/`MIRROR` refuse to activate until the axis is homed. Remaining: deltesian/rotary-delta homing sequences and per-kinematics `queue_step` assertions.
- Fixture robustness fix found while adding the kinematics tests: the `TrsyncEmu` move-end trigger model needed a quiet period after the last executed step, which a starved pump could step past — the trsync then reported "No trigger" for an endstop that was simply sitting at the move target. Two mechanisms were fixed: (1) a move fully enqueued *before* `endstop_home` lands exactly on `armEnq` and stops, so the motion-start crossing test fires on a single tick; if that tick is skipped the motion start is never observed and every later fallback is unreachable — at the trsync deadline a drained stepper's position is now accepted as the motion start, and (2) endstops fire at the deadline itself (`EndstopState::atDeadline`) instead of letting the expire path report a spurious "no trigger". Measured effect on the homing group: ~1/15 failures in isolation before, 0/8 after. **Residual**: the emulator advances the device clock with *wall* time, so a heavily loaded machine (6+ busy spinners on 8 cores) can still starve the pump past a whole homing move — 6/8 runs failed under that artificial load, and the full suite still shows the occasional `ProbeE2E.*`/`G28.*` "No trigger" failure. Making the fixture CPU-load-independent needs decoupling device time from wall time (a pump-quantum clock), which is a separate harness refactor.
- TMC drivers: validate UART/SPI transactions, field encoding, current/microstep/interpolation/stealthchop/stallguard/coolstep/homing behavior, dump/error handling, and multi-device chains. A fields table alone is not parity. **PARTIAL (UART transport validated on the wire)** — new `tests/klipper/test_klipper_host2_tmc_transport.cpp` drives `McuTmcUart`/`TmcUartBitbang` over the loopback MCU with a firmware-side `tmcuart_send` handler and asserts the actual bytes: `WriteFrameCarriesSyncAddrRegValueAndCrc` (8-byte payload, sync `0xf5`, address, register with the write bit set, big-endian value, CRC8-ATM — including the full read-IFCNT / write / read-IFCNT handshake), `ReadRequestUsesReadSyncNibble` (4-byte payload, sync `0xf5`, address, register, CRC8, 10-bit framed to 5 bytes), `ReadReplyIsDecodedAfterCrcCheck` (a chip reply is a *write-format* frame with sync `0x05` and address `0xff` — decoding it validates both the 10-bit framing and the CRC), and `CorruptReplyIsRejected` (a flipped CRC bit never satisfies the read). The CRC/framing helpers in the test are independent reimplementations of upstream `tmcuart.py`/`logextract.py`, so a bug in the port cannot hide behind them. **SPI chain datagrams now validated too** — a firmware-side `TmcSpiEmu` in the same test file models the TMC shift register (40-bit `{addr|w, b3..b0}` frames, per-group register file, and the one-transaction-late response pipeline that makes upstream `reg_read` send the command twice and `reg_write` verify through a dummy read): `ReadReturnsRegisterAfterPrimingTransaction` (read frame on the wire + decoded value/status), `WriteStoresRegisterAndVerifiesOnWire` (write frame `{reg|0x80, BE value}` persists and reads back), `DaisyChainPositionsAddressIndependentChips` (chainLen=2 padding layout `[zeros][frame]`/`[frame][zeros]`, each position hitting its own chip), and `ChainWriteTouchesOnlyItsPosition`. **Still open**: `DUMP_TMC`/`SET_TMC_FIELD` command surface, stealthchop/coolstep/`INIT_TMC` behavior, and the per-driver register maps (only field encode/decode + current helpers are covered).
- Environmental/ADC sensors: several comments still say families are unported or deferred; finish all documented sensor types, calibration equations, min/max validation, sampling/reporting, and fault behavior. **PARTIAL (I2C + 1-Wire path + LM75/AHT3X/SHT3X/HTU21D/DS18B20)** — `tests/klipper/test_klipper_host2_env_sensors.cpp` exercises the real `McuI2c` → legacy `i2c_transfer` → `i2c_response` path end-to-end over the loopback MCU fixture with a firmware-side register-file responder: `EnvSensorLm75.SamplesTemperatureOverI2cTransfer` (TEMP register decode `{int, lsb<<7}` → 0.5 °C resolution, periodic `lm75_report_time` sampling, status reporting) and `EnvSensorLm75.BusErrorInvokesShutdown` (`i2c_bus_status=NACK` → `invoke_shutdown`), `EnvSensorAht.Aht3xMeasuresTemperatureAndHumidity` (measure command + empty-write 6-byte read, status-byte busy/calibrated bits, 20-bit temp/humidity decode → 25.0 °C/50%), `EnvSensorSht3x.InitSequenceAndPeriodicFetchWithCrc` (break/soft-reset/status-read/periodic-mode init sequence, per-field CRC-8 validation, `-45 + 175*rtemp/65535` decode), `EnvSensorHtu21d.SamplesTemperatureAndHumidityWithDeviceIdCheck` (serial device-id read + checkCrc8, resolution write — including the upstream quirk where the register value is passed as `minclock` and never sent — per-sample temp/humidity reads with the 16-bit LFSR CRC, `0.002681*rtemp-46.85` decode, humidity status-bit clear + HTU21D temp compensation), and `EnvSensorDs18b20.ReportsTemperatureFromOneWireResult` (not I2C: `config_ds18b20`/`query_ds18b20` config commands + unsolicited `ds18b20_result` frames with milli-degree `value`, requiring the three missing dict entries added to `StandardCommands.hpp` from upstream `klipper.dict`). Writing these tests surfaced and fixed a real upstream divergence: upstream `msgproto` wraps enum-named response params in `Enumeration` and reverse-maps the wire integer to the key string on every response, and `i2c_bus_status` was never declared in the data dictionary — so host2 delivered a raw integer that could never equal `"SUCCESS"` and every legacy `i2c_transfer` would log an error + shutdown. Fix: `i2c_bus_status` enum added to `StandardCommands.hpp` (values from upstream `src/i2ccmds.h`), `DataDictionary::reverseEnum` added (exact keys + trailing-digit range expansion, inverse of `resolveEnum`), and `McuSerial::dispatchDecoded` now reverse-maps any response param whose name matches an enum name or ends `_<enum>` (upstream `"?<value>"` format for unknowns). Note: the best-effort PRODID probe in `initSensor` may be skipped when `klippy:connect` fires before the async MCU config handshake finishes `i2c_set_bus` — upstream swallows that error identically (`// ignore errors since many chips don't have it`), so it is intentionally not asserted. Upstream ordering quirk verified against `bus.py`: a sensor's first `i2c_write` issued inside its `klippy:connect` handler lands in `_to_write` *after* `MCU_i2c._handle_connect` already flushed — it is silently dropped upstream too (the SHT3X break pulse is the observed case; harmless since it is only a wake-up - host2's post-init flush actually delivers it, a benign superset). `EnvSensorBase` humidity status lives on the `<prefix> <sensor>` object, not `PrinterSensorGeneric` (temperature only). `EnvSensorBme280.SamplesTemperaturePressureHumidity` + `EnvSensorBme280.Bmp280ChipSkipsHumidity` (chip-id probe 0xD0 → BME280/BMP280 dispatch, RESET + STATUS IM_UPDATE poll, CAL_1/CAL_2 little-endian calibration decode incl. packed 12-bit H4/H5, CONFIG/CTRL_HUM/CTRL_MEAS init writes, 8-byte PRESSURE_MSB block decode, full Bosch `compensateTemp`/`compensatePressureBme280`/`compensateHumidityBme280` polynomial chain → 25.0 °C / 1013.24 hPa / 50.0 %; BMP280 chip id 0x58 takes the 6-byte read with no CTRL_HUM write and no humidity status). Covering BME280 surfaced two real host2 divergences in `McuI2c`: (1) upstream `i2c_transfer`/`i2c_read` have no `_configured` gate — upstream's config exchange runs synchronously inside the first `klippy:connect` handler so reads at connect time are already ordered after `i2c_set_bus`; host2's exchange is async, so `i2cTransfer` now waits for `build_config` (bounded by serial connectivity) instead of throwing, and the `pendingWrites_` flush moved from `klippy:connect` to `registerPostInitCallback` (the point where config commands are on the wire — the true upstream `_handle_connect` equivalent); (2) response matching completes *every* pending waiter keyed on `(name, oid)`, and host2 detaches write-transfers where upstream blocks — overlapping `i2c_response` waiters cross-delivered an empty write response into the PRESSURE_MSB read. `i2cTransfer` now chains transfers FIFO per bus via a `Completion<void>` tail, restoring upstream's one-outstanding-waiter invariant. The remaining BMxx80 variants are covered by `EnvSensorBme280.Bme680SamplesTemperaturePressureHumidityGas` (chip id 0x61 → BME680 dig layout, forced-mode sampling gated on EAS_STATUS_0 new-data bit, periodic CTRL_GAS_1 run/idle, GAS_R_MSB 10-bit gas decode + RANGE_SWITCHING_ERROR read → 25.0 °C / 1013.0 hPa / 50.2 % / ~437987 gas), `EnvSensorBme280.Bmp180TwoPhaseTemperaturePressure` (chip id 0x55 → MSB-first 11-word CAL_1 at 0xAA, per-sample CTRL_MEAS temp (0x2E) then pressure (0x34|osPres<<6) conversions both read back from 0xF6 — exercises the new per-register read queue in the fake → 25.0 °C / 1013.0 hPa, no humidity), and `EnvSensorBme280.Bmp388StatusGatedSampling` (chip id 0x50 via the 0x00 BMP3 fallback → own register map, STATUS 0x03 bit5/bit4 gating temp/press reads, PWR_CTRL/OSR/ORD/INT_CTRL init writes, 21-byte CAL_1 at 0x31 → 25.0 °C / 1013.0 hPa, no humidity). SPI thermocouple/RTD sensors are covered by the `SpiTempSensor` suite in the same file (firmware-owned SPI: `config_thermocouple`/`query_thermocouple` config commands + unsolicited `thermocouple_result` frames, requiring the three missing dict entries + `thermocouple_type` enum added to `StandardCommands.hpp` from upstream `klipper.dict`): MAX31855/MAX31856/MAX6675 shift/mask/sign decode → 25.0 °C each, MAX31865 Callendar-Van Dusen RTD decode → ~25.0 °C, and a fault-frame test proving `handleFault` logs chip-specific warnings without touching temperature. `EnvSensorLm75.OutsideMinMaxInvokesShutdown` covers the temperature_sensor min_temp/max_temp → `setupMinMax` → `sampleOnce` out-of-range `invoke_shutdown` path (and surfaced a real divergence: host2 passed `max_temp`'s bound as `maxval` instead of upstream's `above=min_temp`, rejecting every `max_temp > min_temp` config — fixed in `PrinterSensorGeneric`). `tests/klipper/test_klipper_host2_adc.cpp` (`AdcTemperature` suite) covers the `[adc_temperature]`/`temperature_sensor` -> `MCUAdc` path end-to-end: `config_analog_in`/`query_analog_in` wire encoding (pin-name->enum resolution, sample_ticks/rest_ticks, bytes_per_report, and min_value/max_value derived from min_temp/max_temp through the converter's reverse-interpolate — the host's half of the firmware range check — plus range_check_count=4), and `analog_in_state` LE-u16 decode into temperature + measured_min/max_temp. Required adding the `ADC_MAX` constant to `withStandardCommands` (upstream src/*/adc.c declares it per-firmware). Writing it surfaced a real UAF: `PrinterADCtoTemperature` and `PrinterTemperatureMCU` stored a raw `AdcPin*` while the owning pin shared_ptr was dropped at ctor end (upstream the MCU owns it) — both now retain the pin object, matching the existing `PrinterADCScaled::pinObjects_`/`Buttons::adcObj_` pattern. `AdcScaled.VrefVssaScaleConsumerSamples` covers `[adc_scaled]` end-to-end: three per-pin `config_analog_in`/`query_analog_in` streams (vref/vssa with default 0..ADC_MAX*sample_count bounds and no range check; the consumer inheriting the sensor's min/max-derived bounds verbatim, matching upstream's forwarding), exponential `calc_smooth` convergence on vref/vssa, and the (v-vssa)/(vref-vssa) scaling feeding the AD595 converter. Note: firmware `next_clock` must be realistic — a zero/negative readTime makes calc_smooth's adjTime negative and corrupts the smoothed rails. `Adc1x1x.Ads1115SamplesTemperatureOverI2c` covers `[ads1x1x]` end-to-end over the shared `FakeI2cDevice` (promoted into `host2_mcu_fixture.hpp`): general-call reset on klippy:connect, per-sample config-register write (verified pcfg = OS_SINGLE|AIN0|PGA4.096V|MODE_SINGLE|comp|8SPS = 0xC303), OS_SINGLE polling, 16-bit conversion decode with the pgaVoltage/adcVoltage remap, and range-check min/max forwarding. Writing it surfaced a real crash: `ADS1X1XChip::mutex_` was default-constructed (null ReactorMutex state) — every [ads1x1x] config segfaulted on first sample; now initialized from `printer->reactor().mutex()` like every other ReactorMutex member. `Ldc1612.ConfiguresRegistersAndStreamsSamples` + `Ldc1612.IntbPinSelectsWithIntbConfig` (`tests/klipper/test_klipper_host2_ldc1612.cpp`) cover the LDC1612 bulk sensor end-to-end: config-time `config_ldc1612{,_with_intb}` commands (intb_pin resolved through the `pin` enum — out-of-range names throw EnumerationError upstream-faithfully), `startMeasurements`' MANUFACTURERID/DEVICEID I2C probe reads, the 8-register init sequence (RCOUNT0/OFFSET0/SETTLECOUNT0/CLOCKDIVIDERS0/ERRORCONFIG/MUXCONFIG/CONFIG/DRIVECURRENT0 verified byte-exact), `query_ldc1612` rest_ticks = secondsToClock(0.5/dataRate), and `sensor_bulk_data`/`sensor_bulk_status` streaming through FixedFreqReader -> convertSamples (raw & 0x0fffffff mantissa * freqConv -> frequency mHz, z placeholder 999.9, error-bit logging paths). Required the bulk-sensor/trigger-analog/spi-angle command formats + enums added to `StandardCommands.hpp` (upstream klipper.dict @ ce7002b). Writing it surfaced a real port bug: `Ldc1612` called `getInt`/`getFloat` with upstream's `(name, default, minval, maxval)` signature against host2's `(name, minval, maxval)` — every ldc1612-derived config threw 'must be specified'; now `getIntOr`/`getFloatOr` with the upstream defaults. Still open: ads1220/ads131m0x (load_cell bulk sensors, SPI fixture needed), HX71x (GPIO bit-bang), trigger_analog/sos_filter sessions, spi_angle, and the firmware-side out-of-range -> 'ADC out of range' clarify path.
- Load cells (`hx71x`): **HX711 E2E** — `tests/klipper/test_klipper_host2_hx71x.cpp`
  drives `[load_cell] sensor_type=hx711` (`dout_pin`/`sclk_pin` on the loopback MCU)
  through the real `HX71xBase` → `FixedFreqReader` → `BatchBulkHelper` path: firmware-side
  `config_hx71x`/`query_hx71x`/`query_hx71x_status` handlers stream a `sensor_bulk_data`
  frame of 12 LE-int32 counts and the test observes decoded batches through the
  `load_cell/dump_force` webhooks mux endpoint (rows `[time, grams, counts, tare_counts]`).
  Writing it surfaced and fixed three real bugs: (1) `HX71xBase` passed `std::nullopt`
  as the `gain` choice fallback, so a `[load_cell]` without `gain` threw
  "Choice 'None' ... is not a valid choice" instead of defaulting to `A-128`
  (upstream `getchoice(..., 'A-128')`); (2) `LoadCellCommandHelper` registered the
  `LOAD_CELL_*` mux commands twice for an unnamed `[load_cell]` section (duplicate
  registration throws); (3) the wire `rest_ticks` assertion pins
  `secondsToClock(1/(kHxUpdateInterval*sps))`. Remaining for `load_cell`: the
  ADS1220/ADS131M0X/CS1237 sensor paths and `load_cell_probe` tap/calibration flows.
- Eddy-current probe (`probe_eddy_current`): **E2E** —
  `tests/klipper/test_klipper_host2_eddy.cpp` loads `[probe_eddy_current eddy]
  sensor_type=ldc1612` through `registerAdvancedProbeModules` → `eddyProbeFactory`
  and exercises the real object graph (`PrinterEddyProbe` → `EddyCalibration` +
  `Ldc1612` + `EddyTaSensor` + `McuTriggerAnalog` + `TaMcuSosFilter`) over the
  loopback MCU: `FakeI2cDevice` answers the LDC1612 register file while firmware-side
  handlers answer `config_ldc1612`/`config_trigger_analog`/`config_sos_filter`/
  `ldc1612_attach_trigger_analog` and stream `sensor_bulk_data` frames of 12
  samples (mantissa `0x01000000` = exactly 1.5 MHz at the default clock/sensorDiv).
  Batches are observed through the `ldc1612/dump_ldc1612` webhooks mux endpoint
  (`sensor=eddy`) with the `calibrate = 0:1000000,2:2000000` table applied —
  `EddyCalibration::applyCalibration` bisect+interpolation maps 1.5 MHz to
  z = 1.0 mm per row `[time, freq, z]`; `query_ldc1612` `rest_ticks` pins
  `secondsToClock(1/(kLdcUpdateInterval*freq))`. Writing it surfaced and fixed a
  real bug: `PrinterEddyProbe`'s ctor called `shared_from_this()` for
  `addObject("probe", ...)`, which throws `bad_weak_ptr` before `make_shared`
  completes — every `[probe_eddy_current]` config would have failed at load;
  the registration is now deferred to `registerProbeAlias()` called by the
  factory (same pattern `LoadCellProbe` already uses). The descend probe
  session is now E2E as well (`EddyProbe.DescendProbeFiresTriggerAnalogAndReportsZ`):
  full cartesian config + `G28 Z` homing, then `PROBE` drives
  `EddyDescend::runProbe` → `probingMove` → `trigger_analog_home` arm /
  `trsync` dispatch / `stepper_stop_on_trigger` binding / mid-move trigger /
  `clearHome` disarm + `trigger_analog_query_state` → `trigger_analog_state`,
  with the LDC1612 bulk stream feeding the `[lastTrigger+0.05,+0.15]` gather
  window and `eddyProbeResultsFromAvg` producing the reported z. `TrsyncEmu`
  gained the `trigger_analog_home`/`trigger_analog_query_state` handlers
  (reusing the stepper-travel trigger model; `monitor_ticks==0` disarms per
  upstream `command_trigger_analog_home`). Writing it surfaced and fixed two
  real bugs: `McuTriggerAnalog::clearHome` sent 8 params to the 7-param
  `trigger_analog_home` format (every probe session died with "Failed to
  encode"), and `PrinterEddyProbe`'s ctor built `LookupZSteppers` as a
  temporary whose `klippy:mcu_identify` handler dangled (now a
  `zSteppers_` member). The emu also had to mirror upstream
  `ta->homing_clock` semantics (armed clock → trigger time, survives disarm)
  or `clearHome` read back 0 and the host reported "No trigger". Scan and
  tap sessions are now partially covered: `EddyProbe.ScanMethodGathersSamplesAtCurrentPosition`
  drives a real `PROBE METHOD=scan` session (dwell + bulk-stream gather +
  result), and `EddyProbe.TapMethodAnalyzesPullbackAndReportsZ` exercises
  the full tap path — descend, trigger, lift, gather — but is `GTEST_SKIP`ped:
  `EddyEmu`'s pullback curve emits freq vs the MCU step schedule replayed
  at sequence-derived sample times, while the host pairs each sample with
  `getPastMcuPosition()` (its own sequence→clock regression). The two time
  bases diverge ~70 ms nonlinearly with poll batching, so `EddyTapBestFit`
  never sees the slope kink ("no contact found" for every offset tried).
  The skip TODO documents the unblock condition (exact sample-time
  anchoring to the host ptime domain). Remaining for `probe_eddy_current`:
  `PROBE_EDDY_CURRENT_CALIBRATE`/`NEXT` gcode flows and the tap
  freq/ptime alignment above.

- Test-suite build ergonomics (not parity work, but it gates every R-item): the
  Klipper suite is split into `tether_klipper_{core,host2,motion,features}_tests`
  (30/31/29/30 TUs) with `tether_klipper_tests` kept as an aggregate CMake target,
  and builds now route through ccache (`-DTETHER_USE_CCACHE=ON`, default). All 2392
  tests pass across the four binaries (thermal-integration excluded).

- Filament sensors: prove motion-aware switch/encoder behavior at print time, runout/pause insertion, insert/remove detection, event debounce, negative/positive movement, and interaction with virtual SD. **PARTIAL (switch sensor)** — `tests/klipper/test_klipper_host2_filament.cpp` now covers `RunoutRunsPauseGcodeWhenConfigured` (a runout edge while `idle_timeout.state == "Printing"` fires `runoutEventHandler`, which calls `pause_resume.send_pause_command()` immediately and then the `PAUSE\n` + `runout_gcode` script — `isPaused()` becomes true) and `EdgeReversalWithinEventDelayDoesNotFire` (upstream `note_filament_present`: the first edge past `event_delay` fires, a reversal inside the window is dropped while `filament_detected` still tracks the physical state), alongside the existing insert-flow, `QUERY_/SET_FILAMENT_SENSOR` mux and disabled-sensor coverage. Notes pinned down while writing these: the runout path is gated on `idle_timeout.get_status()["state"] == "Printing"` (upstream parity, so the test supplies a stub `idle_timeout`), and `pause_on_runout = True` implicitly loads an *empty* `runout_gcode` template so `hasRunoutGcode_` is true even with no `runout_gcode` option. **Encoder + width sensors now covered** — `tests/klipper/test_klipper_host2_filament_motion.cpp` (2 tests, real-MCU extruder stack): `EncoderRunoutAfterDetectionLength` (encoder tick re-arms the window at current E + `detection_length`; the 0.25 s `extruderPosUpdateEvent` timer fires runout → `runout_gcode` once extrusion exceeds it — with `pause_on_runout = False` exercising the upstream-conditional `PAUSE\n` prefix, which was a real divergence fixed in `RunoutHelper::runoutEventTask`) and `EncoderTickResetsDetectionWindow` (ticks inside the window prevent runout). `tests/klipper/test_klipper_host2_filament_width.cpp` (5 tests, fake `IPinChip` ADC pins on the `pins` object + real extruder): tsl1401cl flow compensation (`M221 S<percent>` = nominal²/width², missing-filament → S100, QUERY/toggle) and hall two-point raw→mm calibration converging through the (5d+new)/6 filter plus runout gcode when diameter leaves [min,max]. Pinned-down quirk: `toolhead.commandedPos_` jumps to a move's end at queue time and width-sensor `filament_array` entries are stamped `epos + measurement_delay` with one pop per 1 s tick — a single large extrusion leaves the trailing entry permanently pending (upstream-faithful), so tests stream 5 mm steps. **Still open**: negative/positive extruder movement edge cases for the encoder, palette2, and the runout → virtual-SD pause path end-to-end (needs `virtual_sdcard` + a real SD file in the same fixture).
- LEDs/display/menu: display groups currently parse but `DisplayGroup::show()` is deferred, and earlier code referenced fake surfaces. Implement real display objects/chips, backlight/brightness, glyphs, menus/templates, encoder/button input, timed rendering, and physical pin output. No “would be displayed here” output is acceptable.
- Utility modules (`save_variables`, delayed G-code, sdcard loop, exclude object, tuning tower, idle timeout, statistics, buttons, duplicate pin override, multi-pin, verify heater, PID calibrate) need per-command/status fixtures. `ExcludeObject.cpp` already notes tuning tower is not ported. **PARTIAL** — `exclude_object` now has a 7-test suite (`tests/klipper/test_klipper_host2_exclude_object.cpp`, over the loopback MCU fixture so gcode_move/toolhead are real): `EXCLUDE_OBJECT_DEFINE` parsing (uppercased names, `CENTER`/`POLYGON` payloads, sorted definitions in the status dict), `EXCLUDE_OBJECT NAME=`/`RESET=` semantics (idempotent exclusion, per-name un-exclude, bare reset), `EXCLUDE_OBJECT_START`/`_END` current-object tracking (including the null status when idle), `EXCLUDE_OBJECT CURRENT=1` → `CommandError` "There is no current object to cancel", `EXCLUDE_OBJECT_DEFINE RESET=1` clearing definitions *and* exclusions, and the list commands' output (`// Known objects: A`, `// Excluded objects: A`). `ExcludeObjectMoveTransform.SkipsMovesAndCompensatesExtrusion` exercises the move-transform path end-to-end (real extruder + `setMoveTransform`): after `initial_extrusion_moves` priming, `EXCLUDE_OBJECT_START` drops travel+extrusion moves physically (toolhead position frozen) while gcode_move's logical position still advances via the transform offsets, and `EXCLUDE_OBJECT_END` resumes motion with the skipped-extrusion E debt compensated (physical E = commanded − skipped delta). Axes are marked homed via `toolhead->setPosition(pos, "xyz")` rather than G28 — the emulated endstop's dry-run trigger lands after the host's move-end deadline, so plain cartesian G28 cannot complete against `TrsyncEmu` without `defaultTriggerSteps`. Already covered elsewhere: `save_variables` (7), `delayed_gcode` (6), `sdcard_loop` (3), `tuning_tower` (5), `idle_timeout` (4), `buttons`/`rotary_encoder` debounce (5), `duplicate_pin_override` (2). `verify_heater`/`homing_heaters`/`pid_calibrate`/`heater_bed`/`heater_generic` now have an 11-test suite (`tests/klipper/test_klipper_heater_modules.cpp`, real-MCU HomingFixture + injectable `test_sensor`): M140/M190/SET_HEATER_TEMPERATURE/M105, HeaterCheck stall->shutdown + debugoutput opt-out, homing target save/restore + flaky-stepper eligibility + connect-time validation, and ControlAutoTune peak recording -> `PID parameters:` report. The suite caught a real bug: `secondWord()` returned the first word, so every `[verify_heater <name>]` section looked up a heater named "verify_heater" at klippy:connect (fixed). `[statistics]`/`system_stats` covered by 3 tests in `test_klipper_utilities.cpp` (registration, status/stats fields, 1 Hz object-stats aggregation via `Printer::setLogSink`). Still open: `exclude_object`'s `was_excluded_at_start`/polygon-region variants of the move transform, and per-driver TMC register maps / DUMP_TMC / SET_TMC_FIELD / INIT_TMC command surface. `multi_pin` is covered by 5 tests in `test_klipper_misc_modules.cpp` (`MultiPin.*`: digital fan-out to children, outer `!` propagation, unconfigured-name PinError, double-setup rejection, PWM fan-out).
- CAN/error MCU/misc support: implement or explicitly reject with upstream-native config errors. Hidden defaults and silent omissions are prohibited.

### R11. Native UDS and webhooks conformance (`KLIPPY-069`)

Current tests exercise UDS-shaped endpoint plumbing, but they do not prove a native host object graph.

- Implement the real `webhooks` printer object and lifecycle (`state`, `state_message`, subscriptions, endpoint registration, remote methods, mux endpoints) in host2.
- Route all endpoint mutations through the reactor/HostInstance thread. Endpoint worker threads must never mutate printer state directly.
- Match upstream methods and error envelopes for `objects/list`, `objects/query`, `objects/subscribe`, `gcode/script`, `gcode/help`, `gcode/subscribe_output`, `emergency_stop`, `register_remote_method`, connection close behavior, partial frames, malformed JSON, ids including null/string, and notification ordering.
- Add concurrency tests with multiple clients, subscriptions, disconnects, large frames, fragmented/coalesced messages, shutdown during a request, and remote method callbacks.
- Only after native klippy endpoints pass, maintain Moonraker-prefixed aliases as an adapter layer rather than confusing them with klippy parity.

### R12. Moonraker separation (`KLIPPY-070`)

Create the planned `src/klipper/moonraker/` adapter boundary. Native klippy objects/endpoints must not depend on Moonraker-specific machine/power/history behavior. Move or namespace Moonraker-only endpoints and document which API surface is native klippy, which is Moonraker compatibility, and which is Tether extension.

### R13. Populate and enforce the executable parity matrix (`KLIPPY-071`)

This is mandatory acceptance work, not documentation polish.

- Every fixture row in `docs/KlipperParityMatrix.md` is currently `PENDING`. Populate it with executable fixtures under `tests/klipper/parity/fixtures/` and extend `tools/klipper_parity/generate_inventory.cpp` or a proper runner.
- Each fixture must record config, input transcript, expected upstream object set, command acceptance/errors/output, status keys/types, macro output, virtual-SD lifecycle events, and relevant MCU command bytes/timing.
- Start with Appendix C fixtures, then add one fixture per upstream module family. A fixture that only checks “server did not crash” is not acceptable.
- Gate completion of each module ticket on its rows changing from `PENDING` to passing, with failures linked to exact upstream evidence.

### R14. Replace and remove the legacy facade (`KLIPPY-072`)

- Migrate production endpoints/examples to `HostInstance`.
- Delete or quarantine legacy fallback behavior only after feature migration. Do not leave two object models answering the same command differently.
- Remove legacy registrations that are not backed by host2 modules. Unknown commands/configs must fail, not be accepted by facade compatibility code.
- Audit `examples/klipper_http.cpp` for manual virtual-SD pumping and remove it.
- Add a test that no `KlippyInstance` objects are constructed in native parity startup.

### R15. Documentation and generated matrices (`KLIPPY-073`)

Generate the supported config/command/status matrix from the actual host2 registry and parity fixtures. Do not manually mark support. Document intentional deviations and Tether extensions separately from native parity. Update build/API docs only after behavior is true.

### R16. Hardware validation campaign (`KLIPPY-074`)

`tests/klipper/hardware/` currently contains scaffolding, not evidence of a successful campaign.

- Record exact hardware, firmware build, wiring, host transport, config, commit, upstream reference result, host2 result, and artifacts in `LAST_RUN` for each campaign.
- Validate at minimum: cartesian homing, probing, mesh/tilt, extrusion/pressure advance, input shaping, heaters/PID safety, fans/output pins, TMC UART/SPI drivers, filament runout, virtual-SD print/pause/resume/cancel, multi-MCU sync, and shutdown/restart recovery.
- Loopback success is not physical validation. A hardware row cannot pass without oscilloscope/log/telemetry or a completed physical print demonstrating the claimed behavior.


## Appendix E — implementation traps that previously caused false compatibility

These are specifically prohibited in host2 code review:

- registering a command because documentation mentions it, before behavior exists;
- registering printer objects unconditionally;
- storing a numeric state field without using it in behavior;
- formatting “would be displayed here” or equivalent output;
- treating loopback success as proof of physical behavior;
- using current commanded position as if it were real-time machine position;
- running timers on endpoint threads;
- mutating printer state from UDS/HTTP worker threads;
- treating wall-clock completion as MCU print-time completion;
- hiding unsupported features behind defaults;
- implementing a superset command in a way that changes native behavior for native inputs;
- accepting config silently and failing only when a feature is used.

A code reviewer should reject any host2 merge that violates one of these rules.
