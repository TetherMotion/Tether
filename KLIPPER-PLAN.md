# Tether klippy parity — remaining work plan

**Upstream reference:** clean Klipper checkout at
`/home/uli/dev/Metexon/MetexonKlipperAdapter/klipper`, pinned at commit
`ce7002bedf37e938bb483572949f3703ac6476cb`. The upstream Python source in
`klippy/` is the authoritative behavioral contract.

This file intentionally lists only work that is still incomplete. Completed
migration history and completed implementation details are not repeated here,
except where an existing component is needed as implementation context for an
open item.

Do not close an item unless it has production integration, targeted regression
tests, and, where applicable, fixture evidence recorded in
`docs/KlipperParityMatrix.md`.

## Handoff status (P1 landed, verification incomplete)

P1 was committed and pushed as `fd772efb` ("klipper host2: restore upstream
`[printer]` config semantics (KLIPPER-PLAN P1)"). Verified at commit time:
`tether_klipper_core_tests` 716/716, `tether_klipper_motion_tests` 505/505,
`tether_klipper_features_tests` 778 pass / 5 skipped (pre-existing
Docker/vcan skips). A **full clean run of `tether_klipper_host2_tests`
(501 tests) was never completed** — it was interrupted mid-run. Observed
before interruption:

- `KinematicsHost2.PolarHomeHomesXyAndZTogether` failed once inside the
  suite (`homed_axes` was `""` instead of `"xyz"`) but **passed on an
  isolated rerun** — treat as flaky/timing until proven otherwise.
- `LevelingE2E.QuadGantryLevelAdjustsFourZSteppers` failed **twice** with
  `!! No trigger on stepper_z after full movement!!` during the
  `QUAD_GANTRY_LEVEL` probe descend (once inside the suite, once isolated,
  ~167 s runtime). Uninvestigated — could be a real P1 regression
  (four-Z-rail homing/probe path) or an emu-trigger timing flake. First
  thing to check on takeover: rerun it isolated, then against the parent
  commit `b6363e9c` if it reproduces.
- All other host2 tests observed up to the interruption point passed,
  including the new `HostInstance.LegacyToolheadSectionFailsAtStartup`
  regression test.

Working tree leftovers (unrelated to P1, do not commit blindly):
untracked runtime artifacts `printer_vars.cfg`, `save_variables.cfg`;
`dependencies/glyb` submodule shows modified.

---

## P1 — Restore upstream `[printer]` config semantics and object inventory — COMPLETE

Completed: host2 root config wrappers (`PrinterConfig::readConfig()` and
`readMainConfig()`) are now bound to the `'printer'` section exactly like
upstream `configfile.py`; `ToolHead` is constructed from that root wrapper;
the invented `[toolhead]` section was removed from `SimPrinter`, all host2
tests, and every `ConfigWrapper` root binding in the test suite (unknown
sections now fail with upstream's `Section 'x' is not a valid config
section` wording, pinned by `HostInstance.LegacyToolheadSectionFailsAtStartup`).
The unconditional object list was restored to upstream's seven defaults
(`gcode_move`, `homing`, `idle_timeout`, `statistics`, `manual_probe`,
`tuning_tower`, `garbage_collection`); `aio_executor`, `print_stats`,
`pause_resume`, `display_status`, and `exclude_object` are again created
only by explicit config sections or lazy consumer loads
(`virtual_sdcard`, filament sensors, display, `[exclude_object]`).

Module-universe policy (decision recorded): host2 supports exactly the
122 upstream extras module entry points at the pinned baseline (121
top-level files plus the `display` package) plus the documented Tether
extensions (`[ir_texec]`/`TEXEC`, which only activate when explicitly
configured and never alter strict-parity configs). Third-party Python
`extras` modules are unsupported: an unknown section fails config
validation with `Unable to load module '<name>'`/unused-section errors,
matching the "no silent ignore" standing constraint. There is no shim or
embedding path for arbitrary upstream plugins.

Remaining cross-references (tracked elsewhere, not open P1 work):

- The eight parity fixtures still fail upstream validation for reasons
  unrelated to the `[printer]` binding (missing `position_endstop`,
  invalid option names, Jinja dialect, pin conflicts). Their correction is
  P5 required-work item 3; until then the fixtures cannot demonstrate the
  P1 acceptance "loads without `[toolhead]`".
- Machine-readable object-inventory parity evidence belongs to the P5
  matrix; the code-side inventory rules are now upstream-faithful.

---

## P2 — Implement the missing klippy-equivalent runtime and API socket

`host::HostInstance` is only a single-run library composition root. There is
still no production executable or host2-native API transport comparable to
running upstream `klippy/klippy.py`.

### Evidence

- `include/tether/klipper/host/HostInstance.hpp` explicitly says restart
  looping — creating a new reactor and printer per attempt — is the caller's
  responsibility. No production caller exists.
- No executable in `src/`, `tools/`, or `examples/` loads a user-supplied
  `printer.cfg`, creates the upstream input PTY and API socket, connects to
  real serial/CAN MCUs, logs like klippy, and performs the restart loop.
- Host2 `Webhooks` implements endpoint registration and request semantics,
  but there is no host2 `ServerSocket`/`ClientConnection` implementation.
  The only AF_UNIX server in the tree is the legacy
  `src/klipper/klippy/KlippyUdsServerCore.cpp`. Host2 tests use in-memory
  `FakeWebhookClient` implementations.
- Upstream `klippy/webhooks.py` accepts clients on the `apiserver` AF_UNIX
  socket, frames both requests and responses as JSON followed by byte
  `0x03`, handles partial writes and unresponsive clients, closes clients on
  `klippy:disconnect`, and dumps recent requests during shutdown analysis.
  None of that transport behavior currently exists in host2.
- Host2 has the `debuginput`/`debugoutput`/`dictionary` fields in
  `StartArgs` and many modules contain fileoutput-mode branches, but
  `Mcu::onMcuIdentify()` still always runs the real transport identify
  handshake. There is no equivalent of upstream
  `MCUConnectHelper._attach_file()`: open the debug output sink, load the
  supplied per-MCU dictionary, install it without identify, and connect the
  clock-sync fileoutput path. The advertised debug MCU mode is therefore
  internally inconsistent and unusable.

### Required work

1. Add a host2-native `ServerSocket`/`ClientConnection` transport for
   `Webhooks`:
   - bind/unlink the `apiserver` AF_UNIX path from the early webhooks
     construction point, but remain disabled when no `apiserver` is
     configured or when `debuginput` is active (upstream file-input mode);
   - accept nonblocking clients through the reactor;
   - split incoming data on `0x03` and preserve partial frames;
   - decode upstream request objects `{id, method, params}` and log/drop
     malformed frames without killing the client or printer;
   - serialize responses/notifications as compact JSON plus `0x03`;
   - implement partial-write wake handling, client close accounting, and the
     upstream unresponsive-client timeout behavior, with the once-per-second
     timeout check driven through the `Webhooks` object stats path;
   - bind early enough that API clients can observe `startup`, config error,
     MCU error, shutdown, and `ready` transitions while the asynchronous
     host2 connect poll is still in progress;
   - close/unregister everything on `klippy:disconnect` and expose request
     logs for `klippy:analyze_shutdown`.
2. Add a production executable (for example `tether_klippy`) that mirrors
   the useful upstream CLI surface: config path, `-I/--input-tty`,
   `-a/--api-server`, `-l/--logfile`, `-v`, and debug input/output modes
   where practical. It must populate the upstream-shaped `start_args`
   metadata (`software_version`, `cpu_info`, `device`, and
   `linux_version`) because both the rollover log header and the webhooks
   `info` response expose those fields. Also replace or consciously record
   the current placeholder `info` values (`klipper_path` is hardcoded to
   `"klipper"` and `python_path` to an empty string) with meaningful
   host2 installation/executable metadata or explicit permanent deviations.
3. Create the input PTY (upstream default `/tmp/printer`) or open debug
   input, pass its fd through `StartArgs::gcodeFd`, and let the existing
   `GcodeIO` object process it. Match upstream `util.create_pty()` where
   practical: replace any existing symlink/path, symlink the slave pts at
   the requested name, chmod the slave `0660`, disable echo, and use the
   nonblocking master fd.
4. Implement the upstream debugoutput/fileoutput MCU path or remove the
   half-implemented branches. The implementation must parse the dictionary
   artifacts accepted by upstream, support the upstream per-MCU output-file
   naming, bypass the transport identify handshake, install the dictionary
   and constants in `McuSerial`, use the fileoutput clock-sync mode, and
   provide the dummy response behavior upstream modules already expect.
   `Mcu::isFileoutput()` must never be true while the object is still trying
   to perform a real serial identify.
5. Use the default real-transport MCU factory for serial MCUs; CAN depends
   on P6.
6. Implement upstream-style process lifecycle around `HostInstance::run()`:
   `startup` → `restart`/`firmware_restart` creates a fresh reactor/printer,
   while `exit`/`error_exit` terminates. Preserve the one-second delay
   between restart attempts and the correct `start_reason`.
7. Implement enough logging/rollover support for a production deployment:
   human-readable logfile output, config dump, connect errors, shutdown
   analysis, software/version/device information, and no stderr-only silent
   failures.
8. Add integration tests using a real AF_UNIX client and PTY, not only
   in-memory fake clients. Cover partial frames, multiple requests in one
   write, partial socket writes, subscriptions/notifications, client
   disconnect, restart, and shutdown.

### Acceptance

- A command such as
  `tether_klippy printer.cfg -I /tmp/printer -a /tmp/klippy.sock -l klippy.log`
  starts host2 against a real or simulated serial MCU.
- A client can connect to `/tmp/klippy.sock`, call `objects/query`,
  subscribe to status, run `gcode/script`, and receive upstream-framed
  responses.
- G-code written to `/tmp/printer` is executed and responses are written
  back through the PTY path.
- `RESTART` and `FIRMWARE_RESTART` rebuild the printer object graph and
  reconnect MCUs; `M112`/fatal shutdown paths do not silently continue.
- The executable is wired into the hardware-validation scripts rather than
  being an example-only shell.

---

## P3 — Finish migration off the legacy `KlippyInstance` facade

The facade is still compiled, tested, documented, exported to Python, and
used by the matrix-teststand host. The host2 bridge and `SimulatedMcu` are
useful migration scaffolding, but they are not the final architecture.

### Remaining live dependencies

- `examples/matrix_teststand_host.cpp` directly constructs
  `KlippyInstance`. It uses facade-specific access to the motion backend,
  manual stepper configuration, position polling, direct object mutation,
  and custom `TS_HOME`/`TS_POS`/`TS_SYNC` commands. A mechanical include
  swap is not sufficient; the replacement needs a host2 design for these
  teststand-specific operations.
- `python_bindings/bindings/klipper_bindings.cpp` and
  `python_bindings/src/tether/klipper.py` export `KlippyInstance` plus many
  legacy object classes. Decide whether the Python API is replaced by a
  host2 `HostInstance` binding, versioned as a legacy API and then removed,
  or intentionally retained with a clear owner.
- `KlippyServer` no longer requires a live `KlippyInstance`, but its public
  object/callback model is still the legacy facade model: host2 objects are
  wrapped in `klippy::PrinterObject` adapters by `KlippyServerHost2`, while
  endpoint callbacks cross from UDS/HTTP threads into the host2 reactor via
  posted tasks and shared lifetime guards. Deleting only `KlippyInstance`
  therefore does not remove the legacy object model or the threading bridge;
  the service layer itself needs an explicit host2-native object/status and
  dispatch contract or an equally explicit decision to remain legacy.
- Facade tests remain concentrated in these files (about 524 `TEST` macros
  across 20 files):
  `test_klipper_auto_wire.cpp`, `test_klipper_autotuning_bridge.cpp`,
  `test_klipper_calibration.cpp`, `test_klipper_callbacks.cpp`,
  `test_klipper_e2_features.cpp`, `test_klipper_e3_features.cpp`,
  `test_klipper_e4_wiring.cpp`, `test_klipper_extended_commands.cpp`,
  `test_klipper_extrusion_compensation.cpp`,
  `test_klipper_instance_motion.cpp`, `test_klipper_megaplan.cpp`,
  `test_klipper_missing_features.cpp`, `test_klipper_motion_e2e.cpp`,
  `test_klipper_polar_winch.cpp`, `test_klipper_rotary_delta.cpp`,
  `test_klipper_stubs_fix.cpp`, `test_klipper_system_stats.cpp`,
  `test_klipper_tier_features.cpp`, `test_klipper_tmc_advanced.cpp`, and
  `test_klipper_tsl1401cl.cpp`.
- Several facade-only or facade-integrated Tether extensions need an explicit
  fate decision rather than silent deletion: extrusion compensation and the
  deconvolution controllers, the autotuning bridge, polar/winch/rotary-delta
  support, TMC advanced helpers, and any Marlin/CNC-oriented command surface
  that is not part of upstream Klipper parity.
- `docs/KlipperArchitecture.md` still presents `KlippyInstance` as the top
  level architecture. Generated `docs/api` references can be regenerated,
  but hand-written architecture documentation must be corrected.

### Required work

1. Migrate or redesign `matrix_teststand_host`:
   - use `HostInstance` and host2 MCU objects/transports for the firmware
     connection;
   - recreate custom teststand commands through host2 G-code registration;
   - replace direct facade object mutation with supported host2 mechanisms
     or a documented teststand extension module;
   - keep dummy-stepper binding and firmware-position readback behavior or
     explicitly document what is removed.
2. Decide and implement the Python binding migration. Do not leave two
   unversioned printer-object models exposed as equally supported APIs.
3. Decide the future of the Moonraker-facing service layer explicitly. Either
   decouple `KlippyServer`/`KlippyHttpServer` from facade object types and
   keep them as supported services over host2, or replace them with a
   host2-native implementation. A replacement must preserve the endpoint,
   subscription, file-root, authentication, and print-control behavior used
   by the examples; a retained service must not require `KlippyInstance`.
4. Triage every facade test file before deleting it:
   - delete tests that only test facade wiring/mechanisms;
   - port genuine upstream-behavior coverage to `test_klipper_host2_*`;
   - move useful low-level unit tests so they test reusable components
     directly rather than through `KlippyInstance`;
   - port valuable Tether extensions into host2 as documented extension
     modules, or delete them deliberately with a documented decision.
5. Remove the facade object graph and headers once references are gone. Do
   not remove independent low-level pieces that remain useful (transport,
   dictionary, motion math, service types) merely because they were
   historically under the facade include path; move or rename them instead.
6. Update architecture documentation to describe host2 as the production
   architecture, with `KlippyServerHost2` clearly marked temporary bridge
   scaffolding if it still exists.

### Acceptance

- No production code, example, test, or Python binding constructs or
  includes `KlippyInstance`.
- No genuine behavioral coverage is lost: surviving upstream-parity cases
  have host2-native regression tests, and surviving Tether extensions are
  explicitly documented as extensions.
- Examples and the HTTP/Moonraker-facing API run from host2 state. A bridge
  may remain only as a temporary, clearly marked compatibility layer with a
  removal item tracked here or in the parity matrix.
- `docs/KlipperArchitecture.md` no longer describes the facade as the
  current architecture.

---

## P4 — Resolve the non-upstream template dialect intentionally

This item is narrower than the old plan suggested. Single-brace upstream
expressions and callable macro actions are implemented and differential
tests pass. The remaining problem is an explicit dialect decision.

### Evidence

- Upstream `gcode_macro.py` creates
  `jinja2.Environment('{%', '%}', '{', '}')`: blocks use `{% ... %}` and
  expressions use single braces, for example `{ speed }` or
  `{ action_raise_error(msg="x") }`.
- With that upstream environment, `{{ speed }}` is a `TemplateSyntaxError`
  and `{% action_raise_error(...) %}` is an unknown-tag error.
- `src/klipper/host/TemplateEngine.cpp` normalizes upstream single-brace
  expressions for Jinja2Cpp, but deliberately continues to accept
  `{{ ... }}` as a Tether extension.
- `tests/klipper/test_klipper_host2_jinja.cpp` currently passes the
  `TemplateEngineTest.Differential*` tests, so the open issue is not a
  wholesale missing expression implementation.
- `tests/klipper/parity/fixtures/macros.cfg` is not an upstream-valid macro
  corpus: it uses `{{ ... }}` expressions and puts macro actions in block
  tags such as `{% action_raise_error(...) %}`.

### Required work

1. Choose one policy and encode it in tests:
   - **strict parity:** reject `{{ ... }}` in macro templates exactly as
     upstream does; or
   - **documented extension:** continue accepting it and record the
     extension in the parity matrix, while proving it does not change the
     meaning of any upstream-valid template.
2. Correct `tests/klipper/parity/fixtures/macros.cfg` to upstream syntax
   regardless of the policy: use `{ ... }` expressions and callable action
   expressions, not `{% action_* ... %}` block tags; quote
   `variable_msg` as a valid Python literal. Keep the semantic corrections
   tracked in P5 (feed units and `params` access) separate from the dialect
   decision.
3. Audit host2 macro/display tests for templates that depend on the
   extension and either convert them to upstream syntax or mark them as
   extension-only tests.
4. Keep the existing differential Jinja tests as regression coverage and add
   negative tests for whichever syntax is meant to be invalid.

### Acceptance

- The accepted/rejected status of `{{ ... }}` is explicit in
  `docs/KlipperParityMatrix.md`.
- The macro parity fixture is valid upstream Klipper input.
- Upstream-valid macros behave identically in host2; extension-only macros
  are clearly labeled if they remain supported.

---

## P5 — Build the parity-fixture execution harness and populate the matrix

The matrix is not yet a release gate: no evidence cell is populated, there is
no runner, and the only inventory tool is static and unbuilt.

### Evidence

- `docs/KlipperParityMatrix.md` contains eight fixture rows; 63 evidence
  cells are `PENDING` and the only other one is a prefilled `N/A` for macro
  motion.
- Its header still says `Plan source: KLIPPER-PLAN.md section 7`, but the
  plan has no section 7. It also defines only `PENDING`/`PASS`/`FAIL`/`N/A`
  even though the required outcome needs structured `DEVIATION` rows.
  `dependencies/reference/klipper-upstream.VERSION` similarly points at a
  now-nonexistent `KLIPPER-PLAN.md section 2.2` licensing note.
- `tools/klipper_parity/generate_inventory.cpp` only scans config text and
  prints section/option counts. It is not referenced by CMake and does not
  execute either upstream klippy or host2. Even the scan is wrong for the
  checked-in corpus: it looks only for `=` while the fixtures use upstream
  `key: value` syntax, so it currently reports zero options for nearly every
  fixture.
- No host2 binary consumes the configs in
  `tests/klipper/parity/fixtures/` and records object/command/status/output
  or motion behavior.
- At the pinned upstream baseline, all 122 upstream extras module entry
  points with a `load_config`/`load_config_prefix` function (121 top-level
  files plus the `display` package) have a same-named host2 registry entry.
  The 13 remaining upstream extras filenames are support libraries or
  sensor-type implementations with no independent load function
  (`bus`, `bulk_sensor`, `shaper_defs`, `tmc`, `tmc_uart`, `ads1220`,
  `ads131m0x`, `cs1237`, `hx71x`, `ldc1612`, `pulse_counter`,
  `shaper_calibrate`, and `trigger_analog`). Thus the open problem is not
  missing registry inventory; it is unverified behavioral fidelity and the
  lack of fixture coverage for much of that nominal surface.
- One concrete cross-module fidelity gap is already visible without the
  harness: `EndstopPhase::lookupTmc()` still claims host2 has no TMC driver
  modules and `PhaseCalc::calcPhase()` never calls
  `TmcDriver::getPhaseOffset()`. Those drivers and that interface do exist
  (and `ProbeAngle` already uses them), so configs combining
  `[endstop_phase]` with a TMC driver either lose the driver phase offset or
  fail with the spurious "phase unknown" path.
- Even with P1's `[printer]` binding fixed, the fixtures are not valid
  upstream `ce7002be` inputs. Running upstream `Printer._read_config()`
  (config validation only, no MCU connect) fails first at:
  - `bed_mesh_probe.cfg`: missing required `safe_z_home.home_xy_position`;
  - `corexy.cfg`, `minimal_cartesian.cfg`, and `multi_extruder.cfg`: missing
    required `stepper_x.position_endstop`;
  - `delta.cfg`: missing required `stepper_a.position_endstop`;
  - `full_featured.cfg`: missing required
    `filament_switch_sensor runout.switch_pin`;
  - `input_shaper_adxl.cfg`: pin `PF1` used as both ADXL345 chip select and
    software-SPI MOSI;
  - `macros.cfg`: Jinja syntax error in `gcode_macro HELLO` (P4).
- Iterating upstream validation after those first errors exposes further
  stale or invalid fixture content:
  - all seven cartesian/corexy-style fixtures omit `position_endstop` from
    every homing stepper;
  - `delta.cfg` already has the required `[printer] delta_radius`, but its
    `delta_diagonal_rods`, `delta_vertical_towers`, and `delta_print_radius`
    options are not upstream names. Move the rod length to per-stepper
    `arm_length` (stepper b/c may inherit stepper a's value), replace the
    print radius with `[printer] print_radius` if it must differ from
    `delta_radius`, and delete `delta_vertical_towers` — build height is
    derived from the top-endstop positions rather than configured directly.
    Its unread `position_min`/`position_max` stepper options are also
    validation errors. A corrected delta fixture must model top endstops
    (`position_endstop` at the tower end and positive-direction homing),
    not merely add low-end values to silence the parser;
  - both probe fixtures use invalid `probe.tolerance` (upstream has
    `samples_tolerance` and retry settings, not `tolerance`);
  - both safe-Z fixtures use invalid `home_x_pos`/`home_y_pos`/`home_z_pos`/
    `z_hop_height` names instead of `home_xy_position` and `z_hop`;
  - `full_featured.cfg` uses invalid `filament_switch_sensor.pin` instead of
    `switch_pin`, misspells `[pause_resume]` as `[paused_resume]`, and uses
    invalid `save_variables.file` instead of `filename`. Its `START_PRINT`
    macro also reads bare `{BED_TEMP}`/`{NOZZLE_TEMP}` names; upstream macro
    parameters are only in `params` (for example
    `{ params.BED_TEMP|default(60) }`), so the template parses but does not
    implement the intended parameterized behavior;
  - `input_shaper_adxl.cfg` uses invalid `adxl345.query_axis` in addition to
    the `PF1` pin conflict;
  - `multi_extruder.cfg` uses `PF4` as both an extruder enable pin and the
    bed temperature sensor pin, and its `T0`/`T1` macros recursively invoke
    themselves rather than activating the corresponding extruder;
  - `macros.cfg` leaves `variable_msg` as the invalid Python literal `ok`
    instead of a quoted string. Its motion/feed examples also need semantic
    review after the syntax fix: upstream macro variables are valid bare
    names and `printer.toolhead.position` is a coordinate object, but feed
    rates are in mm/min and macro parameters live under `params`.
  - `M117` is registered by `display_status`, which is not one of the
    unconditional upstream objects. `macros.cfg` and `multi_extruder.cfg`
    use `M117` without `[display_status]` (or a display that loads it), so
    even semantically corrected macros would fail at runtime upstream.
    Either add an explicit `[display_status]` section where display output
    is part of the scenario or use `action_respond_info`/other always
    available commands instead.
- The fixtures and the controlled MCU inventory are inconsistent: all eight
  fixtures use `PF*` pins extensively, while the standard `SimulatedMcu`
  dictionary built by `withStandardCommands()` enumerates only `PA0..PC15`.
  The runner must either make the simulated pin inventory configurable or
  correct the fixture pin names; unknown pins must never be silently
  accepted. (The repeated `PF14` stepper enable pin is intentional and valid
  because upstream uses the `stepper_enable` share type.)

### Required work

1. Add a real runner target, not just an inventory printer. It should load a
   fixture through `HostInstance` with `SimulatedMcu` or another controlled
   MCU implementation and capture at least:
   - lifecycle stage (after config load, `klippy:connect`, and
     `klippy:ready`) so connect-time renames/registrations are visible;
   - config parse/startup success or exact error;
   - ordered printer-object list;
   - registered G-code command list;
   - status object keys and JSON value types;
   - G-code responses for scripted scenarios;
   - exact errors for negative scenarios;
   - generated MCU command stream or host motion decisions for motion rows.
2. Produce upstream expectations using a committed, reproducible generator.
   Where possible, run the pinned upstream Python implementation in its
   file-output/debug MCU mode or against the same controlled fake MCU wire
   implementation. Pin a fixed upstream MCU target/dictionary artifact for
   comparison and make the host2 controlled MCU expose the same message,
   enumeration, constant, and pin inventory; otherwise command encoding and
   pin validation cannot be compared apples-to-apples. Commit the expected
   artifacts and the exact generation command; do not make normal CI depend
   on a Python runtime.
3. Correct invalid fixtures before treating failures as host2 bugs. Validate
   each corrected fixture with the pinned upstream `Printer._read_config()`
   before generating expectations, and keep that validation output as part
   of the artifact provenance. Keep fixture inputs upstream-valid unless a
   fixture is explicitly labeled as a negative/error test.
4. Repair the known `endstop_phase`/TMC integration before recording that
   area: use `TmcDriver::getPhaseOffset()` exactly as upstream
   `PhaseCalc.lookup_tmc()`/`calc_phase()` do, adopt the driver phase count
   when no explicit count exists, and add a regression test combining a TMC
   driver with `[endstop_phase]`. If the integration is intentionally not
   supported, record a permanent deviation and remove the stale misleading
   comments instead.
5. Map the eight fixture rows against the supported module universe. Add
   focused upstream-valid fixtures or scripted scenarios for important
   loadable modules that currently have no execution evidence; support
   libraries must be exercised through their consuming modules. Any module
   intentionally left outside parity evidence needs an explicit scope
   decision rather than an accidental gap.
6. Compare machine-readable artifacts rather than eyeballing logs. Encode
   intentional differences as structured deviation records, not prose-only
   notes.
7. Populate every matrix cell with `PASS`, `FAIL`, `DEVIATION`, or `N/A`
   plus evidence: upstream commit, Tether commit or test target, fixture,
   and scenario name.
8. Fix the stale matrix and upstream-version-file references to this plan,
   and update the matrix schema so `DEVIATION` is a first-class machine-
   readable status rather than an undocumented prose value.
9. Use the matrix to adjudicate known deliberate deviations. Audit every
   in-code `deviation` note rather than relying on memory; current examples
   include the `{{ ... }}` template extension, synchronous rather than
   threaded `aio_executor`/host-temperature file I/O, Palette2's more
   lenient heartbeat timeout check, half-away-from-zero rather than Python
   banker's rounding in ADC sensor bulk values, and the live host2 serial
   scheduling deviation in `McuSerial::flushOutgoing()` (host2 uses a
   0.150 s request window while upstream `serialqueue.c` uses
   `MIN_REQTIME_DELTA = 0.100`).
10. Correct stale in-code deviation notes so future matrix triage is not
    based on false evidence. Known examples: `PauseResume.hpp` still claims
    its webhooks endpoints are not implemented even though `PauseResume.cpp`
    registers them; `MiscModules.cpp` still claims `MCU_bus_digital_out` has
    no consumer even though the display LCD chip code uses it; and
    `EndstopPhase.cpp` still claims no TMC driver modules/phase-offset API
    exist. Remove or update each note when the underlying behavior is fixed
    or consciously recorded as a deviation.

### Acceptance

- The runner is built by CMake and exercised by the test suite or CI.
- Each fixture has committed upstream and host2 artifacts plus a diff/result.
- No matrix cell remains `PENDING` without an explicitly linked open item.
- `DEVIATION` rows include rationale and either a permanent acceptance
  decision or a link to the work item that will remove the deviation.
- Future regressions in object names, command inventory, status key/type,
  output text, or motion command generation fail automatically.

---

## P6 — Implement upstream CAN MCU support or record a bounded deviation

CAN MCU configuration is explicitly rejected even though pieces of the CAN
object model and a low-level frame transport exist.

### Evidence

- `src/klipper/host/Mcu.cpp` throws
  `CAN bus MCU ... is not yet supported by host2` whenever `canbus_uuid` is
  present. `tests/klipper/test_klipper_host2_mcu.cpp` pins that rejection.
- `canbus_ids` and `canbus_stats` host modules exist in
  `src/klipper/host/MiscModules.cpp`; do not re-port those objects blindly.
- `include/tether/klipper/transport/CanTransport.*` is compiled only with
  `TETHER_ENABLE_KLIPPER_CAN` and tunnels bytes in 8-byte classic-CAN frames
  over caller-selected fixed CAN IDs. It has no upstream admin/node-id
  assignment, no `canbus_interface` integration, no SocketCAN filter setup,
  no UUID verification, and is not used by `Mcu` connection logic.
- `tests/klipper/test_klipper_can_hal.cpp` is mostly structural and skips
  unless `vcan0` already exists; it does not validate the Klipper CAN
  protocol.
- Upstream `mcu.py` behavior when `canbus_uuid` is present:
  read `canbus_interface` defaulting to `can0`, load `canbus_ids`, call
  `add_uuid`, load `canbus_stats <mcu-name>`, obtain the node id during
  attach, and call `serial.connect_canbus(uuid, nodeid, iface)`.
- Upstream `serialhdl.py::connect_canbus` behavior:
  - validate the UUID as a 48-bit hex integer;
  - compute `txid = nodeid * 2 + 256` and filter only `txid + 1`;
  - send admin frame id `0x3f0` with payload
    `[0x01, uuid_byte0..uuid_byte5, nodeid]` where UUID bytes are
    most-significant first;
  - retry bus open/node-id assignment for up to 90 s;
  - start serialqueue session type `'c'` with client id `txid`;
  - verify `get_canbus_id` returns the same UUID before accepting the
    connection.
- Upstream `serialqueue.c` CAN mode reuses the normal Klipper message-block
  byte stream, chunks writes into 8-byte frames with CAN id `txid`, and
  reassembles frames received on `txid + 1`. Bit-time/retransmission timing
  accounts for CAN frame overhead.

### Required work

1. Decide whether `CanTransport` is the right abstraction. It may be usable
   as the data plane, but upstream node administration/filtering/session
   behavior needs a dedicated host-side CAN connection layer. Do not expose
   the current fixed-ID transport as if it were upstream CAN support.
2. Implement `canbus_interface` and UUID validation in host2 `Mcu` config.
3. Wire `[canbus_ids]` through `PrinterCANBus::addUuid()` exactly as
   upstream, including duplicate/unknown UUID errors and node-id allocation.
4. Load `canbus_stats <mcu-name>` for CAN MCUs and verify its query/status
   behavior once connected.
5. Implement SocketCAN setup in `LinuxCan` or a new connection layer:
   opening the named interface, applying the upstream receive filter,
   nonblocking I/O or reactor integration, admin SET_NODEID transmission,
   session startup, UUID verification, close/retry semantics, and useful
   error reporting.
6. Account for CAN frame overhead in transmission timing/retransmission
   decisions rather than treating the link as a UART byte stream.
7. Replace the current negative `RejectsCanbusUuid` test with positive
   protocol tests. Use a fake `ICan` and, where possible, a `vcan0`
   integration test that is explicitly skipped only when the interface is
   unavailable.
8. Validate at least one real CAN MCU in the hardware campaign before
   calling the feature production-complete.

### Acceptance

- A `[mcu]` section using `canbus_uuid` reaches `klippy:connect` against a
  protocol-faithful fake CAN node.
- Tests pin admin frame id/payload, tx/rx CAN id calculation, filtering,
  UUID mismatch retry/error, duplicate UUID errors, and `canbus_stats`
  status behavior.
- Real-hardware CAN evidence is recorded in the hardware results and parity
  matrix.
- If full CAN support is intentionally rejected, the matrix must contain an
  explicit permanent `DEVIATION`/`N/A` decision and the error/test wording
  must match that decision. Silent omission is not acceptable.

---

## P7 — Run and close the hardware-validation campaign

The scaffolding exists, but no hardware result has ever been recorded. This
remains the final gate because loopback tests cannot validate clocking,
ordering, electrical, or firmware-timing behavior.

### Evidence

- `tests/klipper/hardware/LAST_RUN.md` still says every group is
  `not yet run`: `mcu-firmware`, `device-backend`, `homing-probe`,
  `multi-mcu`, `motion-soak`, `io-validation`, and `fault-injection`.
- `tests/klipper/hardware/README.md` documents real remaining limitations:
  `scripts/klippy_wire.py` uses a simplified retransmission sender that is
  not adequate for timing-sensitive motion validation, and the
  `KlipperDevice`/example device binaries lack richer endstop/ADC/PWM/
  digital-out peripheral wiring. Restart coverage is currently transport-level
  only and does not exercise host2's restart helper/printer restart paths.
- Two other “known gap” notes in that README are stale and must be corrected
  before the campaign:
  - msgids are now encoded with upstream signed `PT_int32` semantics; the
    one-byte `<96` and two-byte `96..12287` ranges are pinned by
    `KlipperVlqExt.MsgId*` tests; and
  - symbolic pin values are resolved through data-dictionary enumerations
    and host2 ADC coverage (`AdcTemperature.*`) exercises the wire path.
- The production runtime in P2 does not yet exist, so the scripts currently
  have no final host executable to validate.
- The campaign configs in `tests/klipper/hardware/configs/` do not load
  under upstream klippy at all (verified with upstream `Printer._read_config`
  on the pinned commit), so the campaign cannot currently satisfy its own
  same-config-in-both-implementations methodology. Errors confirmed in
  `printer_single_mcu_stm32.cfg` (the other configs share most of them;
  re-validate each file after fixing):
  - `sensor_type: NTC 100k B 3950` is not an upstream sensor name; the
    generic equivalent in `klippy/extras/temperature_sensors.cfg` is
    `Generic 3950`.
  - Every stepper lacks `position_endstop`, which upstream requires
    (`Option 'position_endstop' in section 'stepper_x' must be specified`),
    and the value must agree with `homing_positive_dir` (upstream rejects a
    max-position endstop with negative-direction homing).
  - `control: water_heater` is not a valid choice; upstream heater control
    algorithms are `watermark` and `pid` only, and `control` is a required
    option with no default (the extruder sections omit it entirely).
  - `[fans]` is not a valid config section; upstream uses singular `[fan]`.
  - `[output_pin case_light]` uses option `scale`, which does not exist
    upstream.
  - `[probe]` uses `pullup_resistor` and `deactivate_on_release`, neither of
    which exists upstream; pullup is expressed with the `^` pin prefix and
    the real option is `deactivate_on_each_sample`.
  - `printer_tmc2209.cfg` additionally puts `tmc_uart_pin` inside
    `[stepper_*]` sections; upstream stepper sections have no such key
    (TMC pins live in the `[tmc2209 stepper_x]` sections, where this file
    already duplicates them), so upstream's unused-option check rejects it.

### Required work

1. Update `tests/klipper/hardware/README.md` so stale msgid/pin warnings and
   obsolete ticket/section references (`KLIPPY-074`, `§25.7`) no longer
   misdirect implementation work; retain only verified gaps and point at the
   current parity-plan sections.
2. Fix every `tests/klipper/hardware/configs/*.cfg` until each one passes
   upstream `Printer._read_config` validation at the pinned commit (see the
   error catalog above) and passes host2's strict parser identically. Pin
   this with a host2 test or script that runs the upstream-style validation
   over all five configs so the files cannot silently regress again.
3. Finish any missing harness prerequisites, especially the production
   executable from P2 and a reliable way to connect it to upstream MCU
   firmware.
4. Run all seven scenario groups on the documented board setup. Do not
   collapse them into a single smoke test.
5. Record exact board, MCU firmware commit/build, host commit, transport,
   wiring, commands, failures, and raw logs in `results/*.json` and
   `LAST_RUN.md`.
6. For `SKIP` results, state whether the skip is accepted or blocked by a
   specific open item. Accepted skips need rationale; unaccepted skips keep
   this item open.
7. Investigate and fix root causes exposed by real firmware, especially
   clock-sync convergence, retransmission behavior, homing/trsync timing,
   step timing, ADC sampling, PWM output, probe timing, and shutdown
   ordering.
8. Feed validated results and unavoidable platform differences back into
   `docs/KlipperParityMatrix.md`.

### Acceptance

- Every scenario group has a dated `PASS`, `FAIL`, or explicitly justified
  `SKIP` result.
- At minimum, stock upstream MCU firmware connects and configures, homing
  triggers correctly, motion soak completes without clock/sequence errors,
  heater PWM/ADC behavior is sane, and fault-injection shutdown behavior is
  observed.
- Hardware evidence is linked from the parity matrix.
- The hardware README's known-gap list is accurate at the end of the
  campaign.

---

## Recommended execution order

1. ~~**P1**~~ complete: `[printer]` binding, ToolHead construction, object
   inventory, and `[toolhead]` rejection are upstream-faithful.
2. **P4** and the fixture corrections in **P5** next: they are small and
   prevent bad upstream-expectation data from being baked into the harness.
3. **P5** harness: build it so subsequent behavior work produces durable
   evidence.
4. **P2** runtime/API socket: required before real deployment and hardware
   validation; also clarifies what the facade examples must migrate to.
5. **P3** facade removal in parallel where independent, but only delete
   facade tests after their behavioral coverage has been triaged.
6. **P6** CAN when the serial runtime architecture is stable; it can proceed
   in parallel if owned separately.
7. **P7** hardware validation last, although small smoke tests should start
   as soon as P2 can connect to real firmware.

---

## Standing constraints

- No Python interpreter or runtime Python dependency in `tether_klipper`.
- Unknown config sections/options must error, never be silently ignored.
- Unknown G-code commands must never be silently acknowledged.
- No command may be registered or documented as implemented while being a
  text-only placeholder.
- Printer objects must exist only because corresponding config/modules exist
  or because upstream lazy-load semantics create them, with native names and
  native-compatible status keys/types.
- External C/C++ dependencies are allowed only for `tether_klipper` and must
  not leak into unrelated Tether components.
- Licensing: upstream Klipper is GPL. Use upstream source as the semantic
  reference; do not copy it wholesale. The project-wide licensing position
  in `LICENSE.md` must remain consistent.
