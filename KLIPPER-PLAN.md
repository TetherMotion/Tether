# Tether klippy parity — remaining work plan

**Status:** verified remaining-work backlog (rewritten after line-by-line verification against the codebase)
**Audience:** a junior developer implementing the work without needing to rediscover the architecture
**Upstream reference:** clean Klipper checkout at `/home/uli/dev/Metexon/MetexonKlipperAdapter/klipper`, pinned at commit `ce7002bed`. The upstream Python source in `klippy/` is the authoritative behavioral contract.

## How to read this document

This document previously mixed implementation guidance with a completion audit. All items that are **fully and correctly implemented** have been removed — re-verified by reading the code and running the tests, not by trusting old `DONE` annotations. What remains below is only the concrete, verified work that is still open: missing modules, concrete bugs with their failure modes, missing evidence, and stale documentation to fix.

Do not close an item unless it has production integration, targeted regression tests, and (where applicable) fixture evidence recorded in the parity matrix (`docs/KlipperParityMatrix.md`).

---

## 1. Verified complete — do not re-do

The following were re-verified as correctly implemented in host2 (with tests) and are **out of scope** for the remaining work. They are listed here only so nobody re-opens them:

- Core reactor/config-file parsing/G-code tokenizer-dispatch/`gcode_macro` template engine (except the deliberate `{{ }}` deviation, see W4), printer object lifecycle, `klippy:ready`/`klippy:shutdown`/`klippy:disconnect` event flow.
- MCU wire protocol basics: serial/PTTY loopback transport, msgproto, clock sync, stepcompress/steppersync/trapq ports, oid allocation, config/start handshake for **serial** MCUs (CAN is open, see W1).
- Kinematics implementations including cartesian/corexy/corexz/delta/polar/rotary delta/winch/hybrid-corexy, limited-cartesian/limited-corexy, and IDEX `dual_carriage` (`IDEXModes`, `GenericCartesianKinematics`).
- `bed_mesh` including adaptive mesh, `zero_reference_position`, faulty regions, scan overshoot (`BedMesh.cpp`). Dedicated host2 end-to-end coverage now pins all four (`LevelingE2E.BedMesh*` in `test_klipper_host2_leveling.cpp`).
- `pause_resume` including the async pause task — verified line-faithful to upstream.
- `firmware_retraction` G10/G11 — verified faithful.
- `display` chip drivers: hd44780/st7920/uc1701 including `MCU_bus_digital_out` (implemented as `BusDigitalOut` in `src/klipper/host/display/LcdChips.cpp`).
- TMC `DUMP_TMC`/`SET_TMC_FIELD`/`INIT_TMC`/`SET_TMC_CURRENT` command surface (`TmcDriver.cpp`) — field-level coverage pinned by `TmcCommandHelperTest.*` in `test_klipper_tmc_host2.cpp`.
- Accelerometer dump endpoints exist via `addAccelDumpEndpoint` in `AccelSensors.cpp`, and the `query_endstops`/endstop-status UDS endpoint exists in both stacks: the host2 `QueryEndstops` module registers `query_endstops/status` on `webhooks` (deferred-response infra in `Webhooks`, pinned by `QueryEndstopsEndpoint.StatusEndpointDefersAndReturnsState`) and the facade `KlippyServer` serves it as a native module endpoint (`KlippyUdsTest.QueryEndstopsStatusEndpoint`).
- Eddy-current probe end-to-end including the tap-pullback fit: `EddyProbe.TapMethodAnalyzesPullbackAndReportsZ` is un-skipped and passes. The fix was emulator-side — `EddyEmu` now latches the 400 Hz stream start at `query_ldc1612 rest_ticks>0`, emits completed frames *before* the `sensor_bulk_status` reply so `next_sequence` is collinear with the status clock (the host's chip→print-time regression otherwise lags one poll interval and shifts every sample time late), and anchors sample device-times at stream start.
- `exclude_object` ↔ `tuning_tower` interaction: `ExcludeObject.cpp` now checks `TuningTower::isActive()` in both register and unregister paths exactly as upstream `exclude_object.py` does, pinned by `ExcludeObjectTuningTower.*` tests.
- All five previously-missing host2 modules are now native ports with tests: `axis_twist_compensation` (`test_klipper_host2_axis_twist.cpp`, 10 tests incl. e2e calibration), `delta_calibrate` (`test_klipper_host2_delta_calibrate.cpp`, 15 tests incl. delta e2e probe+descent+save), `respond` + `gcode_button` (`test_klipper_host2_respond.cpp`, 6 tests), `z_thermal_adjust` (`test_klipper_host2_z_thermal_adjust.cpp`, 13 tests incl. transform e2e). Two latent bugs the ports exposed were fixed: `Rail` never populated `homingInfo_.positionEndstop` (broke delta `absEndstops_`/`maxZ_` and every kinematics `homePos`), and `Printer::configObject()` now falls back to the object registry so fixture-loaded `configfile` objects work.
- All four test binaries `tether_klipper_{core,host2,motion,features}_tests` build and pass — including the five formerly-`DISABLED_` tests (display mux error response, menu encoder navigation, PWM LED `config_pwm_out` via the added `PWM_MAX` MCU constant, LED INDEX maxval error, neopixel diff byte count) and the environment-sensor sections now present in the embedded `temperature_sensors.cfg`.
- UDS/webhooks conformance pass against upstream `klippy/webhooks.py` is done on both stacks: `objects/query`/`objects/subscribe` return the upstream `{'eventtime','status'}` pending-query payload (response_template applies only to subscription pushes), field specs are tri-state (null = all fields kept live with union-of-keys diffing so added/removed status fields are reported, explicit `[]` subscribes but never updates, missing fields read as null), `list_endpoints` returns insertion order, `register_remote_method` replaces per-connection, `info` validates `client_info` type and emits start_args keys with JSON null when unset, and `gcode/script` runs under the gcode mutex (`GcodeDispatch::runScript` ≡ upstream `run_script`; the input drain in `GcodeIO::processPendingCommands` holds `gcode_mutex` like upstream `GCodeReader._process_data`). Pinned by `WebhooksObjects.*`/`WebhooksRegistry.*` (host2) and `KlippyUdsTest.*` (facade UDS).
- `McuSerial::kconfig()` now reports the identify-JSON `"kconfig"` value end-to-end: `DataDictionary` parses/serializes it (real firmware embeds savedefconfig text), `KlipperConfig::kconfig()` exposes it device-side, `mcu_kconfig` status is string-or-null like upstream `msgparser.get_kconfig()`, and the connect log uses Python-`repr` formatting. Pinned by `KlipperDataDictionary.JsonRoundTrip`/`KconfigAbsentIsNullopt`.

---

## 2. Remaining work items

### W1 — CAN bus MCU support is absent

`src/klipper/host/Mcu.cpp:84` throws when a `[mcu]` section uses `canbus_uuid`. Upstream supports CAN MCUs through `klippy/canserial.py`. Work:

- Decide scope: full CAN transport (canbus UUID enumeration, CANBridge, message routing) vs. documented unsupported-error parity.
- If implemented: port the canserial transport semantics (rx/tx windowing, node-id assignment, admin commands) with loopback tests analogous to the serial PTTY tests.
- Acceptance: a config with `canbus_uuid` either connects through a mock CAN transport in tests, or is documented as an accepted unsupported deviation in the parity matrix. Today it does throw an explicit `McuError` at connect time, but the deviation is undocumented and there is no test pinning the error behavior.

### W2 — Legacy facade migration incomplete

Seven examples still use the `KlippyInstance` legacy facade (`klipper_http.cpp`, `klipper_bed_leveling.cpp`, `klipper_config_macros.cpp`, `klipper_delta_kinematics.cpp`, `klipper_gcode_commands.cpp`, `klipper_klippy_instance.cpp`, `klipper_printer_objects.cpp`) rather than the host2 runtime. Phased work:

1. **Bridge** — DONE: `KlippyServerHost2` (`klippy/KlippyServerHost2.hpp`) attaches a host2 `Printer` to the facade `KlippyServer`: `syncObjects()` mirrors `Printer::lookupObjects()` into `objects_` via `Host2StatusObject` adapters (shared `StatusJson.hpp` converters), `syncState()` drives `print_stats` state + `stateMessage()` onto the server over a 0.25 s reactor timer, and `syncEndpoints()` overrides the module endpoints (`pause_resume/*`, `bed_mesh/dump_mesh`, `query_endstops/status`, `printer/*` variants) to dispatch through real host2 gcode/mc u paths. Print control (`printer/start|cancel|pause|resume`, `printer/print/*`) routes through real klippy commands. `KlippyServer` gained `objectOrder_` so `objects/list` returns registration order, and `BedMesh::dumpMeshResponse` was made public for the `bed_mesh/dump_mesh` override. Pinned by `tests/klipper/test_klipper_host2_server.cpp` (group `host2`).
2. **Virtual MCU** — DONE: `device::TrsyncEmu` (`device/TrsyncEmu.hpp`) is the firmware-side trsync/endstop/stepper emulation promoted out of `tests/klipper/host2_mcu_fixture.hpp` (which now includes it), and `device::SimulatedMcu` (`device/SimulatedMcu.hpp`) bundles `KlipperDevice` + `TrsyncEmu` + a `LoopbackTransport` pair + wall-clock-driven virtual clock so examples/tests get a motion-capable simulated printer without the test harness.
3. **Examples** — migrate the seven facade examples to `HostInstance` + `SimulatedMcu` (+ `KlippyServerHost2` where HTTP/UDS is involved).
4. **Facade tests** — triage ~526 facade tests across ~20 files: delete facade-mechanism tests, port any feature gaps to `host2_*` tests.
5. **Delete** the legacy facade objects (`KlippyInstance`, `PrinterObjectsProbes` facade types) once nothing references them — they are the source of phantom facade objects for modules that are now ported natively. The HTTP server (`KlippyHttpServer`) binds to `KlippyServer`, which remains as a pure service layer fed by the bridge; removing it entirely requires porting the Moonraker API surface.
- Acceptance: `grep -r KlippyInstance` outside of git history returns nothing; examples and the HTTP server run purely on host2 (possibly via the bridge while `KlippyServer` survives as a service layer).

### W3 — Template engine `{{ }}` deviation decision

The host2 template engine deliberately deviates from upstream Jinja semantics for `{{ ... }}` expressions (documented in code). This is a behavioral parity gap: upstream macros print expression results through full Jinja. Decide and document one of:

- implement full `{{ }}` expression output parity, or
- record the deviation explicitly in `docs/KlipperParityMatrix.md` as a permanent accepted deviation with rationale.

Silence is not acceptable — an undocumented deviation breaks the parity goal that a valid upstream config produces the same command/behavior surface as upstream klippy.

### W4 — Parity matrix population

`docs/KlipperParityMatrix.md` exists but every row is `PENDING`. Work:

- Populate each row with one of: PASS (with the test/fixture name as evidence), DEVIATION (with rationale), or FAIL (linking the W-item in this document).
- The matrix is the release gate for parity claims; it must cover at minimum: config loading of representative upstream example configs, each kinematics type, homing/probing flows, macro execution, virtual-SD lifecycle, pause/resume/cancel, firmware retraction, bed mesh, input shaping, LED/display modules, TMC, endstop/accelerometer endpoints.

### W5 — Hardware validation

`tests/klipper/hardware/` is scaffolding only. No host2 behavior has been validated against real MCU firmware. Work:

- Bring up at least one real MCU (or the upstream Linux-process MCU) running stock Klipper firmware against host2.
- Validate: connect/configure handshake, homing with real endstop triggers, step generation timing, heater PWM control with real ADC feedback, probe trigger timing.
- Record results per fixture in the parity matrix. This is the final gate — software loopback tests cannot catch clock-sync or timing-ordering bugs that real firmware exposes.

---

## 3. Execution order recommendation

1. **W2** — legacy facade removal (facade removal depends on host2 being complete enough for the examples; the UDS/webhooks conformance pass it depended on is done).
2. **W1** CAN — largest single infrastructure decision; can be deferred if documented as an accepted deviation in the parity matrix, but currently the deviation is undocumented and unpinned.
3. **W3/W4** — deviation decisions and matrix population, ongoing as items close.
4. **W5** — hardware validation last, after software conformance is green.

---

## 4. Standing constraints (unchanged)

- No Python interpreter or runtime Python dependency in `tether_klipper`.
- Unknown config sections/options must error, never be silently ignored.
- Unknown G-code commands must never be silently acknowledged.
- No command may be registered or documented as implemented while being a text-only placeholder.
- Printer objects exist only because corresponding config/modules exist, with native names and native-compatible status keys/types.
- External C/C++ dependencies are allowed only for `tether_klipper` and must not leak into unrelated Tether components.
- Licensing: upstream Klipper is GPL; the project-wide licensing position (see `LICENSE.md`) must remain consistent — do not copy upstream code wholesale; use upstream source as the semantic reference.
