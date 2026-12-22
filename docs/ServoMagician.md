# Servo Magician

Servo Magician is a servo testbench: a catalog of motion tests (step,
sinusoid, circle, friction sweep, …), a server-side executor that runs them
against an axis rig while recording every sample, a persistent run store,
and a browser UI (the "Servo Magician" activity in TetherWebUI) for
configuring machines, running tests, watching live plots, and analyzing
sealed runs.

It is a **test and analysis tool, not a safety function.** All limits it
enforces are software limits; the UI repeats this in its safety banner.

## Components

| Layer | Where | Role |
|---|---|---|
| Test catalog | `livetune/ServoTestCatalog` | Data-driven test kinds, params, recommended plots/metrics; shared by UI forms and server validation |
| Trajectories | `livetune/AnalyticTrajectories` | Analytic position/velocity evaluators; TS mirror in `TetherWebUI/src/servo/trajectory.ts` |
| Executor | `servo/TestExecutor` | Arm → run → pause/resume/abort state machine; per-tick ideal-vs-actual checks, stall freeze, overrides |
| Rig | `servo/Rig.hpp` (`IServoRig`) | Axis abstraction: setpoints, feedback, torque limits, scaling |
| Rigs | `servo/SimRig`, `servo/DS402Rig` | Simulated CiA 402 fleet vs live EtherCAT `DS402Master` |
| Persistence | `servo/RunStore` | Per-run `.hdr`/`.bin` under `<data-dir>/servo-runs/`; crash recovery, retention, pinning |
| IO surface | `io/ServoTestService` + `io/ServoProfile` | `machine.servo.*` functions/signals, schema-validated, lease-gated mutations |
| UI | `TetherWebUI/src/servo/` | Setup, Geometry, Tests, Run, Analysis, Compare, Tune sections |

## Running the simulated testbench

```bash
cmake --build build --target web_dashboard_example -j8
./build/bin/web_dashboard_example --port 8080 \
    --web-root /path/to/TetherWebUI/dist \
    --axes 3 --servo-data-dir ./servo-data
```

- `--axes N` — number of simulated CiA 402 axes (1–3 for tests; the sim
  itself supports more).
- `--servo-data-dir PATH` — parent dir; runs land in `PATH/servo-runs/`.
- `--no-servo-test` — disable the testbench entirely.

Open `http://127.0.0.1:8080/`, pick the **Servo Magician** activity in the
rail, and use **Setup** first: verify axis scaling (counts/mm, direction),
then set envelope limits. Mutating calls require an authority lease —
acquire one from the lease bar (engineer role or higher).

The simulated drives run a PD CSP loop with torque saturation and Coulomb
friction (`servoDynamics`/`servoFriction` on `SimulatedCiA402Drive`), so
following-error aborts and torque-limit stalls behave like a real (if
idealized) machine.

## Embedding in a real application

The service is transport-agnostic: build the objects, call
`ServoTestService::install(registry, schemaCatalog)`, and run
`executor.tick(dt, nowUs)` from your cyclic task at the configured rate
(1 kHz in the example). Everything else — lease checks, schema
validation, audit journal, rate limiting — is handled by the service.

```cpp
// Sim rig (tests / bench without hardware)
auto drive = std::make_unique<sim402::SimulatedCiA402Drive>(nowFn);
servo::SimRig rig(*drive, axisCount, scalingConfigs);
servo::RunStore store(dataDir);
servo::TestExecutor executor(rig, store, envelope, /*tickSec=*/0.001);
servo::ServoTestService service(rig, store, envelope, 0.001);
service.setAuthority(&authority);
service.setOperations(&operations);
service.setAuditJournal(&journal);
service.setTickerHz(1000.0);
service.install(registry, schemaCatalog);
```

### `DS402Rig` — live EtherCAT

`DS402Rig` adapts an `EtherCAT::DS402Master` + `CiA402Drive` fleet to
`IServoRig`. Servo axis *i* maps to `DS402AxisConfig::slaveIndex` (EtherCAT
slave position). Object usage:

| Object | Use |
|---|---|
| 0x607A | CSP target position (SDO fallback setpoint) |
| 0x6064 / 0x606C / 0x6077 | Actual position / velocity / torque (feedback) |
| 0x6072 | MaxTorque — torque-limit override (0.1 % units) |

**PDO fast path vs SDO fallback — read before deploying:**

- If the drive's PDO mapping exposes the needed objects, supply
  `readPdoFeedback` / `writePdoSetpoint` callbacks in `DS402AxisConfig`.
  They copy to/from the drive's TxPDO/RxPDO scratch buffers — non-blocking,
  safe at cyclic rates. The callbacks must be written against the vendor's
  PDO layout (byte offsets are drive-specific).
- Without them the rig falls back to CoE SDO mailbox transactions: up to
  **3 sequential SDO exchanges per axis per `readFeedback()`** plus one
  download per `writeSetpointCSP()`. At typical mailbox tuning that is
  ~1–10 ms per transaction — **orders of magnitude slower than a 1 kHz
  tick**. The SDO path is only viable for low-rate polling
  (executor tick ≳ 20–50 ms) or bench probing.
- Statusword reads already prefer the PDO buffer internally
  (`CiA402Drive::getStatusword`) when registered and the slave is in OP.
- Torque-limit writes (0x6072) are **always SDO** — they are rare,
  IO-thread calls, and mailbox latency (~ms) is honest: the limit takes
  effect at the drive's next application, not mid-cycle.

`ensureCspMode(axis)` asserts CSP operating mode once per axis (lazily on
first setpoint); call it again after a drive reset or suspected external
mode change — the rig deliberately does not poll `getOperatingMode()`
because that costs an SDO read.

`setSdoTimeoutMs()` bounds every mailbox transaction (default 1000 ms).

### Cyclic integration

The executor expects `tick(dtSec, nowUs)` calls at a steady rate; the sim
drive advances lazily on SDO access to its injected clock, while
`DS402Rig` feedback comes from whatever the master's cyclic loop last
exchanged — keep the master loop running at its normal cycle and the rig
is rate-agnostic. For deterministic tests use `SimRig`; the soak test
(`tests/servo/test_servo_soak.cpp`) demonstrates the full executor+store
harness with a fake clock.

## Hardware validation procedure (first power-on)

Work through this checklist in order on a real machine. Do not skip
steps — each one bounds the blast radius of the next.

1. **Bench check, axes disabled for motion.** Bring the EtherCAT master
   up, confirm all drives reach OP, and read back 0x6064/0x606C/0x6077
   over SDO. Verify scaling (`AxisScalingConfig`: counts/mm, direction,
   counts/sec-per-mm/s) against the drive's encoder documentation —
   a wrong `countsPerMm` makes every limit meaningless.
2. **Manual jog sanity.** Command a *slow, small* CSP move (e.g. 1 mm at
   1 mm/s) through your existing motion path — not through a test yet.
   Confirm direction and magnitude on the physical axis. If anything is
   wrong, fix scaling/direction now.
3. **Configure the envelope conservatively.** Set position/velocity/
   accel limits and `followingErrorAbortMm` well inside the machine's real
   capability (e.g. 10–20 % of rated). The executor validates every
   trajectory against this envelope before arming — an over-generous
   envelope defeats the last line of defense.
4. **Run the gentlest catalog test.** Step response, small amplitude
   (≤1 mm), low feed. Watch live plots: ideal vs actual should track
   tightly; a large steady-state error means tuning or scaling issues,
   not a test problem.
5. **Exercise abort paths.** User-abort mid-run, then a deliberate
   following-error abort (tighten the limit or command beyond it).
   Confirm the axis stops promptly and torque limits restore to 100 %.
6. **Torque-limit stall (optional, careful).** With a light load, set a
   low `torqueLimitPctAxis<N>` param — the run should stall-freeze, then
   abort cleanly and restore the limit.
7. **Only then** widen limits and run the full catalog.

**Rollback:** the executor restores per-axis torque limits and stops
issuing setpoints on every terminal state (completed, aborted, faulted,
interrupted-at-recovery). If a run misbehaves, hit Abort — it is honored
within one tick. If the service itself hangs, the drive's own CiA 402
fault reaction and your master's safe-stop still apply; Servo Magician is
not in that path.

## Run persistence and retention

`RunStore` writes each run as `<data-dir>/servo-runs/run-<id>.hdr` +
`.bin` (header JSON-ish fields + fixed-stride `RunSample` rows). At
startup, `recoverFromDisk()` seals runs whose `.bin` was left open by a
crash as `Interrupted` so they still appear in history.

Retention policy (`machine.servo.storage.configure`): `maxRuns`,
`maxTotalBytes`, `maxAgeDays` — oldest **unpinned** runs evict first;
pinning (`run.pin`) exempts a run. Samples are stride-`RunSample` rows;
`machine.servo.run.export` serves them back in bounded chunks for the
Analysis/Compare UI.

## Build & test entry points

- Library: `tether_servo` (built when EtherCAT/servo components are on).
  `DS402Rig.cpp` compiles only when `tether_cia_profiles` is available —
  `cmake/components/servo.cmake` wires this automatically.
- C++ tests: `build-servo/bin/tests/tether_servo_tests`
  (executor, runstore, soak, IO-service e2e — 23 tests).
  Build with `cmake --build build-servo --target tether_servo_tests -j8`
  (`EXCLUDE_FROM_ALL` — always build the target first).
- Soak scale: `TETHER_SOAK_RUNS=N ./build-servo/bin/tests/tether_servo_tests --gtest_filter='ServoSoak.*'`
  (default 40 iterations ≈ 3 s; raise for longer campaigns).
- WebUI: `cd TetherWebUI && npm test` (vitest), `npm run test:e2e`
  (Playwright — needs `web_dashboard_example` built; see TetherWebUI
  README). Servo e2e: `npx playwright test e2e/servo.spec.ts`.
- Wire protocol: `docs/IOProtocolServoTest.md`.

## Drive-in-the-loop rig: `CascadedEmulatorRig`

`servo::CascadedEmulatorRig` (`include/tether/servo/CascadedEmulatorRig.hpp`)
implements `IServoRig` over `CascadedServoDriveEmulator` +
`SingleAxisRotationalPlant` — a much higher-fidelity drive model than
`SimRig`'s PD loop: 16 kHz torque loop with pipeline delay, 4 kHz
P-PI/PI-P cascade, encoder quantization/noise, command quantization,
velocity feedforward, torque saturation flags. Cyclic calls advance the
simulation to an injected clock (manual clock in tests, steady_clock in
production), so it drops into `TestExecutor` unchanged — see
`tests/servo/test_cascaded_emulator_rig.cpp`.

Coverage gaps vs. a real CiA 402 drive (documented, not blocking):
- No CiA 402 state machine / statusword / fault bits — `faulted` is
  always false; use `drive(axis)->txPdo()` (`internalLimitActive`,
  `followingError`) for fault-injection assertions.
- CSP only (`writeSetpointCSP`); profile-position/velocity/touch and
  CST/CSV modes are not mapped — the emulator itself only models
  Position/Torque `ServoDriveOperationMode`s.
- No PDO loss/jitter — `applyRxPdo` is instant command-hold; pair with
  `CyclicFrameLink` manually if packet impairment is needed.
- Torque limit is applied at the next CSP write, not via 0x6072 SDO.
