# Axia80 Force/Torque Sensor (`tether/sensors`)

`include/tether/sensors/` contains drivers for external sensors that
hang off the EtherCAT bus. Today that is the **ATI Axia80** — a
6-DOF (Fx, Fy, Fz, Tx, Ty, Tz) industrial force/torque transducer —
implemented in `Axia80.hpp` plus the `Axia80/` subdirectory
(`Axia80PDO.hpp`, `Axia80Registers.hpp`, `Registers/`).

The driver does not own the bus: you construct it on a running
`Master` and a slave index, and it maps PDOs and configures sampling
for you.

## Typical usage

```cpp
#include "tether/sensors/Axia80.hpp"

EtherCAT::Sensors::Axia80Sensor sensor(master, /*slave_index=*/1);

if (!sensor.isAxia80Device()) { /* not an Axia80 — bail */ }

if (!sensor.init(Tether::Platform::LogLevel::Info, /*to_op=*/true)) {
    // init() verifies identity, maps TxPDO 0x1A00 / RxPDO 0x1601,
    // programs SM/FMMU entries, and (optionally) transitions to OP
}

// One-time setup: pick filter, calibration slot, sample rate, bias.
sensor.setConfiguration(
    EtherCAT::Sensors::Axia80::FilterType::NO_FILTER,
    EtherCAT::Sensors::Axia80::CalibrationSlot::SLOT_0,
    EtherCAT::Sensors::Axia80::SampleRate::RATE_1953_HZ);
sensor.setBias();            // pulse the bias bit, then clearBias()

// Read calibration once (SDO):
EtherCAT::Sensors::Axia80::CalibrationData cal;
if (sensor.readCalibrationData(cal)) {
    // cal.counts_per_force / counts_per_torque scale raw counts
}
```

## Cyclic data path

After `init()`, each process-image cycle delivers a packed 32-byte
TxPDO that `txPDO()` exposes as a typed struct:

```cpp
const auto* tx = sensor.txPDO();   // Axia80_pdo::Axia80_TxPDO*
// tx->fx, tx->fy, tx->fz, tx->tx, tx->ty, tx->tz   (int32 counts)
// tx->status  — device status word (0x6010)
// tx->counter — sample counter (0x6020)

// Convert counts → engineering units:
int32_t raw[6] = { tx->fx, tx->fy, tx->fz, tx->tx, tx->ty, tx->tz };
double wrench[6];
EtherCAT::Sensors::Axia80Sensor::convertWrench(
    raw, wrench, cal.counts_per_force, cal.counts_per_torque);
```

`txPDOBuffer()`/`txPDOSize()` give the raw mapped bytes if you need
them; `printPDOLayout()`/`printTxPDOData()` dump the layout and the
latest sample for debugging. `rxPDO()` returns the writable 8-byte
control PDO (`control1`/`control2` — filter, calibration slot, sample
rate, bias bits, packed by `buildControl1()`).

## Diagnostics

`status` in the TxPDO decodes via static helpers:
`hasError`, `hasTemperatureError`, `hasVoltageError`,
`hasBrokenGage`, `hasSensingRangeExceeded`, `isBusy`. SDO reads give
deeper info: `readStatusInfo`, `readVersionInfo`,
`readProductDescription` fill the structs declared in
`Axia80Registers.hpp`.

## Caveats

- **Bias before measuring.** The sensor needs `setBias()` (or a
  manual bias via `control1`) after mounting or load changes, or the
  zero drifts — this is a mechanical tare, not a software offset.
- **Sample rate vs. your cycle.** `SampleRate` goes up to 7.8 kHz; the
  PDO only updates as fast as your cyclic loop and the sensor's own
  ADC. Don't expect 7.8 kHz samples at a 1 kHz cycle.
- **Counts ≠ engineering units.** Always run `convertWrench` (or the
  calibration matrix path) — raw counts are device-specific.
- **`init()` can fail late.** Identity check, PDO mapping, and the
  optional OP transition are separate steps inside `init()`; check
  the return and the slave state rather than assuming failure is
  always "wrong device".

## See also

- `examples/axia80_stream.cpp` — full discovery → init → stream →
  engineering-units example
- [EtherCAT Stack](EtherCATStack.md) — PDO mapping and cyclic loop
  underneath this driver
- [CiA Profiles & Drives](CiAProfiles.md) — how profile-driven devices
  differ from vendor drivers like this one
