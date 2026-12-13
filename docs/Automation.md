# Industrial Protocol Adapters (`tether/automation`)

`include/tether/automation/` contains lightweight adapters for
non-EtherCAT industrial protocols — the "talk to the rest of the
factory" layer. Each subdirectory is an independent implementation;
there is no shared runtime you must adopt, so include only what you
need.

| Directory | Protocol | Header(s) |
|---|---|---|
| `profinet/` | PROFINET | `Dcp.hpp` (discovery/config), `PnioCm.hpp` (PNIO context management), `Dcerpc.hpp` |
| `eip/` | EtherNet/IP | `Enip.hpp` |
| `bacnet/` | BACnet/IP | `BacnetIp.hpp` |
| `s7/` | Siemens S7 | `S7comm.hpp` |
| `iec870/` | IEC 60870-5-104 | `Iec104.hpp` |
| `s5/` | SIMATIC S5 RK512 | `Rk512.hpp` |
| `sacn/` | sACN / E1.31 lighting | `E131.hpp` |
| `ocpp/` | OCPP (EV charging) | `OcppJ.hpp`, `WsFrame.hpp` |
| `pjlink/` | PJLink projectors | `Pjlink.hpp` |
| `aes70/` | AES70 audio networking | `Ocp.hpp` (Open Control Protocol) |
| `iolink/` | IO-Link | `DataLink.hpp` |
| `ftp/` | FTP | `Ftp.hpp` |
| `protocols/` | Misc fieldbus | `Dmx.hpp`, `Enocean.hpp`, `Genibus.hpp`, `Mbus.hpp` (M-Bus), `Mpbus.hpp` (MP-Bus) |
| — | Serial/text helpers | `PosixSerial.hpp`, `TextReply.hpp` |

## What these are (and aren't)

- **They are protocol codecs/clients, not device models.** Each header
  implements the wire protocol (framing, PDUs, sessions) at the level
  needed to exchange data with real equipment — read a VFD's
  parameters over S7, push lighting cues over sACN, fetch a file over
  FTP. Device-specific semantics live in the consuming application or
  in `modbus/drivers`-style wrappers.
- **Scope is deliberately narrow.** These are adapters for machines
  that already speak these protocols — Tether does not try to be a
  PROFINET controller or a full BACnet stack. Check the header for the
  exact feature coverage before assuming a function exists.
- **Independence.** Nothing here links against `ethercat/` or the
  motion stack; any integration is glue code you write.

## Typical shape

Most adapters follow the same pattern seen across the codebase:
configure a connection (host/port or serial spec via
`PosixSerial.hpp`), open a session/channel, then synchronous
request/response calls returning `Expected`/`tl::expected`-style
results. For example, an S7 read looks like connect → COTP/TPKT setup
→ read DB block; the header's class comment documents the exact call
sequence for that protocol.

```cpp
// Illustrative — see each header for the real API:
//   tether/automation/s7/S7comm.hpp
//   tether/automation/sacn/E131.hpp
//   tether/automation/profinet/Dcp.hpp
```

Because the APIs differ per protocol, treat this directory as a
catalog: open the header you need — each is self-documenting with its
protocol reference.

## When to use what

- **VFDs / older PLCs** → `s7/` (Siemens), `s5/` (legacy SIMATIC),
  `iec870/` (utility/telecontrol RTUs), `modbus/` (see
  [Modbus](Modbus.md) — the most complete fieldbus implementation).
- **PROFINET / EtherNet/IP devices** → `profinet/`, `eip/`.
- **Building automation** → `bacnet/`.
- **Lighting / AV** → `sacn/` (sACN), `aes70/` (audio), `pjlink/`
  (projectors), `protocols/Dmx.hpp`.
- **EV charging** → `ocpp/`.
- **Serial fieldbus sensors** → `iolink/`, `protocols/Mbus.hpp`,
  `protocols/Mpbus.hpp`.

## Caveats

- **Verify feature coverage per header.** These are lean adapters —
  e.g. `Enip.hpp` implements the CIP path needed for common reads,
  not the full CIP object model.
- **Serial links need `PosixSerial`** (POSIX-only; ESP builds use
  their own UART path).
- **No discovery/scan helpers** — you supply endpoints; pairing these
  with `ethercat_fleet_probe`-style discovery is your job.
- **Not safety protocols.** None of these carry a safety integrity
  level; FSoE ([FSoE](FSoE.md)) is the safety layer and lives on
  EtherCAT.

## See also

- [Modbus](Modbus.md) — the deepest fieldbus implementation
- [EtherCAT Stack](EtherCATStack.md) — the primary machine bus
- `include/tether/automation/` — per-header protocol documentation
