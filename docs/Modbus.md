# Modbus

`tether/modbus` (namespace `tether::modbus`) is a self-contained
Modbus implementation: wire protocol codec, serial/TCP/UDP links,
channels, a typed client, a server data model, device profiles, a
driver layer, simulation, and integrations with `tether::io` and the
Klipper emulation layer. It targets RTU (RS-485/RS-232), TCP and UDP
transports, and runs on Linux and ESP-IDF.

The stack is layered — each level is usable on its own:

```
protocol/   function codes, PDU/ADU codec, CRC — pure wire format
link/       ILink transports + IFramer + Channel (link+framer+timing)
client/     IModbusInvoker → BusExecutor → ModbusClient / Poller
server/     DataStore + RequestDispatcher → ModbusServer / TcpServer
sim/        SimBus + SimSlave + SimInvoker (in-memory device, fault injection)
typed/      ScalarCodec, TypedRef, address-notation parser
profile/    named register profiles → BoundDevice
robust/     RobustInvoker assurance strategies (retries, read-back votes)
drivers/    ModbusVfd, ModbusRemoteIo, JUMO Imago500
bridge/     ModbusIoExposer — registers as tether::io params/signals
klp/        Klipper objects ([modbus_sensor], [modbus_output], MODBUS_* gcodes)
```

## Client quick start

The shortest path is `makeTcpMaster`, which builds a channel +
`BusExecutor` + `ModbusClient` in one call:

```cpp
#include "tether/modbus/client/ModbusClient.hpp"

using namespace tether::modbus;

auto m = makeTcpMaster("192.168.1.10", 502, /*unit=*/1,
                       /*connectMs=*/3000,
                       TransactionOptions{1000, 1, 0, {}});
if (!m) { /* m.error().format() */ }

ModbusClient& cli = *m->client;

// Synchronous reads — Expected<T>, never throws:
auto regs = cli.readHolding(0, 4);          // Expected<vector<uint16_t>>
auto one  = cli.readHoldingOne(10);         // Expected<uint16_t>
auto coils = cli.readCoils(0, 8);           // Expected<vector<bool>>
auto ins   = cli.readInput(0, 2);           // input registers (FC4)
auto dis   = cli.readDiscreteInputs(0, 8);  // FC2

// Writes:
(void)cli.writeReg(10, 1234);               // FC6 single register
(void)cli.writeRegs(20, std::vector<uint16_t>{1, 2, 3});  // FC16
(void)cli.writeCoil(0, true);               // FC5
(void)cli.writeCoils(8, std::vector<bool>{true, false});  // FC15
(void)cli.readWriteMulti(0, 2, 10, {7});    // FC23

// Every sync call has an Async twin returning std::future<Expected<T>>:
auto fut = cli.readHoldingAsync(0, 4);
```

`ModbusClient` also supports `setUnit()` for gateways and
`defaults()` for transaction-wide `TransactionOptions` (timeout,
retries, inter-request delay).

### Polling

`Poller` schedules repeating reads and invokes a callback per item —
the normal way to keep a process image fresh:

```cpp
Poller poller(cli);
PollItem it;
it.fc = FunctionCode::ReadHoldingRegisters;
it.addr = 0; it.qty = 4; it.intervalMs = 100; it.name = "watch";
it.onResult = [](const PollItem& i,
                 const std::vector<uint16_t>& v,
                 const ModbusError* e) {
    if (e) { /* error->format() */ return; }
    // v holds the decoded registers
};
poller.add(std::move(it));
(void)poller.start();
```

### Typed access (`typed/` + `profile/`)

Raw `uint16_t` registers are rarely what you want — `TypedRef`
decodes scalars (u16/i16/u32/i32/f32, byte/word orders, scale+offset)
and `parseAddress()` accepts familiar notations (`"40001"`, `"3x0005"`,
`"hr:10"`, `"coil:9"`, `"ir:4"`):

```cpp
TypedRef temp(cli, Address{TableId::HoldingRegister, 4},
              {ValueType::I16, WordOrder::BigEndian, 0.1, 0.0});
double c = temp.read().value_or(0.0);   // engineering units
temp.write(24.5);                        // → raw 245
```

`BlockPlan` merges scattered reads into minimal request ranges:

```cpp
BlockPlan plan(/*maxGap*/4, /*maxQty*/125);
plan.add(TableId::HoldingRegister, 0, 2);
plan.add(TableId::HoldingRegister, 4, 1);   // merges into one FC3
```

Device profiles name registers with types and quirks (data, not
subclasses). `ProfileRegistry::registerBuiltins()` ships profiles like
`generic/vfd`; bind one to a client for semantic access:

```cpp
ProfileRegistry reg; reg.registerBuiltins();
BoundDevice vfd(cli, *reg.find("generic/vfd"));
(void)vfd.write("freq_set", 48.25);
auto f = vfd.read("freq_set");
```

### Resilience

- `client/ErrorPolicy.hpp` — classify errors (timeout vs. exception vs.
  transport).
- `client/WriteCache.hpp` — cache last-written values.
- `robust/RobustInvoker.hpp` — `IModbusInvoker` decorator implementing
  assurance strategies: retries, read-back verification votes,
  stale-while-revalidate. Wrap any invoker:

```cpp
RobustInvoker robust(inner_invoker, AssuranceOpts{...});
```

### Simulated bus

`sim/Sim.hpp` gives you a full in-memory Modbus network for tests and
demos — no hardware, no sockets:

```cpp
SimBus bus;
auto& dev = bus.add(1);                       // unit id 1
dev.store().declare(TableId::HoldingRegister, 0, 64);
dev.store().declare(TableId::InputRegister, 0, 64);
dev.preload(0, {1234, 0xFF9C});
ModbusClient cli(bus.invoker(), 1);           // same API as TCP
```

`SimTraits` injects faults (drop request/response, corrupt a byte,
busy exceptions, latency) for resilience testing.

## Server quick start

A server is a `DataStore` (declared, non-overlapping extents — every
access outside them answers IllegalAddress) plus a dispatcher and a
channel:

```cpp
DataStore store;
(void)store.declare(TableId::HoldingRegister, 0, 100);
(void)store.declare(TableId::InputRegister,  0, 100);
(void)store.declare(TableId::Coil,           0, 64);
for (uint16_t i = 0; i < 100; ++i) {
    (void)store.setReg(TableId::HoldingRegister, i, uint16_t(i * 10));
    (void)store.setReg(TableId::InputRegister,  i, uint16_t(1000 + i));
}
store.setWriteHook([](TableId t, uint16_t a, uint16_t n,
                      std::span<const uint16_t> regs,
                      std::span<const uint8_t> bits) {
    /* audit / gate — return false → IllegalDataValue */
    return true;
});

RequestDispatcher disp(store, ServerOpts{.units = {1}});
```

Then pick a transport:

```cpp
// RTU slave on a serial port:
auto cfg  = SerialConfig::parse("/dev/ttyUSB0:19200-8E1");
auto link = makeSerialLink(*cfg, OpenOpts{});
auto ch   = std::make_unique<RtuChannel>(std::move(*link),
                                       RtuTiming::forSerial(*cfg));
ModbusServer server(std::move(ch), disp);
(void)server.start();          // spawns serve thread
// server.stats() → requests/responses/exceptions/broadcasts/badFrames

// TCP slave: TcpServer accepts connections, one worker per client.
// Gateway: TCP front-end → RTU downstream (see examples/modbus/gateway.cpp).
```

`DataStore` also exposes `getReg/setReg/getBit/setBit` for
application-side access, and `covers()`/`extents()` for diagnostics.
`ModbusIoExposer` (`bridge/`, compile-time `TETHER_MODBUS_IO_BRIDGE`)
exposes profile registers as `tether::io` parameters/signals so the web
UI and IO protocol see them like native signals.

## Transports and framing

`link/` provides:

| File | Role |
|---|---|
| `ILink.hpp` | `ILink` transport interface + `makeSerialLink`/`makeTcpLink` factories + `OpenOpts` |
| `TcpLink.hpp` | TCP client link + `TcpListener` for servers |
| `SerialPortLink.hpp` | POSIX serial (RTU) |
| `UdpLink.hpp` | UDP transport |
| `EspUartLink.hpp` | ESP-IDF UART (ESP builds) |
| `TestLinks.hpp` | Loopback/test links |
| `Framer.hpp` / `AsciiFramer` | RTU/ASCII frame encode+decode |
| `Channel.hpp` | `IChannel` ADU interface; `RtuChannel`, `MbapChannel` (TCP MBAP) |
| `SerialConfig.hpp` | `"/dev/ttyUSB0:19200-8E1"`-style spec parsing |
| `RtuTiming.hpp` | t3.5 frame-end timing per baud rate |

`protocol/` is the pure codec: `FunctionCode`, `Builder`/`Codec`,
`Pdu`/`Address`, `BitPacker`, `Crc` (CRC-16, LRC), `ExceptionCode`,
`TableId`, `Constants`. Use it directly only for exotic function codes
or custom gateways — `ModbusClient` covers FC1–FC6, FC15, FC16, FC23.

## Integrations

- **Klipper layer** (`klp/`, compile-time `TETHER_MODBUS_KLIPPER`):
  `[modbus_sensor]`/`[modbus_output]` printer objects backed by Modbus
  registers, plus `MODBUS_READ`/`MODBUS_WRITE`/`SET_MODBUS_OUTPUT`/
  `QUERY_MODBUS_OUTPUT` g-codes.
- **Device drivers** (`drivers/`): `ModbusVfd` (VFD bound to a device
  profile) and `ModbusRemoteIo` (remote-I/O block on raw tables), plus
  `drivers/JUMO/Imago500*` for the JUMO Imago 500 instrument — see
  `examples/modbus/jumo_imago500.cpp` and `vfd_driver.cpp`.
- **Diagnostics** (`diag/Trace.hpp`, `config/Config.hpp`,
  `ui/ModbusPanels.hpp`): transaction tracing and TUI panels.

## Examples

`examples/modbus/` covers every layer: `sim_demo` (in-memory bus),
`tcp_client`/`tcp_server`/`rtu_client`/`rtu_slave`/`rtu_loopback`,
`gateway` (TCP→RTU), `master_poller`, `master_robust`, `master_typed`,
`slave_dynamic`, `vfd_driver`, `jumo_imago500`, `diag_capture`,
`ingress_isr`. Tests live in `tests/modbus/`.

## Caveats

- **Serial is single-master.** RTU has no arbitration; run one master
  per bus (use `Gateway` if you must share).
- **Broadcast writes (unit 0) get no response** — `sendOnly` semantics;
  the client still reports success on write.
- **`Expected` everywhere** — check `has_value()`/`error().format()`;
  nothing throws for wire errors.
- **Async futures must be consumed before the client/invoker is
  destroyed** (documented on `ModbusClient`).
- **ESP builds** exclude POSIX-only parts (`ESP_PLATFORM` guards);
  `EspUartLink` is the embedded transport.
- **Profiles are data** — a wrong `ScalarSpec` (word order, scale)
  produces plausible-but-wrong engineering values; verify against the
  device manual.

## See also

- `examples/modbus/` — runnable demos for every layer
- `tests/modbus/` — layer-by-layer tests including end-to-end and KLP
- [IO Protocol](IOProtocol.md) — the tether::io surface ModbusIoExposer feeds
- [EtherCAT Stack](EtherCATStack.md) — the fieldbus side of the same machines
