# Custom PDO Entries and Mappings

This guide describes Tether's canonical API for creating, inspecting, and
modifying CiA 301 PDO mapping objects (`0x1600`-`0x17FF` for RxPDOs and
`0x1A00`-`0x1BFF` for TxPDOs).

A PDO mapping object is an ordered list of object references. On the wire,
each reference is a 32-bit value:

```text
0xIIIISSBB
  IIII = object-dictionary index
  SS   = object subindex
  BB   = mapped width in bits
```

Tether represents that list with two central types from
`include/tether/ethercat/CustomPDOMapping.hpp`:

| Type | Purpose |
|------|---------|
| `EtherCAT::PDO::MappingEntry` | One self-contained index/subindex/bit-width entry |
| `EtherCAT::PDO::CustomMapping` | PDO object index, direction, and ordered mutable entry list |

The low-level encoder/decoder lives in
`include/tether/ethercat/PDOMappingWire.hpp` and is shared by the master,
slave-emulator, diagnostic, and sync-manager code.

## Prefer object-dictionary descriptors

Object descriptors already know their index, subindex, data type, and name.
Pass them directly instead of repeating those facts as raw numbers:

```cpp
#include "tether/ethercat/CustomPDOMapping.hpp"
#include "tether/drives/NexcobotESC211/NexcobotESC211Registers.hpp"

namespace Pdo = EtherCAT::PDO;
namespace Reg = EtherCAT::Drives::Registers::NexcobotESC211;

const auto rx_mapping = Pdo::CustomMapping::rx(0x1601, {
    Reg::FSOETx::OutputCounter,
    Reg::FSOETx::SAFE_DO,
});

EtherCAT::Slave& slave = /* discovered slave */;
if (slave.configureCustomPDO(rx_mapping) != EtherCAT::SlaveError::Ok) {
    // handle SDO/validation failure
}
```

For a fixed-width object such as `Unsigned16` or `Unsigned32`, the bit width
is inferred from the descriptor's `data_type`. `MappingEntry` copies the
wire-relevant facts (`index`, `subindex`, `bit_length`) into the entry, so the
mapping does not depend on synthesized object-descriptor lifetimes.

## Variable-width entries

`OctetString`, `Domain`, and similar types do not have an inherent fixed
width. State the unit explicitly:

```cpp
const auto tx_mapping = Pdo::CustomMapping::tx(0x1A10, {
    Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_1, 31),
    Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_2, 12),
});
```

Use `withBitLength()` when the object width is not byte-sized:

```cpp
auto entry = Pdo::MappingEntry::withBitLength(descriptor, 12);
```

A byte-length override must fit in the CiA 301 8-bit bit-length field; at
most 31 bytes (248 bits) can be represented.

## Building and modifying mappings

`CustomMapping` is a local, mutable value. Add, insert, replace, or remove
entries before writing it to the device:

```cpp
auto mapping = Pdo::CustomMapping::tx(0x1A02);

mapping.add(Reg::FSOERx::InputCounter)
       .add(Reg::FSOERx::SAFE_DI);

// Insert another object at a precise wire position.
mapping.insert(1, Reg::FSOERx::PowerStatus);

// Replace or remove by object identity.
mapping.replaceObject(
    Reg::FSOERx::PowerStatus.index,
    Reg::FSOERx::PowerStatus.subindex,
    Reg::FSOERx::DOMonitor);
mapping.removeObject(
    Reg::FSOERx::DOMonitor.index,
    Reg::FSOERx::DOMonitor.subindex);
```

Ordering matters: the order in `CustomMapping` is both the order of the SDO
mapping entries and the bit-packed order of the process data.

CiA 301 does not provide a portable way to edit one entry in place while the
mapping is enabled. `Slave::configureCustomPDO()` therefore performs the
required complete sequence:

1. write `0` to mapping subindex `0`;
2. write all entries starting at subindex `1`;
3. write the final entry count to subindex `0`.

Modify the local `CustomMapping` and write it again rather than trying to
patch individual subindices yourself.

## Validation, layout, and wire values

Validation is explicit and inspectable:

```cpp
const auto validation = mapping.validateForWrite();
if (!validation) {
    logError(validation.error.message());
}
```

Useful derived views:

```cpp
const uint32_t bits = mapping.totalBits();
const uint16_t bytes = mapping.byteLength();       // ceil(bits / 8)
const auto layout = mapping.layout();              // bit offset per field
const auto words = mapping.wireValues();           // 0xIIIISSBB words
```

PDO process data is bit-packed in entry order. Tether accepts bit-level
mappings and rounds the PDO buffer size up to whole bytes. Typed field
accessors (`customPDOField<T>()`) only return a pointer for fields whose
offset and width are byte-aligned; use the raw PDO buffer and explicit bit
decoding for bit-packed fields.

## Applying a custom PDO on the master

The complete master-side sequence is:

```cpp
if (slave.configureCustomPDO(mapping) == EtherCAT::SlaveError::Ok &&
    slave.applyCustomPDOs() == EtherCAT::SlaveError::Ok &&
    slave.configurePDOSyncManagers() == EtherCAT::SlaveError::Ok) {
    // PDO is assigned and process-data storage is available
}
```

- `configureCustomPDO()` writes the mapping object and stores field layout.
- `applyCustomPDOs()` allocates process-image storage and writes the PDO
  assignment objects (`0x1C12` for SM2/RxPDO, `0x1C13` for SM3/TxPDO).
- `configurePDOSyncManagers()` programs the sync-manager registers.

Afterwards:

```cpp
const uint8_t* raw = slave.customPDOData(mapping.pdoIndex());
const auto* status = slave.customPDOField<uint16_t>(mapping.pdoIndex(), 0);
const auto* named  = slave.customPDOField(mapping.pdoIndex(), &descriptor);
```

`clearCustomPDOs()` forgets only the master-side registration; it does not
rewrite the device.

### Compatibility wrappers

The older calls remain as wrappers:

- `configureCustomRxPDO(index, {...})`
- `configureCustomTxPDO(index, {...})`
- the span overload with an explicit direction

New code should use `configureCustomPDO(const PDO::CustomMapping&)`. In
particular, do not use the old misleading `configureCustomTxPDO(..., RxPDO)`
spelling for dynamically built RxPDO mappings.

## Raw fallback entries

Descriptors are preferred, but probing tools and devices without a complete
descriptor table can still represent entries explicitly:

```cpp
Pdo::CustomMapping probe(spec.pdo_index, spec.direction);
probe.addRaw(0x2004, 0x0A, 16, "brake output voltage");
```

The label is optional but recommended because it makes diagnostics useful.
This is the intended low-level fallback; do not create temporary object
dictionary entries merely to satisfy the mapping API.

## Reading and temporarily rewriting an existing mapping

`include/tether/ethercat/utils/PDO.hpp` uses the same canonical model for
diagnostics and deliberate remapping:

```cpp
Pdo::CustomMapping original;
if (EtherCAT::Utils::readPDOMapping(coe, 0x1602, original, timeout_ms)) {
    const auto brake_mapping = Pdo::CustomMapping::rx(0x1602, {
        Registers::Synapticon::Obj2004::OutputVoltage,
    });

    EtherCAT::Utils::writePDOMapping(coe, brake_mapping, timeout_ms);

    // ... use the temporary mapping ...

    EtherCAT::Utils::writePDOMapping(coe, original, timeout_ms);
}
```

`writePDOMapping()` only performs the CoE writes. It does **not** register a
Tether process-data buffer or alter the master-side PDO assignment. Use it
for controlled temporary remaps and diagnostic tools; use
`Slave::configureCustomPDO()` when the application owns the mapping.

An empty mapping is a legitimate device state. Writing an empty
`CustomMapping` with `writePDOMapping()` clears the entry count and leaves
the PDO unmapped.

## Slave/emulator-side mappings

The slave emulator uses the same `PDO::MappingEntry` representation. Its
`PDOMapEntry(index, subindex, bits)` compatibility helper now returns a
canonical entry instead of a privately packed `uint32_t`, and
`ProfileSlave::registerPDOMapping()` centralizes conversion back to the wire
value. Profile implementations should prefer descriptors where they exist.

## Worked example: Synapticon CSP

`examples/synapticon_csp_custom_pdo.cpp` is a complete CiA 402 CSP example
based on `synapticon_csp_2motors.cpp`. It rewrites the SOMANET 0x1600/0x1A00
mapping objects with compact descriptor-driven CSP layouts, then uses the
normal multi-PDO sync-manager assignment for the surrounding SOMANET PDO set.

The example illustrates the intended layering explicitly:

1. `PDO::CustomMapping` describes which objects are inside 0x1600/0x1A00.
2. `Slave::configureCustomPDO()` writes those entries in PRE_OP, followed by a
   canonical readback comparison of the wire values.
3. `MultiPDOAssignment` places the customized PDOs plus the auxiliary SOMANET
   PDOs into SM2/SM3.
4. `CiA402Drive` owns the cyclic process-image buffers used by the motion
   controller.

It also demonstrates index-0 padding entries, which Synapticon supports for
aligning mapped frames.

## What this API does not replace

These layers remain deliberately separate:

- `PDO::PDOEntry` / `PDO::PDOMapping`: runtime process-image storage and
  exchange state.
- `PDO::PDOMappingRegion` / `Slave::MultiPDOAssignment`: assignment of whole
  PDOs to sync managers, including physical addresses, control bytes, and
  device-specific ordering constraints.
- Vendor fixed-layout descriptor tables (for example AS715N or Synapticon
  packed PDO layouts): documentation and typed access for device-defined
  PDO contents.

Custom entries decide **which objects are inside one PDO**; sync-manager
assignment decides **where complete PDOs are placed in ESC memory**, and the
runtime process image decides **how PDO bytes are exchanged**.

## Migration quick reference

| Older spelling | Canonical replacement |
|----------------|-----------------------|
| `CustomPDOMappingEntry(&desc, 4)` | `PDO::MappingEntry::withByteLength(desc, 4)` |
| `CustomPDOMappingEntry(&desc)` | `PDO::MappingEntry(desc)` or pass `desc` directly to `CustomMapping` |
| CiA406 `PDOMappingEntry{index, sub, bits}` | `PDO::MappingEntry::raw(index, sub, bits, "label")` or a descriptor |
| manually packed `(index << 16) \| (sub << 8) \| bits` | `PDO::encodeMappingEntryValue()` / `MappingEntry::wireValue()` |
| `std::vector<uint32_t>` emulator mappings | `std::vector<PDO::MappingEntry>` |
| `Utils::PDOMappingEntry` | `PDO::CustomMapping` plus `PDO::FieldLayout` |
| `configureCustomTxPDO(index, entries, RxPDO)` | `configureCustomPDO(PDO::CustomMapping::rx(index, ...))` |

## Related documentation

- [PDOAddressSpace](PDOAddressSpace.md) — logical, physical, and process-image addressing
- [PDOModes](PDOModes.md) — direct, queue, and callback PDO exchange modes
- [MultiDriveInitialization](MultiDriveInitialization.md) — multi-slave PDO bring-up and keep-alive behavior
