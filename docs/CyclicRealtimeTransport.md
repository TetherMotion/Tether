# Cyclic Realtime Transport

This document describes the zero-copy cyclic datapath: the concepts behind it,
how it is implemented, where its limits are, and why the design choices were
made.  It covers `ICyclicChannel`, the Linux socket/PACKET_MMAP backends, the
kernel-BPF traffic demultiplexer, the `ProcessImage` multi-buffering API, and
the `Master`/`LogicalAddressManager` integration.

Target audience: developers integrating an external motion source (Klipper-style
planners, CNC controllers) or porting the cyclic datapath to a new platform.

---

## 1. Motivation

The framework targets deterministic cyclic operation up to **4 kHz** on
Raspberry-Pi-class embedded Linux systems — a 250 µs cycle budget.  The
original cyclic path was functionally correct but paid for it in jitter:

| Stage (per cycle, LRW path)        | TX copies | RX copies | per-entry loops | sync primitives        |
|------------------------------------|-----------|-----------|-----------------|------------------------|
| Legacy path                        | 3         | 3         | 2 (gather+scatter) | router + condvar + mutex |
| This design — socket backend       | 0–1       | 1         | 0–1             | seqlock + eventfd      |
| This design — ring + Rotating      | **0**     | **0**     | **0**           | seqlock only           |

The payload bandwidth is trivial (a typical image is 200–500 B/cycle).  The
real jitter sources were structural:

* **Per-entry gather/scatter loops** — branchy, data-dependent work inside
  the deadline.
* **`RxDatagram` materialization** — a 1.5 kB copy per response, plus a
  `TransactionRouter` lookup and a condition-variable wakeup.
* **Wake-up races** — the asynchronous poll thread and the cyclic thread
  shared one socket; whichever blocked in `poll()` first got the response,
  so the cyclic response frequently took a detour through the poll thread
  (deposit → eventfd → wake).
* **API friction** — an external motion source had to bounce setpoints
  through per-entry application buffers rather than writing a process
  image directly.

The redesign removes copies where they are cheap to remove, removes the
router/condvar from the hot path entirely, and makes the kernel — not the
thread scheduler — responsible for keeping cyclic and async traffic apart.

### Design goals, in order

1. **Determinism before bandwidth.**  Every mechanism is judged on worst-case
   latency, not throughput.
2. **Correctness must never depend on acceleration.**  Every fast path has a
   software fallback with identical semantics; a failed BPF attach or an
   unavailable ring degrades performance, never correctness.
3. **A selectable safety/speed hierarchy.**  The application picks how much
   contract it is willing to sign (safe multi-buffered → unsafe zero-copy).
4. **External motion sources are first-class.**  Writing setpoints must be
   possible from a non-Tether thread with no per-entry bookkeeping.
5. **Platform-specific datapaths.**  Linux gets rings+ BPF; microcontrollers
   and Windows get their own channel implementations behind the same
   interface.

---

## 2. The wire contract

Everything builds on one invariant about the EtherCAT datagram index byte.

### 2.1 Reserved index range

```
idx 0x00..0x9B   asynchronous traffic  (allocIdx() pool, router-routed)
idx 0x9C..0xDF   rotating cyclic pool positions 0..67
idx 0xE0..0xEF   PDO-slice slots       (kSliceSlotBaseIdx, kNumSliceSlots=16)
idx 0xF0..0xFD   rotating cyclic pool positions 68..81
idx 0xFE         fire-and-forget / piggyback (kFireAndForgetIdx = kPiggybackIdx)
idx 0xFF         dedicated DC-timepoint datagram (kDcTimeIdx, pool pos 82)
```

The whole `0x9C..0xFF` band is reserved for cyclic execution — 100 wire
indices.  The rotating image pool maps **pool positions**, not wire
indices, so the slice band can stay fixed: positions 0..67 → `0x9C..0xDF`,
positions 68..81 → `0xF0..0xFD` (`cyclicPoolWireIdx()`), and position 82
is the dedicated DC-timepoint index `0xFF`.  Each cyclic send draws the
next position; up to `kNumCyclicSlots` (82) requests can be in flight,
and a position's pending request is only re-armed when that same
position is sent on again — a late response always lands in its own
mailbox instead of being dropped or aliasing a reused index.

`kPiggybackIdx` (0xFE, shared with `kFireAndForgetIdx`) is the reserved
index for datagrams piggybacked *inside* a cyclic frame — mailbox/async
traffic riding the cyclic wire slot.  It numerically lies inside the
band but owns no mailbox: the demux keys on the *first* datagram's idx,
so the invariant is: **LRW first, piggybacks after** — the trailing
non-cyclic datagrams fall out of the slot range at dispatch and are
forwarded to the regular parser.  The socket-A filter treats `0xFE` as a
hole in the accept range so its echoes always reach the async parser.

`kFastSlotBaseIdx`/`kFastSlotEndIdx`/`kNumCyclicSlots` are defined in
`Types.hpp`; the same values are re-exported as
`IPDOTransport::kCyclicSlotBase` / `kNumCyclicSlots`.  `allocIdx()` never
returns an index ≥ 0x9C, so **no async datagram can ever carry a cyclic
index** — the separation is enforced by the allocator, not by convention.

### 2.2 Why index-based demultiplexing is exact

EtherCAT slaves never originate frames.  Every frame on the wire was created
by this master, and a response frame returns with the *same datagrams in the
same order with the same indexes*.  Therefore the index of the *first*
datagram in a received frame identifies the class of the whole frame —
provided a frame never mixes classes, which the allocator guarantees.

The first datagram's index sits at a fixed byte offset in an untagged frame:

```
byte  0..13   Ethernet header (dst 6 | src 6 | EtherType 0x88A4)
byte 14..15   EtherCAT header (len:11 | rsvd:1 | type:4)
byte 16       datagram command
byte 17       datagram index          ← the demux byte
byte 18..25   datagram address/len/irq fields
byte 26       first datagram payload  (kCyclicFramePayloadOff)
```

There is no L2 fragmentation in EtherCAT: a frame is always whole on the
wire, and the "more" flag only chains datagrams *inside* one frame.  A
process image larger than one datagram (~1468 B payload) is exchanged as
multiple LRW datagrams (`exchangeLRWSlice`); in the cyclic path each slice
gets its own slot index, so every one of those frames still has a cyclic
first index.

### 2.3 Fixed response slots

Each reserved index maps to a fixed `CyclicRxSlot` in `Master`:

```cpp
struct CyclicRxSlot {
    std::atomic<uint64_t> seq{0};   // bumped after fields are written
    uint8_t  cmd;  uint16_t adp, ado, datalen, wkc;
    uint8_t  gen;                   // echoed send generation (lenFlags bit 13)
    const uint8_t* payload;         // view into channel memory, or data[]
    int64_t cookie{-1};             // channel cookie, -1 = inline copy
    uint8_t  data[kMaxDatagramDataSize];  // inline buffer (2047 B, 11-bit max)
};
```

Publication is single-writer: write fields → `seq.fetch_add(1, release)`.
The reader (cyclic thread) snapshots the token *before* sending and waits
for `seq != token` — no router lookup, no allocation, no condvar on the
wait itself.

**Send generation (stale-deposit guard):** the seq token alone can't
distinguish "this cycle's response" from "last cycle's response that
arrived a hair after its timeout".  Every cyclic send therefore toggles a
per-slot generation bit carried in datagram `lenFlags` reserved bit 13 —
reserved bits are echoed verbatim by slaves (bit 14 is the
circulating-frame flag, bit 15 the more flag; 11–13 are free).  Collect
rejects a deposit echoing the previous generation, refreshes the token
baseline, and re-waits once inside the *same* deadline — the real
response still lands on this cycle's budget, and the stale deposit can
never alias a later slot wait.  Transports that don't stamp `gen` report
0 from `cyclicSlotGen()`, which matches unmarked deposits — the check
self-disables.  Residual: a deposit exactly two cycles late aliases (the
bit repeats); one-cycle-late — the only physically plausible case on an
in-order ring — is covered.

### 2.4 Counter trailer and DC timepoint

Two more datagrams ride the last frame of every cyclic image exchange:

* **64-bit LRW counter trailer** (`kLrwCounterTrailerBytes`) — an `LRD`
  datagram on its own rotating-pool index carrying a monotonically
  increasing per-exchange counter.  It is addressed past the end of the
  mapped image, so slave FMMUs pass it through the ring unmodified and
  the echo is verbatim.  Collect compares the echoed value to the sent
  counter: a mismatch — or a missing echo — means the response cannot be
  proven fresh, so the last image slice is invalidated rather than
  trusted (`stats_.counter_mismatches`).  This is the residual-alias
  backstop behind the 1-bit generation guard: an echo that survived
  ≥82 in-flight sends and lands after position re-arm is still provably
  stale.  The verified counter is published via `lastLrwCounter()`,
  letting consumers detect dropped exchanges (counter gaps) instead of
  trusting data age implicitly.
* **DC timepoint** — when `setCyclicDcTimeSlave(position)` is set, an
  `APRD` of DC System Time (`0x0910`, 8 B) on that slave rides the same
  frame on the dedicated `0xFF` index.  The value is published via
  `lastDcTimeNs()`/`dcTimeValid()`; a missing or invalid DC response is
  informational only (`stats_.dc_timeouts`) and does not fail the
  exchange.

When the image's last slice plus both trailers fit one frame they are
composed as a single multi-datagram `sendPoolFrame` (M-bit chaining);
otherwise the trailers go out on a second frame.

---

## 3. Architecture

```
                 ┌──────────────────────────────────────────────┐
                 │ CyclicExecutive (deadline + phases, shared)  │
                 └───────────────┬──────────────────────────────┘
                                 │  exchange_fn → PDOManager
                                 │             → LogicalAddressManager
                                 │             → IPDOTransport fast path
                 ┌───────────────▼──────────────────────────────┐
                 │  Master cyclic slot bank + ICyclicChannel    │
                 │  waitCyclicSlotView / dispatchChannelFrame   │
                 └───────┬───────────────────────┬──────────────┘
                         │                       │
              ┌──────────▼─────────┐   ┌─────────▼───────────┐
              │ Socket A (cyclic)  │   │ Socket B (async)    │
              │ AF_PACKET, 0x88A4  │   │ existing iface fd   │
              │ BPF: idx∈[9C,FF]   │   │ BPF: idx∉[9C,FF]    │
              │      minus 0xFE    │   │      incl. 0xFE     │
              │ ├ ring backend     │   │ poll thread, router │
              │ └ socket backend   │   │ (unchanged)         │
              └────────────────────┘   └─────────────────────┘
```

The `CyclicExecutive` (deadline scheduling, phase ordering, jitter stats) is
unchanged and platform-shared.  The wire datapath is pluggable behind
`ICyclicChannel`; Linux has two backends, other platforms get their own.

### Component map

| Component | File | Role |
|---|---|---|
| `ICyclicChannel`, `CyclicFrameView`, `CyclicTxParts`, `CyclicSlotView` | `include/tether/ethercat/CyclicChannel.hpp` | Datapath abstraction |
| `LinuxSocketChannel`, `LinuxRingChannel`, BPF programs, factory | `src/ethercat/raw/CyclicChannel_linux.cpp` | Linux backends |
| `ProcessImage`, `ImageMode` | `include/tether/ethercat/ProcessImage.hpp`, `src/ethercat/ProcessImage.cpp` | Multi-buffered image API |
| Slot publish/dispatch/wait, channel TX | `src/ethercat/raw/Master_transport.cpp` | Master fast path |
| Channel + image wiring in `startCyclicLoop` | `src/ethercat/raw/Master.cpp` | Lifecycle |
| `computeImageOffsets`, `exchangeAllLRWCyclic` | `src/ethercat/raw/LogicalAddressManager.cpp` | Image-mode exchange |
| `PDOEntry::image_exclude`, `CyclicLoopConfig::{wire_mode,image_mode}` | `PDOManager.hpp`, `Master.hpp` | Configuration surface |

---

## 4. `ICyclicChannel` — the datapath abstraction

```cpp
class ICyclicChannel {
    // TX
    virtual uint8_t* txAcquire() = 0;                     // compose in place
    virtual size_t   txCapacity() const = 0;
    virtual bool     txCommitFrame(uint32_t len) = 0;
    virtual bool     txSendParts(const CyclicTxParts&);   // scatter-gather
    // RX
    virtual int  rxPoll(CyclicFrameView*, int, uint32_t timeout_ns) = 0;
    virtual void rxHold(uint32_t cookie) = 0;
    virtual void rxRelease(uint32_t cookie) = 0;
    // introspection
    virtual int  fd() const = 0;
    virtual bool zeroCopy() const = 0;
    virtual const char* backendName() const = 0;
    virtual uint64_t droppedRx() const { return 0; }
};
```

### 4.1 RX view model

`rxPoll()` fills `CyclicFrameView` records — `{frame, frame_len, stamp_ns,
cookie}` — pointing into **channel-owned memory** (a ring slot or a bank
buffer).  A view is valid until the next `rxPoll()` *unless held*:
`rxHold(cookie)`/`rxRelease(cookie)` refcount the underlying buffer.  This is
what lets the slot table and the process image publish *pointers* instead of
copies.

Contract details:

* `rxPoll` returns `>0` views filled, `0` on timeout, `<0` on error
  (`-errno`).  Callers must keep the result signed — assigning it to an
  unsigned type turns `-EAGAIN` into a giant loop bound.
* Hold/release is a *consumer* contract.  Releasing an unheld cookie is a
  contract violation; both backends clamp the refcount at 0 so a
  double-release cannot pin a slot forever.
* `droppedRx()` counts *deferrals* — `rxPoll` calls that could not emit a
  received frame because every bank slot was held.  The datagram stays
  queued in the kernel; nothing is lost.  A rising counter means a consumer
  is leaking holds.

### 4.2 TX: two styles

* **`txAcquire()`/`txCommitFrame(len)`** — compose a complete Ethernet frame
  in channel memory.  Required by the *Rotating* image mode (the app writes
  the payload region of the acquired buffer directly).  On the ring backend
  this is a kernel-mapped TX slot → zero copies.
* **`txSendParts(header, payload, wkc)`** — scatter-gather from separate
  buffers.  Socket backend: one `sendmsg()` with a 3-part `iovec` → zero
  payload copies.  Ring backend: one contiguous copy into a TX slot.
  Default implementation stages through `txAcquire()` (one copy) so new
  backends get correct behaviour for free.

### 4.3 Backend selection

`CyclicWireMode`:

| Mode | Behaviour |
|---|---|
| `Auto` (default) | Try PACKET_MMAP rings; on any failure log a warning and fall back to socket mode. |
| `SocketIO` | Plain AF_PACKET `recvfrom`/`sendmsg` + owned frame bank. |
| `PacketRing` | Rings only — `createCyclicChannel` returns `nullptr` if setup fails. |

If no channel can be created at all (no `CAP_NET_RAW`, bad ifindex,
non-Linux), `Master` runs the **software deposit path**: the existing socket
+ parser deposits into the slot's inline `data[]` buffer.  Same semantics,
one extra copy.

---

## 5. Linux backends

### 5.1 `LinuxSocketChannel`

* RX: a bank of 4 × 1600 B buffers.  `rxPoll` drains the nonblocking socket
  into free bank slots; each emitted slot gets a refcount.  Unheld slots are
  recycled at the top of the next `rxPoll`.
* The timeout path is a single `ppoll()` on the fd — the cyclic thread
  sleeps in the kernel until the frame arrives.
* Timestamps are `CLOCK_MONOTONIC` (`PACKET_TIMESTAMP` is enabled on the
  socket; software stamps are used for simplicity — see limitations).
* TX `sendmsg` builds `sockaddr_ll` from the frame's own destination-MAC
  bytes, so callers never configure MACs on the channel.
* Frames shorter than 60 B are padded on send (minimum Ethernet frame
  without FCS).

### 5.2 `LinuxRingChannel` — PACKET_MMAP TPACKET_V2

Two `mmap`'d rings on the same socket: `PACKET_RX_RING` (default 128 ×
4 KiB blocks) and `PACKET_TX_RING` (16 blocks).  Frames are laid out one per
slot (`frame_size = TPACKET_ALIGN(TPACKET2_HDRLEN + 1600)`).

**RX walk:** `rxPoll` scans slot headers for `TP_STATUS_USER`.  A surfaced
frame keeps `TP_STATUS_USER` and is marked *consumed*; the slot returns to
the kernel (`TP_STATUS_KERNEL`) only when consumed *and* hold-count is zero —
either at the start of the next walk or eagerly inside `rxRelease`.  The
view's `frame` pointer is `hdr + tp_mac`, `stamp_ns` comes from the ring
metadata (`tp_sec`/`tp_nsec` — kernel timestamps, hardware when the NIC
provides them).

**TX:** `txAcquire` hands back a `TP_STATUS_AVAILABLE` slot (skipping
in-flight ones); `txCommitFrame` stamps `tp_len`/`tp_mac`/`tp_net`, flips
`TP_STATUS_SEND_REQUEST`, and kicks the ring with one `sendto(fd, NULL, 0,
MSG_DONTWAIT)`.  One kick flushes *every* queued slot — a multi-datagram
cyclic frame or back-to-back slices cost one syscall total.  `EAGAIN` on the
kick is benign (deferred to the next commit).

If the TX ring fails to initialize the channel keeps running: TX falls back
to the socket path (`sendto`/`sendmsg`) while RX stays zero-copy.

**TPACKET_V3 RX prototype:** `CyclicChannelConfig::rx_tpacket_v3` switches
the RX ring to V3 block mode (`TP_STATUS_USER` block descriptors instead
of per-frame slots; cookies encode `block<<16|pkt`, blocks retire in
batch after the sweep).  V3's block packing optimises memory for
mixed-size capture traffic — irrelevant at fixed 1600 B slots — so V2
remains the default; the prototype exists to measure burst-retire cost
if profiling ever shows slot-scan overhead.  TX stays V2 in both modes.

### 5.3 Two sockets, kernel-enforced separation

Socket A (the channel) and socket B (the existing async socket) are two
independent AF_PACKET taps on the same interface.  Each carries a classic
BPF filter (`SO_ATTACH_FILTER`) that runs in softirq
**before** the kernel copies the frame into that socket's queue or ring:

```c
/* socket A program — mirror program on socket B (14 insns) */
ldh  [12]              ; EtherType
jeq  0x88A4, +0, +2    ; untagged ECAT → idx at [17]
ldh  [12]              ; (reload) EtherType
jeq  0x8100, +0, ->B   ; not VLAN → B verdict
ldh  [16]              ; VLAN inner EtherType
jeq  0x88A4, +0, ->B   ; VLAN-non-ECAT → B verdict
ldb  [21]              ; tagged: first datagram idx
jge  0, ->chk, ->chk   ; join: idx in A → range check
chk: jge 0x9C, +0, ->B ; below cyclic range → B
     jgt 0xFF, ->B, +0 ; above cyclic range → B (dead — kept for symmetry)
     jeq 0xFE, ->B, +0 ; fire-and-forget hole → B (async parser owns it)
ret  ACCEPT            ; A: accept / B: reject
ret  REJECT            ; A: reject / B: accept
```

Socket A binds `ETH_P_ALL` (not `0x88A4`) so VLAN-tagged EtherCAT frames
reach the filter at all — the program itself does the full demux
(`frame[17]` untagged, `frame[21]` on `0x8100`), and `PACKET_IGNORE_OUTGOING`
is probed so own-TX echoes never reach either socket where supported.

Consequences:

* **The poll thread literally cannot wake for cyclic traffic** — rejected
  frames are never copied, queued, or scheduled on socket B.  The wake-up
  race that used to route cyclic responses through the non-RT thread is
  eliminated, not just made unlikely.
* **The cyclic ring stays clean** — an async burst (SDO storm, FoE transfer)
  cannot occupy ring slots ahead of the cyclic response.
* **Cross-traffic is impossible by construction**, not by scheduling
  convention.
* **Failure is soft.**  `SO_ATTACH_FILTER` failing logs a warning and the
  sockets run unfiltered; a cyclic datagram arriving on socket B is still
  deposited correctly because `parseEtherCATFrame` keys on the index byte,
  not on which socket delivered the frame.  The filter is a *latency
  boundary*, never a correctness boundary.
* `PACKET_IGNORE_OUTGOING` is set on both sockets so socket B does not tap
  socket A's transmitted frames.

Edge semantics (verified by tests):

* **Short frames** (< 18 B): the index load is out-of-bounds; kernel cBPF
  semantics reject the packet on *both* filters.  Malformed traffic is
  dropped entirely — desirable.
* **Non-EtherCAT EtherTypes**: socket B accepts them (the EtherType branch
  bypasses the index load), socket A rejects.
* **VLAN-tagged frames** (EtherType 0x8100): the extended program checks
  the inner EtherType at [16:18] and the idx at byte 21 — tagged cyclic
  traffic gets the same fast path as untagged.
* **Ordering between sockets is not synchronized** — an async TX can
  overtake a cyclic TX sent µs earlier on the other socket.  Benign for
  EtherCAT (protocols are per-slave ordered by arrival), but documented.

---

## 6. `ProcessImage` — the multi-buffered image API

The LRW datagram payload *is* a fixed-layout process image: RxPDO region
`[0, rx_bytes)` (master→slave setpoints), TxPDO region `[rx_bytes,
rx_bytes+tx_bytes)` (slave→master inputs).  `ProcessImage` exposes it
directly instead of bouncing through per-entry buffers.

### 6.1 Mode hierarchy (safe → unsafe)

| Mode | Writer contract | Copies/cycle | Tearing | Pointer stability |
|---|---|---|---|---|
| `Buffered` | per-entry `storage[]` gather/scatter | 2 + per-entry loops | n/a | n/a |
| `DoubleBuffered` | **partial writes OK** — call `commitOutputs()` after a burst | 1 hidden memcpy (W→S under seqlock) | none for any field size when burst markers used; aligned ≤4 B fields never tear regardless | `outputWrite()` stable |
| `Direct` | writer in-loop, or only aligned ≤4 B fields | 0 | possible on >4 B fields from a foreign thread | stable |
| `TripleBuffered` | **full refresh per commit** | 0 | impossible (buffer rotation) | `outputWrite()` rotates |
| `Rotating` | **full refresh every cycle** + re-query pointer per cycle | **0 — writes land in the TX frame** | impossible (frame ownership) | changes every cycle |

#### DoubleBuffered — carry-forward semantics

`dbl_[0]` is a *persistent* write buffer owned by the application writer;
`dbl_[1]` is the send snapshot owned by the wire.  Untouched fields keep
their last values forever — partial writes are inherently safe.

`acquireSendImage()` (cyclic thread) copies W→S only when `commitOutputs()`
set the *dirty* bit; the copy runs under a seqlock word
(`dblSeq_`: bits 31:2 sequence, bit 1 dirty, bit 0 writer-active):

* Without a commit, the previous snapshot is resent verbatim — a stalled
  writer never produces a blank or rotated frame.
* A commit landing *during* the copy sets dirty again → next cycle refreshes.
* `beginWrite()`/`commitOutputs()` bracket a multi-field burst so the
  seqlock detects mid-burst snapshots (retries up to 8, then sends the
  best-effort copy — aligned ≤4 B fields are still coherent values).
* The W→S copy is one contiguous `memcpy` hidden inside the RX wait window
  — tens of nanoseconds for a typical image — versus the per-entry loops it
  replaces.

This is the mode for external motion sources that update a subset of axes
per cycle (e.g. only the axes that moved).

#### TripleBuffered — lock-free publication

Three buffers rotate through write/ready/send roles via a packed atomic
(`bits [1:0]=write, [3:2]=ready, [5:4]=send, bit6=fresh`).  `commitOutputs()`
swaps write↔ready and sets fresh; `acquireSendImage()` swaps ready↔send and
returns the *old ready* buffer.  Tearing is impossible at any field size
because the wire never reads the buffer being written.

Contract: the writer must **fully refresh** the output region per commit —
each buffer carries its own history, there is no carry-forward across
commits.  Repeated acquires without a commit resend the last sent buffer
(the fresh bit gates rotation).

#### Rotating — write into the next frame

`outputWrite()` points *inside the channel's next TX frame* at
`base + kCyclicFramePayloadOff`.  The exchange composes the 26-byte header
in place, appends WKC, commits — zero copies end to end, including on the
ring backend where the buffer is kernel-mapped.

Contract: **full refresh every cycle and re-query the pointer per cycle.**
After commit the pointer goes null until the executive attaches the next
frame (`attachTxFrame`); writes to nullptr are dropped, and unwritten bytes
would be sent verbatim — there is intentionally no memset on this path.

#### Direct — single staging image

One owned image; `outputWrite()` is the send buffer.  Safe when the only
writer is in-loop (MotionControl phase — same thread as the exchange) or
when all written fields are naturally aligned ≤4-byte values
(single-copy-atomic on x86 and ARMv7+).  An asynchronous writer tearing a
wider field is the documented hazard.

### 6.2 Input side — always view-based

`publishInputView()` points `inputRead()` at the received payload inside
channel ring/bank memory (held via cookie); `publishInputCopy()` stages into
an owned bank allocated at `configure()` time for the no-channel path (no
RT allocation).  `inputSeq()` bumps per publish — readers detect new data or
staleness.  The previous hold is released before the new one is taken;
`configure({})`/destruction release the final hold.

Input is the *whole LRW payload* — outputs echo at `[0, rx_bytes)`, inputs
at `[rx_bytes, size)` — matching what the wire returns.

### 6.3 Entry addressing and forced-buffered entries

`entryOffset(i)` is entry *i*'s byte offset in the image, computed by
`LogicalAddressManager::computeImageOffsets()` using the same layout walk as
`describeEntries()` (per-slave running offsets from the FMMU base).  Entries
marked `-1` stay on the per-entry storage path even in image modes — the
gather/scatter loops in `exchangeAllLRWCyclic` skip only entries with
`entryOffset >= 0`.

Marked `-1`:

* **Bit-packed entries** — any entry whose `[offset, offset+size)` overlaps
  a neighbour's.  Two writers doing read-modify-write on a shared byte is a
  real race; detection is a pairwise range check over the mapping.
* **`PDOEntry::image_exclude`** — set for FSoE-managed PDOs: safe frames are
  staged and CRC'd by the FSoE layer and must not be written in place.
* Disabled entries, zero-size entries, entries on inactive slaves.

Typed accessors `outputPtr<T>(entry_idx)` / `inputPtr<T>(entry_idx)` combine
offset lookup + bounds check; `epoch()` bumps on every `configure()` so
cached offsets/pointers can be validated across re-mapping.

**Storage-bound accessors bridge automatically:** CiA402 drives,
Beckhoff terminals, RP20 and Axia80 bind their PDO accessors to
`PDOEntry::storage` (`PDOMapping::entryDataMut` et al.).  Every
buffered-path accessor marks the entry `storage_bound`; such entries
are kept out of the image-offset table (`computeImageOffsets` → −1)
and are bridged by the exchange itself — the gather copies
storage→wire and the scatter copies wire→storage even in image modes.
Because the gather/scatter predicates test the flag directly (not the
offsets table), an accessor taken *after* `configureProcessImage` —
e.g. a recovery re-registration — still bridges.  Cost: one per-entry
`memcpy` per direction for bound entries, versus zero-copy for pure
image-mapped entries (`outputWrite()`/`inputRead()`/`EntryHandle`).

### 6.4 `EntryHandle` — epoch-checked entry references

`entryHandle(i)` returns a small value object `{index, offset, epoch}`
that stays meaningful across reconfiguration: `handle.valid()` is false
for unmapped entries, and resolving a handle whose `epoch` no longer
matches `image.epoch()` returns `nullptr` instead of a dangling pointer.
This is the safe replacement for caching `outputPtr`/`inputPtr` results
across a remap — the pointer itself can move, the handle cannot lie.

**Manager-owned storage (Q1):** `PDOEntry` carries inline
`storage[kMaxPDOSize]` — registration (`add_rxpdo`/`add_txpdo`/broadcast
variants) takes a *size*, not a caller buffer.  Buffered-path entries
gather/scatter through `entryData()`/`entryDataMut()`/`entryDataAs<T>()`;
`entryHandle()` + `resolve()`/`resolveMut()` give the epoch-checked form.
The mapping `epoch()` bumps on `clear()` and `remove_entries_for_slave()`,
so a stale handle fails resolve instead of pointing at a recycled slot.
No allocation happens after registration: entry storage is fixed inline
and image offsets are precomputed.

### 6.5 `waitInput` — cycle-tick for external motion threads

`waitInput(seq, timeout_ns)` blocks until `inputSeq()` advances past
`seq` — a kernel-blocked phase-lock to cycle completion for external
motion sources.  Implemented on a futex word shared with the publish
path: the publisher wakes waiters only when a waiter is registered, so
an idle loop pays nothing.  Returns `false` on timeout or when the image
is reconfigured underneath the waiter (epoch bump is observable).

For an *in-process* external source this replaces polling `inputSeq()`
on an unsynchronized timer — which otherwise adds up to a full period of
setpoint staleness.

### 6.6 Shared-memory image — process-external motion sources

`configure(cfg, shm_name)` exports the image through POSIX shared memory
(`shm_open("/tether_img_<name>")`): a fixed header + output region +
input region + atomic sequence/futex words, laid out so a second process
can `attach()` and use the same `outputWrite`/`inputRead`/`waitInput`
APIs — same semantics as in-process, including the futex wake on
publish.  This is the Klipper-host model: Tether owns the wire, a
separate motion process owns setpoints.

| | |
|---|---|
| Magic / version | `0x54494D47` (`TIMG`) / `2` — attach validates both |
| Owner | `configure` creates + owns; destructor `shm_unlink`s when the last owner detaches |
| Attacher | `attachProcessImage(shm_name)` — maps the same layout; `detach()` only unmaps |
| Sync | header carries `in_seq`/`out_seq`/`send_seq` (futex words) + packed waiter words |
| Handshake | `ready` flag + `checksum` over the fixed geometry fields — a half-written header never attaches with wrong sizes |
| Entry table | `[header][outputs][inputs][ShmEntryDesc table]` — `exportEntryTable()` publishes `slave_index`/`pdo_index`/`direction`/`offset`/`size` per entry; `entry_count` is the release-store publication word |
| Seqlock | `kShmFlagSeqlock` regions: `shmWriteBegin/End` wrap external writes, `shmReadBegin/End` give bounded-retry consistent snapshots — opt-in, single-writer users pay nothing |
| Producers | `send_seq`/`send_waiters` + `producer_claims`/`producer_triggers[]` — `triggerSend(producer_id)` is attributed per slot (`claimProducerSlot`/`producerTriggerCount`); `send_waiters` packs `{epoch:8|count:24}` so a crashed waiter's count is reclaimed race-free |

Layout: `[ShmImageHeader][output region][input region][entry table]` —
attachers `fstat` the segment for total size, so a table appended by a
newer owner is discovered, and an older attacher on a table-less segment
simply sees `entry_count == 0`.

Limitations: the shm mode serves the `Buffered`-style accessor contract
(flat output/input regions); multi-buffered modes are in-process only.
An attacher that outlives the exporter keeps a valid map but a dead
sequence counter — attachers should treat stalled `in_seq` as link-down.
Owner-unlink races with a *new* attacher arriving between unlink checks
are a documented edge.

---

## 7. Master integration

### 7.1 Exchange flow — atomic or split-phase, single or multi-slice

The cyclic LRW exchange is split into two halves so the wire round-trip
can overlap with in-loop work:

* **`cyclicSend()`** — gather + transmit all slices, anchor the collection
  deadline, remember per-slice slot tokens.
* **`cyclicCollect()`** — wait each slice against the *send-anchored*
  deadline, validate WKC, publish the input image once, scatter
  forced-buffered entries.

`exchangeAllLRWCyclic()` = `cyclicSend(); cyclicCollect();` — the atomic
default.  `CyclicLoopConfig::exchange_placement` selects the overlap:

| `ExchangePlacement` | send | collect | use when |
|---|---|---|---|
| `Atomic` | Exchange phase | Exchange phase | default; in-loop motion reading fresh inputs |
| `Split` | Exchange | PostExchange (or `collect_phase`) | wire RTT overlaps intermediate phases |
| `SplitLate` | Exchange | Diagnostics | maximum overlap; inputs one phase staler |

`CyclicLoopConfig::collect_phase` (Q2) overrides the collect task's phase
for `Split` — any phase after Exchange is valid (MotionControl,
Diagnostics); `Atomic` ignores it and out-of-range/pre-exchange values
clamp to PostExchange with a warning.  When `collect_phase` resolves to
`MotionControl`, the collect task is registered **before** the in-loop
motion task so the controller sees this cycle's inputs rather than
one-cycle-stale ones (in-phase execution order is registration order).

With `motion_in_loop = false` (external motion source) `Split` is pure
win: the ~10–30 µs wire round-trip stops consuming the wait budget.

#### Send half

1. Pick the TX payload per slice:
   * `Rotating` (single-slice only) → the payload region of the acquired
     TX frame (`image->rotatingFrameBase()`).
   * `Direct`/`Double`/`TripleBuffered` → `image->acquireSendImage()`
     (multi-slice sends disjoint `[off, off+len)` windows of it).
   * Buffered/fallback → the persistent `cyclic_payload_` staging buffer.
2. Gather RxPDO entry-storage bytes for **forced-buffered entries
   intersecting each slice** only.
3. Send slice *k* on reserved slot *k*: `sendCyclicDatagram` → channel
   `txSendParts` (socket: `sendmsg` iovec; ring: zero-copy TX slot), or
   Rotating → `composeCyclicHeader` + `sendCyclicFrame`.

#### Collect half

4. `waitCyclicSlotMask(mask, tokens, deadline)` (Q3) — **one** wake for
   all in-flight slices against the send-anchored deadline; returns the
   arrived-bitmask so per-slot timeouts are attributed.  Transports
   without a mask wait fall back to sequential `waitCyclicSlotView` per
   slot (`IPDOTransport` default) — same deadline, more loop overhead.
5. **WKC validation** (Q6/Q7): WKC == 0 is always a failure.  The
   expected WKC is **derived** from the mapped slave/direction sets
   intersecting each slice (RxPDO +1, TxPDO +2 per entry —
   `deriveExpectedWkc`), so a degraded first exchange can never poison
   the baseline.  Slices whose set can't be derived keep the `0xFFFF`
   sentinel and learn the first successful response; `strict_wkc`
   enforces the derived/learned value, `setCyclicStrictWkc(false)`
   disables mismatch counting for systems where WKC legitimately varies,
   and `resetCyclicWkc()` re-derives/re-learns after a re-OP cycle.
6. Publish the input image **once** from all slices
   (`publishInputParts` — view references where the channel holds them,
   copy-bank staging otherwise), then scatter forced-buffered TxPDO
   entries.

**Recovery coordination — suspend + epoch guard:** the supervisor wraps
`reinitializeSlave` (which re-registers PDO mappings) in
`Master::suspendCyclicExchange()`/`resumeCyclicExchange()` when
`RecoveryConfig::suspend_cyclic_exchange` is set (default; timeout via
`exchange_suspend_timeout_us`, 20 ms).  Suspend sets a flag the
exchange/collect tasks check at entry and blocks until a quiesce bump
proves no send/collect is in flight (the loops are single-threaded, so
one gated entry is a full proof).  An idle async loop in `OnSend` mode
is kicked out of `waitSend` so the gate is observed promptly rather than
after the full timeout.  On timeout the flag is released and recovery
proceeds anyway — the epoch guard below covers that window.  Suspension
doesn't survive a loop restart (start clears it) and isn't reentrant.

**Mapping-epoch guard (mid-exchange mutation):** the safety net under
the handshake, and the only protection when suspension is disabled or
times out.  Both halves snapshot `mapping.epoch()` at entry.
`cyclicSend` re-checks after the gather — a
`clear()`/`remove_entries_for_slave()` racing the gather makes the cycle
return false without emitting a frame built from torn offsets.
`cyclicCollect` re-checks after the slot wait — a mutation landing while
responses were in flight skips the scatter into now-stale entries
(logged once per occurrence) but still consumes the responses.  The race
degrades to a skipped cycle, never to torn data;
`stop_loop_during_recovery` remains the hard-serialization option for
legacy loops.

#### Multi-slice images

`total_data` is divided into `ceil(total / maxSliceLength())` slices —
`maxSliceLength()` = `maxEtherCATPayloadPerFrame() − 12` (LRW header).
A slice is one LRW datagram on one reserved slot; slices of one frame
travel together when they fit (multi-datagram cyclic frames dispatch to
all their slots — §7.2).

Limits: at most `kNumCyclicSlots` (82) slices ⇒ ~118 KiB of image;
`configureProcessImage` fails loudly at startup when the image exceeds
that instead of failing every cycle.  `Rotating` cannot span frames —
multi-slice falls back to staged send (logged).  Each slice's WKC is
learned independently since different slaves respond per slice.

### 7.2 `dispatchChannelFrame` — frame classification

Every frame surfaced by the channel's `rxPoll` gets a *classify pass* that
walks the datagram chain (honouring the `more` flag and bounds):

* **All datagrams cyclic** → publish pass: each datagram's payload view is
  published to its slot (`rxHold` the frame cookie per published datagram;
  the slot releases the *previous* cookie it held).  Multi-datagram cyclic
  frames — e.g. `[LRW 0x9C][LRD counter 0x9D][APRD DC 0xFF]` — fill all
  their slots from one ring read.
* **Anything else** (async or mixed — only possible when the BPF is absent
  or failed) → the whole frame goes to `handleRxFrame`, the normal parser,
  which deposits cyclic datagrams by copy and routes async ones.  Nothing
  is ever lost to misclassification.

### 7.3 `waitCyclicSlotView` — one unified wait point

The wait is a single loop over *all* wake sources, not a chain of
different mechanisms:

1. **Fast path** — `seq != token` already → seqlock-read the slot (bounded
   8-try re-check; a second publish mid-read is detected and retried).
2. **Waiter registration** — `cyclic_waiters_` is incremented *before* any
   blocking point, and the deposit path's waiter check + slot `seq` store
   are `seq_cst` (Q13): a deposit either observes the registered waiter or
   the waiter's re-check observes the bumped seq — the register-then-sleep
   window is closed by ordering, not by luck.  Deposit paths write the
   eventfd **only while a waiter is registered** — idle operation pays
   zero wakeup syscalls.
3. **RX spin window** (channel + `rx_spin_ns` configured) — busy-poll
   `rxPending()` for up to the spin budget.  On the ring backend this is
   pure memory reads: a NIC DMA write is visible *before* the kernel could
   schedule a `ppoll` wake — the lowest-latency receive path, and what
   makes a fully syscall-free cycle possible on a dedicated core.
   `slot_spin_ns` (Q11) is the *separate* budget for spinning on the
   deposit seq word — channel ring vs slot seq are independent knobs.
4. **Channel drain** — `rxPoll(views, 8, 0)` each iteration; dispatched
   frames deposit inline.  The cyclic thread receives its own response —
   zero hops.
5. **`ppoll(eventfd ∪ wire fd)`** — one sleep covers every wake source:
   the deposit eventfd (poll-thread deposits when the BPF is absent or
   failed), and the wire fd itself (channel socket, or the iface socket
   on the no-channel software path — drained inline, **bounded to 8
   frames per wake** so an async burst cannot burn the cyclic thread's
   RX budget; `POLLIN` stays asserted for the rest).
6. **Portable fallback** — no fds at all (non-Linux, no eventfd): a
   bounded seq-counter spin until the deadline, paced by
   `CyclicLoopConfig::slot_wait_fallback` (Q22) — `Yield` (default)
   `sched_yield`s between re-checks so a dead link can't wedge a loaded
   non-RT system; `Spin` restores the pure busy loop where yield latency
   exceeds the budget (MCU-class targets).

Cancellation (`cancel_requested_`) and the absolute deadline are checked
at the top of every iteration — a dead link or shutdown can never wedge
the cyclic thread.

`waitCyclicSlot` (the old `RxDatagram`-copy API) is a thin wrapper that
copies the view out — legacy callers keep working.

### 7.4 Lifecycle (`startCyclicLoop` / `stopCyclicLoop`)

`startCyclicLoop`, in order:

0. **Mutual exclusion**: stops the async loop, any running cyclic loop, and
   the motion-control loop.  A running **legacy DC realtime loop**
   (`dc().start()` / `startDistributedClocks()`) is stopped too — its
   `RealtimeLoop` drives `exchangePhysical` on its own cadence and must
   never share the wire with the cyclic exchange.  DC sync under the
   executive needs only DC *initialization*: the sync task gates on
   `DCManager::isInitialized()`, so `enable_dc_synchronization` emits sync
   frames from the dedicated DC task without a legacy loop.
   `startAsyncLoop` applies the same exclusion and gate.
0a. **DC auto-init** (`dc_config`, optional): when set, `startCyclicLoop`
    calls `dc().init(*dc_config, discovered_slaves)` unless DC is already
    initialized — the `initializeDistributedClocks()`-before-start
    ordering rule disappears.  Setting `dc_config` implies
    `enable_dc_synchronization`.  Init failure or zero discovered slaves
    logs a warning and the DC task idles (`referenceSlave() < 0`); the
    loop still starts.
0b. **Validation warnings** — combinations that would otherwise silently
    no-op are logged at start: `motion_in_loop` without a registered
    motion callback, `SplitLate` + in-loop motion (collect lands after the
    motion phase → controllers read previous-cycle inputs), and DC sync
    enabled with DC never initialized.
1. **CPU claims** (`cpu_isolation.enabled`, opt-in): the runtime allocator
   claims `cyclic_cpu`/`dc_cpu` (explicit or auto-selected, preferring
   kernel-isolated CPUs and never taking the last CPU).  With root +
   `create_cpuset`, auto selection prefers a cgroup **v2 threaded isolated
   partition** covering every claimed CPU and migrates RT threads through
   its `cgroup.threads` file; ordinary threads stay in a sibling
   housekeeping cgroup.  Legacy cgroup **v1** (`/sys/fs/cgroup/cpuset/
   tether_rt`, `cpu_exclusive=1`) remains available as the fallback/strict
   backend, but v1 is weaker because `cpu_exclusive` does not fully fence
   tasks already in the parent/root cpuset.  Opt-in `isolate_siblings`
   reads hyperthread topology, prefers completely reservable physical cores
   during auto-selection, and includes sibling CPUs in the cpuset/IRQ
   exclusion set while the RT thread remains pinned to the primary logical
   CPU.  `steer_irqs` is enabled by
   default and rewrites `/proc/irq/*/smp_affinity_list` away from claimed
   CPUs when permitted (originals restored on release).  Both cpuset
   creation and IRQ steering are best effort: failures only degrade coverage
   and log warnings — claims are never denied.  Selected CPUs become the
   executive/DC affinities — §8.
2. **Realtime scheduling**: `SchedClass::Deadline` → `sched_setattr`
   `SCHED_DEADLINE`.  With `dl_runtime_ns == 0` and `dl_auto_measure`
   (default) the thread first runs `dl_measure_cycles` (512) on
   SCHED_FIFO, takes the **P99 work duration × (1 + dl_margin_pct/100)**
   as the CBS runtime (clamped below the deadline), then switches —
   stats report `deadline_active` (kernel accepted CBS) +
   `dl_runtime_ns` (the computed/requested budget — nonzero even when
   admission failed, so a rejected budget stays diagnosable).  Any
   failure logs and falls back to `SCHED_FIFO`; FIFO failure logs and
   runs unprivileged — never silent.
3. **Memory hardening** (`memory_lock` opt-outs, all independent):
   `lock_all_process` → `mlockall(MCL_CURRENT|FUTURE)`;
   `prefault_stack` → the cyclic thread pre-touches its stack;
   `lock_image` / `lock_slots` → `mlock` on the image buffers and the
   cyclic slot/TX staging.  All failures are logged, never fatal
   (missing `CAP_IPC_LOCK` just runs demand-paged).
4. **Channel** — created only when the transport exposes a raw fd:
   `iface_.receive && iface_.native_handle && !isUdpEncapsulationEnabled()`.
   `ifindex` via `getsockname()`; `async_fd` carries the mirror BPF to
   socket B.  `rx_spin_ns` forwarded from the config.
5. **Process image** — `configureProcessImage(mode, rx_bytes, tx_bytes,
   shm_name)`: `computeImageOffsets` + sizes from the LAM; failure →
   Buffered.  `Rotating` without a channel degrades to `Direct` (logged).
   `shm_name` non-empty exports the image (§6.6).
6. **Exchange wiring** — `Atomic` → one exchange closure;
   `Split`/`SplitLate` → send in Exchange phase + a collect task in
   PostExchange/Diagnostics (or the user-selected `collect_phase`).
   `strict_wkc` forwarded to the LAM.
   The exchange closure calls `exchangeAllLRWCyclic(200 µs, &process_image_)`.

`stopCyclicLoop`: stops the executive, `process_image_.configure({})`
(releases the held input cookie *before* the channel dies), releases every
slot's held cookie, destroys the channel, then **releases the CPU claims**
— the `atexit` hook covers abnormal exit.

#### Convenience API

* `CyclicLoopConfig::lowLatency(cycle_us)` — preset for the common
  low-jitter configuration: `Split` placement, `Auto` wire mode, runtime
  CPU-isolation opt-in, granular default memory locking.  Every step still
  degrades gracefully without privileges.
* `startCyclicLoopScoped(cfg)` → `Master::CyclicLoopGuard` — move-only RAII
  handle; the destructor stops the loop, so early returns and exceptions
  cannot leave a realtime exchange running.  A disengaged guard means
  startup failed.  `DS402Master::startCyclicLoopScoped` wires the motion
  callback and returns the same guard.
* `DS402Master` motion-controller mutation is safe at any time: with no
  loop running, `addMotionController`/`removeMotionController`/
  `clearMotionControllers` act synchronously (start/stop on the caller).
  While a loop runs they enqueue ordered ops applied by the loop thread at
  the top of the next `updateMotionControllers()` pass — `start()` stays
  synchronous on add, `stop()` runs on the loop thread after the last
  `update()`.  `stopCyclicLoop`/`stopMotionControlLoop`/`~DS402Master`
  drain leftover ops, and `clearCyclicTasks()` defers task destruction the
  same way (`CyclicTaskScheduler` rebuilds its schedule snapshot only on
  the executing thread).

### 7.5 Test seam

`friend struct MasterCyclicTestAccess` exposes `cyclic_channel_` injection
and `dispatchChannelFrame` to tests — the whole publish/release lifecycle
is testable with a scripted `ICyclicChannel`, no raw sockets needed.

### 7.6 Async send-on-change loop (`startAsyncLoop`)

The deadline-driven executive is the wrong shape for producers whose RxPDO
data is clocked *externally* — a motion planner, a fieldbus gateway, a
simulation tick.  `startAsyncLoop` is the explicit alternative: an
event-driven sibling that transmits **on producer trigger**, never on a
free-running period.  The two loops are mutually exclusive — starting one
stops the other; the user picks the model deliberately.

**Producer contract** — deliberately two calls:

```cpp
img.commitOutputs();   // publish the new output image (unchanged semantics)
img.triggerSend();     // "send it now" — bumps send_seq, wakes the loop
```

`commitOutputs()` stays send-neutral in every loop mode — the cyclic loop
transmits on its own deadline regardless.  `triggerSend()` is the *change
edge*: it bumps a dedicated `send_seq` counter and wakes `waitSend()` —
C++20 `std::atomic::wait`/`notify_all` for the in-process word, a **shared
`FUTEX_WAIT`/`WAKE`** pair when the image is shm-backed, so a
process-external producer attached via `attachProcessImage()` drives the
master's wire directly (§6.6).

**TxPDO collection policy** (`AsyncLoopConfig::collect_mode`):

- `OnSend` — every triggered send is immediately followed by a collect:
  one wire exchange per producer edge (TxPDO-synchronous).
- `Periodic` — collects run on their own `collect_period_us` deadline
  (e.g. 1 kHz) independent of sends: inputs stream at a fixed rate while
  outputs fire on change.

Both actions serialize on the single loop thread — the channel stays
lock-free, and a periodic collect can never collide with an in-flight
send.  Sends are strictly send-on-change: a periodic tick never piggybacks
a pending send.

**Coalescing** — triggers that arrive while a send is in flight (or closer
than `min_send_interval_ns`) merge into one trailing send carrying the
latest committed image (`sends_coalesced` stat).  Send-latest is the
correct realtime policy: a superseded image is dead data on the wire.

**Keep-alive** — `max_idle_ns` (OnSend only): when the producer goes
silent for that long, a collect-only exchange ticks so slaves'
SyncManager/DC watchdogs stay fed.  Drives needing strict DC periodicity
belong on `CyclicExecutive` — async + DC is a mismatch by construction.

`AsyncLoopConfig` carries the same datapath knobs as `CyclicLoopConfig`
(`wire_mode`, `image_mode`, `rx_spin_ns`, `shm_image_name`, `strict_wkc`,
`cpu_isolation`, `memory_lock`, scheduling class/priority) — the channel,
image, CPU-claim, and mlock setup is shared verbatim with the cyclic path
(`setupCyclicDatapath`/`teardownCyclicDatapath`).  `stopAsyncLoop`/
`Master::stop` release the async CPU claim identically.

---

## 8. Realtime platform layer

The wire machinery only pays off if the cyclic thread is actually
scheduled deterministically.  Three opt-in platform services cover the
remaining jitter sources — all degrade loudly, never silently.

### 8.1 Scheduling — `CyclicExecutive`

| Config | Effect |
|---|---|
| `sleep_mode = Nanosleep` | `clock_nanosleep(TIMER_ABSTIME)` to the next tick — baseline, and the right choice on shared/contended CPUs (a spinning RT thread can itself be preempted) |
| `sleep_mode = HybridSpin` | sleep until `spin_window_us` before the tick, then busy-poll — wake jitter ≈ 0 at the cost of the spin window's CPU.  **Isolated CPUs only**: under SCHED_DEADLINE the tail is charged to the CBS budget (folded into the auto-measured runtime); on a contended CPU it pays the burn and still gets preempted |
| `sched_class = Auto` (default) | resolved once at thread start: **Fifo** on a hard-isolated cyclic CPU (`isolcpus=`, own isolated cgroup2 partition, or the exclusive v1 cpuset from `create_cpuset`), **Deadline** elsewhere — a shared CPU exposes FIFO to `sched_rt_runtime_us` (~50 ms RT-group dequeues); the resolution is logged |
| `sched_class = Fifo` | `SCHED_FIFO` at `priority`; failure logged, thread runs on.  On a non-isolated CPU with the RT throttle armed the exec warns — see `disable_rt_throttle` |
| `sched_class = Deadline` | `sched_setattr(SCHED_DEADLINE)`: period = cycle, deadline = `dl_deadline_ns` (default period), runtime = `dl_runtime_ns` (+ the HybridSpin tail when configured) — or **auto-measured** (`dl_auto_measure`, default on): N=`dl_measure_cycles` cycles on FIFO, runtime = P99_work × (1 + `dl_margin_pct`/100) + spin tail, clamped below deadline.  Failure → FIFO fallback (logged); `deadline_active` in stats |
| `disable_rt_throttle` | root: `sched_rt_runtime_us = -1` at thread start, removing the ~50 ms RT-group dequeue risk for FIFO — **isolated CPUs only** (a runaway RT task on a shared CPU then starves the core; warned when written non-isolated) |
| `low_timer_slack` | `PR_SET_TIMERSLACK=1ns` — removes the ~50 µs default slack on `nanosleep`/`ppoll` timeouts that dominates 250 µs cycles under non-RT scheduling |
| `stack_prefault_bytes` | per-thread stack pre-touch before the loop starts |

`SCHED_DEADLINE` is the notable option: CBS reserves the cyclic thread's
budget on a **vanilla** kernel — no PREEMPT_RT needed — and bounds the
damage if the RT thread itself overruns (it gets throttled, not the
system).  `sched_class = Auto` (the default) picks it automatically on
non-isolated CPUs and picks FIFO on isolated ones.  `HostDeadlineTimer`
implements the hybrid sleep/spin boundary — note busy-waiting is a
dedicated-CPU tool: under CBS every spin nanosecond is charged against
the thread's own runtime, and on a contended CPU the spinner can be
preempted anyway.  `Stats::max_wake_overshoot_ns`/`avg_wake_overshoot_ns`
measure the sleep path directly (woke − deadline), separating wake
latency from work overrun.

### 8.2 `RtMemory` — granular memory locking

A minor page fault mid-cycle is 1–10 µs of jitter; without locking, pages
can also be evicted under memory pressure and fault *every* cycle.
`src/platform/RtMemory.cpp` provides:

* `lockAllMemory()` — `mlockall(MCL_CURRENT | MCL_FUTURE)`
* `lockMemory(addr, len)` / `unlockMemory` — per-section `mlock`
* `prefaultMemory(addr, len)` — touch pages without pinning them
* `prefaultCurrentStack(bytes)` — stack pre-touch at thread start
* `setCurrentThreadTimerSlack(ns)`

`Master::MemoryLockConfig` gates each section independently — the user
opts *out* per section, not in:

| Flag | Section | Default |
|---|---|---|
| `lock_all_process` | whole-process `mlockall` | off — heaviest hammer, opt in |
| `lock_image` | process-image backing memory | on |
| `lock_slots` | cyclic slot bank + TX staging | on |
| `prefault_stack` | cyclic-thread stack pre-touch | on |

Every operation is **best effort**: failure is logged (`CAP_IPC_LOCK`,
`RLIMIT_MEMLOCK`) and never fatal — an unprivileged process simply runs
demand-paged.

### 8.3 `CpuIsolation` — runtime CPU claiming

`src/platform/CpuIsolation.cpp` implements **opt-in, best-effort CPU
claiming** for systems without boot-time `isolcpus`:

* `Spec{cpu=-1|explicit, role}` — `claim(spec)` returns a RAII `Claim`
  (`valid()` = got a CPU).  `cpu < 0` → auto-select.
* Selection order: kernel-isolated CPUs (`/sys/devices/system/cpu/isolated`)
  first, then online CPUs — skipping CPU 0 when `avoid_cpu0` (IRQ landing
  zone) and **never claiming the last available CPU** — the rest of the
  system always keeps capacity.
* Claims are process-local reservations: `sched_setaffinity` pins the
  thread, and the allocator tracks its own claims to avoid
  double-assigning.  It detects *kernel* isolation; without it a claimed
  CPU still runs other tasks' spillover unless the opt-in hardening
  below is used.  Degraded claims are logged as such.
* **cpuset hardening** (`create_cpuset`, root only): the default `Auto`
  backend first creates a per-process cgroup **v2** topology: a threaded
  housekeeping cgroup for ordinary threads and a threaded isolated
  partition covering all claimed CPUs.  RT threads are moved individually
  through the partition's `cgroup.threads` file; later claims extend the
  partition, partial releases shrink it, and final release tears it down.
  Because cross-domain thread migration is invalid in cgroup v2, the whole
  process is first moved from its original domain cgroup into the
  root-level housekeeping cgroup.  Tether moves it back when possible, but
  systemd may garbage-collect an emptied service/scope cgroup, in which
  case the process is restored to the cgroup root.  This can bypass
  systemd cgroup accounting/limits while active and is an explicit
  deployment trade-off.
* **Legacy cgroup v1 cpuset**: on hybrid systems auto selection falls back
  to `/sys/fs/cgroup/cpuset/tether_rt` with `cpu_exclusive=1`, and v1 can
  also be requested explicitly.  It supports per-thread `tasks` migration
  but is weaker than v2: `cpu_exclusive` constrains sibling cpusets, not
  the parent/root cpuset, so it is not a complete systemwide shield by
  itself.
* **IRQ steering** (`steer_irqs`, default-on automatic best effort):
  rewrites `/proc/irq/*/smp_affinity_list` to exclude claimed CPUs when root
  permissions allow it; the original masks are saved and restored on release.
  Missing privileges or per-IRQ restrictions only produce warnings/degraded
  coverage, never a loop-start failure.  Set it to `false` to opt out.
* `stopCyclicLoop` releases claims (plus cpuset teardown + IRQ restore);
  an `atexit` handler releases everything the process still holds on
  normal exit and handled abnormal-exit paths.  In direct/unbrokered mode a
  `SIGKILL` cannot run that handler, so the now-empty v2 cgroups may keep
  CPUs isolated until the next privileged Tether cpuset setup reaps them
  (they carry unique per-process names and are removed only when empty) or
  an administrator removes them.  IRQ affinity restoration also cannot run
  after a direct-mode SIGKILL; because IRQ masks are global and have no
  per-process ownership, they may need administrator restoration in that
  crash path.  Brokered wrapper mode avoids both crash-cleanup problems
  because the broker parent performs final cleanup after the child dies.

```cpp
cfg.cpu_isolation.enabled       = true;
cfg.cpu_isolation.cyclic_cpu    = 3;      // or -1 → auto
cfg.cpu_isolation.dc_cpu        = -1;     // auto, prefer isolated
cfg.cpu_isolation.prefer_isolated = true;
cfg.cpu_isolation.avoid_cpu0    = true;
cfg.cpu_isolation.create_cpuset = true;   // root/CAP_DAC_OVERRIDE: v2 isolated cpuset, v1 fallback
cfg.cpu_isolation.isolate_siblings = true; // opt-in: reserve the whole SMT core
// Optional strict backend selection:
// cfg.cpu_isolation.cpuset_backend =
//     Tether::Platform::CpuIsolation::CpusetBackend::CgroupV2;  // or CgroupV1
cfg.cpu_isolation.steer_irqs    = true;   // default: best-effort IRQ affinity away
```

#### Direct versus brokered capability mode

The two supported launch forms are:

```bash
# Direct mode: the application itself performs scoped privileged operations.
runec-cpuisolate ./your_tether_program

# Brokered high-security mode: only the small wrapper parent retains DAC.
runec-cpuisolate tether-cpuisolate-wrapper -- ./your_tether_program
```

Direct mode keeps `CAP_DAC_OVERRIDE` permitted because teardown must restore
IRQ affinities, migrate the process back, and remove root-level cgroup
directories.  Tether minimises exposure by clearing the effective, inheritable, and
ambient bits on threads entering CpuIsolation outside scoped cpuset/IRQ
operations.  That is useful hardening, but not
a security boundary — code in the same process can re-enable a permitted
capability.

In brokered mode `tether-cpuisolate-wrapper` pre-creates the per-process
cgroup-v2 housekeeping/isolated pair and remains alive as a small broker.
The real Tether executable runs with `CAP_DAC_OVERRIDE` removed from all
capability sets and `no_new_privs=1`, so later execs cannot reacquire it.
The broker accepts only validated high-level requests: process enter/restore,
RT-thread adoption for threads belonging to the application, partition
release, and IRQ steering/restoration.  IRQ masks overlapping the isolated
cpuset are rejected.  `CAP_NET_RAW`, `CAP_NET_ADMIN`, and `CAP_SYS_NICE` are
passed to the application by default and can be removed with the wrapper's
`--no-net-raw`, `--no-net-admin`, and `--no-sys-nice` options.  The broker
itself keeps those target capabilities permitted because kernel cpuset
migration security checks require a privilege superset, but enables them
only around operations.  Because the broker outlives the application, it
also restores IRQ masks and removes the cgroup pair even when the application
dies with `SIGKILL`.  This mode is cgroup-v2-only; strict cgroup-v1 backend
selection is a direct-privilege path.  It is narrower than root or direct DAC
override, but still not a complete same-user sandbox.

`tools/cpu_isolation_test.cpp` builds the Linux-only
`cpu_isolation_test` executable.  It performs the adversarial scheduler
experiment directly: claim a CPU, pin a worker, start an independent
external process that explicitly requests the same CPU, count the CPUs on
which both tasks actually execute, and measure worker throughput before,
during, and after contention.  The external process runs separate
CPU-load and memory-bandwidth proofs, each at 0%, 50% and 100% generated
load; the memory-bandwidth mode ping-pongs large buffers with non-temporal
stores to pressure CPU-to-DRAM bandwidth while using little CPU.  Independent
of throughput, each load phase additionally switches the worker into the same
cyclic realtime loop primitives as the production execution path
(`Platform::createDeadlineTimer()` absolute-deadline sleeps, optionally
`createHybridDeadlineTimer()` with `--cyclic-spin-us`) and measures wake
latency plus period jitter at 1 kHz, 4 kHz and 10 kHz under the
`RealtimeJitterMonitor` criteria (warning = 50% of period, critical = 200%);
`--cyclic-ms` sizes each window (500 ms default, `--no-cyclic` disables).
With
`--isolate-siblings` the adversary rotates through the primary CPU and
every reserved hyperthread sibling.  It reports backend selection, cgroup
membership, readback state, automatic IRQ steering state, per-phase CPU
placement/throughput metrics, cyclic latency/jitter statistics, and
post-release cleanup.  Exit status 0
means the external noise process executed zero times on the claimed
CPU/reservation group; status 2 means interference or no hard isolation.
Typical use:

```bash
# automatic backend (v2 preferred, v1 fallback), exact CPU, direct mode
runec-cpuisolate ./build/bin/cpu_isolation_test --cpu 7

# same isolation with the real test process stripped of CAP_DAC_OVERRIDE
runec-cpuisolate ./build/bin/tether-cpuisolate-wrapper -- \
    ./build/bin/cpu_isolation_test --cpu 7

# reserve/isolate CPU 7's hyperthread sibling as well (for example 3,7)
runec-cpuisolate ./build/bin/cpu_isolation_test --cpu 7 --isolate-siblings

# compare affinity-only degradation without needing privileges
./build/bin/cpu_isolation_test --cpu 7 --no-cpuset --report-only

# run only the memory-bandwidth proof (CPU-to-DRAM pressure)
./build/bin/cpu_isolation_test --cpu 7 --mode memory --no-cpuset --report-only

# force/validate one backend
runec-cpuisolate ./build/bin/cpu_isolation_test --cpu 7 --backend v2
runec-cpuisolate ./build/bin/cpu_isolation_test --cpu 7 --backend v1 --report-only
```

### 8.4 What this buys at 4 kHz

On a suitable deployment (Pi 4/5-class PCIe NIC, PREEMPT_RT or
SCHED_DEADLINE fallback, claimed/isolated core, IRQs steered away,
performance governor):

```
wake:     HybridSpin / deadline      ~0–2 µs   (vs 5–50 µs nanosleep,
                                               higher under contention —
                                               see max_wake_overshoot_ns)
TX:       1 syscall (ring kick/sendmsg)         irreducible
RX wait:  spin on rxPending          ~0        (vs 2–15 µs sched wake)
notify:   gated eventfd              0         (vs 1 write per publish)
faults:   mlock + prefault           ~0        (vs 1–10 µs per fault)
```

The cycle boundary becomes **syscall-free except the TX kick** on a
claimed core — the difference between occasional 100 µs+ excursions and
holding ~10–30 µs worst-case at 250 µs periods.

---

## 9. Correctness & fallback hierarchy

Every acceleration layer degrades independently:

```
ring backend      ──setup fail──▶  socket backend
channel exists?   ──no CAP_NET_RAW▶ software deposit path (inline copies)
BPF attached?     ──fail─────────▶ unfiltered sockets + parser deposit
Rotating mode     ──no channel───▶ Direct mode
image mode        ──configure fail▶ Buffered (entry-storage) exchange
cyclic fast path  ──no transport──▶ exchangeAllLRW (router path)
```

Invariants that hold on *every* level:

* A cyclic-index datagram always ends up in its slot — via view publish,
  inline deposit, or the parser — regardless of which socket/fd delivered it.
* A missed response is a timeout error counted in stats, never a hang:
  every wait is deadline-bounded.
* `allocIdx()` can never allocate a reserved index; the demux invariant is
  structural.
* Held buffers are refcounted; the channel outlives its cookies by
  construction of `stopCyclicLoop`.

---

## 10. Limitations & hazards

### 10.1 Platform / privilege

* **`CAP_NET_RAW` is required** for any channel (AF_PACKET).  Without it the
  master silently runs the software path — same semantics, more copies.
  `Auto` mode's ring→socket fallback needs the capability too; only the
  socket-fd-less deposit path needs nothing.
* **Linux only.**  Non-Linux builds return `nullptr` from all factories and
  attach helpers; the software deposit path is the portable baseline.
  ESP32 (EMAC descriptor channel) and Windows (Npcap) channels are intended
  follow-ups behind the same interface — the `ICyclicChannel` contract was
  shaped for them (e.g. `rxRelease` returning driver-owned buffers to a DMA
  pool).
* **VLAN-tagged cyclic traffic** takes the fast path — socket A binds
  `ETH_P_ALL` and the extended BPF demuxes `frame[21]` on `0x8100` tags.
  Non-EtherCAT VLAN traffic still routes to the async socket.
* **UDP encapsulation** and transports without `receive`/`native_handle`
  (pure polling transports) never get a channel.
* **Two sockets** means two AF_PACKET fds and two binds; on systems where
  socket count is restricted this can matter.

### 10.2 Mechanism limits

* **TPACKET_V2 walk is resume-cursor based.**  `walkRing` makes one
  wrap-around pass per call, emitting from `rx_cursor_` and recycling
  consumed-and-unheld slots anywhere in the ring.  A quiescent poll is
  O(frames-since-last-poll) emit work plus O(`rx_frames`) of cheap
  flag checks — a handful of microseconds worst case, not a rescan of
  live frames.
* **Frame size ceiling.**  Bank/ring slots are sized for 1600 B frames;
  jumbo frames are not supported.  `txSendParts`/`txCommitFrame` reject
  over-capacity compositions.
* **Bank exhaustion** on the socket backend defers delivery (frames stay
  kernel-queued) and bumps `droppedRx()` — monitor it if you hold views.
* **`stamp_ns` precision.**  Ring backend stamps are kernel-provided
  (`tpacket2_hdr::tp_sec/tp_nsec`); the socket backend reads
  `SCM_TIMESTAMPNS` from `recvmsg` — also a kernel stamp taken at driver
  RX, not a `clock_gettime` in userspace.  Software-deposit copies carry
  a monotonic stamp taken at deposit.  `SIOCSHWTSTAMP`-grade *hardware*
  timestamps are a possible extension (V2 metadata carries them when
  enabled).
* **Slice ceiling.**  At most `kNumCyclicSlots` (82) LRW datagrams per
  cycle ⇒ ~118 KiB of process image; `configureProcessImage` refuses
  larger images at startup.  **Sizing rule (Q16):** at 100 Mbit/s one
  max-size frame ≈ 120 µs on the wire — at 4 kHz (250 µs) an image past
  ~2 frames is physically infeasible regardless of slicing.  Plan the
  image to fit one frame where possible; two slices leave ~10 µs of
  slack for turnaround, and beyond two the wire time alone exceeds the
  cycle.
* **Rotating can't span slices** — a rotating image maps one frame, so
  multi-slice images fall back to a staged send (logged at configure).
* **Deferred TX is counted, not hidden.**  A ring `txCommitFrame` whose
  kick hits `EAGAIN` returns success but bumps `txDeferred()` — the frame
  flushes on the next kick, i.e. *late*.  At 4 kHz a nonzero count is a
  deadline event worth alarming on.
* **RX spin window burns CPU.**  `rx_spin_ns` is a busy-poll inside the
  deadline budget — it trades idle CPU for wake latency.  On a shared
  (non-isolated) core it can starve the very threads you need — and
  under `SCHED_DEADLINE` (what `sched_class=Auto` picks there) every
  spin ns is charged against the loop's own CBS runtime, so it can
  throttle the loop it's meant to help.  Keep spins at 0 unless the
  CPU is isolated; the exec warns when spins meet a Deadline class.

### 10.3 Application contract hazards

* **Rotating mode sends stale bytes** if the writer doesn't fully refresh —
  by design; there is no memset or versioning on that path.  A stalled
  writer produces repeated-but-valid frames only because slaves see a valid
  datagram; the *contents* are whatever was last written.
* **Direct mode can tear** >4-byte or unaligned fields when written from a
  foreign thread during `sendmsg`.  In-loop writers and aligned ≤4 B fields
  are safe by hardware single-copy atomicity.
* **DoubleBuffered without burst markers** can send a mid-burst snapshot —
  individual ≤4 B fields stay coherent, but a cross-field invariant
  (e.g. position+velocity pair) can be split.  Use `beginWrite()`/
  `commitOutputs()` for multi-field updates.
* **Pointer lifetime.**  `inputRead()`/`outputWrite()` pointers are
  invalidated by the next publish/commit/cycle attach and by
  `configure()` — check `epoch()` if you cache them, and never cache
  `Rotating`'s pointer across cycles.
* **Image offsets are byte-granular.**  Bit-level PDO fields inside an
  image-mapped entry can still be updated by the app, but two entries that
  share a byte are forced-buffered precisely because byte-level RMW races
  can't be made safe.
* **Ordering between sockets** is not globally serialized (§5.3).

### 10.4 Realtime platform limits

* **CPU claims are reservations unless hardened.**  `CpuIsolation` pins
  threads via affinity and tracks process-local claims; with
  `create_cpuset` + root it *creates* scheduler isolation
  (cgroup v2 isolated partition by default, legacy v1 fallback, plus
  automatic IRQ steering, torn down on final release).  Without root,
  cpuset creation and IRQ steering degrade with warnings — the allocator
  always detects and prefers kernel-isolated CPUs when they exist.  Every degraded claim
  is logged.  cgroup v2 isolation moves the process into a root-level
  housekeeping cgroup while active; see §8.3 for the systemd-cgroup
  accounting/restoration caveat.
* **`SCHED_DEADLINE` needs kernel support** (`CONFIG_SCHED_DEADLINE`,
  and admission control must accept the runtime/period — a `runtime`
  near `period` on a busy CPU fails `sched_setattr` with `EBUSY`).
  Failure falls back to `SCHED_FIFO` with a logged warning.
* **mlock needs `CAP_IPC_LOCK`/`RLIMIT_MEMLOCK`** — without them every
  lock call logs and the loop runs demand-paged.  Nothing is fatal, by
  design.
* **Split exchange changes input freshness ordering.**  `Split` collects
  after intermediate phases — an in-loop motion callback that reads
  *this* cycle's inputs must use `Atomic` (or accept one-phase-stale
  data).  `SplitLate` collects in Diagnostics — freshest for the *next*
  cycle only.
* **Strict WKC is derived, with a learned fallback.**  Expected values
  come from the mapped slave/direction sets per slice
  (`deriveExpectedWkc`), so the baseline exists before the first
  exchange and a degraded first frame can't poison it.  Only slices
  whose set can't be derived fall back to learning the first good WKC;
  `resetCyclicWkc()` invalidates learned values on a re-OP cycle.
* **shm image is Buffered-contract only** and survives its exporter in a
  degraded state (§6.6): a live map with a dead sequence counter.
  `waitInput` timeouts are the attach-side detection path.
* **`waitInput` is level-triggered on `inputSeq`** — a caller that is
  more than one publish behind returns immediately; it is a cycle-tick,
  not a per-frame queue.

---

## 11. Rationale — decisions and alternatives considered

**Why a channel abstraction instead of #ifdef'd fast paths?**
The platform datapaths are genuinely different (AF_PACKET rings vs. ESP32
EMAC descriptors vs. Windows Npcap buffering), while the executive,
slot semantics, and image modes are shared.  An interface with per-platform
implementations keeps `Master` platform-clean and makes the whole datapath
mockable — every Master-level test injects a scripted channel.

**Why two sockets + BPF instead of one socket with an owner rule?**
With one socket, whoever is blocked in `poll()` when the response lands
gets the frame — and the non-RT poll thread, which waits permanently, often
wins.  The "direct drain" then degenerates to deposit→eventfd→wake, the hop
we set out to remove.  Two readers on one PACKET_MMAP ring are genuinely
racy.  Two sockets + cBPF make crosstalk *impossible* in kernel for ~80
lines of filter code, keep the poll thread's code unchanged, and fail soft.

**Why TPACKET_V2 over V3?**  Per-frame slots map 1:1 onto the cookie
hold/release contract; V3's block packing optimises memory for mixed-size
capture traffic — irrelevant at 1600 B fixed slots — and complicates
per-frame holds.  A V3 RX prototype exists behind
`CyclicChannelConfig::rx_tpacket_v3` (Q17) — measured if slot-scan cost
ever shows up in profiles.

**Why the persistent-write-buffer DoubleBuffered instead of rotating
ping-pong?**  A rotating pair breaks partial writers: the rotated-in buffer
carries two-cycle-old values for untouched fields.  Options were
full-refresh contract (that's just TripleBuffered) or copy-forward after
swap (a hidden memcpy per cycle *and* pointer instability).  The persistent
W + snapshot S design gives partial-write safety, a stable write pointer,
and one bounded memcpy under a seqlock — the strongest contract per cost.

**Why is the BPF filter not a correctness boundary?**
Because a missed demux is unobservable except in latency: the parser keys
on the index byte.  Keeping correctness off the filter means `SO_ATTACH_FILTER`
failure, a kernel without cBPF, or a future mixed-index frame are all
performance events, never protocol bugs.

**Why manager-owned entry storage instead of caller buffers (Q1)?**
`PDOEntry::storage[kMaxPDOSize]` replaces `void* app_buffer`: the caller
never owns a pointer the exchange path dereferences, so registration can't
hand in a stack/temporary buffer, storage is inline (no per-entry
allocation, cache-adjacent), and `EntryHandle` + epoch gives a checked
access form that survives remapping.  Per-entry granularity is preserved:
FSoE-managed PDOs stay staged for CRC computation, bit-packed entries
can't be written in place, and Buffered mode remains the semantic
reference implementation — image modes are opt-in per
`CyclicLoopConfig::image_mode`.

**Why eventfd + ppoll instead of the condvar?**
`ppoll` on real fds gives kernel-scheduled wakeup with nanosecond deadlines
and no userspace lock; the eventfd only exists for the residual case where
the poll thread consumed the frame (BPF absent/failed).  On the ring path
the cyclic thread polls the ring itself — no wakeup object at all.

**Cost accounting honesty:** the bandwidth removed is ~µs-scale per cycle;
the wins are the *structural* costs — per-entry loops, the 1.5 kB
`RxDatagram` materialization, router lookup, condvar wakeup latency, and the
poll-thread detour — which are exactly the jitter sources on a 250 µs
budget.  Zero-copy is the enabler; deterministic ownership is the point.

---

## 12. Testing & verification

Tests live in `tests/ethercat/test_cyclic_channel.cpp`,
`tests/ethercat/test_process_image.cpp`,
`tests/ethercat/test_async_loop.cpp`,
`tests/ethercat/test_rt_privileged.cpp`, and
`tests/platform/test_rt_platform.cpp`, in the
`tether_ethercat_master_tests` / `tether_ethercat_pdo_tests` /
`tether_platform_tests` / `tether_ethercat_rt_privileged_tests` targets.

### What is proven where

| Layer | Method | Coverage |
|---|---|---|
| BPF program correctness | userspace cBPF interpreter over the exact exported instruction bytes (`cyclicChannelBpfProgram`) | accept/reject at boundary indexes 0x9B/0x9C/0xFD/0xFE/0xFF, the 0xFE hole, non-ECAT EtherTypes, short frames, **VLAN-tagged ECAT demux on `frame[21]`** |
| BPF **kernel execution** | same bytes attached via `SO_ATTACH_FILTER` to an `AF_UNIX` datagram socketpair — the real kernel verifier+interpreter, no privileges needed | accept/reject behaviour in-kernel |
| Socket channel | `createCyclicSocketChannelForFd` over `AF_UNIX` sockets | rxPoll delivery/timeout/nonblock, bank exhaustion + `droppedRx`, hold/release lifecycle, invalid cookies, TX failure paths, `txSendParts` staging + oversize + null-payload, `recvmsg`/`SCM_TIMESTAMPNS` stamps |
| Ring channel | `createCyclicRingChannelForMemory` — synthetic `tpacket2_hdr`/`tpacket3` block layout on caller memory, socketpair fd for kick/poll | V2: slot emit + kernel stamps, consume→recycle, hold pins/release frees, double-release clamp, resume cursor, `rxPending` semantics, TX acquire/commit/pad/exhaustion, EAGAIN → `txDeferred`, poll deadline, spin-window late delivery.  V3 prototype (`rx_tpacket_v3`): block walk, per-pkt holds, batched retire, cursor-advance-after-sweep |
| Wait path | `MasterCyclicTestAccess` + scriptable channel/`iface_.receive` | seq fast path, eventfd waiter wake, no-missed-deposit race, bounded 8-frame drain, channel spin phase + deadline + cancel, `stamp_ns` propagation, `waitCyclicSlotMask` single-wake + arrived-bitmask, no-fd `slot_wait_fallback` Yield/Spin, VLAN dispatch |
| Master fast path | `MasterCyclicTestAccess` + scripted channel | software deposit copy path, view publish + cookie release, mixed-frame → parser routing, short-frame ignore, `txSendParts` composition, header layout |
| ProcessImage / LAM | `configure()` + fake `IPDOTransport` | all 5 modes, carry-forward, commit gating, rotating attach/detach, publish view/copy/parts + seq, entry offsets + exclusions, `EntryHandle` epoch invalidation, `waitInput`/`waitSend` wake/timeout/reconfigure, shm export + attach lifecycle + **ready/checksum handshake + entry table + seqlock regions**, multi-slice send/collect, **derived-WKC + sentinel learn + `resetCyclicWkc`**, forced-buffered gather/scatter, producer slots/trigger stats |
| PDO storage (Q1) | `test_pdo_*.cpp` | manager-owned `storage[]`, `entryData*`/`resolve` access, epoch bump on `clear`/`remove_entries_for_slave`, broadcast registration, typed access bounds |
| Rt platform | `test_rt_platform.cpp` | `CpuIsolation` claim/release/auto-select/leave-one-free/explicit + conflict + cpuset/IRQ best-effort paths, `RtMemory` lock/prefault/slack best-effort paths |
| Async send-on-change | `test_async_loop.cpp` + `RtVethTest.AsyncLoopTriggerDrivesWireExchange` | `triggerSend`/`waitSend`/`sendSeq` (in-process atomic wait + shm futex), OnSend send+collect per edge, Periodic independent tick, dedicated DC thread (`enable_dc_synchronization`), `max_send_latency_ns` trigger→TX stat, rate-limit + burst coalescing, idle keep-alive, stop-from-wait, double-start, Master lifecycle + cyclic/async mutual exclusion, **real wire**: trigger → ring TX → veth echo → RX collect |
| **Live kernel demux + rings** | `LivePacketTest` on loopback: two real AF_PACKET sockets with opposite filters, real ring RX/TX, factory `Auto` | **auto-skipped without `CAP_NET_RAW`** — runs in the `privileged-tests` CI job |
| **Privileged end-to-end** | `test_rt_privileged.cpp` under `runec` / `unshare -rn` / `sudo` — see below + the `privileged-tests` CI job | real veth wire, kernel rings, SCHED_FIFO/DEADLINE, CPU claims |
| Factory validation | `CyclicChannelFactory.InvalidIfindexFails` — fails before socket creation | unconditional |

### The privilege seam

The container/CI matrix matters: `AF_UNIX` sockets accept `SO_ATTACH_FILTER`
without privileges, which is what makes the kernel-BPF tests runnable
everywhere.  Three seams keep the rest testable: `createCyclicSocketChannelForFd` /
`createCyclicRingChannelForFd` (caller-provided fds),
`createCyclicRingChannelForMemory` (caller-provided ring buffers — the
ring walk/hold/cursor machinery runs on synthetic `tpacket2_hdr` slots,
no AF_PACKET needed).  The live AF_PACKET tests
(`KernelDemuxOnLoopback`, `RingChannelRxAndTx`, `FactoryAutoOnLoopback`,
`AsyncFilterAttachViaConfig`) gate on a runtime `CAP_NET_RAW` probe and
`GTEST_SKIP()` — they are real integration coverage where privileges
exist, and honest skips where they don't.

A skipped live test is **not** claimed as live AF_PACKET coverage — the
kernel-verifier path (AF_UNIX attach) plus the userspace VM over the exact
instruction bytes plus the memory-seam ring tests is the proof that runs
unconditionally.

### Privileged suite — `runec`

`tether_ethercat_rt_privileged_tests` is the dedicated privileged binary.
Every test probes its required capability at runtime and `GTEST_SKIP()`s
cleanly when it is absent, so the binary is safe to run unprivileged (it
just skips).  Run it under `runec` to grant the ambient capabilities
without becoming root:

```bash
cmake --build build --target tether_ethercat_rt_privileged_tests -j8
runec ./build/bin/tests/tether_ethercat_rt_privileged_tests
```

`runec` is a setuid helper that launches the binary with
`CAP_NET_RAW + CAP_NET_ADMIN + CAP_SYS_NICE` while keeping the caller's
uid — enough for AF_PACKET/TPACKET/cBPF, veth creation, `SCHED_FIFO`,
`SCHED_DEADLINE`, and CPU affinity.  It deliberately does not grant
`CAP_DAC_OVERRIDE`; use `runec-cpuisolate` (or root/equivalent deployment
capabilities) for tests that must create cgroup cpusets or rewrite
`/proc/irq` affinities.  For high-security CPU-isolation runs use
`runec-cpuisolate tether-cpuisolate-wrapper -- <test-or-app>` so the actual
test/application process does not carry `CAP_DAC_OVERRIDE`.  The suite proves on a **real `veth`
pair** (created and torn down by the test):

- `createCyclicChannel` socket/ring/auto backends on a live ifindex.
- `LinuxRingChannel` on a real kernel ring: `walkRing`, `rxPending`,
  `rxHold`/`rxRelease`, `txAcquire`/`txCommitFrame`/`txSendParts`,
  TX-ring exhaustion, deferred-kick `txDeferred`.
- The full TX→wire→RX path: a ring-committed frame crosses the veth to a
  peer socket and is echoed back into a slot.
- Kernel cBPF demultiplexing: cyclic idx `0x9C–0xFF` (minus `0xFE`)
  reaches only the cyclic socket, not the async socket, on a clean
  interface.
- `Master::startCyclicLoop` on a real wire + `waitCyclicSlotView`
  success/timeout, and `CyclicExecutive` exchanging at `SCHED_FIFO`.
- `CpuIsolation` runtime claims/release, `PR_SET_TIMERSLACK`,
  `SCHED_DEADLINE` admission + affinity ordering, `mlock`/`mlockall`/
  stack-prefault best-effort paths.

`mlockall` skips when `RLIMIT_MEMLOCK` is too small to lock the whole
process — an environment limit, reported as a skip rather than a failure.
Under `runec` the cyclic transport file reaches ~95 % line coverage.

---

## 13. API quick reference

```cpp
// --- Minimal: preset + RAII + auto-DC ----------------------------------
auto cfg = Master::CyclicLoopConfig::lowLatency(1000);  // Split, CPU iso
cfg.dc_config = DC::DCConfig::defaults();      // init DC + enable sync task
{
    auto loop = master.startCyclicLoopScoped(cfg);     // stops on scope exit
    if (!loop) { /* startup failed */ }
    ... run ...
}                                                // loop stopped

// --- Configure (full knob set) ------------------------------------------
Master::CyclicLoopConfig cfg;
cfg.cycle_period_us = 250;                       // 4 kHz
cfg.wire_mode  = CyclicWireMode::Auto;           // ring → socket → software
cfg.image_mode = ImageMode::DoubleBuffered;      // or Rotating / Triple / Direct
cfg.motion_in_loop = false;                      // external motion source
cfg.rx_spin_ns   = 30'000;                       // ring busy-poll window
cfg.slot_spin_ns = 10'000;                       // deposit-seq spin (indep.)
cfg.slot_wait_fallback = Master::CyclicLoopConfig::SlotWaitFallback::Yield;
cfg.exchange_placement = Master::ExchangePlacement::Split;
cfg.collect_phase = TaskPhase::PostExchange;     // Split collect override
cfg.strict_wkc = true;                           // verify derived/learned WKC
cfg.sched_class = Master::SchedClass::Deadline;  // or Fifo
cfg.dl_auto_measure = true;                      // runtime = P99_work×margin
cfg.shm_image_name = "printer0";                 // export to motion proc

cfg.cpu_isolation.enabled   = true;              // opt-in CPU claiming
cfg.cpu_isolation.cyclic_cpu = -1;               // auto-select
cfg.cpu_isolation.create_cpuset = true;          // root/CAP_DAC_OVERRIDE: v2 isolated cpuset, v1 fallback
cfg.cpu_isolation.isolate_siblings = true;         // opt-in: whole-SMT-core reservation
cfg.cpu_isolation.steer_irqs    = true;          // default: best-effort IRQ steering
cfg.memory_lock.lock_image  = true;              // per-section opt-out
cfg.memory_lock.lock_all_process = false;        // heaviest, off default
master.startCyclicLoop(cfg);

// --- Writer thread (any thread) ----------------------------------------
auto& img = master.processImage();
if (auto* w = img.outputWrite()) {
    // mode-dependent contract:
    //   Double/Partial: poke changed fields, then commitOutputs()
    //   Triple/Rotating: fully refresh [0, outputBytes()) every cycle
    img.beginWrite();                            // DoubleBuffered, optional
    *img.outputPtr<int32_t>(axis_pos_entry) = target;
    img.commitOutputs();
}

// --- Reader -------------------------------------------------------------
const uint64_t s = img.inputSeq();               // bump = new frame
if (const uint8_t* in = img.inputRead())
    int32_t pos = *img.inputPtr<int32_t>(status_pos_entry);

// --- Cycle-tick wait (external motion thread) ----------------------------
img.waitInput(s, /*timeout_ns*/ 1'000'000);      // futex-blocked tick

// --- Process-external attach (motion process side) ----------------------
ProcessImage remote;
remote.attachProcessImage("printer0");           // same accessors + waitInput

// --- Entry offsets (stable within an epoch) -----------------------------
const int32_t off = img.entryOffset(entry_idx);  // -1 = entry-storage path
const uint32_t ep = img.epoch();                 // changes on reconfigure
auto h = img.entryHandle(entry_idx);             // epoch-checked reference
// ...later, even across a remap:
if (int32_t* p = img.outputPtr<int32_t>(h)) *p = target;  // nullptr if stale

// --- Async send-on-change loop (external-clock producers) --------------
Master::AsyncLoopConfig acfg;
acfg.collect_mode      = AsyncCyclicLoop::CollectMode::OnSend;   // or Periodic
acfg.collect_period_us = 1000;                 // Periodic tick (µs)
acfg.min_send_interval_ns = 0;                 // burst coalescing window
acfg.max_idle_ns       = 20'000'000;           // OnSend keep-alive (0=off)
acfg.wire_mode   = CyclicWireMode::Auto;
acfg.image_mode  = ImageMode::Direct;
acfg.exec.priority    = 80;
acfg.exec.sched_class = Master::SchedClass::Fifo;
acfg.cpu_isolation.enabled = true;             // same opt-in claims
master.startAsyncLoop(acfg);                   // mutually exclusive w/ cyclic

// Producer side (same process, or shm-attached process):
img.commitOutputs();
img.triggerSend();                             // the send edge

auto ast = master.getAsyncLoopStats();         // wakes/sends/coalesced/
                                               // collects/idle_collects
master.stopAsyncLoop();

// --- Recovery coordination (normally via SlaveSupervisor) ---------------
// RecoveryConfig::suspend_cyclic_exchange (default on) wraps the
// recovery handler in this pair; direct use for custom mutation windows:
master.suspendCyclicExchange(/*timeout_us*/ 20'000);   // gates send+collect
// ... mutate the PDO mapping safely here ...
master.resumeCyclicExchange();
```

`PDOManager::configureProcessImage()` is called internally by
`startCyclicLoop`; `PDOEntry::image_exclude` is the per-entry opt-out (set
it for FSoE-managed PDOs).  `Master::cyclicChannel()` exposes the active
channel for diagnostics (`backendName()`, `zeroCopy()`, `droppedRx()`,
`txDeferred()`).

---

## 14. Source map

| File | Contents |
|---|---|
| `include/tether/ethercat/CyclicChannel.hpp` | `ICyclicChannel`, views, modes, config, factories, BPF access, `CyclicSlotView` |
| `src/ethercat/raw/CyclicChannel_linux.cpp` | BPF programs, `LinuxSocketChannel`, `LinuxRingChannel`, `recvmsg` stamps, ring cursors/holds, `txDeferred`, factories, test seams, non-Linux stubs |
| `include/tether/ethercat/ProcessImage.hpp` / `src/ethercat/ProcessImage.cpp` | image modes, buffers, publish/hold/parts, `EntryHandle`, `waitInput` futex, `triggerSend`/`waitSend`/`sendSeq` trigger words, shm export/attach, entry offsets |
| `include/tether/ethercat/AsyncCyclicLoop.hpp` / `src/ethercat/AsyncCyclicLoop.cpp` | event-driven send-on-change loop: `CollectMode` (OnSend/Periodic), rate-limit coalescing, idle keep-alive, RT plumbing |
| `src/ethercat/raw/Master_transport.cpp` | `depositCyclicSlot`, `publishCyclicSlotView`, `dispatchChannelFrame` (VLAN-aware), unified `waitCyclicSlotView` + `waitCyclicSlotMask`, `sendCyclicDatagram`/`sendCyclicFrame`/`composeCyclicHeader` |
| `src/ethercat/raw/Master.cpp` | `startCyclicLoop`/`stopCyclicLoop` + `startAsyncLoop`/`stopAsyncLoop` wiring: CPU claims, mlock sections, sched class, split placement, shm name, mutual exclusion, `MasterPDOTransport` forwards |
| `src/ethercat/raw/LogicalAddressManager.cpp` | `computeImageOffsets`, `cyclicSend`/`cyclicCollect` (multi-slice, mask wait), `deriveExpectedWkc` + sentinel learn/`resetCyclicWkc`, `maxSliceLength` |
| `include/tether/platform/RtMemory.hpp` / `src/platform/RtMemory.cpp` | `lockAllMemory`, `lockMemory`, `prefault*`, timer slack — best-effort RT hardening |
| `include/tether/platform/CpuIsolation.hpp` / `src/platform/CpuIsolation.cpp` | runtime CPU claim allocator, RAII-style claim handles, `atexit` release, cgroup-v2 isolated cpuset default + legacy v1 backend, IRQ affinity steering |
| `include/tether/platform/Platform.hpp` / `src/platform/Platform.cpp` | `setCurrentThreadDeadline` (`SCHED_DEADLINE` via `sched_setattr`) |
| `include/tether/ethercat/CyclicExecutive.hpp` / `src/ethercat/CyclicExecutive.cpp` | `SleepMode`, `SchedClass`, phase tasks, prefault + slack at thread start |
| `include/tether/ethercat/PDOManager.hpp` | `PDOEntry::image_exclude`, `IPDOTransport` cyclic API |
| `include/tether/ethercat/Master.hpp` | `CyclicLoopConfig` (wire/image/sched/mlock/cpu-iso/split/shm/strict-wkc), slot bank, test seam |
| `tests/ethercat/test_cyclic_channel.cpp` | BPF VM + kernel BPF + socket channel + ring-memory + wait-path + Master + live tests |
| `tests/ethercat/test_rt_privileged.cpp` | privileged suite: real veth wire, kernel rings, demux, Master wait, CyclicExecutive, AsyncCyclicLoop-over-wire, sched/CPU/mem (run under `runec`) |
| `tests/ethercat/test_process_image.cpp` | image modes + LAM exchange + handles + waitInput + shm |
| `tests/ethercat/test_async_loop.cpp` | trigger/wait/coalesce, both collect modes, idle keep-alive, shm cross-process trigger, Master async lifecycle |
| `tests/platform/test_rt_platform.cpp` | `CpuIsolation` claims + `RtMemory` best-effort paths |
