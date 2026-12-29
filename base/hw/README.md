# halos-hw (`hw`)

The vocabulary every driver in this workspace is written in: the effect
traits a caller implements, the verified primitives over them, the bus
*views* a function driver needs, and the shared error and observation
vocabulary. `no_std`, no dependencies, `#![forbid(unsafe_code)]`.

## Scope: the charter

`hw` is the `core` layer of `docs/cohesion-pass-4.md` D1. A module belongs
here only if it is one of the following **and** at least two driver
families use it:

* **an effect trait:** `mmio`, `portio`, `dma`, `hal`;
* **a verified primitive over those traits:** `bits`, `flags`, `ring`,
  `tags`, `wait`, `bytes`, `crc16`, `crc32`, `exec`, `time`;
* **a function-side bus view:** `pci`, `amba`;
* **the shared error and observation vocabulary:** `error`, `event`,
  `lifecycle`, `regmap`.

Anything bus-owner-side (enumeration, resource assignment, AER, hotplug)
belongs in a subsys (`subsys/pci`), anything about one external
specification in a `spec` crate, anything about one vendor's family in a
family crate. Changes here are additive and small; prefer a new module to
a changed signature.

## API tour for driver authors

### Effects: what a driver may ask of its caller

| Trait | Methods | Who asks for it |
|-------|---------|-----------------|
| `Mmio` | `read32/write32/..`, `read(Reg<T>)`, `write`, `modify`, `window` | anything with registers (`M: Mmio`) |
| `PortIo` | `inb/outb/..`; `PortWindow` makes a port range an `Mmio` | x86 port devices |
| `DmaBuffer` | `bus_addr`, `read_*`/`write_*`, `sync_for_device/cpu` | rings and tables (`D: DmaBuffer`) |
| `Clock` | `now() -> Instant` | anything that measures time |
| `Sleep: Clock` | `sleep(d) -> Self::Delay<'_>` (may return early) | control paths that wait |
| `Barrier` | `fence(Fence)` | data paths that publish or consume memory |
| `Diag` | `log`, `log_enabled`, `events_enabled`, `event` (all defaulted) | control paths that report |
| `Hal` | blanket alias of `Sleep + Barrier + Diag` (no associated types) | methods that wait *and* publish memory |

Ask for the narrowest bound: a data path takes `B: Barrier`, a wait
`H: Sleep + Diag`, an IRQ entry nothing. `Sleep::Delay` is a named type so
generic embedders can require `Send`; `hw` ships two: `core::future::Ready`
(a blocking sleep) and `time::Deadline` (an embedder that polls).

Use `dma::View::new(&mut memory, offset, len)` for a bounded DMA
subrange. `View::aligned` also checks the starting bus address. Both
adapters preserve the parent’s typed access widths and translate cache
maintenance ranges. Validate device-provided offsets before any access.

Use `dma::Remap::new(buffer, bus)` for the same bytes presented at
another bus address. The caller establishes the mapping and retains it
through quiescence. The adapter checks source and target bounds and the
alignment of all supported access widths. `BusAddr::with_tag32` and
`untag32` check the entire range when a device combines an upper-word
tag with a 32-bit address.

### Waiting: `wait::{until, field, bit, backoff}`, `wait::Paced` and `Bound`

Use `wait::delay(hal, duration).await` for a minimum hardware delay such
as a reset pulse. It accepts `H: Sleep + ?Sized` and sleeps the remainder
after an early wake. Zero skips the clock read. Only waits with a condition
need a label and emit `Event::Waited`.

Keep a `wait::Delay` in the controller if an interval must survive
cancellation. Call `arm(now, duration)` at the hardware edge, then
`finish(hal).await` before changing the device again. Overlapping
constraints use the later deadline. Retry `finish` after cancellation
with the same monotonic clock.

```rust
use hw::{Bound, wait, time::{ms, us}};

pub struct Timeouts { pub ready: Bound }                    // was ready + ready_poll
impl Timeouts { pub const LINUX: Self = Self { ready: Bound::new(ms(500), us(100)) }; }

wait::bit(hal, Wait::Ready, &self.regs, CSTS, Csts::RDY, true, t.ready).await?;
let c = wait::until(hal, Wait::Counting, t.counting, || (self.count() != first).then(|| ..)).await?;
```

Each returns `Result<T, Waited<W>>`; `?` turns it into the crate's
`Error::Timeout { waiting_for, timeout }` or `Error::Gone` (an all-ones
register read). `timeout.last` carries the last register value a `field`/
`bit` wait read. Every wait reports `Event::Waited` (label, bound,
elapsed, outcome) to an observing caller, so drivers do not log their own
timeouts.

Drivers requiring sleep between probes can validate timing with
`Bound::is_paced`. This admits immediate probes with a zero limit and
requires a positive interval on a nonzero timeout. A driver choosing
to spin can still construct a bound with a zero interval.

Two more shapes, both reporting `Event::Waited` the same way:

```rust
// A doubling poll interval (pci_dev_wait(), __mmc_poll_for_busy()):
let ready = Bound::new(s(60), ms(1)).backoff(Duration::MAX);       // a `Backoff`
wait::backoff(hal, Wait::Ready, ready, || (cfg.read32(PCI_COMMAND) != !0).then_some(())).await?;

// A look that is itself an awaited operation (MDIO, an SD command, a codec verb):
let mut w = wait::Paced::start(hal, Wait::OpCond, t.op_cond);      // any `Pace`: Bound or Backoff
loop {
    let r = host.cmd(hal, APP_OP_COND, ocr).await?;              // early `?` reports Failed
    if r & OCR_BUSY != 0 { return Ok(w.ready(r)); }               // reports Ready
    w.not_yet(r).await?;                                          // sleeps, or Timeout { last: r }
}
```

`Paced` keeps the driver's loop (and its `&mut self` borrows, so the
future stays `Send`) and only owns the clock, the interval and the
report; its rustdoc shows the hda `sync_power_state`, sdhci ACMD41 and
e1000e `wait_autoneg` loops in this form. A state machine that says how
long it wants before its next step (ipmi) sleeps that instead with
`w.not_yet_in(interval, last)`, under the same deadline. A register in configuration
space is waited on with `wait::field`/`bit` through
`pci::ConfigMmio::new(&cfg)` (an `Mmio` view of a `PciConfig`), so an
all-ones read there is `Gone` too.

### Errors: `errors!` and `Error<V>`

```rust
hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait { Ready => "CSTS.RDY to set", Port(u8) => "port {} to settle" }
    pub enum Invalid { BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}" }
    pub enum Unsupported { Bcd => "BCD counting" }
    pub enum Fault { Fatal { csts: u32 } => "controller fatal status (CSTS {csts:#x})" }
}
```

expands to the four enums (with `Debug`, `Clone`, `Copy`, `Eq`, a `Display`
from the messages and a `Label` from the variant names), `From` impls
into the error, a marker `Vocab`, and `pub type Error = hw::Error<Vocab>;
pub type Result<T, E = Error>`. `hw::Error` has five variants —
`Timeout { waiting_for, timeout }`, `Gone`, `Invalid(_)`, `Unsupported(_)`,
`Device(_)` — and `kind() -> Kind` classifies any driver's error the same
way. Omitted blocks become `hw::error::Never`. A row's attributes go on
its variant and its match arms, so a `#[cfg(feature = "net")]` row is a
per-feature variant. The macro's rustdoc lists the row forms and the
expansion.

`error::BusError` carries this classification across adapter boundaries.
It is implemented by every `Error<V>` and by `Kind`. An adapter whose
protocol has a more specific error vocabulary can provide its own trait.

### Lifecycle: `staged!` and `lifecycle::enter`

```rust
hw::staged! { State { New => Attached, Disabled => Reset, Ready => Running, Failed => Failed } }
lifecycle::enter(hal, &mut self.state, State::Ready);   // Event::Entered { nvme, Disabled -> Ready }
```

`Stage` is the shared vocabulary of every `lib.rs` Lifecycle table
(`Attached`, `Handoff`, `Reset`, `Configured`, `Running`, `Stopped`,
`Failed`).

`lifecycle::Votes` records one consumer's independent on/off requests.
The caller chooses the sequence and providers arbitrate shared supplies.
An interrupted change has unknown status until a callback confirms the
desired state. Reconcile clocks before accessing registers after a
cancelled suspend. Reconcile each outstanding claim before final release.

### Logging and ignored results

* `log!(hal, Warn, "bad crto {:#x}", x)` passes the crate's
  `pub const DEVICE: &str` (one line in each `lib.rs`); messages carry no
  hand-typed prefix.
* `hw::ignore(hal, Wait::X, result)` replaces `let _ = …await` where
  Linux discards a result: a failure becomes `Event::Ignored`.

### Registers: `regs!`, `RegMap`, `bitfield!`

```rust
hw::regs! {
    /// NVMe controller registers.
    pub map NVME {
        NVME_REG_CAP: u64 = 0x00;
        NVME_REG_CC: Cc = 0x14;
        NVME_REG_INTMS: u32 = 0x0c, unordered;
        NVME_REG_DBS: u32 = 0x1000, region;
        PORT_CMD: PortCmd = 0x118, array(32, 0x80);
    }
}
```

emits the same `pub const NVME_REG_CC: Reg<Cc> = Reg::new(0x14);` a driver
writes by hand, plus `pub const NVME: RegMap` naming every row (width,
fields from `bitfield!`, shape, whether a write may publish memory).
`regmap::lookup(map, offset)` resolves an access for tracers and auditors.

### Memory and tags

* `ring::{Ring, PhaseRing, DescRing}`: verified index math and the
  host-produced descriptor ring with its doorbell. `DescRing::restore(head,
  rung, tail)` and `PhaseRing::restore(head, phase)` rebuild a queue from
  the three numbers it reported, so a queue moves between contexts as its
  buffer plus a `Copy` state.
* `ring::WordRing<D, W>`: a host-produced ring of `u32` or `u64` command
  words. `batch(n)` sets space aside, `commit` adds the words, `publish`
  fences and kicks. Positions never wrap; `index` gives the device its view.
* `tags::TagSet<T>`: command slots as a bit set — `reserve` (lowest
  free), `reserve_in(mask)`, `reserve_tag(n)`, `release`, `take_all`, and
  `drain(done)` (release and iterate the finished tags, lowest first).
  Masks range from `u8` through `u128` for larger ID spaces.
* `dma::memory::Memory` accepts an ordinary `DmaBuffer`, an owned
  `Protected` device-only lease or a mixed `Allocation`. The driver checks
  the device address and range. The allocator owns access control and
  coherence of protected memory. CPU staging is available through
  `Mappable` only when the allocation has a mapping.
* `dma::Segment`, `bytes::ByteSource` as before.

### Bus views

* `PciConfig`, `Capabilities`, `MsixCap`/`MsixTable` as before.
* `pci::SavedFunction` captures a type 0 endpoint's existing BARs,
  command, conventional MSI and PCIe Device and Link Control words.
  Use `quiesce` only after DMA stops and host interrupts are masked.
  Use `restore` after D0 and link recovery, with address, interrupt and
  IOMMU mappings reinstated. The snapshot checks the identity and
  capability layout, verifies BAR and MSI writes and restores the
  command word last. Enabled MSI-X needs its own table-aware protocol.
  The caller retains vendor registers, extended capabilities and all
  bus policy. See the S51xx modem and Broadcom fullmac drivers.
* `pci::{ExtCapabilities, find_ext_capability}`: the extended list at
  `0x100`, bounded at 480 headers (`subsys/pci` re-exports it).
* `pci::pcie::{ExpCap, Devctl, Lnkctl, mps_code, readrq_code, mps_bytes}`:
  Device and Link Control for a function driver.
* `pci::PciKey { id, subsystem, revision, class }` with `read_from(cfg)`:
  everything an id table matches on; `pci::vendor::{INTEL, AMD, ..}`
  from `pci_ids.h` (plus the two raw ids HD Audio matches, `LISUAN` and
  `TERADICI`).
* `pci::ConfigMmio<C>`: configuration space as an `Mmio`, for typed
  registers and `wait::field`/`bit` (offsets past `u16` read all ones).
* `amba::AmbaId::identify(regs) -> Result<AmbaId, NotAmba>`: a PrimeCell's
  peripheral id, telling a cell that is gone (an id register read all ones)
  from a page that is not a PrimeCell; `read_from` is its `.ok()`. A crate
  whose `Vocab` implements `amba::AmbaVocab` (one const: its "not this
  cell" `Unsupported` row) gets `From<NotAmba>` for its `Error`, so a probe
  writes `Config::for_amba_checked(AmbaId::identify(&regs)?, ..)`.

### Running futures without an executor

`exec::step(fut)` polls once with a no-op waker; `exec::Task` holds a
pinned future and its output so one loop can advance several bring-ups.
With `Sleep::Delay = time::Deadline` (`hal-baremetal::PollingHal`) a
sleeping driver yields instead of blocking. `testing::assert_send(&fut)`
checks a control future is `Send`: build it over `testing::ZeroMmio` (a
zero-sized `Sync` register block that reads zero), `testing::ZeroConfig`
(the same for configuration space), `HostDma` and `NopHal`, never polled;
`testing::PresetMmio(&[(offset, word)])` when attach checks an id register.
`ArrayMmio` is `Cell`-based, so a future holding `&ArrayMmio` is not
`Send`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `bits`, `flags`, `ring`, `bytes`, `portio`, `pci` (narrow access, MSI-X) | T3 | Kani harnesses (pre-existing) and proptests |
| `tags::TagSet` | T3 | Kani: reserve takes the lowest free (all u32 states), reserve_tag/release, drain yields exactly done ∩ reserved in order (all u8 states); proptest against a list model |
| `pci::ExtCapabilities` | T3 | Kani: the walk reads at most 480 headers from an adversarial device (inductive step plus initial budget); doc test over a built list |
| `wait::Bound`, `wait::Backoff` | T3 | Kani: deadline saturation for all u64; `max_probes` covers the wait loop under any clock that advances ≥ `poll` per sleep; `Backoff::next_interval` never shrinks and doubles only below the cap (all u64); the backoff loop lands its last look on the deadline and never looks more often than `max_probes`; proptests of the same |
| `wait::Delay` | T1, T3 | Repeated cancellation, overlapping delays, early wakes and a proof of minimum intervals across clock saturation |
| `wait::delay` | T1 | Property test across early wakeups and saturating deadlines, zero delay, repeated immediate wakes and a `Send` check |
| `wait::{until, field, bit, backoff}`, `wait::Paced` | T1 | unit tests: immediate, late, timeout with last value, all-ones, events emitted / not built when disabled; Linux's pci and mmc schedules; `Paced` reports Ready, TimedOut (with `last`) and Failed (an early `?`) exactly once, and sleeps caller-chosen intervals (`not_yet_in`) under one deadline; futures `Send` over `ZeroMmio`; proptest of the backoff schedule; doctests of the hda, sdhci and e1000e shapes |
| `pci::ConfigMmio` | T1 | unit test against a byte array (every width, window, out of range); doctest of a config-space wait that reports `Gone` |
| `dma::Remap`, `BusAddr` | T3 | Typed width and sync forwarding, alternate address and tag checks, differential test with wide arithmetic, two Kani proofs |
| `dma::memory` | T3 | Mixed mappings and compile-time staging exclusion. Property test and Kani proof for every device-only window and lease identifier |
| `dma::View` | T3 | Nested offsets, alignment, typed widths, cache maintenance, adjacent-range isolation, property test and Kani proof for all address bounds |
| `crc16` | T3 | Reflected 0x1021 with protocol-selected seed. Check strings, arbitrary chunk splits and a Kani proof against the bitwise 0x8408 recurrence |
| `crc32` | T3 | IEEE polynomial in both bit orders. Standard check strings, arbitrary chunk splits and a Kani proof of bit reversal for every seed and byte |
| `pci::SavedFunction` | T3 | PCIe power cycle, MSI widths, field preservation, removal at every access, rejection of changed functions, property test, Kani bounds on capability coverage and MSI offsets |
| `errors!`, `Error<V>` | T1 | unit tests and doctests: every row form, `Display`, `Kind`, `?` from `Waited`, `cfg` rows (gated off, gated on, a block whose only row is gated off) |
| `regs!`, `regmap::lookup` | T1 | unit tests and proptest (array rows invert `Reg::at`), doctest |
| `lifecycle::Votes` | T3 | Interrupted clock release, invalid IDs, idempotence, a property test against an array model and one Kani proof for every initial mask and request |
| `lifecycle`, `event`, `exec`, `time` | T1 | unit tests and doctests |
| `pci::pcie` | T1 | field positions against `pci_regs.h`, proptests of the size codes |
| `DescRing::restore`, `PhaseRing::restore` | T3 | Kani: for every (head, rung, tail) on rings of 2..4 slots, `restore` accepts exactly the triples with the rung tail between head and tail, rebuilds that state (length, owed doorbell) and restores to itself; a rejected triple leaves the ring empty; doctest |
| `amba::AmbaId`, `testing` | T1 | unit tests: QEMU's PL011/PL031 ids, CoreSight, not-a-PrimeCell, all ones and one id byte register gone mid-read; `ZeroMmio`/`ZeroConfig`/`PresetMmio`/`NopHal` are `Sync` and their futures `Send`; `PresetMmio` reads its table at every width; AMBA `?` through `AmbaVocab` (doctest) |

Counts: 99 unit tests, 40 doctests, 35 Kani harnesses
(`scripts/kani.sh -p hw`).

## Performance

Every method is `#[inline]` and generic; nothing allocates or uses `dyn`.
Events cost nothing unobserved: `Diag::events_enabled` defaults to
`false`, and `hw` builds an `Event` (and reads the clock for its elapsed
time) only behind it, so with `NopHal` or a caller that ignores events the
code is not emitted. No event or log comes from a data path.
`scripts/asm-check.sh` asserts a doorbell write, a completion poll and a
descriptor write each compile to one memory instruction.

## Known gaps

* `errors!` tuple rows take at most four fields, each used by the
  message.
