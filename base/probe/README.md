# halos-probe (`probe`)

Observation for every driver in this workspace without any driver code:
wrap an effect trait, get records; run pure analysers over them.
`no_std`, no allocation, `#![forbid(unsafe_code)]`, depends on `hw` only.
The design is `docs/cohesion-pass-4.md` D6.

## Scope

`probe` is a `core` crate (D1): the observation half of the vocabulary.
It owns everything that *watches* a driver from outside: adapters over the
`hw` effect traits, the record type, sinks, analysers and fault injection.
It never appears in a driver's dependencies; an embedder, a test or `sim`
opts in by choosing a wrapped type. `sim` depends on it (D2: `sim → hw,
probe`), models and tests may.

| Module | What |
|--------|------|
| `record` | `Record` (one `Copy` enum: `Mmio`/`Port` accesses, `Fence`, `Dma` read/write/sync ranges, `Sleep`, the `hw` events `Waited`/`Entered`/`Ignored`, `Log`), `Stamped { at, record }`, `AsRecord` (what every analyser reads) |
| `traced` | `Traced<M, S, C = NoClock>` (`Mmio` and `PortIo`), `TracedConfig<P, S, C>` (`PciConfig`), `TracedDma<D, S, C>` (`DmaBuffer`), `TracedHal<H, S>` (fences, sleeps, events, logs; turns events on) |
| `sink` | `Sink` (`record(&self, at, &Record)`; `&S` and `(A, B)` are sinks), `CellRing<N>` (last `N` records, power of two, one context), `Tally<N>` (per-register read/write counts without a trace, `RegCount` per `(tag, port, offset)`), `LogSink<H: Diag>` |
| `audit` | `fences(trace, map)` → `Unfenced`, `sync(trace, map)` → `Unsynced` (`.publishing(f)`: a doorbell republishes only the bus range `f` says, for per-buffer reads); `first_gap` |
| `decode` | `with(map)`: `record`, `trace`, `span(trace, from, to)`, `name(offset)` |
| `metrics` | `Counters<W = 16>`: register/port/DMA/fence/sync counts, time slept, per wait label count/total/max/limit/timeouts/gone/failed |
| `query` | `find`, `find_from`, `rfind`, `count`, `find_write`, `count_writes`, `writes`, `find_read`, `count_reads`, `reads`, `only_reads`, `fences`, `tagged`, `in_order` (`sim::trace` re-exports them) |
| `fault` | `Faulty<M, P: Plan>` (`Mmio` + `PortIo`) and `FaultyConfig<C, P>` (`PciConfig`) with `GoneAfter`, `Removal` (gone after `k` accesses counted across every wrapper sharing it, with the reads lost), `Stuck`, `DropWrites`, `Flip` (tuples compose); `FaultyHal<H>` (`jump`, `early_sleeps`) |

## Debug a driver on real hardware

Wrap the device's register block (and, if it does DMA, its buffers and its
`Hal`) where the kernel constructs the driver, keep a ring per device
context, and dump it decoded when something goes wrong:

```rust
use probe::{CellRing, Stamped, Traced, TracedHal, audit, decode};

// In the device's private data, next to the controller.
let ring = CellRing::<512>::new();
let mmio = Traced::new(bar0, "nvme0", &ring).with_clock(&kernel_clock);
let hal = TracedHal::new(&kernel_hal, &ring);      // fences, sleeps, waits, transitions
let mut ctrl = nvme::ctrl::Controller::new(mmio, asq, acq, cfg)?;

if let Err(e) = ctrl.enable(&hal).await {
    let mut buf = [Stamped::EMPTY; 512];
    let trace = ring.snapshot(&mut buf);
    printk!("nvme0: enable failed: {e}\n{}", decode::with(nvme::regs::NVME).trace(trace));
    for f in audit::fences(trace, nvme::regs::NVME) {
        printk!("{f}\n{}", decode::with(nvme::regs::NVME).span(trace, f.dma, f.write));
    }
}
```

which prints lines like

```
   12 rd32 nvme0.NVME_REG_CSTS -> 0x0 {RDY=0 CFS=0 SHST=0 NSSRO=0 PP=0 ST=0}
   13 wr32 nvme0.NVME_REG_CC <- 0x460001 {EN=1 CSS=0 MPS=0 AMS=0 SHN=0 IOSQES=6 IOCQES=4 CRIME=0}
   14 nvme: wait Ready timed out after 500ms (bound 500ms, poll 100µs, last 0x0)
```

For a live trace instead of a post-mortem, record into
`LogSink::new(&kernel_hal, Level::Debug)`, or into both:
`Traced::new(bar0, "nvme0", (&ring, LogSink::new(&kernel_hal, Level::Debug)))`.
Without a wrapper nothing is compiled in; with one, each access costs one
sink call (two `Cell` stores for `CellRing`).

The ring is not `Sync`: give each context that records (a CPU, an
interrupt handler) its own, or implement `Sink` over whatever the kernel
uses for that. `Record` keeps no log text (only level and device) and no
`Ignored` error text: both are gone when the call returns.

## In tests

`sim::Sim` records everything as `probe` records already:
`sim.records()` is a `Vec<Stamped>` with register accesses (tag `"mmio"`),
fences, DMA buffer reads/writes/syncs (tag `"dma"`), sleeps, events and log
lines. `sim.trace()` stays the register-and-fence view (`Vec<sim::Access>`,
which is `AsRecord` too), and `sim::trace`'s scans (`find_write`,
`find_read`, `count_*`, `fences`, `only_reads`, `find`, `in_order`, ..) *are*
`probe::query`'s, so a test never matches `sim::Access` by hand. So:

```rust
let t = sim.records();
assert_eq!(probe::audit::fences(&t, nvme::regs::NVME).count(), 0);
assert_eq!(probe::audit::sync(&t, nvme::regs::NVME).count(), 0);
let c: probe::metrics::Counters = probe::metrics::Counters::of(&t);
```

Fault injection for any driver, model or silicon: construct the driver
over `Faulty::new(mmio, GoneAfter { accesses: 40 })` or run it under
`FaultyHal::new(&sim).jump(n, s(5))` (`early_sleeps(k)` needs `k >= 2`
under `sim`, whose time moves only on sleeps). A model's own `inject(..)`
stays for faults only the device can express.

## The rules the auditors check

* **`audit::fences`**: a register or port write that follows a CPU write
  to DMA memory with no `Fence::DmaWrite` (or `Full`) between is reported
  once per unfenced batch. A row marked `unordered` in the map (interrupt
  masks) is exempt; an offset the map does not name counts as ordered, so
  an empty map (`&[]`) checks every write.
* **`audit::sync`**: (1) every byte of a DMA write that the next write
  fence publishes must be covered by `sync_for_device` calls between the
  write and that fence; (2) every byte of a DMA read must be covered,
  since the last ordered register write, by a `sync_for_cpu` or by the
  CPU's own write (bytes the CPU wrote after the last doorbell are not
  device-written).

Linux gets both orderings implicitly from `writel()` (a `wmb()` before
the store on arm64) and `dma_sync_*`; the pure drivers must issue them,
which is what these check.

## Auditing your driver

Every driver crate has a `tests/audit.rs` (cohesion pass 4, Phase 4) with
the same three parts; `drivers/storage/nvme/tests/audit.rs` is the
reference, `tests/nvme_audit.rs` here the minimal form.

1. **A scenario that returns the records.** Bring the controller up on
   its model under `sim`, do one round of real work (an I/O queue pair and
   a block written and read back, a frame sent and received, a stream
   started), tear it down, and return `sim.records()`. Fill and drain data
   buffers the way the layer above would: `sync_for_device` after the CPU
   writes one, `sync_for_cpu` before it reads one, or the sync audit
   rightly flags the test.
2. **Both auditors, against the crate's map, asserting empty.**

   ```rust
   let t = scenario();
   let unfenced: Vec<_> = probe::audit::fences(&t, nvme::regs::NVME).collect();
   for u in &unfenced {
       eprint!("{u}\n{}", probe::decode::with(nvme::regs::NVME).span(&t, u.dma, u.write));
   }
   assert_eq!(unfenced, [], "nvme: register writes not ordered after DMA writes");
   // the same for probe::audit::sync, spanning write..fence or the read
   ```

   The map is the crate's `hw::regs!` map; a register Linux writes with
   no ordering requirement (an interrupt mask) is marked `unordered` there,
   with the `// linux:` reason, rather than excused in the test.
3. **Surprise removal at every access.** Construct the driver over
   `probe::Faulty::new(sim.mmio(), &removal)` with
   `let removal = probe::Removal::after(k)` for every `k` up to the access
   count of a clean bring-up (`removal.accesses()` of a run with
   `Removal::after(u64::MAX)`; a proptest over `k` when the count is
   large). Wrap every register block of the device (BARs, configuration
   space through `FaultyConfig`, an MSI-X table) with the same `&removal`
   so they leave together. Drive each run with `sim.run_within(HANG, ..)`
   and assert it ends in `Error::Gone` / `Kind::Gone`, or `Ok` with
   `removal.lost_reads() == 0` (every access lost was a write the driver
   never read back); `None` from `run_within` is a hang.

A finding is a driver bug: fix it in the driver (a `Fence::DmaWrite`
before the register write, a missing `sync_for_*`), and the audit test is
its regression test. The `probe::query` scans (also re-exported as
`sim::trace`) and `metrics::Counters` help a test pin the specific
ordering it fixed.

## Findings

`tests/nvme_audit.rs` runs both auditors over the halos-nvme bring-up
(enable, identify, queue count, AEN, I/O queue pair) and a block write and
read-back. When `probe` landed it found two register writes not ordered
after the admin CQ zeroing (`CompletionQueue::new` and
`AdminQueues::reset` in `Controller::enable`, Linux `nvme_init_queue()`'s
memset): `CC` (EN=0, from `disable_inner`) and `AQA`. Linux's `writel()`
supplies that barrier; the pure driver issued none, so on a weakly
ordered machine the controller could be enabled before the zeroed phase
bits were visible. Phase 3 fixed both (nvme now fences before those
writes, and declares `nvme::regs::NVME` with `hw::regs!`); the test
asserts no findings from either auditor.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `sink::{slot, oldest}` (ring index math) | T3 | Kani: for every count and ring size up to 2^12, held slots are in bounds, pairwise distinct, and the newest is the last written; proptest of `CellRing` order, loss and `snapshot` |
| `Tally` (open-addressed register table) | T3 | Kani: from any hash, the probe sequence visits each slot of a table up to 2^12 exactly once (a lookup that finds no free slot has seen the whole table); proptest against a map (counts while keys fit, every access counted once, the rest as `untracked`) |
| `fault::place` (sub-register overlay) | T3 | Kani: byte-exact for every access/register offset < 32, width and value; proptest against a byte array |
| `audit::fences`, `audit::sync`, `first_gap` | T2 | proptests against direct models (index-level fence model, byte-level sync model, bitmap union); doctest of the per-buffer `publishing` rule |
| `query`, `metrics` | T2 | proptests against direct scans and folds |
| `Faulty` plans, `FaultyHal`, `FaultyConfig` | T2 | proptests (stuck bits through every width, exact access counts for `GoneAfter`, `Flip` from `after`), unit tests, doctests (a `Removal` shared by two blocks; a removed function's configuration space) |
| `Traced*`, `decode`, `LogSink` | T1 | unit tests and doctests; end-to-end over nvme (`tests/nvme_audit.rs`) and a deliberately broken driver whose missing fence and syncs the auditors find (`tests/broken_driver.rs`) |

Counts: 23 unit tests, 7 integration tests, 15 doctests, 3 Kani
harnesses (`scripts/kani.sh -p probe`).

## Performance

Unobserved, nothing exists: the adapters are types an embedder opts into,
and `hw` builds no event unless `Diag::events_enabled()` (which only
`TracedHal`, `sim` and the caller's own `Diag` turn on). Observed, each
access is the wrapped call plus one inlined `Sink::record`; `CellRing`'s
is two `Cell` stores and an increment. The analysers are offline:
`audit::sync` is quadratic in the window between a write and its fence
(or a read and the last doorbell), fine for rings of thousands.

## Known gaps

* `decode` takes one map for the whole trace; a capture spanning two
  devices is decoded per device (filter with `query::tagged`).
* `audit::sync`'s read rule cannot tell device-written bytes from stale
  ones in a polling loop: a `sync_for_cpu` anywhere since the last
  doorbell covers every later read of the range.
* No `PciConfig` adapter yet (configuration-space accesses are not traced).
