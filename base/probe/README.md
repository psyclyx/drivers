# pure-probe (`probe`)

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
| `traced` | `Traced<M, S, C = NoClock>` (`Mmio` and `PortIo`), `TracedDma<D, S, C>` (`DmaBuffer`), `TracedHal<H, S>` (fences, sleeps, events, logs; turns events on) |
| `sink` | `Sink` (`record(&self, at, &Record)`; `&S` and `(A, B)` are sinks), `CellRing<N>` (last `N` records, power of two, one context), `LogSink<H: Diag>` |
| `audit` | `fences(trace, map)` → `Unfenced`, `sync(trace, map)` → `Unsynced`; `first_gap` |
| `decode` | `with(map)`: `record`, `trace`, `span(trace, from, to)`, `name(offset)` |
| `metrics` | `Counters<W = 16>`: register/port/DMA/fence/sync counts, time slept, per wait label count/total/max/limit/timeouts |
| `query` | `find`, `find_from`, `rfind`, `count`, `find_write`, `count_writes`, `writes`, `reads`, `tagged`, `in_order` |
| `fault` | `Faulty<M, P: Plan>` (`Mmio` + `PortIo`) with `GoneAfter`, `Stuck`, `DropWrites`, `Flip` (tuples compose); `FaultyHal<H>` (`jump`, `early_sleeps`) |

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

(Until Phase 5 removes `Hal::Mmio`/`Hal::Dma`, a driver still written as
`Controller<H: Hal>` takes `H::Mmio`, so the embedder's `Hal` names the
traced type there; drivers generic over `M: Mmio` take it directly. The
`wait … timed out` line appears once the driver uses the labelled
`hw::wait` functions, Phase 3.)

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
which is `AsRecord` too), and `sim::trace::{find_write, count_writes}` *are*
`probe::query`'s. So:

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

## Findings on existing drivers

`tests/nvme_audit.rs` runs both auditors over the pure-nvme bring-up
(enable, identify, queue count, AEN, I/O queue pair) and a block write and
read-back. `audit::sync` is clean. `audit::fences` reports two register
writes not ordered after the admin CQ zeroing (`CompletionQueue::new` and
`AdminQueues::reset` in `Controller::enable`, Linux `nvme_init_queue()`'s
memset): `CC` (EN=0, from `disable_inner`) and `AQA`. Linux's `writel()`
supplies that barrier; the pure driver issues none, so on a weakly ordered
machine the controller can be enabled before the zeroed phase bits are
visible. The test pins the two findings so it fails when the driver is
fixed (then it becomes `assert_eq!(unfenced, [])`).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `sink::{slot, oldest}` (ring index math) | T3 | Kani: for every count and ring size up to 2^12, held slots are in bounds, pairwise distinct, and the newest is the last written; proptest of `CellRing` order, loss and `snapshot` |
| `fault::place` (sub-register overlay) | T3 | Kani: byte-exact for every access/register offset < 32, width and value; proptest against a byte array |
| `audit::fences`, `audit::sync`, `first_gap` | T2 | proptests against direct models (index-level fence model, byte-level sync model, bitmap union) |
| `query`, `metrics` | T2 | proptests against direct scans and folds |
| `Faulty` plans, `FaultyHal` | T2 | proptests (stuck bits through every width, exact access counts for `GoneAfter`, `Flip` from `after`), unit tests |
| `Traced*`, `decode`, `LogSink` | T1 | unit tests and doctests; end-to-end over nvme (`tests/nvme_audit.rs`) and a deliberately broken driver whose missing fence and syncs the auditors find (`tests/broken_driver.rs`) |

Counts: 21 unit tests, 7 integration tests, 10 doctests, 2 Kani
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
* nvme does not yet declare its map with `hw::regs!`; the end-to-end test
  carries a local one until Phase 3 does.
