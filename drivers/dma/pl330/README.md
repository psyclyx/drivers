# halos-pl330 (`pl330`)

## Scope

Arm PL330 PrimeCell DMA controller with optional Exynos 36-bit address
extension words. The controller implements the `halos-dma` channel
interface. It supports memory copies, fixed-address peripheral scatter
lists, and cyclic streams in either direction. Multiple physical threads
can run concurrently.

| Source | Area |
|---|---|
| Linux `drivers/dma/pl330.c` | Identity, synthesis, channel state, CCR, debug instructions, finite programs, burst handling, events and faults |
| Samsung `drivers/dma/pl330.c` | Per-channel read and write extension words, common instruction extension, TX instruction variant, infinite cyclic program |
| Linux `include/linux/dmaengine.h` | Request shapes and completion semantics |

## Layout

* `regs` has maps for the 4 KiB PrimeCell and separate single-word
  address extensions. `wire` decodes synthesis and generates
  instructions. It checks every branch displacement and all request
  geometry in a size-only pass before writing the program.
* `ctrl` owns channel leases, the debug port, command memory and
  startup or teardown. `irq` splits event capture and deferred owner
  notifications. `Port` is a short exclusive borrow of the controller.
  It can be dropped between calls while DMA continues.
* The model fetches instructions from the simulated DMA bus. It
  executes DMAMOV, loads and stores, peripheral handshakes, loops,
  events, barriers and termination. A FIFO request consumes one credit.
  The simulated endpoint verifies direction, burst geometry and the
  actual 36-bit FIFO address. The engine models ordering with
  synchronous byte copies and timed execution slices.

## Integration

1. Enable power and APB clocks, deassert reset, configure the IOMMU
   and map the PrimeCell register page. If the high address extension
   is present, supply the instruction word and a separate read/write
   pair for each owned thread. One controller owner must serialize all
   debug operations. The instruction word is global.
2. Allocate physically contiguous device-visible storage, aligned to
   32 bytes, with one fixed-size slot per channel index. Slots must be
   multiples of 32 bytes. Include unused lower indices when using a
   sparse channel mask. All slots share one 4 GiB window.
3. Set caller-owned channel, event and request masks. `start`
   intersects these with the synthesized limits and security masks.
   The default refuses a live channel or manager. Only enable
   `takeover` with authority to halt the manager and all selected
   threads. Resume after clock loss verifies the same controller
   identity and restores the instruction extension.
4. Bind a chosen `Binding` or use `allocate`. Pass the resulting
   controller-local token to `channel` for a DMA client, or call
   `submit` directly. Keep every payload pinned. Synchronize for device
   access before submission and for CPU access after receiving data.
   The driver synchronizes its own instruction memory.
5. For a peripheral, issue the DMA program before enabling requests.
   Choose `Quirks::SAMSUNG` for integrations using conditional DMAST
   and post-write DMAFLUSHP. The standard path uses DMASTP and an
   initial flush. Separate quirks suppress flushing or force burst
   requests. The FIFO width and maximum burst must fit the hardware.
6. Route the active power epoch's `irq_handle` to the hard IRQ side.
   Forward `take_irq` snapshots exactly once to `on_irq`. Rebuild the
   handle after restart or power loss. For one active transfer, create
   `channel_irq(token)` after submit and before enabling peripheral
   requests. It acknowledges only that channel's event. Late snapshots
   from that program return `Invalid::Stale` after reuse of the lease.
   Unroute the handle before stopping its transfer. Both capture paths
   flush the interrupt clear before returning for parent EOI. Alternatively
   poll a specific event through `poll_event` or `wait`. The
   `dma::Finite` implementation uses `poll_event` to service one
   lease at a time during concurrent peripheral transfers. A finite completion still needs
   `stop_channel` to confirm quiescence before reuse. For cyclic
   operation use `position` and `dma::Cyclic::completed` after the
   period event. Multiple events can coalesce. Service the ring before
   a full revolution and allow for device prefetch.
7. Disable peripheral requests and stop the channel before release.
   Drain queued snapshots before reusing an event. With the owning
   thread stopped, the driver clears each event and checks raw `ES`
   before reuse and after power restoration. A stale masked event fails
   the transition before `DMAGO` can run. A failed or cancelled
   start or stop leaves the reservation available for cleanup. A
   manager fault requires controller shutdown and recovery. Without
   manager takeover, reset externally after isolating DMA. Only call
   `removed` after isolation and IRQ drain. Recover instruction storage
   through `into_buffer` or `into_parts`.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Whole crate | T0 | no_std, unsafe forbidden, clippy, bare metal, wasm32 and docs |
| Geometry and control | T3 | 6 Kani harnesses for synthesis masks, authorization, debug instructions, the beat of any copy, the exact size of copies up to 256 beats and each pair of loops in longer ones |
| Instruction encoding | T1 | 2 property tests and 2 exact byte or cursor checks |
| Execution | T2 | 8 scenarios with parallel channels, high addresses, cyclic wrap, legacy barriers, scatter tails, capacity errors and stale interrupts |
| Recovery | T2 | 10 scenarios including handoff, manager and channel faults, blocked debug and kill, clock loss, unrelated IRQs and lost writes |
| Boundaries | T2 | 3 tests covering DMA publication and sync, cancellation, 155-point removal |
| Future placement | T1 | 1 Send test |

26 integration tests pass natively. `pl330_wasm_demo` executes cyclic playback across
a ring wrap under Wasmtime. Debug future sizes in bytes with `NopHal`,
`PresetMmio` and `HostDma` are 576 for start and resume, 704 for submit,
288 for wait, 648 for stop_channel and 568 for stop. The criterion
benchmark builds. No timings have been recorded.

## Known gaps

One active program per channel, without a software queue or preemption.
A single transfer may use one upper read nibble and one upper write
nibble. Split requests crossing a 4 GiB boundary in the caller. The
cyclic program supports up to 256 periods and rejects loop displacements
above 255 bytes. Memory fill, interleaved DMA, externally supplied
microcode and byte swapping are outside the interface. The simulator
does not model bus contention or the silicon FIFO pipeline. No physical
hardware or captured Linux traces have been used.
