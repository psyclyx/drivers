# halos-gcip-mailbox

Shared register-level transport for the Callisto DSP and Rio TPU
firmware interfaces. The protocol encoders, image parser, metrics and
wrapped log formats live in `spec/gcip`.

## Queues and ownership

* Callisto uses a DMA descriptor and two packed cursor registers. One
  register belongs to each side. KCI and UCI are duplex. Fence unblock
  notifications use a dedicated simplex port or a shared UCI queue.
* Rio programs 36-bit queue addresses, entry counts, independent cursors,
  context enables and doorbells in one CSR aperture. The KCI context also
  exposes the boot stage. VII uses standard 48-byte commands. `External`
  programs queues owned directly by peer processors.
* `Config::layout(N)` sizes one contiguous DMA arena aligned to 64 bytes.
  Each producer boundary starts on a cache line. Keep the arena coherent
  or uncached and pinned. The driver synchronizes CPU and device accesses
  and issues explicit barriers at cursor updates and doorbells.
* The owner serializes KCI against one 4 KiB workspace. Only copy firmware
  information or usage data after successful completion and before the
  next KCI submission. A reverse command can arrive during any operation.
  `control` processes these via a callback before sending any required
  acknowledgments. For asynchronous handling, use `issue`, `wait` and
  `complete_reverse`. An acknowledgment held behind a full queue is
  retried without replaying the callback.
* The owner assigns UCI and VII sequences and correlates results by
  client and sequence. A UCI supplementary object stays in its slot until
  the matching completion, including when replies arrive out of order.
  The caller owns client grants, per-client credits and payload mappings.
* `Telemetry` is a separate manager for logs and trace rings. Initialize
  each region before mapping it in firmware. Payload consumption commits
  the host cursor only after a complete copy.

## Lifecycle and recovery

Power, firmware authentication, IOMMU grants and processor reset belong
to the enclosing driver. Configure contexts with the peer quiescent.
Only the MMIO-only `IrqHandle` may run concurrently with the owner. After
a top half, call `on_irq` and `drain` until empty. `poll` also checks for
coalesced or lost edges. Disable the interrupt handler before shutdown.

A timeout, cancellation or protocol error never authorizes DMA buffer
reuse. `pending` distinguishes an unpublished request from one still
owned by firmware. Resume an issued command with `finish_control`.
Use `stop` after draining. Use `stop_after_reset` to discard stale queue
ownership only after the processor has halted. `quiesced` handles a
platform reset that already disabled the mailbox. Removal remains terminal.

The device model reads queue addresses from CSRs or the shared descriptor,
validates DMA grants, executes control operations, records runtime bytes
and writes responses through the simulated bus. It supports delayed and
reordered results, queue pressure, client and sequence corruption, rejected
operations, reverse requests, stalls, lost interrupts and removal. It does
not execute runtime programs, authenticate images or model a peer's
private offload payload.

## Sources and verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Queue separation and credits | Callisto and Rio doorbells | Arena bounds and peer entries |

Register and firmware behavior follow Linux `gxp-mailbox.c`,
`gxp-mailbox-driver.c`, `gxp-gsx01-mailbox.c`, `callisto/mailbox-regs.h`,
`gxp-{kci,uci,iif}.c`, `edgetpu-mailbox.[ch]`, `edgetpu-kci.c`,
`edgetpu-ikv-mailbox-ops.c` and shared `gcip-{mailbox,kci,telemetry}.c`.

`scripts/check.sh -p gcip-mailbox` covers 27 native tests and six Kani
proofs. Miri passed 26 tests, excluding the removal sweep. Fence and
DMA-sync audits cover all six profiles. The removal sweep covers 85
Callisto KCI, 73 UCI, 29 IIF, 116 Rio KCI, 108 VII and 45 external
context accesses. The control, finish and wait futures measure 408,
256 and 240 bytes in the native debug test. The WASI example
`gcip_mailbox_wasm_demo` exchanges identification and reverse power
requests on both models. Hardware validation remains outstanding.
