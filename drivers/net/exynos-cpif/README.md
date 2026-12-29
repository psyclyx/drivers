# Samsung CPIF shared modem memory

`halos-exynos-cpif` implements the shared-memory part of the Samsung
external modem link. It uses `cpif` for SIT, SIPC5 and interrupt
formats. The runtime crate has no allocator, platform lookup, device
tree parser, image data or radio policy.

## Integration

Supply a coherent or uncached IPC window. Adjacent AP and CP words
can share a cache line. The optional MSI control area is the shared
ROM block. The GNSS mapping is for firmware and diagnostics. Addresses
are DMA addresses as seen by this modem. The host sets up the IOMMU
and grants, owns any firmware authentication and prevents peer access
before reset or release.

`Map` describes formatted and raw queue pairs, optional priority
traffic, configuration pointers, capability words, status fields,
handover storage, reset information and a boot log. Every offset is
IPC-relative except the offsets inside `Words`, which are relative to
its table. Use a zero table base for absolute control words.
Construction checks sizes, alignment, overflow, overlap and dynamic
field widths before accessing memory. Writes to diagnostic ranges
require the host to own the selected range.

1. Call `prepare` with the CP quiescent and initialize the packet
   processor separately. Select boot or dump mode. Initialize the
   status and time fields and supply handover information as needed.
2. For a PCIe image, stage contiguous pieces with `begin_image` and
   `append_image`. The idle raw queue may be reused, starting on the
   next 64 KiB boundary. Live control tables are protected. Use
   `offer`, deliver the resulting message doorbell and call
   `finish_image`. S5300 supports a single stage. S5400 supports a
   single stage or separate first-loader and bootloader images.
   The split path preserves settle timing across cancellation.
   `boot::spi_image` provides a separate one-message SPI path.
3. Restore the link at runtime speed and call `start`. Use `write_boot`
   on the polling boot or dump queue. A retained partial-reset dump
   uses `prepare_partial_dump` followed by `start`.
4. With the source masked, capture `take_irq`. Dispatch `on_irq` once
   for each snapshot. Route INIT_START to the packet processor's
   receive arm, then call `ack_init` and deliver INIT_DONE. The driver
   verifies both capability words at PHONE_START. Accept the uplink
   quota and call `activate`. After radio clients are ready use
   `announce`, deliver INIT_END and wait for `ready` or `wait_online`.
   `wait_ready` can drive a bounded host event worker during setup.
5. Check the status interrupt for network flow control. Apply
   `paused` to separate packet traffic too. On removal call `lost`,
   quiesce DMA externally, call `stop` and recover the buffers or
   start a new generation. Reset the inbox when the mode changes.

`publish` first synchronizes the queue or control words and returns
a stable `Notice`. Ring the transport source indicated by `signal`.
Call `notified` exactly once after confirmed delivery. A sleeping
link may retain the ticket. Resolve uncertain writes before another
attempt. Only one AP mailbox word is in flight. New queue indications
are combined separately, including the packet processor's `notify`
bits. Serialize all calls through one owner.

## Legacy data path

`send` performs an all-or-nothing message publication. `transfer` and
`advance` handle messages spanning several queue turns with bounded
per-call work. Once a partial message is published, keep its token
until completion or explicitly reconcile and discard the group.
Both peer cursors are checked against outstanding ownership on every
observation. On a malformed RX frame the driver preserves the queue
for inspection. `discard_queue` explicitly advances to the sampled
head. Flow-control requests are answered when the lane is serviced.

For direct reception, `peek` and `receive_frame` expose a checked
header and copy only the body. For multiplexing use `pump` with
caller-supplied slots and scratch storage. Reserve at least one slot
per concurrently active message and enough space in each slot for
the complete message. `port` implements `ipc::Datagram` and `channel`
implements `ipc::Packet`. These reads consume previously assembled
messages. A short destination preserves the completion. Both endpoints
expose the controller's boot generation for `ipc::Binding` checks on
reborrow. An in-band transition to IPC retains the same boot but requires
fresh message assembly state. A new boot or partial dump rejects old
tickets and inboxes even when the queues and numeric channels are reused.

## References and verification

[T1 properties](tests/) cover region extents and ring lengths.
[T2 model tests](tests/) cover modem startup and shared memory traffic.
[T3 Kani proofs](src/proofs.rs) cover ring arithmetic and peer ownership.

The Linux comparison is `radio/samsung/s5400`, especially
`modem_ctrl.h`, `modem_ctrl_s5100.c`, `modem_ctrl.c`,
`link_device.c`, `link_device_memory_legacy.c`,
`link_device_memory_flow_control.c`, `boot_device_spi.c`,
`ipc_io_device.c` and `bootdump_io_device.c`.

The DMA model reads the published image descriptor, boot and
capability state, mailbox and actual ring bytes. Its timed ROM and
fault injection cover dropped acknowledgements, corrupted messages,
a sleeping link and loss. The WASI example is
`exynos_cpif_wasm_demo`. Run `scripts/check.sh -p exynos-cpif`.

| Coverage | Cases |
| --- | --- |
| Native | 39, including two properties, packet-processor negotiation and Exynos SPI integration |
| Removal | Every point of a 42-access SPI trace, plus explicit CP link loss with retained RAM |
| Ordering | DMA synchronization audit and cursor fence checks |
| Kani | Four harnesses for circular arithmetic, cursor ownership, region bounds and status fields |
| Debug futures | 256 bytes for boot writes, 480 for ROM completion, 216 for initial setup, 112 for the quiet interval and 600 for SPI on the tested host |
| Criterion | Map validation and empty RX polls |

## Scope

The separate packet processor owns raw IP offload. This crate handles
legacy rings and DRAM control words. SBD rings, MCU mailbox registers,
DIT, direct logging hardware and platform clock tables require other
transports. Modem firmware and user-space radio messages remain opaque.
The host routes interrupts, maps sideband signals, controls power and
link speed, and chooses recovery after a repeated PHONE_START or
fatal indication. Tests exercise modeled devices and synthetic memory
layouts. Physical timing and firmware interoperability need hardware.
