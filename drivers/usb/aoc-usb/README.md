# halos-aoc-usb (`aoc_usb`)

## Scope and Linux sources

The Google AoC USB service accepts xHCI host and peripheral notifications,
the optional DCBAA address, the end of setup, isochronous transfer ring
descriptions and offload state. This crate implements the USB commands
used by `aoc/usb/aoc_usb_dev.c` and `aoc/usb/xhci_hooks_impl_whi.c` in
the packed protocol from `aoc-interface-zuma.h`. The AoC audio output
control service remains separate. The optional coherent-memory path
follows `soc/gs/drivers/usb/host/xhci-goog-dma.c` and
`usb_audio_offload_init` in `aoc/usb/xhci_hooks_impl_whi.c`.

## Layout and ownership

* `wire` recognizes audio configurations across alternate settings,
  validates ring geometry and encodes the five commands into caller storage.
* `ctrl` borrows a single 2071-byte scratch buffer for requests and replies.
  A `Session` retains the next counter, 256-bit slot map, lifecycle and
  HCD ownership through temporary `ipc::Packet` bindings. A dedicated
  `Controller::new` stores its own session.
* `model` implements a peer that checks order, lengths and reserved fields,
  exposes the connection state and rings, and simulates back pressure,
  latency, rejection, late messages, corruption and removal.

## Reserved DMA windows

When using shared xHCI pools, prepare an ordered slice of
`iommu::lease::Mapping` entries. Put SRAM and DRAM first and any additional
buffer windows last. `memory::identity` supplies the identity-mapped
read/write attributes used by Linux. For a translated aperture ensure the
same device addresses are valid on both processors. All windows need
exclusive physical backing and coherent or uncached access.

1. Size the caller-owned bitmap with `memory::Pools::words`. Construct
   one `Pools` owner for the reserved memory. Install the entire plan
   with `iommu::lease::Lease` before publishing any descriptors. On an
   interrupted invalidation keep its lease and retry after recovery.
2. Reserve contexts, DCBAA and other host memory with `reserve`.
   `reserve_ring` checks the 32-bit service limit. Orders are measured
   from each bank's first page. The first complete aligned SRAM run wins,
   then DRAM. Additional windows participate only in the domain mapping.
3. Lend host-provided physical buffers to `Reservation::initialize`.
   It exposes a zeroed, synchronized `DmaBuffer` at the shared device
   address. The host supplies disjoint subranges for concurrent users.
4. Stop both DMA masters, recover all xHCI buffers and return every
   reservation with `Pools::release`. Withdraw the mapping lease only
   after `is_clear` and all extra users have quiesced.

## Integrating

1. Map xHCI shared memory for both DMA masters. Keep the AoC USB channel
   awake and serialize all traffic through one session. Bind each
   `usb_control` queue lease with `Session::bind`, then release the
   lease to use `audio_output_control` on the same AoC. Both directions
   of the USB queue need room for a 2071-byte payload plus framing.
2. Call `start` with the DCBAA address, or `None` for direct host access.
   For split initialization, `connect` can precede host setup and `setup`
   signals completion. The command owner drains stale replies and checks
   lengths, counters, IDs and signed service status.
3. For each `wire::compatible` device, use `notify` on add and remove.
   Keep the same bus, device and slot numbers until removal. Open the
   USB audio class stream and arrange for a secondary interrupter and
   event ring that the remote processor can use independently.
4. Enable USB offload with `offload(true)`. Use `lend` with the same
   `usb::host::IsochOffload` controller and device handle for each
   empty endpoint. It reserves the ring with the HCD, checks the slot,
   endpoint context and geometry, then publishes it. Explicit playback
   feedback uses a separate IN endpoint and occupies the capture
   direction. The USB service has no endpoint discriminator beyond
   direction. The DCBAA pointer is 64-bit and every segment of each
   ring must fit the 32-bit aperture. Use identical bus addresses for
   both consumers. `ring` accepts a manually reserved ring for hosts
   that manage these lifetimes externally.
5. Configure the output audio service, including any feedback endpoint,
   before starting streams. Follow `aoc/alsa/aoc_alsa_usb.c` and
   `aoc_alsa_hw.c`. Stop audio production and consumption, confirm
   `offload(false)` on the USB service, then `reclaim` each loan through
   its HCD. Disable the secondary interrupter and close the class
   stream before notifying device removal. Call `stop` on host exit.
6. Check `loan` even after an error. Before publication a failed or
   cancelled send can leave a reserved endpoint for `reclaim`.
   A doorbell error after DMA publication, cancellation while waiting
   for a reply or an invalid reply leaves `State::Pending`. Use `stop`
   to disable a potentially live peer and acknowledge host disconnect.
   A reset of the service with both DMA masters quiescent can be
   confirmed with `after_reset`. Neither operation releases the HCD
   reservation. Retain all mappings until reclamation or complete
   hardware teardown. If only offload was disabled, publish a fresh
   ring for each retired direction before enabling it again.

## Watchdog recovery

`Session` retains the first command's `ipc::Packet::generation` across
channel leases. Reusing a session on a different boot or changing
generation support fails with `Error::Gone` before draining the queue or
reserving an endpoint. Check `Controller::current` before relying on cached
slot and loan state. When the old firmware is stopped and the endpoints
quiescent, confirm `after_reset`, reclaim the HCD loans, then start and
publish fresh device and ring state on the new service. Owners of a
legacy transport or an independently restarted service must report the
reset themselves. A generation identifies one boot on one controller.

## Processor sleep during audio

The application processor can sleep with a live offloaded stream.
After the audio owner confirms playback or capture, call
`Controller::host_sleep` with the active device handles, omitting
feedback-only endpoints. This checks the service boot, acknowledged
offload and matching published loans. A pending or mismatched loan
blocks the transition. The decision covers endpoints handed over
through `lend`. A caller using `ring` tracks equivalent state itself.

For `HostSleep::KeepRunning`, leave USB devices and xHCI awake.
After checking the rest of the USB topology, the Exynos wrapper
can use `park_host` to retain clocks, PHY, bandwidth and mappings.
Arrange remote DMA and wake interrupt routing before sleeping.
On wake, resume the wrapper, check `Controller::current` and service
pending host events. Use the reset flow on a generation mismatch.
After disabling offload and reclaiming all rings, `HostSleep::Suspend`
permits the normal USB sleep path. This follows the suspend and
resume hooks in `aoc/usb/usb_hooks_impl_whi.c`.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | scoped gate, no_std, unsafe forbidden, clippy, wasm32, bare metal and docs |
| USB service ABI | T3 | 3 property tests and 6 Kani harnesses covering ring bounds, packed device fields, direction, offloaded sleep, loan retirement and reply matching |
| Coherent pools | T3 / T2 | 6 tests including allocation-order property, 32-bit fallback, ordered release, real xHCI and system-mode SysMMU-v9 page walks and a Kani proof of order rounding |
| Setup and offload | T2 | 7 service tests including timeout, cancellation, retry and malformed peer handling |
| USB parsing and addressing | T1 | 2 examples covering alternate settings and aperture boundaries |
| Integration | T2 | 2 audit tests including actual xHCI DCBAA and ring synchronization, barriers and surprise removal at every queue operation |
| Ring ownership | T2 | 9 tests covering stream ownership at sleep, boot changes, publication failures, cancellation, reclaim retry, reset, Send and removal across 37 queue operations |
| Audio integration | T2 | 6 tests through AoC, GS mailbox, USB Audio Class, xHCI and remote TRBs with secondary events. The Exynos wrapper retains power during DMA. Three two-boot tests cover active reset, lost mailbox and cancelled reply. |
| Placement | T1 | 1 Send test for command futures and Miri with four property cases |

In these six tests a SysMMU-v9 model translates event table, event ring
and PCM addresses. The other HCD allocations use identity mappings.
The simulated controller and remote producer use a snapshot of checked
page translations. Capture crosses a page boundary. The tests check the
physical backing, halt both consumers before returning reservations and
confirm both ends of every range fault after invalidation. For mailbox
loss and reply cancellation the remote peer reads a valid feedback ring
descriptor after the failure. Both HCD loans remain held across watchdog
restart until explicit recovery and renewed publication.

36 tests total. `aoc_usb_wasm_demo` runs under Wasmtime on
`wasm32-wasip1`. Future sizes in bytes with `NopHal` and the packet model
in a debug build are 568 for start, 464 for connect, 496 for setup, 480
for notify, 488 for ring, 464 for offload and 480 for stop. With a
borrowed packet peer and the test HCD, lend takes 504 bytes and
reclaim 176.
`benches/datapath.rs` builds device and ring command benchmarks. No
timings were recorded.

## Known gaps

Only the v2 notification and direct host setup path is implemented.
The older page-copy protocol and diagnostic GET commands are outside
this driver's scope. Ring segments are contiguous, 256 TRBs each, and
the service identifies one stream per direction. Physical memory
reservation, domain attachment, stream formats and audio sequencing
belong to the caller.
The service model checks commands. Integration tests use the returned
ring addresses to drive UAC1 playback and UAC2 capture, playback and
explicit feedback through a simulated remote producer. They do not
execute AoC firmware, model the audio graph or synthesize clocks.
No physical AoC service or Linux trace comparison was used.
