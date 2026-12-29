# halos-google-lwis

Google Lightweight Imaging Subsystem register transactions, DMA buffer
access, interrupt routing and hardware event numbering. Event delivery,
fences and scheduling live in [halos-lwis](../../../subsys/lwis).
Sensor bus programs use [halos-camera-ctrl](../camera-ctrl).

## Scope and Linux files covered

- `regs` and `wire` cover `lwis_ioreg.c` and `lwis_commands.h`. There
  are up to 20 independently guarded apertures with native widths from
  8 to 64 bits. Subword accesses select little-endian fields and must
  fit one native word. Batches use whole native words. Fixed-port
  writes and sequential writes have distinct bounds.
- `io` follows `lwis_io_entry.c` and `lwis_transaction.c`. The complete
  program is checked before MMIO or DMA writes. Entries include masked
  updates, assert, short and long polls, waits up to one second, scalar
  reads and writes, batches and writes into mapped command buffers.
  Read metadata includes the sample timestamp and byte range.
- `buffer` covers the contiguous mapping, range and CPU/device handoff
  behavior in `lwis_buffer.c` and `lwis_io_buffer.c`. Both DMA cache
  maintenance and ordering are explicit.
- `irq` follows `lwis_interrupt.c`. Regular, aggregate and leaf sources
  can use W1C, separate clear aliases, read-to-clear, overflow banks,
  active-low masks and sparse event assignments. An external GPIO
  root emits the enabled events associated with one edge. A pure GPIO
  source uses zero register windows. Deliver only claimed pin interrupts
  to its bank. Run register transfers using the scheduled worker.
- `zuma` covers the device-local codes in
  `soc/gs/include/dt-bindings/lwis/platform/zuma/*.h`. Its 59 groups
  describe 232 interrupt banks and 2,586 named events across ISP FE,
  BE core, GDC, GSE, GTNR align and merge, LME, MCSC and ToF. These
  constants describe the published numbering. The embedder selects
  implemented banks, register mappings, critical bits and routing.
- `zuma::capture` combines the CSIS_CORE groups with register layout
  and aggregate semantics from the shared SoC
  `google/zuma/dts/zuma-isp-event-info.dtsi`. Addresses are relative to
  the caller's core subwindow. Independent comparison against the
  definitions checked all 120 descriptors and 749 event codes, including
  the 118 leaves and their summary bits. The [native RAW10 path](#native-raw10-image-capture)
  adds the front-end mode and image channel WDMA registers for
  single frames and [successive capture](#successive-raw10-images).
- `zuma::map` adds register bindings for the remaining front-end and
  image-processor banks in that metadata. Including `zuma::csis` and
  `zuma::capture`, the register maps account for 231 MMIO banks and
  2,585 device events. The ToF event uses a GPIO. `zuma::processing`
  combines these layouts with DMA ownership and one-shot completion
  checks from `isp_fe.h`, `gse.h`, `gtnr_align.h` and `gtnr_merge.h`.
- `platform` implements the reusable policies in `lwis_device.c`,
  `lwis_device_dpm.c`, `lwis_device_slc.c`, `lwis_clock.c`, and the
  Anchorage, Busan and Casablanca platform backends. It calls
  integration-supplied hardware providers.

## Ownership and integration

Supply one `Block` per authorized register window, with its real length,
width and removal policy. Prefer `Guard::Probe` with a side-effect-free,
always readable identity register. That native word is reserved against
writes, and all-ones data elsewhere is accepted only after rechecking
the probe. `RejectAllOnes` requires a device that never legitimately
returns all ones. A write-only sequence without a probe cannot detect
lost writes. Supply a device ID, bank table and one mutable word per
bank. `Controller::new` only validates the supplied descriptions.

Bring up power and clocks externally. `start` masks and drains the owned
sources. Use `Broker::set` with `Controller::source` to apply first and
last votes. Multiple leaves can share one aggregate bit. The owner
enables a parent after its children and disables it before the last
child. A failed mask readback leaves logical votes unchanged. Drain
interrupts and call `recover` to restore them. Recovery clears pending
hardware status. `Gone` is terminal.

Supply one snapshot slot per root and possible child to
`irq_handle().take_irq`. Deliver the returned slice once to the same
owner via `on_irq`. It filters inactive subscriptions and yields leaves
before parent events. Pass each notice and acquisition time to
`Broker::emit`, then deliver all resulting events to the scheduler.
Alternatively use `poll`. Serialize subscription changes with interrupt
handling. Use a single owner for any status bit, including CSIS banks.
The `zuma::csis` helper uses the four W1C pairs in the Samsung CSIS
8.0 link layout. Confirm compatibility before using it.

Use `Need::for_entries` to size caller storage. A worker calls `execute`
or `execute_with`. Only bounded register work is accepted by
`execute_now`. The synchronous budget counts entries plus transferred
native words, excluding device probes. Polling defaults to 10 µs or
1 ms. After a failed program, `progress` identifies completed entries
and committed read results. Earlier hardware writes remain effective.
If a pending future was dropped, `abort` restores the worker after
ordering and probing. It does not cancel an external DMA engine.

Use `Buffer::publish` before starting hardware and `complete` only after
a real hardware completion or external access revocation. A published
region excludes CPU access to the entire mapping. Program completion
alone does not imply DMA completion. Retain the mapping through all
downstream use. Return it with `into_buffers`. Quiesce the hardware,
drain IRQ handlers, close all broker clients and call `stop` before
power release.

`Buffer::from_lease` checks the direction against the requested RAM
grant as well as the active domain's translation. In AP compatibility
mode a read PTE can also allow writes. Use independent second-stage
protection where isolation requires a strictly read-only source.
Retain both mappings until all users are idle, then release the lease
through every attached translation unit and revoke second-stage rights.
`PageFault::from_sysmmu` and `payload` preserve the fault IOVA and
the nonzero-VID validity flag in LWIS event format.

## CSIS core capture and replay

This register block is separate from the MIPI receiver. Use
`zuma::capture::Layout` to select distinct image (7), phase-detection (7),
auxiliary VC (14) or replay (2) channels. Each of the 28 writers has
abort, processing, error and mute banks. Both readers have the first
three. One aggregate root fans out to the selected channels. One shared
EBUF root reports exhaustion. The selected channels must have exclusive
interrupt ownership, including EBUF. `Layout::append` also exposes the
descriptors for ordinary LWIS event use.

### Native RAW10 image capture

The [community Linux V4L2 port](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L74-L111)
documents the image-channel register map,
[writer setup, arm and DMA completion](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L361-L448),
[front-end mode selection](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L582-L616)
and [row alignment](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L674-L694).
The [Google IRQ metadata](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/zuma/dts/zuma-isp-event-info.dtsi#L1473-L1485)
and [event codes](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/lwis/platform/zuma/isp_fe.h#L521-L528)
agree on the processing status, mask, channel spacing and DMA_DONE bit.
Select this path only for compatible hardware with readable configuration,
destination and gate registers. These register bindings use the same
CSIS_CORE origin as the IRQ layout.

1. Use `Raw10::from_packets` on a primary VC0 RAW10 stream, or
   `Raw10::new` with the actual receiver link and full transmitted
   geometry. The link can differ from the logical image writer index.
   [Paired receiver slices](https://github.com/Trijal08/kernel-mainline/commit/895d3b259129f5508a2cd39b1555dac696f42c82)
   may deliver extra rows or columns. Include those margins in the
   link and DMA geometry and allocate the full stride for every row.
   `Packing::Packed` preserves four pixels per five bytes.
   `Packing::Lsb16` puts each sample in the low ten bits of a
   little-endian word.
2. Bind one `Port::image` per writer through `Layout::image_pointer`
   and `Channel::new`. Use `Raw10::surface` or a larger allocation
   with a 32-byte aligned DMA base and pitch. Supply `Layout::banks`
   to the dedicated controller. Reserve `Raw10::ENTRIES` scratch slots
   and twice that many `Config::event_budget` units per writer.
3. Bring up supplies, isolation, clocks and the PHY. Own the entire
   front end. With all producers stopped, call `Capture::start` and
   `prepare_raw10` with the revision-specific mode settling time.
   The published port uses 1–2 ms. After a cancelled wait call
   `cancel_setup` and repeat preparation. Configure and enable the
   linked receivers. Choose PHY tuning, route pairing and clock rates
   from the applicable hardware information.
4. Call `submit_raw10` with one format per enrolled channel in
   registration order. The owner clears stale events, publishes the
   mappings and verifies static fields and both address words on every
   path before committing any destination. Start the producers.
5. Use `finish` or the split handler below. Each image writer enables
   SOF, EOF, shadow and DMA_DONE events internally. DMA_DONE retires
   the image transfer. The owner clears the logical channels and
   verifies that all context, configuration and DMA enables are zero
   before releasing memory. A failed readback keeps all mappings.
   The generic path's FRAME_DONE requirement remains unchanged.
6. Quiesce sources and drain handlers before rearming or releasing
   resources. Use `read` or `exchange` on successful completion.
   Generic setup and submission invalidate RAW10 preparation. On
   failure, use the abort or reset procedure below. The published
   writer disable sequence alone cannot prove a failed DMA stopped.
   Keep registers clocked until [all handlers have drained](https://github.com/Trijal08/kernel-mainline/commit/4369abd227d3a47d5fa46b819eb4f843f52b5176).

The model queues primary rows by receiver link and decodes the register
settings, including 16-bit expansion, stride, address and context gates.
The [tests](tests/raw10.rs) cover two asynchronous links, ambiguous
completion, incomplete payloads, stale gates and partial programming.

A separate host check compared static writes with the linked V4L2 C
routines. It used 2,016 synthetic submissions spanning all image writer
indices, link fields, both memory formats and twelve frame sizes. All
48,384 ordered mode, channel, address, arm and disable writes matched.
The comparison excluded interrupt masks and acknowledgements, which
LWIS manages across the entire capture session.

### Successive RAW10 images

`zuma::capture::Stream` follows the
[Linux DMA_DONE and rearm sequence](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L361-L448)
for a single live logical channel. Bind two independent buffers to the
same image port and pointer with equal pitches and row counts. Keep
both mapped and use the same startup sequence as for one-shot capture,
passing a single format to `submit_raw10`. Start the sensor after
submission. The first destination is active and the second is idle.

On each DMA_DONE, `poll`, `finish` or `on_irq` publishes the next
destination, checks both address halves, then writes the enable and
commit words. It leaves the logical channel, link and static fields
alone. Returning a `Completion::Frame` hands the old destination to the
CPU. The next transfer can already be active. With split delivery,
serialize both roots and retire each observation before collecting
another. Replace the handler after every frame or abort. A stale
generation cannot retire the new image.

- Read with the ticket and call `release` before retiring the next
  frame. Alternatively `exchange` the completed image for a compatible
  idle mapping. Keep downstream mappings alive through their last use.
- Call `drain` before servicing the intended final completion. If a
  ticket is still held when the next frame completes, the writer also
  stops. In both cases the owner verifies all three gates before
  returning the final image. Check `state` for `Ready`, quiesce the
  producer, drain handlers and return outstanding tickets before
  restarting or calling `stop`.
- Resume `finish` after timeout or cancellation. A failed rearm can
  leave two published mappings. Keep both until an acknowledged abort
  or a physical reset, using the recovery procedure below. A timeout
  alone never permits unmapping.

The [stream tests](tests/raw10_stream.rs) compare six nonzero images in
each packing, verify address and commit writes per rearm, exercise
64-bit address carry and exchange a third mapping during capture.
A [WASI example](model/examples/google_lwis_wasm_demo.rs) captures
two consecutive frames and drains the writer.

### Caller-programmed capture and replay

For grouped one-shot DMA, pass the exact table from `Layout::banks` to
a dedicated controller, using dword blocks and an event budget covering
all pointers and the trigger. Bind each `Channel` to a direction-checked
`Buffer`, a padded `Surface` and a platform-provided `Pointer` consisting
of a low dword, optional upper dword and any implicit alignment bits.
Use `Surface::packed` for unchanged CSI-2 RAW row bytes. For a packet
layout with one unchanged payload per row, `Surface::packets` checks
the pitch against its word count and uses the supplied row count. This
also supports phase-pixel and opaque packet data. The host is
responsible for supplying a trusted, matching format and pitch, the
pointer register locations, routing, and single-frame control writes.
Overlapping mappings, aliasing pointer registers and address truncation
are rejected before DMA.

1. Call `Capture::start` with external producers stopped. Run the
   non-triggering setup through `configure`. A dropped setup worker
   requires `cancel_setup` and reconciliation of the completed prefix.
2. Populate replay data with `input`. Reserve `prefix()` scratch entries
   before the trigger writes passed to `submit`. The owner publishes
   all buffers, writes the addresses and issues the trigger. Start any
   external sensor after arming.
3. Poll or call `finish` with the frame deadline. For split delivery,
   serialize both roots on the current `irq_handle` and deliver each
   observation to `on_irq`. Drain this handle before abort or resubmit.
   A successful ticket requires both DMA and frame completion for
   every selected port. Read the completed surface with `read`, or
   `exchange` one channel to retain its buffer independently.
4. A shared full indication, channel fault or ambiguous completion
   keeps the mapping active. Timeout and cancellation permit continued
   polling. Stop producers and use `abort` with an appropriate abort
   sequence, then wait for both abort acknowledgements on each path.
   If unavailable, physically reset or isolate every affected bus
   master before `after_reset`. Stop the idle controller before unmap.

The model uses the published interrupt layout with a synthetic setup
and trigger aperture for these caller-programmed operations. It checks
mapped row strides, replays source bytes, and separates DMA from frame
retirement. [The capture tests](tests/camera.rs) trace I²C-configured
S5KGNK and IMX858 profiles through C-PHY packet decoding, CSIS filtering
and capture. Both RAW10 cases use the native image writer and
[staged three-trio PHY](../exynos-csiphy/README.md#staged-gs-three-trio-receivers).
The direct path activates one receiver. The paired path holds the
primary receiver active with a separate geometry while the companion
delivers the image after its lock interval. Both paths check
the [published receiver filters](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L304-L358)
with a second RAW10 virtual channel, embedded bytes on the primary
channel where present, and a transmitted area larger than the visible
crop. Only the primary image enters WDMA. A separate IMX858 case uses
a caller-programmed RAW12 path. Each path passes the same DMA range
through a front-end Bayer job with statistics, temporal alignment and
merge using an earlier frame, and a two-output scaling job. The bus
trace contains no CPU frame copies between capture and the final read.
The five jobs reassign the same four IOVA slots in a shared domain.
Each handoff drains the producer, revokes the old grants on every port,
and checks both access direction and physical translation before reuse.

[Paired captures](tests/paired.rs) exercise IMX858 through HSI2C,
interleaved C-PHY packets, CSIS filtering, and two concurrent CSIS_CORE
write paths. The tests cover two-image staggered RAW10, full-width phase
rows and the half-width phase grid. They check every generated sample
and stride byte on two consecutive frames spanning a grouped sensor update.
One case starts with two single-exposure frames on the primary VC
while the secondary filter is armed. CSIS frame interrupts drive the
live transition to staggered capture. Both WDMA ports then retire the
first pair without a sensor or receiver restart.
Three SysMMU-v9 and S2MPU pairs share the mapping. Each frame crosses
a page boundary at a 36-bit IOVA. Both destinations are retired and
remapped for replay through the two readers without a CPU write.
Misdirected accesses exercise both fault paths. The simulation refreshes
its DMA translation snapshot after each mapping or permission change
with all data paths quiescent.

The [performance fixture](tests/paired/performance.rs) supplies a
[CMU](../../clock/exynos-cmu/README.md) sensor divider and gate. It
checks the live primary rate before enabling the gate. A second case
requests a 24 MHz minimum on a 400 MHz parent. The resulting 25 MHz
rate blocks a sensor program that requires exactly 24 MHz.

CAM and INTCAM votes pass through
[GS DVFS](../../clock/gs-dvfs/README.md) and
[ACPM](../../platform/gs-acpm/README.md). The manager and
[BTS](../../interconnect/exynos-bts/README.md) share independent
MIF and INT clock votes. The synthetic capture bandwidth stays in
force when the manager releases its initial floors. When switching to
replay, the firmware peer accepts a lower INT rate and rejects the MIF
change. Recovery proceeds through the clock manager, BTS and LWIS. The
test verifies the prior operating points before retrying and releasing
all votes.

## Image processing

`zuma::map::Region` constructs interrupt banks at checked offsets in
an externally selected aperture. `Pdma` accepts separate core and
reset windows. Map the FE Bayer and phase contexts, shared diagnostics,
GSE, GTNR alignment, LME or a `Queue` engine. The latter covers RGBP,
MCFP, YUVP, GDC, MCSC and GTNR merge. The layouts distinguish W1C,
acknowledge aliases and GTNR alignment's active-low mask. Assign one
writer to every mask and one reader to each W1C bank. Use either a
dedicated engine driver or LWIS for those registers.

The trusted worker `zuma::processing::Processor` binds exactly one
stage to a controller for one frame at a time.

1. Build the controller's banks through `Stage::banks`. Select every
   required output. Assign shared FE diagnostics to one owner, forward
   shared failures before any affected buffers return to clients, and
   use a different device ID for each independent owner.
2. Enroll each range and address binding through `Slot::new`. Direct
   bindings use aligned dwords. `Patch` names disjoint little-endian
   address fields in an external packet. A PDMA or loader stage needs
   one directly addressed command buffer. Pointer encoding checks
   alignment and the last byte of each range. The constructor rejects
   overlapping DMA spans, register words and packet patches.
3. `start`, optionally `configure` the stopped paths, then `submit`.
   Reserve `prefix()` scratch entries before a trusted trigger.
   Provide exactly `packet_bytes()` bytes of mutable authenticated
   packet data, including the caller's terminal IRQ command for PDMA.
   The driver patches the address fields and publishes all DMA ranges
   before writing the trigger. The implementation cannot inspect
   undocumented opcodes or infer a format or trigger from the IRQ map.
4. Feed `irq_handle` snapshots to `on_irq`, or await `finish`.
   `status` exposes outstanding bits and sticky evidence per bank.
   Drop old handles before any abort or resubmit. The ticket for a
   completed frame allows `read`. Use `exchange` to move an idle
   mapping to another worker. Replacing a buffer expires the ticket.

| Stage | Normal retirement | Explicit abort |
| --- | --- | --- |
| Bayer | FC and LMP EOF, selected outputs, optional batch end | FC DMA abort complete and abort done |
| Phase detection | LMP EOF and optional batch end | LMP DMA abort complete and abort done |
| GSE | All-frame done and selected finish flags | ISP flush and software reset |
| GTNR alignment | Selected MSA, NM and FRO flags | External reset |
| GTNR merge | Frame end and optional loader end | External reset |

FE and GSE also require any enrolled PDMA's terminal interrupt, or its
flush and software reset when aborting. Faults or ambiguous completion
events retain the job. Cancellation and timeout allow a later wait.
After a terminal fault or removal, keep the mappings until a successful
abort or external quiescence of all bus masters. Use `after_reset`
only after that quiescence.

The model decodes the published registers and enrolled address fields.
Synthetic triggers separate command, transfer and frame completion.
Test inputs supply deterministic statistics and motion fields. Image
forwarding checks transport and ownership. Neither those fixtures nor
the packet layouts describe proprietary ISP algorithms.

## Platform resources

- `platform::power::Power` accepts explicit up and down step lists.
  Assign a unique resource index to each runtime reference, IOMMU
  registration, BTS scenario, clock gate, regulator, GPIO group,
  pin state and PHY. List each device's resources once per direction.
  Reference counts cover common steps across up to 64 devices, each
  with 64 independent clients. Sharing the same steps covers unified
  power sequences. GPIO pulses hold the opposite level for 1 ms
  by default. `Power::with_timeouts` selects a different duration
  independently of each step’s settling interval.
  Use `acquire` before enabling the device and `release` after shutdown.
  Failed startup attempts to unwind even a partially applied step.
  On removal or failed teardown, recover the provider and `resume`.
  Use `abort` to unwind canceled startup. Calls are idempotent and
  interrupted pulse and settle delays restart in full.
- `platform::dpm::Dpm` manages frequency floors and per-block traffic
  votes. Select deferred or legacy startup explicitly. Processor
  targets accept CAM, INTCAM and TNR floors. The manager also accepts
  MIF and INT frequency requests. A traffic request addresses a resolved
  BTS block. Supply kB/s and a peak or use the Linux estimate.
  `Bandwidth::traffic` resolves the estimate in those same units,
  then converts all four components for `interconnect::Traffic`.
  The caller owns physical scenario lifetime and maps block names.
  `PageFault` pairs a fault payload with the LWIS critical event ID.
- `platform::clocks::Clocks` uses a dedicated `clock::Provider` consumer
  for up to 20 adjustable rate requests. A zero rate withdraws its
  vote. `read` uses a caller callback to sample the primary clock.
  Physical rates include provider rounding and shared demand.
  `verify_primary` rejects a pending change, a released request or a
  mismatch for clients that require an exact input frequency. Keep
  clock changes serialized while using that input.
- `platform::slc::Cache` manages up to 16 preallocated firmware handles
  in ascending nominal KiB capacity. It uses the smallest free entry
  that fits the full byte count and rejects stale generations.
  The provider owns physical allocation, resize handling and mapping
  attributes. Forward notifications for the current enable generation
  to `resize` and monitor `granted` for changes. The ACPM integration
  in `tests/cache.rs` uses the GS system cache and mailbox drivers.

Complete each lower-level recovery before calling `recover` on canceled
or failed clock, DPM or cache requests. It replays the previously
committed state of the affected resource. Other entries completed
before a failure remain committed. Release physical resources after
quiescing consumers and withdrawing all dependent requests.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Arithmetic and events | T3 | Nine Kani proofs and nine tests including six properties |
| Platform arithmetic | T3 | Four Kani proofs and three properties cover kHz conversion, peak estimation, BTS units, power pairing and partition selection |
| Platform control | T2 | Seven power tests, five clock and DPM scenarios, five cache scenarios including an ACPM audit and 228-access removal sweep, and one `Send` test |
| I/O and buffers | T2 | Fourteen tests cover all native widths, timing, partial results, cancellation, directions, ownership and errors |
| IRQ | T2 | Eight tests cover cascades, aliases, overflow, one-shot delivery, mask recovery and GPIO |
| Paired capture | T2 | Three capture and replay paths through real CMU and BTS providers with ACPM fault recovery, and one primary clock mismatch case |
| Pipeline | T2 | S5KGNK RAW10 and IMX858 RAW10 and RAW12 cross the capture and processing path through five jobs. A simulated CSIS frame drives a counter sample and fence-linked I²C and SPI sensor programs. Falling GPIO edges trigger a 1031-byte generic SPI read and a 3364-byte VL53L8 range result through USI |
| RAW10 writer | T3 | Two Kani proofs and two properties cover geometry, pitch, pointer binding and both pixel encodings |
| RAW10 rearm | T3 | Two proofs and two properties check frame generations and split-address programming |
| RAW10 stream | T2 | Eight control scenarios and a 230-access removal sweep cover rotation, drain, starvation, faults, cancellation and retry |
| RAW10 control | T2 | Eight scenarios cover launch, partial setup, interrupt-driven dual capture, corrupt status, failed disarm, abort and reset. A separate removal sweep covers 185 accesses |
| CSIS core | T2 | 22 tests include all 30 channels, mixed replay and capture, terminal overflow, cancellation, mask failure and surprise removal across 254 accesses |
| ISP mapping and DMA | T2 | 27 tests cover direct and indirect launch, independent contexts, split PDMA windows, aliasing, stale and ambiguous completions, reset, cancellation, and surprise removal across 1,173 accesses |
| Audit | T2 | Three tests for `Send`, fence and sync audits and surprise removal across 91 register accesses |

The x86-64 debug worker futures measure 480 and 512 B with `NopHal` and
`ZeroMmio`, without and with DMA buffers respectively.
The capture setup, RAW10 setup and frame wait futures measure 600, 976
and 424 B. Stream setup and frame wait measure 1,016 and 424 B.
The processing setup and frame wait futures measure 552 and 272 B.
Twelve further proofs cover capture isolation and retirement, DMA
intervals, pointer representation, packet integrity, processing contexts,
data completion, duplicated events and reset acknowledgements.
`google_lwis_wasm_demo` runs generic DMA, two native RAW10 captures and
packet-addressed GSE operation under WASI.
The Criterion target covers synchronous I/O and packet address patching.
No performance measurements are available.

## Known gaps

This is a trusted in-kernel interface. Enforce user access policy,
per-register semantics, address validation for programmed DMA engines
and IOMMU isolation externally. Generic register entries cannot infer
an ISP pipeline or verify tuning. Native image writes cover linear
RAW10 on the documented logical channels. Compression, hardware cropping,
concurrent streaming on multiple channels, other writer classes, replay and abort commands
need external programming. The host supplies any additional device
programs, secure services, physical IRQ wiring, buffer allocation,
mappings and resource providers. Only numeric Exynos QoS families are
implemented. V3 named-family latency controls require a different backend.
Do not perform a read-modify-write on a
destructive or write-only register. The model uses a synthetic register
map, FIFO and byte-inverting DMA target alongside imaging and ranging
transport integrations. [Ranging tests](tests/ranging.rs) exercise
the 16-bit LWIS address, write marker and 8-bit payload, first with a
synthetic register window, then with the
[VL53L8 reader](../camera-ctrl/README.md#spi-range-readout) and an
externally supplied synthetic ULD frame. The IRQ path signals the
worker without transferring any SPI bytes. Sensor configuration,
acquisition and private formats are outside this integration. Hardware
operation remains unverified.
