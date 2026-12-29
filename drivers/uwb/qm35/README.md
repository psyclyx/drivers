# QM35 UWB over high-speed SPI

`halos-qm35` handles Qorvo's HSSPI transport, diagnostics and
authenticated firmware transport. It uses `hw`, `gpio`, `spi`, `regulator` and
[`uci`](../../../spec/uci). The host owns application sessions, RF
configuration, regulatory policy, firmware approval and all buffers.

The Linux reference is `uwb/qorvo/qm35/qm35s`. Runtime behavior follows
`qm35-spi.c` and `hsspi{,_uci,_test,_coredump,_log}.c`. The boot
protocol follows `qmrom_spi.c`, `libqmrom/src/qm357xx_rom_{common,b0,c0}.c`,
`libqmrom/include/qm357xx_fwpkg.h` and `libfwupdater/src/fwupdater.c`.

## Integration

1. Supply the SPI client, GPIO polarities, optional VDD votes and
   timing in `Config`. `Adapter` joins the SPI and GPIO providers.
   `Controller::configure` masks the inputs, prepares pre-muxed GPIOs,
   and asserts reset. `irq_handle().arm_edges` enables logical READY
   rising and optional EXTON falling before reset release.
   `Controller::start` asserts reset, requests each supply and waits
   for the application. The vote callback must be bounded, idempotent
   and leave a rejected request unchanged. Alternatively use `start_with`
   and `stop_with` with one `power::Supply` per physical output, grouping
   all of its VDD terminals. Lend `regulator::Level` providers and the
   same regulator bus across transitions. Upstream shared vote managers
   can expose a port per device. Reconcile any interrupted votes with
   `stop_with` after recovering the host bus.
2. Capture SS_IRQ, SS_READY and EXTON with `irq_handle().take_irq` and
   pass each source to `on_irq` on the serialized worker. Use a
   monotonic SS_READY edge count in `Adapter::epoch` where available.
   A level-only host must provide adequate guard time after deselection.
   Deferred READY hints cannot override this guard. Count latched
   READY edges independently of the live level. `IrqHandle::sample`
   accepts an interrupt-side GPIO handle while the SPI worker borrows
   the regular GPIO controller. Keep the parent route masked and
   synchronize the handler during worker-side changes to delivery.
   Call `mask_output` on SS_IRQ, drain the device, then `arm_output`.
   Repeat while the result is `Level::Pending`. Only `Level::Armed`
   permits parent delivery. The host owns priority drop, deactivation
   and parent wake routing.
3. `send` combines a pre-read with a write when output is pending.
   `prepare` returns the exact layer and length. A short read retains
   the offer. `read` or `discard` consumes it. `poll` receives at most
   one block. Complete a pending read before sending again.
4. `client::Client` takes TX fragment, packed RX and whole response
   storage. Use `call` or `begin`, `step` and `complete`. A timed-out
   response may be resumed via `finish`. Route unsolicited packets to
   the host, with an independent `uci::Assembler` per fragmented
   stream. Only one request may own the link. Drain idle blocks using
   `pump`. Use `call_retry` on a drained link for bounded replay of an
   explicitly rejected command. Timeout alone never triggers a replay.
5. `Block::decode` dispatches packed UCI, firmware logs, crash reports,
   byte patterns and opaque layers. `diagnostic::Dump` validates the
   report length and wrapping checksum. Schedule `expire` at its gap
   deadline and send one queued status with `acknowledge`.
6. `suspend_on` checks SS_IRQ and latched output. `suspend` retains power and permits SS_IRQ wake. `resume` resamples
   output. An interrupted SPI operation requires adapter recovery,
   hardware reset and `Client::after_reset`. `recover` bounds repeated
   resets. Synchronize, mask with `IrqHandle::mask` and discard queued
   IRQs before shutdown. `stop` holds reset and releases each acquired
   supply. Retry failed shutdown before removing resources. The controller
   preserves supply settling deadlines across cancelled transitions.

## Session data

Use one `uci::session::Flow` per active session. Feed state and credit
notifications into it during setup and between sends. Check the
session data limit and packet capability independently. `Client::sender`
takes a `Data::send` message, the negotiated packet size and a bounded
retry allowance. It consumes one grant for every UCI fragment, joins
split credits and transfer notifications, matches token and sequence
and preserves incoming traffic for other consumers. A status of 0
reports repetition success and 1 reports successful transmission.
The model makes the next grant visible only after its notification
was read. This follows the
[AOSP UCI manager](https://android.googlesource.com/platform/external/uwb/+/ac502199f0ae0960baed4e43363bdfcee7e49c9b/src/rust/uwb_core/src/uci/uci_manager.rs).

A `Wait::Transfer` timeout permits a further `Sender::finish`. Other
errors or an interrupted write require recovery. Keep the sender
until completion. After reset discard all flows, pending fragments
and session handles. Use a fresh sequence number for each send,
drain late notifications before reusing numbers and clear any
private scratch storage. Raw `begin` accepts a single DATA packet
only when the caller manages its own credit and device limits.

## Firmware

`identify` requires an exclusive bus, `spi::Select` and reset. It holds
chip select during reset, probes C-series or legacy B0 ROM, reads chip
identity, then reboots the application. Active sessions expire.

`program` is a separate persistent write operation. Use it only with
an explicitly authorized, authenticated artifact and uninterrupted
power. `image::Image::parse` validates structure and sizes.
`Image::manifest` exposes the CFWP metadata, selecting the application
package for a two-stage image. `program_for` verifies the authorized
device identity at ROM entry before submitting any image material. The host
must verify the package origin and rollback policy. Device ROM and the
updater perform their own certificate and firmware checks. No images,
keys, debug unlock or raw ROM command API are provided.

| Stage | Framing |
| --- | --- |
| B0 | One-byte command, 1,008-byte chunks |
| C0 and C2 | Four-byte command, 2,040-byte chunks, indirect writes on C0 |
| Second stage | 144-byte package header, 80-byte descriptors, 2,548-byte envelope, up to 3,072 bytes of data per chunk |
| Completion | Bounded status recovery at reduced SPI rate, final status counters and application check |

Supported containers are stitched components, a single-image CFWP
bootstrap and two-package FWMP with an opaque second-stage payload.
The CFWP length must equal all bytes after the header. Direct image
lengths are multiples of 16, updater chunks multiples of four. These
constraints are tested on synthetic structures. Other revisions and
production packages remain unverified. After cancellation, recover
the SPI host and call `abort_rom` before reset or shutdown. A failed
update may require recovery by the platform.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | no_std, bare metal, wasm32, clippy and docs |
| T1 | STC, diagnostics and component bounds, four properties |
| T2 | Shared PMIC regulators, power, wake, cancellation, missing edges and IRQs, fragmented UCI, interleaving, status correlation, credits, NACKs, boot phases and rejected updates |
| T2 | Exynos USI and pinctrl model stack with firmware transfer, fence audits and 1,174 MMIO removal boundaries including identification |
| T2 | USI DMA, executable PL330 programs, three GPIO banks, two-stage transfer, repeated chunk and reduced-rate status recovery |
| T3 | Kani proofs for STC announcements and echo, component bounds, updater checksum and status, report integrity, supply connections and credit-limited retries |

57 native tests and eight Kani harnesses. The WASI demo runs a complete
session with configuration, start, fragmented data, stop and release. The Criterion
target compiles. No benchmark numbers recorded.

| 64-bit debug future with target model | Bytes |
| --- | ---: |
| start / reset / stop | 304 / 184 / 312 |
| start_with / stop_with | 376 / 384 |
| send / poll | 904 / 960 |
| begin / finish / call | 1,040 / 1,192 / 1,328 |
| call_retry / pump | 1,256 / 1,016 |
| sender step / finish | 1,104 / 1,272 |
| identify / program / program_for | 2,216 / 2,304 / 2,312 |

The byte-level model observes SPI and GPIO sequencing. It uses fixture
lengths and synthetic data for the boot protocols. It does not simulate
authentication, persistence, over-the-air ranging or RF timing. No
physical hardware validation.
