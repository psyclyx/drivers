# halos-st21nfc

## Scope and sources

I²C, IRQ, reset, PIDLE, active and reader modes follow
[Google st21nfc.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/nfc/st21nfc.c)
and [Holi st21nfc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/nfc/st21nfc/st21nfc.c).
Firmware loading, hibernate exit, HCI startup and shutdown use the
[ST HAL](https://android.googlesource.com/platform/hardware/st/nfc/+/91b182c6f6efcfb2b01ce0f77930c6a814314b5c/st21nfc/),
especially `hal/hal_fd.cc` and `hal_wrapper.cc`. Observation uses
[hal_st21nfc.cc](https://android.googlesource.com/platform/hardware/st/nfc/+/91b182c6f6efcfb2b01ce0f77930c6a814314b5c/aidl/hal_st21nfc.cc)
and `hal/hal_fwlog.cc`. The shared `nci` crate covers NCI framing,
initialization, connection and RF messages.

## Integration

1. Supply the I²C address, pad assignments, power and clock votes. On
   a shared module claim `nfc::Endpoint::Controller` in `nfc::Package`
   before enabling power. Select shared or independent reset domains
   according to the actual wiring. Use `pulse_shared` and `recover_shared`
   for power and reset coordination with the SPI secure element.
2. If the platform owns an Exynos clock pad, `clock::Pad::enable`
   updates the software clock or external request bit and checks its
   readback through `syscon`. With a PMU `Gate::Nfc` vote, leave bit
   ownership to that provider and use `Pad::status` for inspection.
3. Mask the parent interrupt and synchronize any old handler. Prepare
   pin bias and drive in the pin controller. `Controller::configure`
   initializes pre-muxed GPIOs. `Timeouts::validate` preflights polling
   intervals before any managed command. Pulse reset for 20/10/20 ms or start a
   maintenance inspection. Lend the adapter, clock and 258-byte scratch
   buffer to `Port::new`. Prefer `line` to gate each new header on
   data-ready. With reset on the same GPIO controller use `sample` and
   an independent `IrqHandle::level`. Only the first read is gated.
   Leading idle bytes are stripped before the separate payload read.
4. Call `start_on` to negotiate NCI 1 or 2. For the ST NCI 2 hibernate
   flow call `wake` before opening the session. To use an external stack
   keep `send` and `receive` at packet granularity. `handoff` requires
   an independently verified idle endpoint at a packet boundary.
5. For a managed worker retain one `Session` and notification buffer.
   `command` fragments to the negotiated limit, assembles replies, and
   handles simultaneous data, credits, activation and deactivation.
   Supply reply space including status. `transmit` spends one connection
   credit per packet. On affected firmware only, `advance_hci` authorizes
   one initial HCI packet before its first positive grant. `pump` reads
   at most one packet. The sink receives complete notifications and
   individual data packets. Use one `nci::Assembly` per data connection.
6. Use `arm_pidle` before binding a session for both PIDLE edges. Use
   `arm_data` on the controller or session for level or rising-edge
   delivery. Both modes sample data immediately. `Level::Pending` keeps
   delivery masked. Drain and retry before enabling the parent. The host
   handles priority drop and deactivation. Capture levels with
   `IrqHandle::sample` from a separate GPIO read handle or `take_irq`
   and deliver events via `on_irq`. Keep the parent masked and synchronize
   independent handlers while using `mask_data` on the worker. Drain,
   `resample` and rearm. Select wake before `suspend` and check `resume`
   for pending receive work.
7. Quiesce application traffic, drop the session at a message boundary,
   call `IrqHandle::mask` and use `close` to select off, retained card emulation or
   charging mode. Keep all votes required by retained services. `stop`
   only detaches the worker. Release shared power after the final owner.

On cancellation, a timeout or a framing error, check `must_reset`.
Quiesce the adapter and reset before reuse if required. Bidirectional
IRQ recovery requires detached IRQ routing and a GPIO mux. If
`irq_driven` is set, return the pin to input with `release_irq` before
restoring IRQ configuration. A failed shared reset remains reserved for
the interrupted endpoint until completed.

## Firmware and observation

For maintenance keep stable power, reset access and a dedicated I²C
worker. Bind `Controller::maintenance`, add `shared` when applicable
and call `inspect`. Validate the returned router or loader against the
expected chip. `Image::parse` and `Patch::new` preflight all records
and the legacy or ST54L transition set. `install` checks individual
loader responses and verifies the running version after hardware reset.
`configure` applies customer records or an externally supplied UWB
parameter block, with optional preservation of the shared revision.
On a rejected or interrupted operation inspect again. A progress count
does not authorize replay. Loader inspection holds a shared reset
reservation until verified router boot.

The host supplies authenticated files, production-variant selection,
approved transition APDUs, rollback policy and recovery authority. The
device loader enforces its own authentication. Keep buffers private and
clear them after use, including an aborted transfer. No keys, firmware,
board calibration or update policy are included.

`observe::Support::detect` selects the global or per-technology commands.
Use `filters` and `annotate` only where supported. The caller owns
polling policy and authorized contents. `Frames` decodes ST polling TLVs
with device time, RF type, gain and error information. `Exit` exposes a
suspension frame and its trailing CRC.

## Verification and gaps

| [T1 properties](tests/controller.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Idle-byte handling | Power, wake and NCI traffic | Reset timing and transfer bounds |

45 tests cover header properties, both NCI generations, fragmented
messages, dynamic connections, credit exhaustion, RF events, a shared
SPI secure element, IRQ and PMU handling, shutdown, synthetic loader
transactions, observation and interrupted operations. Both MMIO audits
and surprise removal cover 1,274 accesses across GENI initialization
(112), GENI loader transport (450), Exynos HSI2C sessions with two
pin banks (593), TLMM (110) and PMU (9). Nine Kani harnesses cover header, power and clock
fields, boot and record lengths, calibration field isolation, HCI
credit repayment, timestamps and filter sizing.

Debug x86-64 Send futures over GENI measure 1,448 bytes for start,
1,160 for receive, 1,376 for command, 1,440 for transmit, 1,224 for
pump and 1,360 for close. Exynos inspection, install and configuration
measure 2,424, 2,576 and 2,488 bytes. Criterion builds decode and idle
scanning. The WASI example is `st21nfc_wasm_demo`.

The simulator uses scripted controller exchanges and synthetic APDUs.
It does not verify vendor signatures or model RF propagation. Payment,
tag and peer protocols, factory test modes and application routing
policy belong to the host. No on-air or on-device validation.
