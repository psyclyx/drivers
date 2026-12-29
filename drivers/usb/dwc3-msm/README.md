# halos-dwc3-msm (`dwc3_msm`)

## Scope and Linux sources

Single-port Qualcomm MSM DWC3 glue. The sequences follow
`drivers/usb/dwc3/dwc3-msm.c`, `core.h`, `gadget.h` and
`include/linux/usb/dwc3-msm.h`. The driver controls the clocks and reset
sequence through bounded provider requests. It owns QSCRATCH, the power
event IRQ, the UTMI-only PIPE clock switch, VBUS status, the host L1
threshold, U3 timing and retained suspend. It supports the 3.0 and 3.1
LTSSM layouts, including the 1.70a Gen1 and Gen2 LFPS workaround.

Gadget clients can reserve a DBM 1.5 endpoint bridge or GSI event and
transfer rings with mapped IPA doorbells. These facilities are optional.
Only the device role uses them.

## SM8850

The OnePlus 15's `ssusb@a600000` is a row of this crate: the wrapper, its
resources and its suspend sequence are the same. From
`drivers/usb/dwc3/dwc3-msm-core.c`:

| | Here |
|---|---|
| Core release | `Revision::identify` from `GSNPSID` and `VER_NUMBER`. After 1.70a a host spaces packets by one more clock and leaves USB 2 retries to the scheduler (`dwc3_otg_start_host`). After 1.90a the U2/U3 receive detection timer is held in suspend (`dwc3_msm_suspend_ssphy`) |
| `qcom,dis-sending-cm-l1-quirk` | `Quirks::DIS_SENDING_CM_L1`: UTMI suspends by itself, so suspend skips the wait when it already has (`dwc3_msm_prepare_suspend`) |
| `qcom,use-eusb2-phy` | `Quirks::EUSB2` sets the test-mode polarity, `wake::Utmi::Embedded` selects rising edges for the wake lines, or levels on an empty host port (`configure_usb_wakeup_interrupts`) |
| M31 PHY | `Quirks::RESUME_OPMODE` (`is_m31eUSB2_present`) |
| `tcsr_dyn_en_dis` | `ctrl::interface_enabled`: ask before `start`, since firmware can switch the interface off |
| `qcom,gsi-reg-offset` | `gsi::Layout::SM8850`, three event slots |

The vendor driver turns autonomous UTMI suspend off again on every resume,
although the quirk asks for it. This driver does the same. The analog
switch in front of D+/D- is `halos-wcd939x-usbss`: attach USB there before
`start`. This row is model-only: it has not run on the phone.

## Layout and ownership

* `regs` names wrapper and shared link registers relative to the core
  aperture, with a separate map for an optional AHB2PHY block.
* `wire` resolves legacy connector inputs, speed, bandwidth, PDC edge
  selection, PHY wake and deferred IRQ effects.
* `ctrl` owns the MMIO handle, lifetime of each resource vote and child
  handoff. `power` adds retained P3/L2 entry, rollback and resume.
* `dbm` mirrors the existing core event ring, binds data FIFOs, resets
  individual channels and prepares chained data and link TRBs in a
  caller-owned descriptor buffer.
* `gsi` owns one event ring and one descriptor ring per reserved
  interrupter. Caller payloads are mapped segments. `into_buffers`
  reclaims all descriptors after teardown or confirmed removal.
* `model` checks clock and reset order, emulates W1C events, timed PIPE
  and UTMI sleep, and GSI event counts. `MsmModel::with_core` also runs
  the Synopsys gadget and xHCI models in the shared aperture.

## Integrating

1. Supply one mapping, starting at the xHCI window. Pass compatible
   USB speed, sleep and suspend properties to the core and wrapper.
   Keep clocks, interconnect paths and rates in the provider layer.
   If required, call `ctrl::configure_bridge` with the separate AHB
   clock enabled after each loss of power.
2. Implement a bounded `async |request: Request| -> bool`. Apply one
   vote at a time. Return false only when that change did not take effect.
   Preserve other consumers' votes. Treat missing optional providers as
   successful no-ops. `Request::bandwidth` selects nominal or reduced
   votes. Translate `Resource::HsPhy` and `Resource::SsPhy` into PHY
   start/stop with the supplied data role and mux setting.
   The `dma` integration test binds USB to memory, USB to IPA and CPU
   to USB as three distinct `qcom_icc::Binding` clients. Supply the
   sustained and peak rates for each speed class and path. Request
   the entire vector through `Controller::ports`. After an interrupted
   vote, restore the committed vector before changing targets.
3. `Dwc3` initializes and exits the child controller. `Port` calls its
   role switch. `Transport` starts and stops the selected host or gadget.
   Keep interrupter zero reserved for the core. The `stack` integration
   test exercises all four child drivers across two role swaps.
4. Use `Inputs::session` with ID and data-capable VBUS, or pass a
   negotiated Type-C `Session` to `switch`. The power-role owner decides
   whether a legacy `Vbus` source vote applies. Charger classification,
   current limits and redriver configuration remain with their owners.
   Notify `connected` on gadget connection. Pass `IrqHandle::take_irq`
   snapshots to `on_irq` in order and service the returned `Notice`.
   Synchronize the parent and drain all captures before role changes,
   suspend and teardown. Reacquire the handle after each start and
   suspend attempt before enabling interrupts. A retained session uses
   the new handle after resume. Older captures have no effect.
5. Before retention the `Quiesced` provider must drain outstanding work,
   reject unconfigured gadget suspend and quiesce offload. Providers for
   `HsSleep` and `SsSleep` put the PHYs into autonomous mode. Arrange
   external or wrapper wake as requested. Avoid MMIO in a wake handler
   with the clocks off. Use `wake::Pins::plan` before entry and
   `Pins::for_request` during `WakeRouting`. Combined UTMI and
   SuperSpeed signals use high levels. Separate D+ and D− inputs use
   link-dependent edges. Replay only edge indications after system
   sleep. Keep level sources masked until clocks are restored and the
   PHY causes are acknowledged. Resume and service any returned notice.
6. Use `stop` for full collapse and `restart` after a child failure.
   A provider rejection preserves the remaining votes for retry. A
   cancelled transition must finish `stop` before another `start`.
   `hw::lifecycle::Votes` treats interrupted requests as unknown.
   Reconcile a pending handoff idempotently on the next provider
   request in whichever direction it specifies. This includes clock
   gates, PHY wake and child transitions.
7. For permanent removal, isolate DMA and synchronize all IRQs before
   `release_removed`. The wrapper withdraws every claim without MMIO.
   Use removal-safe callbacks with no register or DMA access.

### Offload

Keep all mappings pinned until both engines stop. Synchronize payload
memory in the client. The core gadget owner reserves each endpoint
exclusively and supplies its commands. DBM uses `Dbm::bind`, `prepare`,
StartTransfer with command IOC, then `disable_updates`, EndTransfer
and `unbind`. The BAM owner supplies each FIFO and direction. A DBM
reset must be coordinated with the corresponding FIFO. An interrupted
`reset_endpoint` retains the duration originally selected for that channel.
When `resetting()` returns a channel, repeat `reset_endpoint` with that
channel and clock before changing assignments, preparing descriptors
or unbinding. The same retry is needed after a rejected release write.
If a partial bind leaves a slot reserved, unbind it before reuse.
`disable_updates` also stops descriptor preparation until a new binding.
An interrupted global DBM pulse finishes in the wrapper's `stop` path
before clocks are gated.

For GSI, supply the six relative offsets from the IP integration,
a mapped sink for temporary doorbell writes and a reserved set of
one-based interrupters. `setup` publishes the interrupt-masked event
rings. `configure` prepares one descriptor ring and returns the GSI
channel information. Set the endpoint's interrupter, enable transfer
complete, in-progress and FIFO error events, then allocate the external
channel. `connect` maps its real doorbell. `enable` starts the bridge.
Use the tagged start address in `Info`. For OUT, call `arm_out` once
before UpdateTransfer. `ring` writes the last TRB address to IPA.
`suspend` blocks new writes and checks for idle before power gating.
After both clients quiesce, `stop` clears the mappings and hands
descriptor ownership back.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | no_std and unsafe forbidden, scoped gate including clippy, wasm32, bare metal and docs |
| Roles, wake, layout and ring arithmetic | T3 | 5 property tests and 7 Kani harnesses |
| Power and child handoff | T2 | 10 power scenarios including all provider failures, stale and coalesced interrupts and PM timeouts, plus 2 multi-driver integration tests |
| DMA | T2 | `tests/dma.rs` maps 32-bit child addresses to physical memory above 4 GiB through SMMU v2. It exercises gadget and xHCI enumeration, bulk data, clock gating, removal and restoration of the mappings, nominal and reduced fabric votes, and audits the combined window |
| External wake | T2 | Separate PDC edge selection and concurrent high-level wake from QUSB2 and QMP via an MPM parent |
| Cancellation | T2 | 212 provider boundaries across both roles and retention, plus interrupted core and DBM block reset holds, failed release writes and suspended removal |
| Offload | T2 | 7 scenarios including both directions, lost event mapping, invalid geometry, all DBM channels, interrupted endpoint resets, partial bind and busy retry |
| Full lifecycle | T2 | 2 audits covering fences, DMA sync and surprise removal at every one of 292 accesses, including the posted power IRQ acknowledgment |
| SM8850 row | T2 | 6 tests: release decoding, host workarounds across a role swap, suspend from both UTMI states, wake edges, the interface switch, audits and removal at every access |
| Future placement | T1 | 1 Send test. The suite without the SM8850 row also ran under Miri with four property cases |

40 integration tests. The `dwc3_msm_wasm_demo` model example runs
under Wasmtime on `wasm32-wasip1`. Debug control future sizes with
`NopHal`, `ZeroMmio` and a ready callback are 400 bytes for start, 536
for suspend, 344 for resume and release_removed, 376 for stop and 456
each for switch and restart. DBM endpoint reset takes 200 bytes. The compiled `benches/datapath.rs` covers IRQ snapshot, wake
mask and channel geometry. No benchmark numbers have been recorded.

## Known gaps

On SM8850, firmware-managed power domains, the PHY soft reset that first
revision repeaters need after a SuperSpeed connection, forcing Gen1 in the
host role and the 1.70a host retry settings are not implemented.
The second physical port and DBM 1.4 layout are outside this scope.
The wrapper models GSI registers and counts. External IPA and BAM data
engines, IOMMU setup and electrical PHY behaviour require separate
clients and hardware validation. The Linux tight loops use paced waits.
A missed L2 indication aborts suspend with a typed timeout. No physical
device or Linux trace comparison was used.
