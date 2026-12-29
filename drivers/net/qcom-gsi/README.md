# halos-qcom-gsi

Qualcomm GSI AP execution environment: GSI 2.11, as used with IPA 4.11,
and GSI 5.x, as used with IPA 5.0 to 5.5.
The family supplies channel and event control, firmware interface setup,
generic execution environment commands, host GPI/GCI DMA and peripheral
WDI2 and xDCI setup.

The register definitions and Linux sequencing references are
[gsi_reg-v4.11.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/reg/gsi_reg-v4.11.c),
[gsi.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/gsi.c),
[gsi_trans.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/gsi_trans.c) and
[downstream GSI](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/gsi). The
[IPA data path](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_dp.c),
[WDI2 interface](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_uc_wdi.c),
[xDCI requests](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_clients/ipa_usb.c) and
[channel control](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_client.c)
supply the additional protocols.

## Hardware generations

`Version` picks one of two rows. `Controller::new` and `Queues::new` take
GSI 2.11. `Controller::versioned` and `Queues::versioned` take either, and
the controller refuses a group made for the other row.

GSI 5.x is an extension by row, not another crate: commands, context
states, descriptors, events, retries and the whole data path are the same.
Every AP register above 0xc000 moved, the event ring index left the first
channel context word, and the protocol, channel and event fields grew. It
adds one firmware entry point and a scheduling bit for the low-latency
data channels, `Queues::low_latency`. The layout comes from
[gsi_reg-v5.0.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/reg/gsi_reg-v5.0.c)
and the SM8850 `gsihal_reg.c` and `dump/ipa5.5/gsi_hwio.h`. This row is
**model-only**: it has not run on a phone.

## Integration and ownership

Map the GSI register aperture once. Use the same region for the controller
and queue views. Firmware loading, clocks, reset lines, the choice of AP
resources and all IOMMU mappings belong to the caller. Use `prepare`
before loading a new image and `enable` only when the host must release
it. Call `handoff` for both newly loaded and already running firmware.
Use `remote` for allocation, halt, primary or secondary flow control
and state queries. An explicit retry result and an inactive channel
are distinguishable. Generic commands also have submit and poll methods.

Allocate one `Queues` per event ring. An event ring can serve several
independent transfer rings. Align each power-of-two ring to its size.
Optionally supply a coherent producer shadow. The queue owns the rings
and one caller-provided metadata slot per transfer descriptor. The
caller pins and synchronizes payload segments, command payloads and
their referenced objects. Each submitted tag identifies that whole
lease. The queue synchronizes descriptor memory, publishes doorbells
and fences event reads. `stage` plus `publish` batches submissions.
`drain` returns one event credit per whole transaction and batches
the credit update. A completion releases its tag even when hardware
reports an error. Check the completion code before consuming bytes.
Malformed completions preserve the unresolved lease. GCI cookies
support out-of-order delivery while descriptor reuse waits for a
contiguous completed prefix.

The wired IRQ handle acknowledges sources and snapshots scratch
results. Deliver snapshots to the command owner in order. During
controller polling serialize the external IRQ consumer with that owner.
`take_ready` preserves event work sampled by control waits. Queue
polling is independent. Recheck producer state when arming interrupts.

Drain a graceful transmit queue before stopping it. Pause preserves
outstanding submissions. Reset and release stop DMA before allowing
`cancelled` to return abandoned tags. Retry an interrupted transition
or finish release on the same controller and group. On a hard failure,
retain all mappings until a platform reset has stopped DMA. Notify
both the controller and every affected group with `lost`, reclaim tags
and then recover ring ownership using `into_buffers`.

For retained suspend, `Queues::group` lends the control path for a
single event ring. Collect groups with different channel counts in one
slice. `Controller::retention` checks the complete channel and event masks
and rejects a busy command engine. `Group::quiet` checks that transmit
rings are empty, receivers have posted storage, and no submissions or
completions are waiting. Recheck after `pause`. Both `pause` and
`start` operate the coalescing channels before the default channels, in
the order required by [ipa3_suspend_apps_pipes](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_utils.c).
The caller serializes wake interrupts and any physical clock changes.

For offload, the Wi-Fi or USB peer retains the mappings. Bind an
`Offload` with its supplied link assignment and bus addresses.
The USB stack test translates the DWC3 export into `Xdci`, attaches
the GSI doorbell, records the resource from StartTransfer and rings
the real AP channel. Suspend peer publication before polling cursors
and releasing the channel. A USB tethering client can request primary
flow control after starting a producer and confirm the channel state
with `Controller::flow_controlled` before publishing descriptors. Primary
and secondary holds release independently.

## Verification

[T1 properties](tests/wire.rs) cover transfer words and event geometry.
[T2 model tests](tests/) cover doorbells and out-of-order completion.
[T3 Kani proofs](src/proofs.rs) cover ring indices and descriptor encoding.

| Component | Evidence |
| --- | --- |
| AP firmware, control, IRQ, recovery and future sizes | 9 model and control tests, including register widths and injected faults |
| Chained DMA, GCI ordering, credits, corruption and wrap and retention | 7 model tests |
| Peripheral offload | 4 geometry, flow, aliasing and WDI2 tests plus 1 DWC3 and MSM wrapper integration |
| Wire and mapping invariants | 7 tests including 5 property tests |
| MMIO and DMA | 1 fence and synchronization audit with removal across all 432 accesses |
| GSI 5.x | 4 model tests: register words, limits, xDCI, mixed generations, and a duplex run with removal at every access |
| Kani | 11 harnesses covering ring arithmetic, pointers, TREs, events, fields of both generations and peer scratch |

Debug x86-64 Send futures over zero MMIO, host DMA and `NopHal` occupy
224 bytes for handoff, 488 for setup, 480 for start, 528 each for stop,
reset and release, 456 for group pause, 408 for group start, 232 for
remote and 256 for event wait. The
[WASI example](model/examples/qcom_gsi_wasm_demo.rs) submits two
fragments with one interrupt. The Criterion target compiles without
benchmark measurements.

## Limits

The driver targets the AP register layouts of GSI 2.11 and GSI 5.x. The
host uses the first 32 channels and event rings, which covers every
assignment of IPA 5.5. WDI2 peers attach on GSI 2.11 only.
The simulator exercises synthetic firmware and independent register
and descriptor consumers. It models peripheral context negotiation
and doorbells without running external Wi-Fi or USB firmware.
Physical interrupt latency, cache maintenance and interoperability
still need validation on hardware. Other peripheral formats such as
MHI, WDI3 and AQC are outside this implementation.
