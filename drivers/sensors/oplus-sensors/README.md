# halos-oplus-sensors

Oplus SSC sensor description and diagnostics across Qualcomm shared
memory. Protocol references are the vendor kernel's
[`oplus_sensor_devinfo.c` and header](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/oplus/sensor),
[`sensor_feedback.c` and header](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/oplus/sensor/oplus_sensor_feedback)
and [SSC panel interaction](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/oplus/sensor/oplus_ssc_interact).
The reusable [RPMh record codec](../../../spec/rpmh-stats) handles
master sleep accounting.

## Scope and ownership

- `layout` writes the 4,684-byte sensor table in global SMEM item 130.
  Supply the physical and virtual sources to publish. Each hardware
  category has two alternative slots. Unspecified slots remain zero.
  The profile has no board selection, calibration defaults or firmware.
  The caller supplies bus and orientation codes, IRQ indices, features
  and algorithm settings. Registry lookup uses the protocol's 0xff
  sentinel. Register helpers check the available room for complete pairs.
- `Controller::start` validates all slot assignments before modifying
  storage, then writes and synchronizes the table. Keep firmware from
  inspecting it until publication completes. `listen` attaches to a
  preconfigured service. Use SMEM item views one at a time.
- `feedback` receives a separately notified count and copies up to 109
  events from item 128. Each aligned event retains signed detail words.
  Interpretation includes device faults, gestures, packed clients, wake
  rates and sensor availability. Unknown codes are preserved. For
  deferred delivery, capture the count with `notify` before queuing and
  use `receive_checked` to reject stale work without touching the item
  after a stop and restart. Discard old notifications when replacing
  the controller and maintain exclusive item ownership while copying.
- `master` takes the caller-selected RPMh item and samples until two
  adjacent synchronized records agree through
  [the shared collector](../../platform/qcom-sleep-stats). The tunable 4 ms host deadline
  bounds retries for a moving record. The format has no generation word,
  so the caller must handle restart and timer discontinuities.
- `panel` quantizes display values using caller-supplied edges, suppresses
  duplicates and emits padded four-byte notifications. Commit a frame
  only after successful delivery to the host service. On withdrawal
  discard stale acknowledgments and call `Panel::invalidate` to clear
  duplicate suppression. It returns the last accepted mode and level
  for optional replay, including brightness in the hold band.

The caller supplies notification transport, event storage, ownership
changes and the subsystem lifecycle. Stopping only ends local use.
Telemetry routing, calibration policy, user interfaces and automatic
restart decisions belong to the system using the driver.

## Verification

| [T1 properties](tests/service.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Feedback events and panel state | Sensor reports and transport loss | Client indices and payload lengths |

Fourteen native tests cover sparse tables, alignment, failed updates,
arbitrary records, unsupported codes, panel transitions, unstable master
counts and the SMEM integration path. The trace audit checks DMA sync and
fences over the real SMEM driver and injects removal at all 25 TCSR access
points. Six Kani harnesses exercise table extents, feedback bounds,
packed slots, frame round trips, quantization and replay. The x86-64 debug
`master` future is Send and 368 bytes with `NopHal` and host DMA.
The WASI example publishes a synthetic profile and handles a diagnostic.
The receive benchmark was compiled only. Hardware behavior remains
unverified.
