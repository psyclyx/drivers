# halos-qbt

Qualcomm QBT sideband fingerprint signals and touch events. The reference
is the kernel's [QFS4008 QBT handler](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/fingerprint/qcom/qfs4008)
and [touch notifier](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/touch/common).
The trusted environment retains all biometric processing.

## Scope and ownership

- Use an ordinary GPIO provider and caller-configured `gpio::Line`
  polarities. QBT can run with no direct detection pin, no INTR2 output,
  or both. Arm IPC on a falling edge. The direct detector uses both
  physical edges and suppresses duplicate logical states.
- `touch` consumes complete ten-slot snapshots. It uses both axes of the
  entry rectangle, expands each dimension for release and suppresses
  movement within the configured radius. INTR2 follows the aggregate
  contact state even when software events are disabled. Packet emission
  and slot updates follow a successful output change.
- `updates` accepts synchronized Type B reports. Collect one set of
  changed slots with `Updates::record` from a `touch::Tracker` callback.
  Omitted slots remain active. A new tracking ID in an occupied slot
  reports another Down and restarts the radius filter. Each report
  commits as a unit. Discard incomplete sets and clear after input loss.
- `low_power` handles wake notifications separately. Forward native
  coordinates from a trusted touch provider. If a provider does not
  distinguish palms or pens from fingers, apply host filtering as needed
  before submitting the snapshot.
- `wire` reads little-endian v2 and v3 touch policy records. It packs
  and validates aligned 64-bit QBT event buffers and IPC event codes.
  Individual touch positions are limited to 16-bit nonnegative axes.
- `Wake` implements the driver's nested host hold deadline. IRQ handlers
  here are synchronous. A platform deferring work can take a separate
  hold with `Timeouts::work` and clear it after dispatch.

The caller owns IRQ masks, hardware wake enables, event queue capacity,
input service permissions, the monotonic timer and suspend scheduling.
Clear outstanding contacts before switching sources. Retry `stop` after
GPIO recovery if the output state became uncertain. No key injection,
Linux character devices, system power policy or trusted commands are
implemented.

## Verification

| [T1 properties](tests/wire.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Contact scaling and margins | Press, release and wake dispatch | Axis thresholds and region containment |

Nineteen native and Miri tests exercise complete and sparse contact reports, direct
input polarity, aggregate output, fault recovery, wake holds, an AoC
touch-service gesture and event ABI properties. The DMA and fence audit
uses real Exynos pinctrl with removal at each of 93 MMIO access points.
Eight Kani harnesses check tracking identity, slot bounds, geometry,
thresholds, coordinate scaling,
firmware codes and hold expiry. The WASI example exercises contact
delivery. The ten-contact benchmark compiled without timing runs. There
are no control futures. Hardware verification remains outstanding.
