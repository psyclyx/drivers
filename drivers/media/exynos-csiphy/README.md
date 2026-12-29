# halos-exynos-csiphy

Samsung camera receiver isolation, reset, D-PHY and C-PHY analog setup.

## Scope and Linux files covered

The GS driver `soc/gs/drivers/phy/samsung/phy-exynos-mipi.c` exposes
shared isolation through `phy_ops`. It also describes 5.1, four 5.2
steppings and 5.4 D-PHY settings, including split clock banks. Its
`power_on` path alone does not select or calibrate a receiver profile.
Use `Profile::External` and `power_on` for that contract.

Separate, explicit dual-mode profiles follow Samsung's
[Exynos 5.4 receiver](https://raw.githubusercontent.com/xfwdrev/android_kernel_samsung_ex2100/dd57fa9bb811bca4b03fccff93d76fea08399b61/drivers/media/platform/exynos/camera/hardware/phy-exynos-mipi.c)
and [8.0 receiver](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/hardware/phy-exynos-mipi.c)
implementations. They include distinct differential and trio settings,
framing, clock recovery, deskew and bias. The Linux
[settle selection](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/ischain/is-v10_0_0/is-hw-chain.c)
and [4 nm LPE](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/include/is-hw-settle-4nm-lpe.h),
[5 nm LPE](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/include/is-hw-settle-5nm-lpe.h) and
[5 nm LPP](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/include/is-hw-settle-5nm-lpp.h) process data
supply the nominal timings. Each process table is represented by
integer arithmetic tested against fingerprints of both published tables.
Rates round up to the next whole megabit or megasymbol per second for
clock selection and to the next 10-unit table entry for settling.
`Settle::Cycles` accepts a caller-calibrated count.

## Layout and ownership

- `wire` validates physical lane order, revision, mode and timing.
- `regs` describes the slice, legacy, bias and reset registers.
- `lanes` programs only active slices, applies checked masked trims and
  verifies controls. `ctrl` owns the isolation callback and all shared
  state. There are no IRQs or DMA buffers.
- `model` implements four synthetic windows with timed slice readiness,
  reset, bias, masked stuck writes and removal.

## Integrating

Supply the receiver mappings via `Channel::new` or `Channel::contiguous`.
Map the reset register at offset zero of the SYSREG view and supply the
active-low bit separately for each channel. Use `None` if managed elsewhere.
The bias view must cover its highest applicable word at offset 0x008,
0x010 or 0x124. `external_bias` delegates programming and arbitration
to another owner. Keep mappings, clocks and supplies live for the entire
vote. Serialize SYSREG updates with all other users.

A single controller covers up to 32 channels sharing one isolation vote.
The callback can use `exynos_pmu::Controller::{acquire,release}` and
`Gate::Camera`. The integration test exercises firmware rejection and
retry. The callback must preserve its prior vote on failure. Bring up
active links with `start` or `start_with` before enabling the sensor.
A 5.4 differential receiver and trios may coexist on compatible bias.
8.0 needs different settings in each mode. An incompatible request fails
before power or register changes. The two 200 µs delays on modern
receivers are fixed analog settling intervals.

Stop traffic before `stop`. It asserts reset, disables owned lanes and
releases the gate on the last vote. Retry `stop` after interruption,
readback failure or failed release. After removal revoke the data path
at the platform, then call `stop` to release any retained vote without
accessing the lost port.

### Staged GS three-trio receivers

The GPL-2.0 [Linux front end](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L56-L72)
documents a second three-trio layout. It has a different
[shared bias sequence](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L465-L491),
[reset order and data controls](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L251-L304)
and an optional [paired analog path](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L306-L359).
Use `Trios` only for compatible, readable registers. The earlier
`Profile::Dc80` path retains its own reset and bias sequence.

1. Map each port at its clock slot. Its three data slots start at
   0x100, 0x200 and 0x300. Provide one reset bit per port, the shared
   SYSREG word at offset zero, six bias words and the isolation callback.
   Keep supplies, clocks and mappings active until the final release.
   Enter with the participating ports idle and their resets asserted.
2. Supply `TrioSetup` for each primary, including any `Companion` port
   and the `TrioTuning` qualified for each slice group and symbol rate.
   `prepare` claims the ports together, programs bias on the first
   vote and releases the primary reset. It sets up both groups with
   their data gates off and the companion held in reset. Independent
   routes can be prepared together before front-end programming.
3. Follow the [front-end ordering](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L582-L611).
   Set the global mode, for example through
   [RAW10 capture](../google-lwis/README.md#native-raw10-image-capture).
   For paired operation call `enable_pair`, start the companion CSIS
   receiver and await `lock`. The reference waits 50 ms. Supply the
   required interval in `Companion::settle`. The companion can carry
   the actual image while the primary supplies shared analog circuitry.
4. Start the primary CSIS receiver and call `enable`. Arm the writer
   before starting sensor traffic. Keep both receivers active while
   streaming. The [capture tests](../google-lwis/tests/camera/phy.rs)
   exercise each path with synthetic tuning and geometry.
5. Quiesce the sensor, writer and receivers. Call `stop` on the
   primary to finish any pending lock time, gate the primary before
   its companion, assert both resets and return the isolation votes.
   A cancelled `lock` or `stop` retains its deadline. Retry `stop`
   on readback or power failure. After removal revoke both paths
   externally before releasing their votes.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Timing, modes, bias and port ownership | T3 | Six tests including three properties and six table fingerprints, five Kani harnesses |
| Hardware and isolation | T2 | Twenty model tests including the PMU monitor, single and paired receivers, concurrent ports, cancellation, lost reset levels, trim validation and fault recovery |
| Integration | T2 | Five tests for fences, sync, `Send` and removal sweeps across 155 and 269 accesses |

The x86-64 debug futures for `start` and `start_with` are 368 and 320 B
using `NopHal` and `ZeroMmio`. The paired `lock` and `stop` futures
use 184 and 216 B. `exynos_csiphy_wasm_demo` exercises direct and
paired trios. The Criterion target compiles a timing calculation.
No benchmark numbers are available.

A separate host check compared 128 synthetic direct and paired
paths against the public Linux PHY routines. After mapping each
register window to the same synthetic base, all 12,928 ordered bias,
reset and lane writes matched. The comparison excludes CSIS and
the image writer.

## Known gaps

The caller selects a documented hardware profile and provides
process-specific calibration. The driver leaves supply sequencing,
global cross-receiver errata, routing and secure access to the integration
layer. No fixed mappings or lane assignments are inferred. The staged
path supplies no tuning data. It leaves receiver filters and any
revision-specific link controls to the CSIS owner. The model
checks digital sequencing and timing. Signal integrity, calibration
margins and the exact installed PHY revision require hardware validation.
