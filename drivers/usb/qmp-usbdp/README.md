# halos-qmp-usbdp (`qmp_usbdp`)

## Scope and Linux sources

Qualcomm QMP v3 USB 3 and DisplayPort combo PHY with shared reset
and clock domains. The register layout, IP tuning tables and DP sequence
follow `drivers/phy/qualcomm/phy-qcom-qmp-combo.c`. The alternative USB
program, reset, power and autonomous wake paths follow
`drivers/usb/phy/phy-msm-ssusb-qmp.c`.

The owner routes the USB PCS, DP AUX and TX banks for the current cable
orientation. It can also attach USB to a live externally owned DP link
without touching the global reset or mux. In simultaneous USB and DP mode,
the PHY retains clocks for the running DP link through a USB suspend.
DP supports RBR through HBR3 and one, two or four lanes. The driver
applies the maximum requested swing and pre-emphasis over the active
lanes using the rate-specific hardware tables.

## SM8850

`Config::sm8850` drives the USB half of the SM8850's PHY (OnePlus 15,
`ssphy@88e8000`). It is a row of this crate because the common block, the
start sequence and the wake selection are the same. What differs sits in
`layout::Layout`:

| | v3 | SM8850 |
|---|---|---|
| USB PCS | 0x1c00 | 0x1e00, wake registers at 0x2100 (`qcom,qmp-phy-reg-offset`, `phy-qcom-qmp-pcs-usb-v8.h`) |
| Tuning | built-in tables or the caller's | the caller's `qcom,qmp-phy-init-seq`, as `Write::new(offset, value)` pairs |
| Power domain | none | `Resource::Domain`, first on, last off, released in suspend (`msm_ssusb_qmp_ldo_enable`, `msm_ssphy_qmp_set_suspend`) |
| Common reset | released after tuning | also pulsed before the port select (`usb_qmp_update_portselect_phymode`) |
| DP | v3 tables | `Unsupported::Dp`. [`halos-qcom-dp`](../../display/qcom-dp/) owns it |

### Sharing the PHY with `halos-qcom-dp`

| | This driver | `halos-qcom-dp` |
|---|---|---|
| Common block, 0x0000 | setup, port select, mode, power down | only `exclusive`, for four lanes |
| USB PLL, lanes and PCS, 0x1000 to 0x21ff | all | never |
| DP PLL, lanes and PHY, 0x3000 to 0x3fff | never | all |
| `global_phy_reset` | on a start without a display | never |
| `phy_reset` | every start | never |
| `DP_PHY_CTRL` in the display controller | never | after `exclusive` |
| Power domain, reference and pipe clock | own votes, dropped in suspend | own votes in `Request::Power` |

The provider counts both drivers' votes. The Type-C owner orders them
(`dwc3_msm_set_dp_mode`):

* Two lanes (pin assignment D): start `Mode::UsbCombo`, call
  `share_dp(true)`, then start the display. Until `share_dp(false)`, after
  the display has stopped, USB can suspend, stop and restart with
  `Mode::ExternalDp` without touching the display. Without this call `stop`
  resets the common block under it.
* Four lanes (C or E): stop USB, then start the display, whose `Exclusive`
  request must be refused while USB runs. Afterwards stop the display and
  start `Mode::UsbCombo` again, which resets the whole PHY.
* A changed orientation is a new plug: stop both first.

Beside a live display the vendor driver still pulses the common reset and
rewrites the port select on a restart. This driver leaves the common block
alone there and refuses a route that does not match. In host mode the
vendor keeps the power domain on through a bus suspend with a cable
(`GENPD_FLAG_ALWAYS_ON`), so the provider of `Resource::Domain` must too.
This row is model-only: it has not run on the phone.

## Layout and ownership

* `layout` places the USB PCS registers and tuning banks of each version.
* `regs` describes the MMIO window starting at the DP common block.
* `wire` checks routing, tuning, wake selection, DP clocks and drive levels.
* `tuning` contains V3 SerDes, TX, RX and PCS register programs.
* `ctrl` owns the common resources, USB PCS, link state and wake handle.
  `dp` adds AUX, PLL, TX lane and drive operations to the same controller.
  No DMA memory or allocation is needed.
* `model` emulates both PHYs with virtual lock times, wake latching,
  dropped routing writes, PLL and port failures.

## Integrating

1. Use `Config::V3` for the standard tables. Supply optional final writes
   with `UsbProgram::V3`, or a complete replacement with `Config::new`.
   Tuning consists of validated relative USB writes and minimum delays.
2. Implement bounded `async |resource, enable| -> bool` operations for
   the platform providers including reset assertion, reference source,
   PIPE mux and DP output clocks. Preserve shared votes. Return false
   for a failed request with unchanged state.
3. Serialize both clients and call `start` with the Type-C route. Use
   `UsbCombo` for combo routing with only a USB consumer, `UsbDp` for a
   split link, `Dp` for dedicated DP or `ExternalDp` for USB beside an
   existing external DP consumer. A separate PHY handles USB 2.
4. The DP link controller can cycle AUX calibration and call `start_dp`
   for the negotiated rate and width. Pass feedback to `train`. Use
   `stop_dp` to retrain at a different rate while USB stays up.
5. Quiesce USB before `suspend` and arrange an external wake source for
   gated clocks. The local IRQ handle requires an accessible PCS. After
   a role or route change, error or cancellation, quiesce both consumers
   and finish `stop`. Outstanding resource releases can be retried.
   `hw::lifecycle::Votes` retains interruptions across callbacks. Ensure
   the provider establishes the target state idempotently in either
   direction, including clocks and reset gates.
6. For permanent removal, isolate both ports, synchronize wake IRQs and
   call `release_removed` with removal-safe callbacks. This relinquishes
   active and interrupted claims without PHY register accesses.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | no_std, unsafe forbidden, scoped gate including clippy, wasm32, bare metal and docs |
| Routing, clocks, wake, drive levels and USB isolation | T3 | 4 property tests and 5 Kani harnesses |
| PHY control | T2 | 10 model scenarios covering both orientations, all DP rates and widths, mux ownership, suspend, timing and fault recovery |
| Cancellation | T2 | 76 provider boundaries spanning power, both resets, autonomous suspend and resume, DP clocks and shutdown. Removal with an active DP link and suspended USB |
| Lifecycle | T2 | 2 audits covering fences, sync and surprise removal at every access |
| SM8850 row | T2, T3 | 6 tests: an audited session, the domain across suspend, an external display owner, refusals before I/O, removal at every access and every interrupted request. 1 more Kani harness for the tuning ranges |
| Shared PHY | T2 | 5 tests with `halos-qcom-dp` on one model of both halves: suspend, restart and every interrupted USB request under a trained two-lane link, four lanes and back, both orientations, refusals, and the damage of an unannounced stop |
| Future placement | T1 | 1 Send test. The v3 suite also ran under Miri with four property cases |

30 integration tests total. `qmp_usbdp_wasm_demo` runs under Wasmtime
on `wasm32-wasip1`. Debug future sizes in bytes with a ready callback,
`NopHal` and `ZeroMmio` are 512 for start, 328 for suspend, 472 for
resume, 344 for stop, 568 for start_dp, 272 for stop_dp and 296 for
release_removed.

`benches/datapath.rs` compiles USB status, wake and drive lookup
benchmarks. No timings have been recorded.

## Known gaps

DP is covered on v3 only, and firmware-managed power domains are not. The
link controllers own USB
traffic, DPCD, HPD and DP training patterns. Cable detection and mux
policy belong to the Type-C owner. The analogue eye, reference quality
and external clocks require hardware validation. No physical PHY or
Linux trace comparison was used.
