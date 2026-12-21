# pure-qmp-usbdp (`qmp_usbdp`)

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

## Layout and ownership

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
| Future placement | T1 | 1 Send test and the full suite under Miri with four property cases |

19 integration tests total. `qmp_usbdp_wasm_demo` runs under Wasmtime
on `wasm32-wasip1`. Debug future sizes in bytes with a ready callback,
`NopHal` and `ZeroMmio` are 512 for start, 328 for suspend, 472 for
resume, 344 for stop, 568 for start_dp, 272 for stop_dp and 296 for
release_removed.

`benches/datapath.rs` compiles USB status, wake and drive lookup
benchmarks. No timings have been recorded.

## Known gaps

Only the v3 combo layout is covered. The link controllers own USB
traffic, DPCD, HPD and DP training patterns. Cable detection and mux
policy belong to the Type-C owner. The analogue eye, reference quality
and external clocks require hardware validation. No physical PHY or
Linux trace comparison was used.
