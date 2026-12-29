# halos-exynos-cmu

## Scope

Zuma CMUs, including 174 named outputs across 30 CMUs and one ETR
clock control window. The provider covers
the published muxes, dividers, manual camera gates, hardware Q-channels,
ATCLK, serial clock tables, integer PLL readback and both PMU clock pads.
The tables describe the SoC. Each host supplies its mappings, input
rates, power sequencing and consumer votes.

1. Bind the required CMUs with `Bank::new`. The minimum span per bank
   is `Cmu::bytes`. Keep the selected source paths powered and stable.
2. Call `Controller::start`. If TOP is present this saves the camera
   Q-channel configuration before switching those gates to manual control.
3. Use typed identifiers from `id`. Twelve pairs share a numeric binding
   in the source header, including PCIe 3A and 3B. `Clock::from_binding`
   reports an alias and `Clock::candidates` enumerates the possible clocks.
   When a consumer specifies the published signal name, match it against
   `Clock::candidates(binding)` with `find(|c| c.name() == name)`.
4. Use `clock::Manager` for shared requests. `Demand::Rate` requests a
   minimum in Hz. For explicit rate changes `set_rate` follows Linux's
   nearest-divider and descending-table policies. The live result can
   differ from a nominal label, especially on oscillator paths. Select
   the source before a rate request when configuring TOP dividers.
5. After a failed or cancelled transition, `recover` restores just the
   modified fields in reverse order. Retry an interrupted `start` or
   `stop` directly. Release all votes before stopping the controller.

For `ATCLK` give `Cmu::EtrSfr` the ETR sideband window, separate from
the TMC register page. A gate request sets bit 0 at offset 0x2c. Link
and sink clients share votes until capture and drain have both finished.
The host can supply `Cmu::Misc` for the parent rate. Rate requests
check the current `DOUT_CLK_MISC_NOCP` without retuning it. See
[the ETR sideband definition](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-coresight-etm-zuma.c)
and `cal_vclk_qactive_enable` in the composite clock driver.

The host lends a `syscon::Syscon` for CLKOUT pads. The PMU provider
preserves other owners' fields, including the NFC oscillator request.
An active pad is disabled before switching its source. Readback confirms
both the disable and all six selector bits before the pad is enabled, even
when restoring an interrupted change. Use `()` for CMU-only operation.

## Reference

The [clock driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/clk/gs/clk-zuma.c),
[composite clocks](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/clk/gs/composite.c) and
[binding header](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/clock/zuma.h)
define the published identities. Register layouts, parents and serial
steps derive from [CMUCAL](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/zuma),
including `cmucal-{node,sfr,qch,vclk,vclklut}.c` and `clkout_zuma.c`.
See also [ra.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/ra.c) for the update
protocol and [vclk.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/vclk.c) for
divider ordering. The hardware tables are GPL-2.0-only.

## Verification

[T1 properties](tests/wire.rs) cover divider ratios and PLL settings.
[T2 model tests](tests/) cover clock handoff and sequencer faults.
[T3 Kani proofs](src/proofs.rs) cover PLL fields, terms and bounds, and minimum dividers.

| Component | Evidence |
| --- | --- |
| Binding and rate tree | All named outputs exercised, alias groups and bank spans checked, all 177 serial entries selected and read back |
| Arithmetic | Property tests against an exhaustive divider search, PLL and table oracles. Kani checks PLL bounds, reduced-domain minimum divider selection and Q-channel flags |
| Sequencing | Firmware state adoption, shared MFC and ATCLK votes, PMU firmware rejection, simultaneous NFC vote, mux timeout and cancellation, recovery and readback failures |
| MMIO | Fence and sync audits and removal at 80 access boundaries through camera startup, rate changes and handback, plus eight ATCLK accesses |

Eighteen tests, including 37 interrupted pad changes and recoveries. The debug x86-64 futures for request, set rate and recovery over
`ZeroMmio` are 856, 888 and 592 bytes. The WASI demo switches a serial
output twice. Criterion targets cover PLL rate calculation and table lookup.

## Known gaps

Hardware-managed gates follow the Linux no-write path. A software vote
does not guarantee a running clock when hardware is idle. A Q-channel
without a declared parent has no discoverable rate. Shared PLLs and
firmware-owned DVFS controls are read-only here. This driver does not
manage pin routing or debug clock export. No physical hardware testing.
