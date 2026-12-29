# halos-exynos-usbdrd (`exynos_usbdrd`)

## Scope and Linux sources

Exynos USB dual-role block control, eUSB2 v7.0.0–7.0.2 and Synopsys
combo PHY v8.0.0–8.0.1. The driver coordinates USB 2.0, USB 3.1 and
DisplayPort Alt Mode with one Type-C crossbar and a shared CR port.

| Area | Linux reference |
|---|---|
| HSI0 low, medium, high votes and repeater supply notification | `soc/google/exynos-pd_hsi0.c`, `soc/google/exynos-pd.c` |
| Clocks, isolation, repeater, wake vectors | `phy-exynos-usbdrd-eusb.c` |
| Link reset, PIPE emulation, HS and U3 remote wake | `exynos-usb-blkcon.c` and `exynos-usb-blkcon-sfr.h` |
| eUSB PLL, reset, IDDQ and ESE1 | `phy-exynos-eusb.c`, `eusb-con-reg.h`, `eusb-phy-reg.h` |
| Combo boot, USB calibration, TCA and deemphasis | `phy-exynos-snps-usbdp.c`, `snps-usbdp-con-reg.h` and `snps-usbdp-tca-reg.h` |
| AUX power, MPLL-B and lane training | `display/samsung/cal_9865/dp_reg.c` and `regs-usbdpphy_ctrl.h` |

The PHY sources above are in `drivers/phy/samsung`. The public configuration
contains physical IP parameters and borrowed data. No patch image,
connector wiring, fuse contents or external calibration is bundled.

## Layout and ownership

* `Windows` takes six independent MMIO mappings. `regs` defines an audit
  map for each. Offsets are relative to the individual region. Reserve
  the four LCSR deemphasis words in the DWC3 mapping for the PHY owner.
* `hsi::Rails` owns one set of three minimum level votes for HSI0.
  The caller supplies the regulators, domain owner, protection and
  clock operations. `exynos-pd` retains the PMUCAL state independently.
* `wire` computes dividers, validates tune fields and maps CC1/CC2 to the
  correct CR lanes. `ctrl` tracks votes and lifecycle. `eusb`, `cr` and
  `combo` sequence the physical transceivers. The PHY owns no DMA.
* `display` configures the Type-C allocation and DP transmitters. The
  DisplayPort source separately owns the link, sink access, lock check
  and training loop. Both consumers use `halos-dp` values.
* `wake` splits the dedicated hard interrupts from the timed handoff.
* The model supplies artificial window bases, power votes, reset timing
  checks, a clocked CR port, SRAM and receiver timing, TCA W1C events,
  lane handshakes and remote wake vectors.

## Integration

1. Start `hsi::Rails` before enabling HSI0. Supply providers and levels
   in low, medium, high order. A shared output such as a Type-C AUX
   supply can use `regulator::Manager`. Pass the power edge to the
   repeater's `supply` callback. Enable the power domain and restore
   the protection state. Construct `Config` from the PHY
   revision, input frequency and boot source. For RAM boot provide the
   correct ordered words and ACK mode. Validate and authenticate the
   program upstream. Apply any per-port tune and fuse overrides here.
2. Implement a bounded `async |resource, enable| -> bool`. Enable the
   repeater during its vote, including supply readiness. UTMI and PIPE
   use `exynos_pmu::Gate::Usb2` and `Gate::Usb3` for single-bit PMU
   isolation. Use one PMU owner and balance acquisitions and releases.
   Return true for absent optional gates. A failed request must leave
   the resource unchanged. Reconcile an interrupted request before the
   following release and handle repeated disable callbacks idempotently.
   `hw::lifecycle::Votes` preserves uncertain state across interruptions.
3. Call `start` with orientation and a SuperSpeed request. The USB2-only
   path keeps PIPE detached. Later `enable_pipe` and `disable_pipe`
   can cycle the combo block without removing eUSB. Use `set_pullup`
   for the link session indications and `reset_eusb` to reset UTMI.
4. Quiesce USB traffic during lane reassignment. Select the source
   oscillator and call `configure_dp`. Pins C/E detach PIPE. D/F reserve
   two lanes for DP and retain SuperSpeed. The PHY handles orientation
   so the link uses the identity lane map. Check source PLL lock before
   switching its clock. After TX clock readiness and enable, call
   `activate_dp` for lane power and DCC settings, then enable TX data.
   Repeat both operations when training falls back.
   Pass receiver drive requests to `drive`. On `leave_dp` the saved USB
   calibration is restored, including values present before driver tuning.
5. Suspend the USB link before arming wake assistance. Enable only the
   selected lines. Serialize the two HS vectors. Take a fresh
   `irq_handle` after each successful suspend, call `capture` on the
   selected line and queue its record. When clocks are available,
   `on_capture` completes the handoff on the same controller or discards
   a delayed record from a previous suspend interval. The synchronous
   `take_irq` / `on_irq` pair requires delivery within the same interval.
   Mask and synchronize external interrupts before `resume`,
   `cancel_suspend` or `stop`. Drain queued work before replacing the
   controller. A failed mask readback requires the line to remain
   externally masked until the hardware is reconciled.
6. Quiesce all consumers and finish `stop` after use or a cancelled
   sequence. Use the same monotonic clock. While `link_reset_pending`
   is set, `stop` finishes the original pulse and checks release before
   accessing the transceivers. An interrupted UTMI startup retains
   the minimum clock and ESE1 interval. A failed release readback
   keeps the clocks and mapping active for retry. `stop` also restores
   the two owned crossbar event enables after an interrupted request,
   preserving other sources.
   After permanent removal, guarantee isolation and drain interrupts
   before `release_removed` to relinquish votes without MMIO.
7. Once all HSI0 clients are idle, revoke access and power down the
   domain. Call `Rails::stop` last. Release also runs low, medium, high,
   then reports loss of power to the repeater. If cancelled, recover
   provider state and call `stop` again. An interrupted enable is
   recorded before awaiting the provider.

The driver bounds CR idle, ACK, SRAM, TCA and DP status handshakes and
reports timeouts. It masks only the two TCA events used by the request.
The USB RX gain update writes the low nibble of RX_EQ, preserving
attenuation. Gen2 overrides follow the LCSR defaults to preserve custom
settings on first boot. These choices address unchecked handshakes and
field overwrites in the reference sequences.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | no_std, unsafe forbidden, clippy, bare metal, wasm32 and docs |
| Dividers, drive, lane mapping, tune fields, wake sources and vote lifetimes | T3 | 6 Kani harnesses and 3 properties |
| USB and power | T2 | 14 scenarios including all clock and revision combinations, both orientations, posted and acknowledged SRAM, transient and stuck handshakes, resource unwind, interrupted link and eUSB resets and failed readbacks |
| DisplayPort | T2 | 4 scenarios covering four assignments, mixed mode, calibration restore, rate and lane fallback, timeout labels |
| Wake | T2 | 7 scenarios covering wake, disconnect, concurrent LFPS and HS vectors, stale snapshots, dropped masks, cancellation and failed handoffs |
| Integration | T2 | I²C repeater and HSI0 with the PMUCAL domain, both PMU isolation gates and S2MPG14 shared levels. Five HSI0 tests include failures, interruptions at all eight rail and notification steps and 24 interruption points around changes to all five PHY resources |
| Access boundary | T2 | 3 audits covering every mapping, cancellation and surprise removal at all 2,503 accesses through USB, DP, IRQ, resume and stop |
| Future placement | T1 | 1 Send test |

38 integration tests. Miri passed 32 cases after the reset and wake
changes, with four cases per property. The five HSI0 tests passed
under Miri separately. The full removal sweep ran natively. The Wasmtime example `exynos_usbdrd_wasm_demo`
runs USB, DP and a wake interrupt. Debug future sizes in bytes with
`NopHal`, `ZeroMmio` windows and a ready provider are 704 for start,
632 for enable_pipe, 488 for configure_dp, 472 for activate_dp,
456 for drive, 464 for leave_dp, 312 for suspend, 440 for resume and
248 for stop. HSI0 start and stop measure 312 and 184 bytes with
fixed providers.
The criterion benchmark builds. No timings have been recorded.

## Known gaps

Only the eUSB2 plus Synopsys combo layout is covered. The eUSB2 input
table supports 19.2, 20, 24, 26 and 48 MHz. DisplayPort uses the
19.2 MHz MPLL-B tables and 8b/10b signalling up to HBR3. DisplayPort
link training policy, USB PD mode negotiation, BIST, PMU access and
electrical calibration are external. The HSI0 sequence targets the
three-rail implementation. Older four-rail variants are outside scope. The simulator checks digital
sequencing and cannot validate analogue performance. No physical PHY
or Linux trace comparison has been used.
