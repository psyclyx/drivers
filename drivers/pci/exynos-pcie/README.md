# halos-exynos-pcie (`exynos_pcie`)

## Scope and sources

Samsung Exynos Gen3 DesignWare PCIe root complex. Each instance owns a
single x1 or x2 port, its PMA and PCS, the controller's MSI target and its
outbound and inbound translation units. It supplies `pci::ConfigSpace`
to the existing PCI subsystem.

| Linux source under `drivers/pci/controller/dwc` | Functionality |
|---|---|
| `pcie-exynos-rc.c`, `pcie-exynos-rc.h` and `pcie-exynos-common.h` | Provider sequencing, link training, shared configuration aperture, outbound memory, cache coherence, history, link power, separated MSI, recovery and sleep |
| `pcie-exynos-zuma-rc-cal.c` | Ordered Gen3 calibration, PMA and PCS overrides, PLL and clock recovery, P-state transitions and receiver eye scan |
| `pcie-designware.c` and `pcie-designware.h` | Unrolled address translation, upper limit and region enable readback |
| `pcie-designware-host.c` | Root port header, negotiated width and speed, MSI geometry |

## Layout

* `wire` covers range arithmetic and aligned message allocation.
  `regs` publishes ten audit maps for the independent register views.
* `ctrl` orders power and external votes. `phy` contains the 38.4 MHz
  reference sequence, both physical lane profiles, peer quirks,
  caller-supplied instruction assist and receiver measurements.
  `setup` configures the bridge and retries bounded link training.
* `atu` supplies narrow configuration reads and writes through DBI,
  CFG0 and CFG1. It handles memory translation and uses `pci::bar` for
  manual assignment. `irq` keeps allocation and masking local to one
  port and separates handler access from owner-side fault processing.
* `power` handles common clock and LTR settings, L1.1 and L1.2,
  independent client vetoes, software L1 exit, directed link changes,
  PME turn-off and retained or powered-off sleep.
* `model` provides independently timed analog and protocol effects,
  provider ordering checks, W1C state, faults and a downstream PCI
  hierarchy backed by `pci-model`.

## Integration

1. Map the local windows as ordered device memory. DBI includes DBI2
   and the unrolled iATU at offset `0x300000`. Supply native 8, 16 and
   32-bit accesses. Configure the physical port, link target, bus
   numbering, auxiliary clock and PERST# delay. Optional endpoint
   profiles select only IP-specific compatibility settings.
2. Provide the CPU address of the config viewport and the platform's
   outbound and inbound windows, their implemented counts and alignment.
   Reserve outbound zero for configuration. Keep the CPU and bus
   addresses distinct when translation is required. Inbound mappings
   require protection and IOMMU policy supplied by the caller.
3. Implement the bounded `async |resource, enable| -> bool` provider.
   Make requests idempotent. A rejection leaves the old state. An
   interrupted provider may have acted already. After cancellation
   `vote_status` is unknown for that request and `has` conservatively
   reports it held. Call `stop` with the same monotonic clock to
   reconcile and release all resources. If calibration or shutdown
   was interrupted, `stop` completes the active-low POWER pulse and
   any reset settling time before touching the link. It checks release
   before powering down the PHY. After the final PLL gate it waits out
   the remaining interval without accessing the PMA. Hold clocks and
   mappings through failed reset or gate readbacks until a successful
   retry or isolated removal.
   Assert endpoint reset in the pin provider, stabilize endpoint power and
   reference clocks before releasing it, and enforce its minimum
   assertion interval on retries. The PMU provider controls isolation
   and the per-port override. `phy::Pmu` accepts a host-selected PMU
   register and a `syscon::Syscon`, including firmware-mediated access.
   Choose one isolation owner. Where a shared gate controls bit 0,
   use only `calibrated` for bit 10. Retry or roll back uncertain
   updates before returning a refusal. Route all interrupts before acknowledging
   `Irq` and mask and synchronize them before releasing it.
4. Use `park` to power down an idle port at handoff or `start` for a
   live connection. Serialise every user of `bus()` since the target
   selector is shared. Set up `pci::Controller` with matching bus numbers
   and PCI address windows. Call `bring_up` and translate BAR addresses
   through `memory`. For a quiescent direct function `assign_bar` also
   handles a caller-selected address. `set_window` changes one
   translation after affected traffic has stopped. Use prefetchable
   BARs above 4 GiB. Keep bridge windows under a single owner.
5. With integrated MSI, reserve a mapped doorbell address reachable by
   the endpoint. Allocate an aligned lease with `allocate_msi` or use
   `reserve_msi` for fixed data values. Program the endpoint using
   `MsiRange::message`, then unmask through `mask_msi`. Serialize
   allocation and mask updates with handlers on that port. Leases
   belong to their issuing controller. Use `take_irq` for the main
   wire and `take_bank` for each split wire. A split MSI wake leaves the
   bank interrupt pending. Dispatch only the returned vectors.
   For deferred work take a fresh `irq_handle` after training and after
   assigning ranges. Queue `capture` or `capture_bank` and pass each
   record to `on_capture` with all live ranges being serviced. This
   returns only vectors whose lease already existed at handle creation.
   Delayed captures after recovery or power-off restart are discarded.
   The configuration viewport and port must identify this root within
   the calling context. Discard outstanding work before replacing the
   controller object.
   Destination, mask and enable writes are read back, including
   full-width banks whose legitimate values can equal all ones.
   Before releasing a range, stop the source and synchronize the
   handler. `try_release_msi` returns the range on failure for retry.
   Keep the source quiescent until release or shutdown completes.
6. Forward snapshots through `on_irq`. On a fault fence DMA and stop
   the children, then call `recover`. Power cycling replays translations
   and interrupt leases. Restore endpoint and any caller-managed bridge
   configuration, then reapply idle policy. Explicit `stop` invalidates
   leases and resets dynamic settings.
7. Apply `set_link_power` with both ends in D0. Use `block_l1` to
   combine independent client requirements. Service pending vectors
   and pending link or legacy events before retained sleep. Keep the
   parent masked until interrupt and wake enables are verified. Use
   `training_target` to request a different
   generation and width before cold start or powered-off resume.
   Power-off sleep performs PME and L2 handoff
   and reports a missing acknowledgement even after power removal.
   Retry `stop` after failed votes. On permanent removal, isolate the
   device first and use `release_removed` for software cleanup.

## Optional auxiliary PHY

For hardware with an unused single-lane block sharing clocks with a
root port, [`phy::Auxiliary`](src/phy/auxiliary.rs) follows
`exynos_pcie_ch2_phy_disable`. Supply the auxiliary PMA window, a word
mapped directly at its PLL gating register, and its PMU control register.
Keep the parent clocks enabled and ensure the lane is idle. During root
port parking the PHY clock release callback can call `Auxiliary::park`
before shutting clocks down. This opens the bypass, powers down the lane
and common PLL, gates the external PLL and restores isolation. On
cancellation repeat `park` with clocks held and the same clock source,
or `isolate` after containing the hardware. An interrupted gate wait
resumes at its original deadline and skips further lane programming. `Isolated` confirms the gate only. `Parked` confirms the
whole sequence. Keep the clocks available until isolation succeeds.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Whole crate | T0 | no_std, unsafe forbidden, clippy, bare metal, wasm32 and docs |
| Arithmetic | T3 | 6 Kani harnesses and 4 property tests for ranges, allocation, messages and history |
| Training and PHY | T2 | 22 tests covering POWER reset and PLL gate interruption, failed edge readbacks, lane variants, peer quirks, eye measurements, retries, timeouts, 128 interrupted provider boundaries, auxiliary shutdown with PMU monitor errors, removal at 15 auxiliary accesses and refused providers |
| Bus and mapping | T2 | 7 tests covering nonzero bus numbers, switches, 64-bit BARs, dynamic inbound and outbound windows, and PCI enumeration through endpoint MSI enable |
| Interrupts | T2 | 15 tests including distinct ports with the same MSI address, deferred route identity through reassignment and retrain, split routes and wake, full-width banks, edge rearming, masked pending bits, dropped enables and retryable release |
| Link power | T2 | 9 tests covering cold generation and width selection, substates, vetoes, directed changes, retained and cold sleep, wake failures and PME |
| Boundaries | T2 | 2 tests for per-window audit and removal at all 715 MMIO accesses |
| Future placement | T1 | 1 Send test |

The initial Miri run passed 52 driver tests with four cases per property.
After adding the reset state, Miri passed all 38 cases for startup,
power, resets, auxiliary parking, address translation, register
auditing and future placement. The quadratic every-access removal
sweep ran natively.

Run `exynos_pcie_wasm_demo` in Wasmtime for a synthetic translated BAR,
MSI, L1 exit and retained sleep. Debug future sizes with `NopHal`,
`ZeroMmio` and a ready provider are 824 bytes for start, 848 for
recover, 560 for set_window, 576 for eye, 320 for change_link, 328 for
exit_l1, 616 for suspend, 840 for resume, 616 for stop and 264 for auxiliary parking. The criterion
benchmark builds. No timings have been recorded.

## Known gaps

The port recipe targets the 38.4 MHz Gen3 PMA with unrolled iATU and
upper-limit registers. The controller tracks up to eight regions per
direction and eight banks of 32 messages. No PCI I/O-port translation
or endpoint-mode controller. The optional instruction-assist program
and its addresses remain with the caller. Vendor link-power profiles
assume one directly connected function with the selected layout. Use
the generic PCI core for hierarchy policy and endpoint state restore.
The model exercises register and request ordering and synthetic
receiver errors. Physical training margins, actual wake latency and
interoperability with hardware have not been measured.
