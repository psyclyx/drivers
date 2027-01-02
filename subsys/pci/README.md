# halos-pci

A pure, verified, `no_std` PCI / PCI Express core: what Linux's
`drivers/pci` knows about finding functions, numbering buses, sizing and
placing BARs and bridge windows, and running the PCIe port services
(AER, hotplug, ASPM, DPC, PTM), without the kernel's device model,
resource tree or port-service framework. Zero dependencies beyond
`halos-hw`, `#![forbid(unsafe_code)]`, no allocation.

## Scope

* **Configuration access**: a bus-level `ConfigSpace` trait (ECAM, `0xCF8`,
  a hypercall: the caller's), `Ecam` over any `Mmio`, and
  `FunctionConfig`, the per-function `hw::PciConfig` every driver in
  this workspace takes.
* **Enumeration** (`probe.c`): the depth-first scan with Linux's bus
  numbering (sane firmware numbers kept, `pcibios_assign_all_busses()`,
  the hotplug bus reserve, the subordinate fix-up), Configuration RRS
  waits, multi-function and ARI-aware function iteration, header and class
  checks, BAR and ROM sizing with decode disabled (`__pci_read_base()`,
  `pci_size()`), capability and extended-capability walks,
  `pci_cfg_space_size()`, PCIe port-type correction, bridge window
  probing, and quirks (`quirks.c`: `PCI_DEV_FLAGS_*` at Linux's bit
  numbers and the `pci_dev`/bus fields acted on, applied once at
  enumeration; the AMD/JMicron SATA and NVIDIA HDA configuration fixups
  before a header is read; MSI ruled out below a bridge or chipset-wide;
  see "Chipset quirks").
* **Resource assignment** (`setup-bus.c`, `setup-res.c`): bridge window
  sizing (`pbus_size_mem()`/`pbus_size_io()`, `calculate_head_align()`,
  hotplug reserves), window selection (`pbus_select_window_for_type()`
  with the root-bus fallbacks), first-fit placement in descending
  alignment, the 4 GiB limit for 32-bit resources, claiming a firmware
  layout and completing it, programming BARs/ROMs/windows in
  `__pci_setup_bridge()` order, enabling bridges, and the hotplug
  rescan-and-assign below one bridge.
* **Per-function services** (`device`, `msi`, `dpc`, `sriov`): command
  register, FLR and AF FLR (`pcie_flr()`, `pci_dev_wait()`), PM states and
  `pci_pm_reset()`, link wait and retrain, secondary bus reset and the wait
  for the bus behind, MPS/MRRS, AER device and root-port reporting,
  ACS, ARI forwarding, PTM, MSI (multi-message, per-vector masks) and
  MSI-X (`msix_capability_init()` order, through `hw::MsixTable`),
  DPC enable/decode/recovery, SR-IOV routing ids, page size, VF
  enable/disable.
* **ASPM / L1SS** (`pcie/aspm.c`): capability and state reads, the L1.2
  timing (`aspm_calc_l12_info()`), the enable/disable order for a link.
* **Native hotplug** (`pciehp`): the slot state machine as pure data
  (`wire::hotplug::Slot`) and the register half (`SlotPort`: slot
  commands with the command-completed handshake, power, indicators, event
  acknowledgement, link check, enable/disable slot).
* **Codecs** (`wire`): everything above that is arithmetic, usable alone
  (a fuzzer, an `lspci -xxxx` reader, the model).

### Linux files covered

`drivers/pci/probe.c`, `setup-bus.c`, `setup-res.c`, `pci.c`, `pci.h`,
`access.c`, `iov.c`, `quirks.c` (the rows audited under "Chipset
quirks"), `msi/msi.c`,
`pcie/aer.c`, `pcie/aspm.c`, `pcie/dpc.c`, `pcie/ptm.c`,
`hotplug/pciehp_hpc.c`, `hotplug/pciehp_ctrl.c`;
`include/uapi/linux/pci_regs.h` (every register name in `regs`).

## Layout and ownership

| Module | Contents |
|--------|----------|
| `regs` | `pci_regs.h` offsets and bits (the PCIe capability register offsets re-exported from `hw::pci::pcie`), `bitfield!` types, and the type 0 / type 1 headers as ECAM register maps (`ECAM`, `ECAM_BRIDGE`) for `probe::decode` and the fence auditor |
| `wire` | pure codecs: BAR sizing, bridge windows, bus numbers, link/MPS, MSI, PM rules, AER decode and names, ASPM latencies and L1.2 timing, hotplug state machine, DPC reasons, SR-IOV routing, PTM/ACS/ARI |
| `bus`, `header`, `caps` | `Bdf`, `ConfigSpace`, `Ecam`, `FunctionConfig`; the common header; capability walks; `PcieCap` with `pcie_capability_*()`'s rules |
| `bar`, `bridge` | BAR sizing/programming and bridge window/bus/reset programming over one `PciConfig` |
| `enumerate`, `topology` | the scan into a caller-sized `Topology<N>`; `rescan_bridge` |
| `assign` | pure planning (`size_bridges`, `assign`, `assign_below`, `release`) and `program` |
| `ctrl` | `Controller` (one host bridge), `Config`, `Timeouts::LINUX` (`hw::Bound`s, the three doubling `hw::wait::Backoff`s Linux uses for RRS, reset readiness and pending transactions, and fixed delays) |
| `device`, `msi`, `dpc`, `sriov`, `aspm`, `hotplug` | per-function, per-link and per-slot services |
| `intx` | the route of the pins of an Intel chipset's device 31: `chipset` (by the bridge at 0:31.0), `Chipset::route` (where the register is), `input` (which input of the I/O APIC) |
| `quirks` | `Quirks` (`hw::flags!`, `u64`: Linux's `PCI_DEV_FLAGS_*` bits, then the `pci_dev`/bus fields), the id table `PCI_QUIRKS`/`pci_quirks(PciId)`, the class table `CLASS_QUIRKS` (vendor, device, class), `quirks_for(PciKey)`, `function_quirks(&impl PciConfig)` (adds the register-, revision- and port-type-keyed fixups), `header_fixups` (configuration rewrites before the header is read), `class_override`, `topology_quirks` (MSI below a bridge / everywhere, the SB700 erratum), `dma_alias`; resolved once at enumeration, never changed after |
| `error` | the `hw::errors!` vocabulary: `Wait` (what a timeout was for, including `Ready(Reset)` for `pci_dev_wait()`), `Invalid`, `Unsupported`, `Fault` (link down, power fault, latch open, refused power state, BAR mismatch, inconsistent SR-IOV capability); `Error = hw::Error<Vocab>` |

The caller owns the `Controller` (immutable), the `Topology<N>` (the
device table: enumeration fills it, assignment plans in it), one
`SlotPort` + `Slot` per hotplug slot, and the MSI messages and mapped
MSI-X tables. `Device` handles hold no state. There is no lock, atomic or
interior mutability; configuration access to one function is the
caller's to serialise.

The shared driver shape, adapted to a bus core: `Controller::new(space,
Config)` touches nothing; `Config::new(root_bus, max_bus, apertures)`
fills Linux's defaults (there is no `Config::for_pci`: a host bridge is
not a PCI function keyed in a table; the per-function quirk lookup is
`quirks::quirks_for(PciKey)`). Every bound and fixed delay is in
`Timeouts` (`LINUX`: 60 s RRS and reset readiness polled 1, 2, 4 ... ms,
700 ms for pending transactions polled 100, 200, 400 ms, 100 ms after
FLR (250 ms more for `FLR_DELAY_250MS`), 10 ms/200 µs around D3hot/D2
(20 ms for `D3HOT_DELAY_20MS`), 2 ms `Trst`, 100 ms link settle, 1 s
link and slot command, 1.25 s presence, 1 s DPC `RP_BUSY`, 100 ms after
VF enable, 1 s after VF disable).

Three contexts: the control context owns the `Controller`, the
`Topology` and each `SlotPort`; the interrupt context holds a
`SlotIrq` per slot (`SlotPort::irq_handle`) and a copy of each port's
`Device`, and calls `take_irq` on them (read and acknowledge, no `hal`,
so no logging); a PCI core has no data path. Control futures are `Send`
when the caller's configuration space and `hal` are (unit test
`control_futures_are_send_and_small`); sizes in a debug build:
`Controller::bring_up` 1288 B, `Device::flr` 408 B (272 B before its waits moved from the
private back-off loop to `hw::wait::backoff` in cohesion pass 4 Phase 5).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `Timeouts::LINUX` back-offs, `regs::ECAM` | T3 | Kani: run through `hw::wait::Backoff` as `wait::Paced` runs it, RRS and reset readiness look at most 17 times and pending transactions at most 4 (Linux's 0/100/300/700 ms), exactly that many with the last on the bound when woken on time; the polling loop itself is `hw::wait`'s (proved there); the ECAM maps resolve every header offset within its own function |
| `wire` codecs | T3 | 16 proptests against models; Kani: BAR and ROM sizing round trips over every kind/size/address, bridge mem/pref/IO windows, bus numbers, MSI multiple/mask, MPS, supported speeds, SR-IOV routing ids and page size, L1.2 threshold, ASPM state rules, DPC reasons, hotplug ISR and "no event overflows `Actions`" |
| `bus` | T3 | unit tests; Kani: `Bdf` routing id / ECAM offset injective and inverse |
| `assign` | T3 | unit + proptests; Kani: first-fit allocator results inside the window, aligned, disjoint (3 symbolic requests), the 32-bit limit, host window choice by type; random-hierarchy property test (below) |
| `enumerate`, `bar`, `bridge` | T2 | scenario tests against the model, decode-off ordering asserted on the access trace |
| `device`, `msi`, `dpc`, `sriov`, `aspm`, `hotplug` | T2 | scenario tests with fault injection: FLR (slow, never-ready, quirked), PM (refused state, wrong-way transition, D3hot→D0 reset), MSI/MSI-X order on the trace, link retrain stuck, secondary bus reset, AER correctable/non-fatal/fatal with root source ids, DPC trigger and recovery, hotplug insert/surprise removal/attention button/command hang/no link, SR-IOV limits, gone functions |
| removal | T2 | `tests/audit.rs`: the ECAM window and the MSI-X table go all ones after `k` accesses (one `probe::fault::Removal` shared by both `probe::Faulty` wrappers, under `Sim::run_within`) for every `k` of a clean bring-up plus an NVMe driver's attach (D0, decode, bus master, MSI-X, AER), and of a hotplug port's attach/notify/power cycle: every step that read all ones returns `Error::Gone`, enumeration never records a function or BAR that is not there, nothing panics or outlives a 600 s virtual-time guard. The core does no DMA, so `probe::audit::{fences, sync}` are asserted trivially clean |
| whole core | T2 | `random_hierarchies`: random trees of switches and endpoints (random BAR kinds and sizes) are found completely at the routing ids the model gives them; every BAR aligned, below 4 GiB when 32-bit, nested in its bridges' windows, endpoint BARs disjoint (run with 3000 cases while developing) |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, builds for `wasm32-unknown-unknown` and `x86_64-unknown-none` |

Counts: 84 unit tests (16 of them proptests), 58 scenario tests plus the
random-hierarchy property test (19 of them the chipset quirks in
`tests/quirks.rs`, wave 9), 27 Kani harnesses (all pass:
`scripts/kani.sh -p halos-pci`; new in wave 9: `quirk_jmicron_ata()`'s
rewrite keeps firmware's other bits, a DMA alias is always another
function of the same slot; new in cohesion pass 4: Linux's three
back-offs look as often as Linux under `hw::wait::Backoff`, the ECAM maps
resolve every header offset within its own function). Miri
(`MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-pci`): the 81 unit
tests are clean, re-run in cohesion pass 4 Phase 5 (659 s), and so are the
four non-sweep `tests/audit.rs` tests (345 s); the other scenario tests
and the removal sweeps were clean before the pass and were not re-run
(they take hours under Miri).

QEMU (`scripts/qemu-run.sh`, feature `pci`): `pci_port_services` runs on
the `virt` machine with a `pcie-root-port` and a `pci-testdev` behind it:
halos-pci enumerates the real hierarchy keeping the harness's layout and
finds every function and BAR the harness placed, reads the link, decodes
the slot, runs slot commands through QEMU's command-completed handshake,
enables AER root reporting and ACS, programs MSI-X through the root
port's own table, and resets the secondary bus (the test device's BAR0
reads zero after, and is reprogrammed).

## Chipset quirks

The wave 9 audit of Linux's chipset-level quirks against this workspace:
each Linux fixup that matters to enumeration or to a device driven here,
where it lives, or why it does not apply. Everything is decided once at
enumeration (`halos-pci`) or attach (the drivers); nothing changes a
quirk set afterwards. Tests: `subsys/pci/tests/quirks.rs`,
`drivers/usb/xhci/tests/pci.rs`, `drivers/storage/ahci/tests/chipset.rs`.

### `drivers/pci/quirks.c` (here, `halos-pci`)

| Linux | Here |
|-------|------|
| `quirk_mmio_always_on()` (host bridges), `quirk_p64h2_1k_io()` | `Quirks::MMIO_ALWAYS_ON` (BAR sizing keeps decode on), `IO_WINDOW_1K` (bridge I/O granularity) |
| `quirk_no_flr()`, `quirk_no_flr_snet()` (revision 1), `quirk_no_bus_reset()`, `quirk_nvidia_no_bus_reset()` (`0x2340` mask), `quirk_no_pm_reset()` (+ ATI VGA class) | `NO_FLR_RESET`, `NO_BUS_RESET`, `NO_PM_RESET`: `Device::has_flr`/`flr`/`af_flr`/`pm_reset` refuse |
| `quirk_no_msi()`, `quirk_pcie_mch()` (+ HiSilicon class row), `quirk_pcie_pxh()`, `quirk_al_msi_disable()`, `pci_quirk_nvidia_tegra_disable_rp_msi()`, `quirk_fsl_no_msi()` (root ports), `quirk_thunderbolt_hotplug_msi()` (pciehp ports, Cactus Ridge ≤ rev 1), `pci_fixup_no_msi_no_pme()` (MSI half) | `NO_MSI`: `msi_enable`/`msix_enable` return `Unsupported::MsiQuirk`; `Device::msi_allowed()` |
| `quirk_disable_msi()` (AMD-8131, VIA, ATI, RDC bridges: `PCI_BUS_FLAGS_NO_MSI`), `quirk_amd_780_apc_msi()` (APC bridge at 1.0 beside an AMD 780 host bridge) | `NO_MSI_BELOW` on the bridge; `topology_quirks` gives every function on its buses `NO_MSI` (`pci_msi_supported()`'s bus walk) |
| `quirk_disable_all_msi()` (ServerWorks GCNB-LE, RS400/RS480, VIA VT3336/3351/3364/8380, SiS 761, Samsung `a5e3`) | `NO_MSI_ALL`; `topology_quirks` gives every function `NO_MSI` (`pci_no_msi()`) |
| `quirk_msi_intx_disable_bug()` (tg3 5714/5715/5780 and S parts, ATI `4373`-`4375`, Attansic), `_ati_bug()` (SB700 SATA/USB when the SMBus revision is 0x30..0x3a), `_qca_bug()` (revision < 0x18) | `MSI_INTX_DISABLE_BUG`: MSI/MSI-X enable/disable leave `PCI_COMMAND_INTX_DISABLE` alone (`pci_intx_for_msi()`); the SB700 rule in `topology_quirks` |
| `quirk_broken_intx_masking()` (Chelsio, RT2800, Ceton, 20K2, RTL8169, i40e XL710/X710 family) | `BROKEN_INTX_MASKING`: `Device::intx_mask_supported()` is false |
| `quirk_no_ata_d3()` (ServerWorks, ATI, ALi, VIA IDE class), `quirk_plx_pex_no_d3()` (PEX 8532/8533/8548 downstream ports) | `NO_D3`: `set_power_state(D3hot)` refuses |
| `quirk_remove_d3hot_delay()` (C600, Lynxpoint-H, Cherrytrail), `quirk_ryzen_xhci_d3hot()` (AMD `15e0`/`15e1`/`1639` xHCI) | `NO_D3HOT_DELAY`, `D3HOT_DELAY_20MS`: `Device::d3hot_delay()` (`Timeouts::d3hot_quirk`, 20 ms) in `set_power_state` and `pm_reset` |
| `quirk_disable_aspm_l0s()` (82575/82598 family, RTS525A), `quirk_disable_aspm_l0s_l1()` (ASM1083/1085, Freescale, PA Semi, HiSilicon) | `ASPM_NO_L0S`, `ASPM_NO_L1`: `aspm::read`/`configure` mask that end's `LNKCAP` (`pcie_aspm_remove_cap()`) |
| `quirk_enable_clear_retrain_link()` (Pericom PI7C9X110/111SL/130) | `CLEAR_RETRAIN_LINK`: `retrain_link` clears `LNKCTL.RL` again |
| `quirk_dma_func0_alias()` (Ricoh, Glenfly), `quirk_dma_func1_alias()` (Marvell 88SE91xx/92xx SATA, HighPoint, JMB388, Plextor M6E) | `DMA_ALIAS_FN0`/`FN1`: `quirks::dma_alias` / `Function::dma_alias()` for the IOMMU's mapping |
| `pci_dev_reset_methods[]`: `delay_250ms_after_flr()` (Intel 750/`0a54`, Solidigm `f1ac`), `nvme_disable_and_flr()` (Samsung SM961) | `FLR_DELAY_250MS`: `Device::flr` waits `Timeouts::flr_quirk` more; `NVME_DISABLE_BEFORE_FLR`: flagged, the caller disables the controller with `halos-nvme` before `flr` (halos-pci does not map BARs) |
| `rom_bar_overlap_defect()` (I210/I211) | `ROM_BAR_OVERLAP`: `program` writes the disabled ROM BAR anyway |
| `quirk_brcm_5719_limit_mrrs()` (BCM5719 A0, `0xf4` = `0x05719000`) | `MRRS_2048`: `Device::enable` cuts MRRS above 2048 |
| `quirk_amd_ide_mode()` (SB600/SB700/SB800/Hudson-2/`7900` SATA in IDE mode) | `header_fixups`: class switched to AHCI through the 0x40 unlock bit before the header is read (class-early fixups still see the IDE class, as in Linux) |
| `quirk_jmicron_ata()` (JMB360-369 function 0) | `header_fixups` + `jmicron_conf` (Kani-proved): AHCI on fn 0, IDE on fn 1 where there is PATA |
| `quirk_nvidia_hda()` (GeForce 320M and later) | `header_fixups`: 0x488 bit 25, so the HDA function is found |
| `quirk_amd_dwc_class()` (AMD NL/VanGogh USB) | `class_override`: recorded as `0x0c03fe` so a DWC3 driver, not xHCI, binds it |
| `quirk_usb_early_handoff()` (class-final, every USB controller) | the xHCI part is `halos-xhci`'s `bios_handoff`, below; no UHCI/OHCI/EHCI driver here |
| `quirk_fixed_dma_alias()` (Adaptec 3405/3805), `quirk_use_pcie_bridge_dma_alias()`, `quirk_pex_vca_alias()`, `quirk_mic_x200_dma_alias()`, NTB aliases, `quirk_aspeed_pci_bridge_no_alias()` | not landed: no device in this workspace, and the requester-id alias walk through bridges is the IOMMU caller's |
| ACS: `pci_dev_acs_enabled[]` (`pci_quirk_*_acs`), `pci_dev_specific_enable_acs()`, `pci_fixup_pericom_acs_store_forward()`, IDT ACS SV erratum | not applicable: IOMMU groups are not computed here; `Device::enable_acs` programs the standard capability |
| `quirk_amd_harvest_no_ats()`, `quirk_intel_e2000_no_ats()`, `quirk_no_ats()` | not applicable: ATS/PRI/PASID are not implemented |
| `quirk_relaxedordering_disable()` | not applicable: halos-pci never configures Relaxed Ordering (`DEVCTL.RELAX_EN` keeps its value), and Linux's rows are class-keyed on `PCI_CLASS_NOT_DEFINED` |
| `quirk_no_ext_tags()` | not applicable: halos-pci does not enable Extended Tags |
| `aspm_l1_acceptable_latency()` | not applicable: `aspm` does not apply the acceptable-latency check the override relaxes |
| `dpc_log_size()` | not applicable: `dpc` does not read the RP PIO log (`wire::dpc::rp_pio_log_size` is the caller's, and reports size 0 as `None`) |
| `fixup_mpss_256()` (Solarflare), `quirk_intel_qat_vf_cap()`, `quirk_cavium_sriov_rnm_link()`, `quirk_nfp6000()`, `quirk_huawei_pcie_sva()`, `quirk_chelsio_*`, `quirk_intel_ntb()`, Switchtec, `quirk_tw686x_class()`, `fixup_ti816x_class()`, `apex_pci_fixup_class()`, `quirk_synopsys_haps()`, `of_pci_make_dev_node()` | not applicable: devices not driven here |
| `quirk_no_imm_ready()` | not applicable: Immediate Readiness is never trusted (every reset waits) |
| PME/runtime PM: `quirk_intel_pcie_pm()`, `pci_fixup_no_d0_pme()` (ASM2142), `pci_fixup_no_msi_no_pme()` (PME half), `quirk_nvidia_hda_pm()`, `pci_fixup_d3cold_delay_1sec()`, `quirk_radeon_pm()`, `quirk_gpu_hda()`/`quirk_gpu_usb*()` device links | not applicable: PME and runtime PM policy are the caller's (`pme_enable` is explicit) |
| AER: `quirk_no_aer_anfe()`, `pci_mask_replay_timer_timeout()`, `vtd_mask_spec_errors()`, `quirk_nvidia_ck804_pcie_aer_ext_cap()`, `quirk_intel_mc_errata()` | not landed: server/legacy root complexes not in this workspace's targets; AER masks are the caller's |
| HyperTransport MSI: `quirk_msi_ht_cap()`, `quirk_nvidia_ck804_msi_ht_cap()`, `nv_msi_ht_cap_quirk_*()`, `ht_enable_msi_mapping()`; DMI: `nvenet_msi_disable()` | not landed: the HyperTransport capability is not walked; no DMI |
| Interrupt routing: `quirk_reroute_to_boot_interrupts_intel()`, `quirk_disable_*_boot_interrupt()`, IOAPIC quirks, `nvbridge_check_legacy_irq_routing()`, `quirk_via_vt8237_bypass_apic_deassert()`, `quirk_e100_interrupt()`, `disable_igfx_irq()` | not applicable: interrupt routing is the platform's |
| `pci_dev_reset_methods[]`: `reset_intel_82599_sfp_virtfn()`, `reset_ivb_igd()`, `reset_chelsio_generic_dev()`, `reset_hinic_vf_dev()`, `reset_qualcomm_wlan()`/`_modem()` | not landed: device-register resets belong to those drivers (VFs are not enumerated here) |
| Ricoh `ricoh_mmc_fixup_*()` (hide the proprietary MMC function so SDHCI takes cards) | not landed (gap): only with `CONFIG_MMC_RICOH_MMC`; `halos-sdhci` binds the SDHCI function either way |
| Legacy PCI/ISA and LPC: `quirk_natoma()`, `quirk_triton()`, `quirk_passive_release()`, `quirk_isa_dma_hangs()`, `quirk_vialatency()`, `quirk_via_*`, `quirk_amd_ordering()`, `quirk_amd_8131_mmrbc()`, `quirk_mediagx_master()`, `quirk_alimagik()`, `quirk_nopcipci()`, `quirk_nopciamd()`, `quirk_disable_pxb()`, `quirk_cardbus_legacy()`, `quirk_s3_64M()`, `quirk_citrine()`, `quirk_dunord()`, `quirk_cs5536_vsa()`, `quirk_tigerpoint_bm_sts()`, `quirk_ati_exploding_mce()`, `quirk_svwks_csb5ide()`, `quirk_ide_samemode()`, `quirk_tc86c001_ide()`, `fixup_rev1_53c810()`, `quirk_eisa_bridge()`, `quirk_transparent_bridge()`, `quirk_hotplug_bridge()`, `quirk_extend_bar_to_page()`, `quirk_unhide_mch_dev6()`, `quirk_sis_*`, `asus_hides_*`, `quirk_*_acpi()`/`quirk_*_lpc()` (ICH/PIIX ACPI and GPIO I/O claims), `quirk_jmicron_async_suspend()` | not applicable: pre-PCIe chipsets, ISA-era I/O, async suspend; the ICH LPC ACPI/GPIO ranges matter only with `reassign = true`, where the caller's host I/O aperture must exclude them (q35's PMBASE sits below the 0x1000 the scenarios use) |

### `drivers/usb/host/pci-quirks.c` and `xhci-pci.c` (`halos-xhci`)

| Linux | Here |
|-------|------|
| `quirk_usb_handoff_xhci()`: USBLEGSUP handoff (1 s, forced on timeout), SMI disable and RW1C clear, TI TUSB73x0 / Renesas `0014` forced handoff, CNR wait, halt | `Controller::bios_handoff(hal, force)` |
| `usb_enable_intel_xhci_ports()` (EHCI→xHCI port switching, from the handoff and `xhci_pci_resume()`) | `Controller::init_pci` → `switch_intel_ports` (USB3PRM→PSSEN, USB2PRM→XUSB2PR, read back); `Config::intel_ehci_companion` stands for the Intel EHCI search; Sony VAIO `104d:90a8` skipped |
| `usb_asmedia_modifyflowcontrol()` (ASM1042A, after `xhci_reset()` and on resume) | `Controller::init_pci`, the poll as `Timeouts::asmedia_write` over `ConfigMmio` (0xff is `Gone`, a timeout is ignored as in Linux) |
| `XHCI_INTEL_HOST` 1 ms after HCRST | `Controller::reset`, `Timeouts::intel_reset_delay` |
| `xhci_pci_quirks()` id/revision rows | `quirks::PCI_QUIRKS` (`quirks_for(PciKey, hci_version)`) |
| AMD PLL (`usb_amd_quirk_pll*`, `XHCI_AMD_PLL_FIX`) | not implemented: isochronous only, and needs another function's SMBus/PM registers; the flag stays advisory |
| AMD prefetch (`sb800_prefetch()`), `usb_amd_hang_symptom_quirk()`, `usb_hcd_amd_remote_wakeup_quirk()` | not applicable: EHCI/OHCI only |
| `usb_amd_pt_check_port()` (`XHCI_U2_DISABLE_WAKE`), SSIC port unused | not implemented: suspend and remote wake are not implemented |
| `usb_disable_xhci_ports()` | not applicable: only when Linux is built without xHCI |
| `quirk_usb_early_handoff()` skips (Netlogic, Raspberry Pi 4 VL805) | the caller's (the RPi case needs the device tree) |

### `drivers/ata/ahci.c` and `libata-core.c` (`halos-ahci`)

| Linux | Here |
|-------|------|
| `ahci_pci_tbl[]` → `ahci_port_info[]`, the revision fixups (MCP65 A1/A2, SB800, Huawei) | `quirks::PCI_ID_TABLE`, `board_for`, `revision_fixups` → `Config::for_pci` |
| non-standard BARs (`AHCI_PCI_BAR_*`) | `quirks::abar_index` |
| ICH6/ICH6M combined mode (yield to `ata_piix`) | `Config::for_pci_function` returns `None` |
| `ahci_mcp89_apple_enable()` | `quirks::mcp89_apple::enable`, before the ABAR is used |
| `ahci_pci_save_initial_config()`: JMB361 one port, Marvell PATA mask | `quirks::port_map_fixup` in `Config::for_pci` |
| `ahci_pci_init_controller()`: Marvell PATA port interrupts | `Config::mv_pata_port`, in `Controller::reset` |
| `ahci_intel_pcs_quirk()` (after reset) | `Controller::init_pci` |
| `ahci_remap_check()` (Intel RST remapped NVMe → no MSI) | `Controller::detect` → `Detected::no_msi()` |
| `__ata_dev_quirks[]` with `ATA_QUIRK_NO_NCQ_ON_ATI` / `NO_LPM_ON_ATI_AND_AMD` (`ata_dev_check_adapter()`) | `quirks::dev_quirks`, applied in `ata_dev_configure` against the adapter's vendor |
| DMI-keyed (`ahci_sb600_enable_64bit`, `ahci_broken_*`, `ahci_gtf_filter_workaround`, `ahci_p5wdh_*`, `acer_sa5_271_workaround`) | not applicable: no DMI; a caller with DMI adjusts `Config` |
| `ahci_mv_irq_handler`, ThunderX handler, `ahci_avn_hardreset()` | not implemented (`halos-ahci` Known gaps) |

## Performance

`cargo bench -p halos-pci` (`benches/datapath.rs`, `NopHal` + `ArrayMmio` +
`HostDma`; one run on the authoring machine, before cohesion pass 4: these
numbers predate the pass and were not re-measured; enumeration now makes
one more configuration read per function found):

| Bench | Time |
|-------|------|
| `ecam_read32` (one config read through `Ecam`) | 1.55 ns |
| `find_ext_capability` (4th extended capability) | 11.7 ns |
| `msix_write_message` (retarget one vector: mask, 3 stores, unmask) | 2.2 ns |
| `scan_bus` (one bus, 4 functions, BAR sizing and capability walks) | 535 ns |
| `plan_resources` (size + assign a 30-function, 3-level hierarchy) | 83 µs |

Planning is quadratic in functions per bus (every bus pass walks the
table) by design: no allocation, and it runs once at boot or per hotplug.

## Integrating

```rust
let ecam = Ecam::with_len(ecam_mmio, ecam_len);
let pci = Controller::new(ecam, Config::new(0, max_bus, host_windows))?;
let mut topo = Topology::<64>::new();
pci.bring_up(&hal, &mut topo).await?;        // scan, assign, program, bridges on
for f in topo.iter() {
    let dev = pci.device(f);
    // bind by f.id() / f.header.class; map f.bar_mem(n)
    dev.enable(true, false);
    dev.set_master(true);
    // the function's driver takes pci.function(f.bdf) as its PciConfig
}
```

To keep a firmware layout, set `Config::reassign = false`: firmware's BARs
and windows are claimed and only what it left unassigned is placed (after
the last claimed address in each window). For hotplug, call
`SlotIrq::take_irq` from the port's interrupt (or poll
`SlotPort::take_irq`), feed the events to `wire::hotplug::Slot`, and carry out its `Action`s:
`enable_slot` → `enumerate::rescan_bridge` → `assign::assign_below` →
`Controller::program`; on removal, `Topology::remove_buses` and
`disable_slot`.

Quirks arrive with the topology: `f.quirks` is final after `bring_up` (or
`rescan_bridge`). A caller programming interrupts checks
`dev.msi_allowed()` before MSI/MSI-X and `dev.intx_mask_supported()`
before sharing a masked INTx line; an IOMMU caller maps `f.dma_alias()`
beside `f.bdf`; an NVMe caller disables the controller before `flr` when
`Quirks::NVME_DISABLE_BEFORE_FLR` is set. The USB and SATA chipset work
is in the drivers (`xhci::Controller::bios_handoff`/`init_pci`,
`ahci::Config::for_pci_function`, `ahci::quirks::mcp89_apple::enable`,
`ahci::Controller::init_pci`).

## Known gaps

* **Chipset quirks not landed** (see "Chipset quirks"): the Ricoh MMC
  hide, the bridge/fixed DMA aliases, ACS isolation quirks, the
  HyperTransport MSI mapping and the device-specific reset methods other
  than the FLR delay; `NVME_DISABLE_BEFORE_FLR` is a flag the caller acts
  on. `topology_quirks` runs over the whole topology after a scan or
  rescan, so a rescan below one bridge re-derives the MSI rules for all
  of it (they only ever add flags).
* **Deliberate deviations from Linux in cohesion pass 4**: the slot's
  command-completed interrupt (`CCIE`) is never enabled and the
  interrupt context never acknowledges `SLTSTA.CC`: `wait_command` polls
  it from the control context, so the two contexts never race over that
  RW1C bit (Linux sleeps on a wait queue its ISR wakes). A function that
  never leaves Configuration RRS during the scan is skipped (as Linux
  does), where halos-pci used to abort the scan with a timeout.
* `wire::hotplug::Slot`'s transitions are pure and take no `hal`, so
  they emit no `Event::Entered`; `SlotState` implements `Staged` for
  callers that report them.
* **Window sizing deviates from Linux in one place**: a bridge window's
  start alignment is the largest alignment inside it, not
  `calculate_head_align()`'s smaller value. With first-fit placement the
  head is not always filled the way Linux's formula assumes, and the
  window would then be too small; the property test found such trees.
  `calculate_head_align()` is still implemented and proved.
* No `pci=realloc` (optional sizes, release-and-retry); a resource that
  does not fit stays unassigned and is counted.
* With `reassign = false`, new resources go after the last claimed
  address of each window rather than into holes between firmware's
  ranges.
* A 64-bit non-prefetchable BAR on the root bus goes to the memory
  aperture (Linux may also match a 64-bit non-prefetchable host window,
  which `HostWindows` does not describe).
* Not modelled from Linux: ATS/PRI/PASID, VC, resizable BARs, Enhanced
  Allocation, VPD, DOE/IDE/TPH, link bandwidth notification, CardBus
  (headers are recognised and not enumerated), PCI-X, power-state
  restore (`pci_save_state()`: the caller's), the AER error-recovery
  ladder (`pcie_do_recovery()`: decisions are the caller's), RCEC
  association, `pciehp`'s in-band presence disable and `broken_cmd_compl`
  relaxation.
* SR-IOV: VFs are not enumerated (their vendor id reads all ones; build
  their `Function`s from `vf_bdf` and the PF), and VF BARs are not sized.
* The model does not materialise VFs, emulate MSI delivery, or ARI
  forwarding; QEMU covers enumeration, slot registers, MSI-X tables and
  bus reset but not hotplug insertion (no monitor in the harness).

## Removal findings (cohesion pass 4, Phase 4)

The surprise-removal sweep (`tests/audit.rs`) found three ways a function
leaving the bus came back as something other than `Gone`; each is fixed
with a regression test.

* **Phantom functions.** A function removed while `setup_function` read
  it was recorded from all-ones reads: no BARs, no capabilities,
  subsystem id `ffff:ffff`. Linux `pci_scan_device()` records it the same
  way and learns of the removal later. `scan_bus` now re-reads the
  vendor/device dword after setup and drops the function (logged) when
  it changed, so the topology only holds functions that answered for the
  whole of their setup.
* **`BarMismatch` for a departed function.** `program_bar`/`program_rom`
  reported a read-back of all ones as `Fault::BarMismatch` (Linux
  `pci_std_update_resource()`: "error updating"). No BAR or ROM BAR reads
  all ones (memory BARs have bit 0 clear, I/O BARs bit 1 reserved, the
  ROM bits 10:1 reserved), so it is now `Error::Gone`; for a 64-bit BAR,
  a high half reading all ones that was not written as all ones is too.
* **Silent `Ok` from MSI-X and AER setup.** `msix_enable` and
  `aer_enable_reporting` read-modify-wrote registers that read all ones
  and returned `Ok` (Linux `msix_capability_init()` and
  `pci_aer_clear_status()` do not check). The MSI-X control word (bits
  13:11 reserved), the AER status registers and `DEVCTL` (bit 15 reads
  zero) never read all ones on a present function; each now returns
  `Error::Gone` before writing, and `msix_enable`'s last control
  read-modify-write reports a function that left while the table was
  written.

The hotplug slot sweep found nothing: `SlotPort` already checked `SLTCAP`,
`SLTCTL` and `SLTSTA` for all ones.

## All-ones findings (cohesion pass 4, Phase 5)

Every remaining read-modify-write in `device.rs` and `msi.rs` now checks
the value it read, and the config-space register waits report `Gone`
through `hw::wait::bit` over `hw::pci::ConfigMmio`. Regression tests in
`tests/audit.rs`.

* **Command register.** `enable`, `set_master`, `intx` and `disable`
  wrote an all-ones `PCI_COMMAND` back with their bit changed (every
  decode, SERR# and INTx-disable on, should the function answer again)
  and returned as if they had worked (Linux `pci_enable_device()` and
  `pci_set_master()` do not check). Bits 15:11 are reserved, so all ones
  is now `Error::Gone` with nothing written; the four methods return
  `Result` (an API change: `enable` returns `Result<u16, Error>`).
* **The other read-modify-writes**: `DEVCTL` (MPS, MRRS, `BCR_FLR` in
  `flr`), `DEVCTL2.ARI`, `LNKCTL.RL`, `RTCTL`, `PCI_PM_CTRL`
  (`pme_enable`, `pm_reset`), `PCI_ACS_CTRL`, `PCI_PTM_CTRL`, the AER root
  status and command, and `PCI_MSI_FLAGS` (`msi_enable`, `msi_disable`)
  each have reserved bits; all ones is `Error::Gone` before any write.
  Before, `set_mps` on a departed function wrote `BCR_FLR`.
* **Waits.** `wait_for_link`/`retrain_link` (`LNKSTA`), the slot's
  command-completed wait (`SLTSTA.CC`) and DPC's `RP_BUSY` wait are
  `wait::bit` over `ConfigMmio`: a removed port is `Gone` at once and the
  `Event::Waited` says so. The DPC wait used to time out after its 1 s
  bound; the other two already returned `Gone` but reported the wait as
  `Ready`.

## Hotplug link check (wave 6)

`SlotPort::check_link` waited for `LNKSTA.DLLLA` and the presence wait for
`SLTSTA.PDS` through `wait::until` over `link_active()`/`card_present()`,
which read all ones as "not yet": a hotplug port that left the bus waited
out `Timeouts::link` (1 s) and reported `Fault::LinkDown`. Both waits are
`wait::bit` over `ConfigMmio` now, so all ones is `Gone` at once (the
presence timeout itself is still ignored, as `pcie_wait_for_presence()`
does), and the final `LNKSTA` read checks for all ones before decoding
`LT`/`NLW`. Regression test: `slot_link_check_on_a_departed_port_is_gone_at_once`
in `tests/audit.rs`. `enable_slot` already ended `Gone` (its `set_slot_off`
read `SLTCTL`), only a second later; the sweep could not see the difference.
