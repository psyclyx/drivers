# pure-pci

A pure, verified, `no_std` PCI / PCI Express core: what Linux's
`drivers/pci` knows about finding functions, numbering buses, sizing and
placing BARs and bridge windows, and running the PCIe port services
(AER, hotplug, ASPM, DPC, PTM), without the kernel's device model,
resource tree or port-service framework. Zero dependencies beyond
`pure-hw`, `#![forbid(unsafe_code)]`, no allocation.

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
  numbers, `mmio_always_on`, `io_window_1k`).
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
`access.c`, `iov.c`, `quirks.c` (the flag rows), `msi/msi.c`,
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
| `quirks` | `Quirks` (`hw::flags!`), the id table `pci_quirks(PciId)`, the class table `CLASS_QUIRKS`, `quirks_for(PciKey)`, and `function_quirks(&impl PciConfig)` (adds the one register-keyed fixup); resolved once per function at enumeration, never changed after |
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
FLR, 10 ms/200 µs around D3hot/D2, 2 ms `Trst`, 100 ms link settle, 1 s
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

Counts: 81 unit tests (16 of them proptests), 39 scenario tests plus the
random-hierarchy property test, 25 Kani harnesses (all pass:
`scripts/kani.sh -p pure-pci`; new in cohesion pass 4: Linux's three
back-offs look as often as Linux under `hw::wait::Backoff`, the ECAM maps
resolve every header offset within its own function). Miri
(`MIRIFLAGS=-Zmiri-disable-isolation miri test -p pure-pci`): the 81 unit
tests are clean, re-run in cohesion pass 4 Phase 5 (659 s), and so are the
four non-sweep `tests/audit.rs` tests (345 s); the other scenario tests
and the removal sweeps were clean before the pass and were not re-run
(they take hours under Miri).

QEMU (`scripts/qemu-run.sh`, feature `pci`): `pci_port_services` runs on
the `virt` machine with a `pcie-root-port` and a `pci-testdev` behind it:
pure-pci enumerates the real hierarchy keeping the harness's layout and
finds every function and BAR the harness placed, reads the link, decodes
the slot, runs slot commands through QEMU's command-completed handshake,
enables AER root reporting and ACS, programs MSI-X through the root
port's own table, and resets the secondary bus (the test device's BAR0
reads zero after, and is reprogrammed).

## Performance

`cargo bench -p pure-pci` (`benches/datapath.rs`, `NopHal` + `ArrayMmio` +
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

## Known gaps

* **Deliberate deviations from Linux in cohesion pass 4**: the slot's
  command-completed interrupt (`CCIE`) is never enabled and the
  interrupt context never acknowledges `SLTSTA.CC`: `wait_command` polls
  it from the control context, so the two contexts never race over that
  RW1C bit (Linux sleeps on a wait queue its ISR wakes). A function that
  never leaves Configuration RRS during the scan is skipped (as Linux
  does), where pure-pci used to abort the scan with a timeout.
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
