//! # halos-pci
//!
//! A pure, verified, `no_std` PCI / PCI Express core: the hardware
//! knowledge of Linux `drivers/pci` (`probe.c`, `setup-bus.c`,
//! `setup-res.c`, `pci.c`, `access.c`, `msi/msi.c`, `iov.c`, `quirks.c`)
//! and the PCIe port services (`pcie/aer.c`, `pcie/aspm.c`, `pcie/dpc.c`,
//! `pcie/ptm.c`, `hotplug/pciehp_*.c`), without the kernel. Enumeration,
//! BAR sizing, bus numbering, bridge window sizing and resource
//! assignment, capability walks, MSI/MSI-X programming, power states,
//! function-level reset, AER, native hotplug, ASPM/L1 PM Substates, DPC,
//! PTM/ACS/ARI and SR-IOV are taken from Linux and cited where used;
//! `struct pci_dev`, `struct pci_bus`, the device model, the resource
//! tree and the port-service driver framework are not.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | `include/uapi/linux/pci_regs.h`: offsets, bits, `bitfield!` types; the headers as ECAM register maps ([`regs::ECAM`], [`regs::ECAM_BRIDGE`]) for tracing |
//! | [`wire`] | pure codecs: BAR sizing reads, bridge windows, link/MPS arithmetic, MSI, PM rules, AER decode, ASPM latencies and L1.2 timing, hotplug state machine, DPC reasons, SR-IOV routing ids, PTM/ACS/ARI; usable alone |
//! | [`bus`] | [`Bdf`], the bus-level [`ConfigSpace`] trait, [`Ecam`], the per-function [`FunctionConfig`] |
//! | [`header`], [`caps`] | the common header, standard and extended capability walks, the PCIe capability with `pcie_capability_*()`'s rules |
//! | [`bar`], [`bridge`] | the BAR sizing protocol and BAR/window programming over a `PciConfig` |
//! | [`enumerate`], [`topology`] | the depth-first scan into a caller-sized [`Topology`] |
//! | [`assign`] | bridge window sizing and resource assignment (pure), then programming |
//! | [`ctrl`] | [`Controller`] (a host bridge), [`Config`], [`Timeouts`] |
//! | [`device`], [`msi`], [`dpc`], [`sriov`] | per-function services: command register, FLR, PM, link, MPS, AER, ACS/ARI/PTM, MSI/MSI-X, DPC, SR-IOV |
//! | [`aspm`] | one link's ASPM / L1SS configuration |
//! | [`hotplug`] | a slot's registers ([`SlotPort`](hotplug::SlotPort)); the decisions are [`wire::hotplug::Slot`] |
//! | [`intx`] | which input of the I/O APIC the interrupt pin of an Intel chipset's device 31 is, for its SMBus, which has no MSI |
//! | [`quirks`] | `quirks.c` as data: `PCI_DEV_FLAGS_*` and the `pci_dev`/bus fields this crate acts on as a `hw::flags!` set, id and class tables keyed on [`PciKey`](hw::PciKey), the configuration-space fixups run before a header is read (AMD/JMicron SATA into AHCI mode, NVIDIA HDA enable) and the topology-wide MSI rules; resolved once at enumeration (the audit is the README's "Chipset quirks") |
//! | [`error`] | the `hw::errors!` vocabulary: [`Wait`](error::Wait), [`Invalid`](error::Invalid), [`Unsupported`](error::Unsupported), [`Fault`](error::Fault) |
//!
//! ## Who owns what
//!
//! The caller implements [`ConfigSpace`] for its
//! configuration mechanism (or wraps an ECAM window's [`Mmio`](hw::Mmio)
//! in [`Ecam`]) and, for the control path, [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for time, waits and logging. Nothing here asks for `Barrier`: configuration space publishes no memory.
//! It owns:
//!
//! * one [`Controller`] per host bridge: the
//!   configuration space and the [`Config`] (bus range,
//!   apertures, policies, timeouts). Immutable; every method takes `&self`.
//! * the [`Topology<N>`](topology::Topology): a fixed-capacity table of
//!   every function found, with BARs, bridge windows, capability
//!   positions and quirks. Enumeration fills it, assignment plans
//!   addresses in it, programming writes it out; afterwards it is the
//!   kernel's device table.
//! * [`Device`] handles, made on demand from a
//!   `Function` and its `PciConfig`; they hold no state.
//! * one [`SlotPort`](hotplug::SlotPort) and one
//!   [`Slot`](wire::hotplug::Slot) per hotplug slot: the outstanding
//!   slot-command flag and the slot state machine.
//! * the interrupt controller's messages ([`hw::MsiMsg`]) and the
//!   mapped MSI-X tables ([`hw::MsixTable`]).
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Configuration space is shared
//! by everything on the segment: the caller serialises access to one
//! function (Linux's `pci_cfg_access_lock()`) and to the
//! `Topology` while it is being written. Different functions may be
//! driven from different contexts at once; their configuration spaces
//! are disjoint. A `SlotPort` is `&mut self` for every slot command, so a
//! slot is driven from one context at a time.
//!
//! Three contexts, as in every driver here:
//!
//! | Context | Owns | Calls |
//! |---------|------|-------|
//! | control | the `Controller`, the `Topology`, each `SlotPort` and `Slot` | the `async fn`s |
//! | irq | a [`SlotIrq`](hotplug::SlotIrq) per slot (from [`SlotPort::irq_handle`](hotplug::SlotPort::irq_handle)); a copy of the port's [`Device`] | [`SlotIrq::take_irq`](hotplug::SlotIrq::take_irq), [`Device::take_irq`](device::Device::take_irq) (AER + DPC): read and acknowledge, no `hal` |
//! | data | none: a PCI core has no data path | |
//!
//! The interrupt context never touches `SLTSTA.CC`: command completion
//! is polled by the slot's owner (and `CCIE` is never enabled), so a
//! slot command in flight and a hotplug interrupt cannot race.
//!
//! ## Waiting
//!
//! Every wait is an `async fn` whose only suspension is `Sleep::sleep`,
//! bounded by a [`Bound`](hw::Bound) or a delay in [`Timeouts`]
//! ([`LINUX`](ctrl::Timeouts::LINUX) holds Linux's values: 60 s for RRS
//! and reset readiness, 100 ms after FLR, 10 ms around D3hot, 1 s for a
//! link or a slot command). Register waits are `hw::wait::until` with a
//! [`Wait`](error::Wait) label; the three Linux polls with doubling sleeps
//! (RRS, reset readiness, pending transactions) are `hw::wait::backoff`
//! (or a `wait::Paced`) under a [`Backoff`](hw::wait::Backoff) in
//! [`Timeouts`]; a link-status wait is `hw::wait::bit` over
//! [`ConfigMmio`](hw::pci::ConfigMmio), so a port that left reports
//! `Gone` at once. Every wait reports `hw::Event::Waited`
//! to an observing caller, so nothing here logs its own timeouts.
//! Nothing waits without a bound.
//!
//! ## Lifecycle
//!
//! | Stage | Here |
//! |-------|------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (touches nothing); [`Device::new`](device::Device::new), [`SlotPort::new`](hotplug::SlotPort::new) |
//! | handoff | [`Controller::enumerate`](ctrl::Controller::enumerate) keeps firmware's sane bus numbers; `Config::reassign = false` keeps firmware's BARs and windows |
//! | reset | [`Device::flr`](device::Device::flr), [`af_flr`](device::Device::af_flr), [`pm_reset`](device::Device::pm_reset), [`secondary_bus_reset`](device::Device::secondary_bus_reset) + [`wait_for_secondary_bus`](device::Device::wait_for_secondary_bus) |
//! | configure | [`Controller::assign`](ctrl::Controller::assign) + [`program`](ctrl::Controller::program) (or [`bring_up`](ctrl::Controller::bring_up)); [`Device::msi_enable`](device::Device::msi_enable)/[`msix_enable`](device::Device::msix_enable); [`aspm::configure`]; [`Device::sriov_enable`](device::Device::sriov_enable) |
//! | start | [`Device::enable`](device::Device::enable) + [`set_master`](device::Device::set_master); [`SlotPort::enable_notification`](hotplug::SlotPort::enable_notification), [`Device::aer_root_enable`](device::Device::aer_root_enable), [`dpc_enable`](device::Device::dpc_enable) |
//! | stop | [`Device::disable`](device::Device::disable), [`msi_disable`](device::Device::msi_disable)/[`msix_disable`](device::Device::msix_disable), [`set_power_state`](device::Device::set_power_state)(D3hot); [`SlotPort::disable_slot`](hotplug::SlotPort::disable_slot) |
//! | recover | [`Device::take_aer_irq`](device::Device::take_aer_irq) + [`aer_report`](device::Device::aer_report)/[`aer_clear`](device::Device::aer_clear); [`take_dpc_irq`](device::Device::take_dpc_irq) + [`dpc_reset_link`](device::Device::dpc_reset_link); hotplug: [`SlotIrq::take_irq`](hotplug::SlotIrq::take_irq) → [`Slot`](wire::hotplug::Slot) → [`enable_slot`](hotplug::SlotPort::enable_slot) → [`enumerate::rescan_bridge`] → [`assign::assign_below`] |
//!
//! ## Wiring it into a kernel
//!
//! ```ignore
//! let ecam = Ecam::with_len(ecam_window, ecam_len);
//! let pci = Controller::new(ecam, Config::new(0, ecam.max_bus(), host_windows))?;
//! let mut topo = Topology::<64>::new();
//! pci.bring_up(&hal, &mut topo).await?;
//! for f in topo.iter() {
//!     // bind a driver by f.id() / f.header.class; map f.bar_mem(n);
//!     // pci.device(f).enable(true, false)?; pci.device(f).set_master(true)?;
//!     // the driver takes pci.function(f.bdf) as its `impl PciConfig`.
//! }
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "pci";

#[cfg(test)]
extern crate std;

pub mod aspm;
pub mod assign;
pub mod bar;
pub mod bridge;
pub mod bus;
pub mod caps;
pub mod ctrl;
pub mod device;
pub mod dpc;
pub mod enumerate;
pub mod error;
pub mod header;
pub mod hotplug;
pub mod intx;
pub mod msi;
pub mod quirks;
pub mod regs;
pub mod sriov;
pub mod topology;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use bus::{Bdf, ConfigSpace, Ecam, FunctionConfig};
pub use ctrl::{Config, Controller, Timeouts};
pub use device::Device;
pub use error::Error;
pub use quirks::Quirks;
pub use topology::{Function, Topology};
