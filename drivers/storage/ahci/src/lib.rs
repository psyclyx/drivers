//! # halos-ahci
//!
//! A pure, verified, `no_std` AHCI (SATA host controller) driver: the
//! hardware knowledge of Linux `drivers/ata/ahci.c`, `libahci.c` and the
//! libata core (`libata-core.c`, `libata-sata.c`, `libata-eh.c`), without
//! the kernel. Every register layout, initialisation ordering, timeout,
//! quirk and recovery decision is taken from Linux (and the AHCI 1.3.1,
//! SATA 3.x and ACS-3 specifications) and cited where it is used; nothing
//! of Linux's structure (the SCSI midlayer, `struct ata_port` and its
//! error-handler thread, `ata_queued_cmd` pools, workqueues) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the `hw::regs!` map `AHCI` (host block, port registers as 32-element arrays), `bitfield!` types |
//! | [`wire`] | command header / table / PRDT, FISes, task file, ATA command builders, IDENTIFY accessors; usable alone |
//! | [`port`] | the sync data path: one `Port` per SATA port, slots, issue, completion scan, error snapshot |
//! | [`ctrl`] | the async control path: HBA reset, port init, COMRESET, identification, recovery, link power management; the IRQ handle |
//! | [`quirks`] | Linux's HBA and device quirk tables as data (`hw::flags!`, `board_for` keyed on `PciKey`, the `CAP_MASKS` capability fixups) |
//! | [`error`] | the error types |
//!
//! ## Who owns what
//!
//! The caller implements the `halos-hw` effect traits: [`Mmio`](hw::Mmio)
//! over the HBA's ABAR, [`DmaBuffer`](hw::DmaBuffer) over memory the
//! HBA can reach, and [`Sleep`](hw::Sleep), [`Barrier`](hw::Barrier) and
//! [`Diag`](hw::Diag) for the clock, sleeping, barriers and diagnostics.
//! Each method asks for the narrowest of those: the data path
//! ([`Port::issue`](port::Port::issue), [`Port::completions`](port::Port::completions))
//! only `Barrier`, a wait `Sleep + Diag`, the IRQ handle nothing. Every mutable piece of driver state is a value
//! the caller owns and can protect however it likes:
//!
//! * one [`Controller<M>`](ctrl::Controller): the ABAR handle, the
//!   capability registers as fixed up by the quirks
//!   (`ahci_save_initial_config()`), the port map, the timeouts. Immutable
//!   after construction; all methods take `&self`. The HBA-level
//!   operations (handoff, reset, interrupt enable, `IS` dispatch) are here.
//! * one [`Port<M, D>`](port::Port) per implemented port: the command list,
//!   the received-FIS area and the command tables (caller-allocated
//!   `DmaBuffer`s), the in-flight slot masks, and a handle to the ABAR
//!   for its register block. The unit of exclusive access: whoever
//!   submits to a port owns it, and the control-path operations on the
//!   port (`init`, `hardreset`, `identify`, `recover`, `set_lpm`) take
//!   `&mut Port` too, so the type system keeps them off a port with
//!   commands in flight.
//! * the tag space: slots are a [`hw::tags::TagSet`], claimed with
//!   [`Port::reserve`](port::Port::reserve) and released when the
//!   completion is observed; the caller maps tags to its requests.
//!   [`Port::into_buffers`](port::Port::into_buffers) returns the port's
//!   memory.
//! * one [`IrqHandle<M>`](ctrl::IrqHandle) for the interrupt context: the
//!   ABAR and the port map, no driver state. Its
//!   [`take_irq`](ctrl::IrqHandle::take_irq) reads and acknowledges `IS`
//!   and every interrupting port's `PxIS` and returns them as a plain
//!   [`Irq`], so the interrupt is serviced even while a long
//!   control operation (a 10 s COMRESET, a 30 s IDENTIFY) holds the port.
//! * all payload memory, handed in as [`hw::Segment`]s per command;
//!   identify and log buffers, handed in as `DmaBuffer`s per call.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may:
//!
//! * use each `Port` from one context at a time: typically the CPU that
//!   owns it submits and its IRQ handler (or poll loop) reaps, with the
//!   caller's own exclusion between the two;
//! * use different `Port`s from different CPUs concurrently with no
//!   coordination: they share no state and touch disjoint register blocks
//!   (the one shared register, `IS`, is RW1C per port bit);
//! * share the `Controller` freely: it only reads its registers, and its
//!   few writes (`GHC.IE`, `IS` acknowledgement) are idempotent.
//!
//! Memory ordering is the driver's job: every `PxCI`/`PxSACT` write
//! issues the [`Fence::DmaWrite`](hw::Fence) Linux's `writel()`
//! implies after the command table and header are written, and every
//! read of the received-FIS area issues the `Fence::DmaRead` after the
//! `PxCI`/`PxSACT` observation. The caller only implements the fences.
//!
//! ## Waiting
//!
//! Data-path methods ([`Port::issue`](port::Port::issue),
//! [`Port::completions`](port::Port::completions),
//! [`Port::irq_status`](port::Port::irq_status)) never wait. Control-path
//! methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is a labelled
//! [`hw::wait`] (so an observing caller gets `Event::Waited` for each),
//! bounded by a [`ctrl::Timeouts`] value whose `LINUX` constant holds
//! Linux's numbers
//! (`ahci_reset_controller()` 1 s, `ahci_stop_engine()` 500 ms,
//! `sata_deb_timing_*`, `ATA_WAIT_AFTER_RESET`, `ata_eh_reset_timeouts[]`,
//! the internal command timeouts of `libata-eh.c`), and every retry count
//! is a [`ctrl::Retries`] value (`Retries::LINUX`).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in AHCI's and
//! libata's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_pci_function`](ctrl::Config::for_pci_function) (bind decision: id, class, ICH6 `MAP`; port map fixups), [`quirks::abar_index`] (which BAR), [`quirks::mcp89_apple::enable`] (Apple MCP89 only, before the ABAR is used), [`Controller::new`](ctrl::Controller::new) (reads `CAP`, `CAP2`, `VS`, `PI`, `PxCMD`; writes nothing), [`Controller::detect`](ctrl::Controller::detect) (Intel RST remapped NVMe) | `ahci_init_one()`, `ahci_pci_save_initial_config()`, `ahci_remap_check()` |
//! | handoff | [`bios_handoff`](ctrl::Controller::bios_handoff) | AHCI 1.3.1 §10.6.3 (Linux has none) |
//! | reset | [`reset`](ctrl::Controller::reset) (HBA; quiets a Marvell PATA port) + [`init_pci`](ctrl::Controller::init_pci) (Intel `PCS`), [`Port::reset_link`](port::Port::reset_link) (COMRESET) | `ahci_pci_reset_controller()`, `ahci_pci_init_controller()`, `ata_eh_reset()` |
//! | configure | [`Port::new`](port::Port::new) + [`init`](port::Port::init), [`identify`](port::Port::identify), [`configure`](port::Port::configure) | `ahci_port_init()`/`ahci_port_resume()`, `ata_dev_read_id()`, `ata_dev_configure()` |
//! | start | [`Port::start_engine`](port::Port::start_engine), [`thaw`](port::Port::thaw), [`Controller::enable_interrupts`](ctrl::Controller::enable_interrupts) | `ahci_start_engine()`, `ahci_thaw()`, `GHC.IE` |
//! | stop | [`Port::stop_engine`](port::Port::stop_engine), [`power_down`](port::Port::power_down), [`Controller::disable_interrupts`](ctrl::Controller::disable_interrupts) | `ahci_stop_engine()`, `ahci_power_down()` |
//! | recover | [`Recovery::analyze`](ctrl::Recovery::analyze) → [`recover_ncq`](port::Port::recover_ncq) / [`recover_reset`](port::Port::recover_reset) / [`kick_engine`](port::Port::kick_engine) | `ahci_error_intr()`, `ata_eh_*` |
//!
//! ## Wiring it into a kernel
//!
//! What Linux `ahci_init_one()` → `ahci_host_activate()` → EH probing does,
//! as the caller's sequence:
//!
//! ```text
//! probe:
//!   key   = PciKey::read_from(&pci_config)
//!   if quirks::mcp89_apple::matches(key) { quirks::mcp89_apple::enable(&pci_config) }  // Apple MCP89: AHCI mode
//!   cfg   = Config::for_pci_function(&pci_config)?                     // quirks::board_for + ICH6 MAP + port map fixups
//!   abar  = map BAR quirks::abar_index(key.id)                           // BAR5 but for a few
//!   ctrl  = Controller::new(abar, cfg)?                                  // reads CAP/CAP2/VS/PI, applies the quirks
//!   if ctrl.detect(key.id, bar, bar_len).no_msi() { use INTx }         // Intel RST remapped NVMe
//!   ctrl.bios_handoff(hal).await?                                       // if CAP2.BOH (AHCI §10.6.3)
//!   ctrl.reset(hal).await?                                              // GHC.AE, GHC.HR, restore CAP/PI
//!   ctrl.init_pci(&pci_config)?                                         // INTEL_PCS_QUIRK: enable the mapped ports in PCS
//!   for n in ctrl.ports():
//!     cfg  = ctrl.port_config(n)?                                       // slots, PRDT size, caps, timeouts
//!     port = Port::new(cfg, abar, cmd_list, rx_fis, cmd_tables)?        // caller-allocated, 1 KiB / 256 B / 128 B aligned
//!     port.init(hal).await?                                             // ahci_port_init + ahci_port_resume; stays frozen
//!   irq   = ctrl.irq_handle()                                           // for the interrupt context
//!   ctrl.enable_interrupts()                                            // GHC.IE
//!
//! per port (control task, owns the port):
//!   class = port.reset_link(hal, Debounce::Normal).await?               // COMRESET with ata_eh_reset_timeouts[], thaws
//!   id    = port.identify(hal, &mut buf, class).await?                  // IDENTIFY DEVICE into a 512-byte DmaBuffer
//!   dev   = port.configure(hal, &id, pci_vendor).await?                 // dev quirks, SET FEATURES xfer, NCQ depth, FUA
//!
//! data path (owner of a port):
//!   slot = port.reserve()?                                              // lowest free tag
//!   cmd  = wire::ata::read_fpdma(lba, n)?                               // or read_dma / write_dma / flush_cache / dsm_trim ..
//!   port.issue(hal, slot, &cmd, &[Segment::new(addr, len)])?            // FIS + PRDT + header, fence, PxSACT, PxCI
//!   ...
//!   for Completion { slot, status, error } in port.completions(hal) { .. }  // one PxSACT (or PxCI) read
//!
//! interrupt handler (no driver state, no hal):
//!   irq = handle.take_irq()                                             // IS, each PxIS, acknowledged
//!
//! each port's owner, for n in bits(irq.ports):
//!   match port[n].on_irq(irq.port(n)) {                                 // freezes if the error needs it
//!     Some(snapshot) => hand it to the control task,
//!     None => drain port[n].completions(hal),
//!   }
//!
//! recovery (control task): match Recovery::analyze(&snapshot, ctrl.quirks()) {
//!   DeviceError { slot, .. } => port.stop_engine(hal).await?; port.start_engine(); fail `slot`
//!   NcqError                 => port.recover_ncq(hal, &mut buf).await?      // READ LOG EXT 10h: failed tag, retry the rest
//!   Reset { hotplug }        => port.recover_reset(hal, Debounce::hotplug(hotplug)).await?  // freeze, stop, hardreset, thaw
//!   LinkLost                 => port.recover_reset(hal, Debounce::Hotplug).await?; re-probe if a device came back
//!   None                     => {}
//! }
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "ahci";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod port;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, Debounce, DebounceTiming, Detected, DeviceConfig, Irq, IrqHandle,
    LpmPolicy, Recovery, Retries, Timeouts,
};
pub use error::{Error, Fault, Invalid, IssueError, Result, Unsupported, Wait};
pub use port::{Completion, Port, PortConfig, PortLayout, Segment, Slot};
pub use quirks::{Board, DevQuirks, PciId, PciKey, Quirks};
pub use wire::{Command, DeviceClass, DeviceIdentity, Protocol, Status, Taskfile};
