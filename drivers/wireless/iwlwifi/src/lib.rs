//! # halos-iwlwifi
//!
//! A pure, verified, `no_std` host-side transport for Intel Wi-Fi NICs
//! (7000 through Bz/Sc): the hardware knowledge of Linux
//! `drivers/net/wireless/intel/iwlwifi` (`pcie/`, `iwl-trans.*`,
//! `iwl-drv.c`, `fw/file.h`, `fw/api/{cmdhdr,alive,ctxt-info*,txq}.h`,
//! `fw/dump.c`, `fw/paging.c`) without the kernel. The PCI id table and
//! the per-family configuration, NIC ownership and power-up, the firmware
//! file's TLVs, both firmware hand-offs (the section load through the FH
//! service channel of 7000-9000, with the secure-boot handshake and
//! paging from 8000/9000; the context-info self-load of 22000 and later),
//! the alive notification, the host command queue, the single-queue and
//! multi-queue RX rings, gen1 TX queues on the host-driven scheduler and
//! gen2 TX queues the firmware allocates, interrupt cause decoding (MSI-X
//! and ICT), firmware error tables and Linux's restart escalation are
//! here, cited where used. To the transport frames are opaque bytes
//! and [`hw::Segment`]s; the op mode above it (`mvm/`: NVM, scan, station,
//! keys, rates) is here for a station on the 8000 family ([`mvm`]), and
//! the caller's for the others.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the CSR and FH map (`iwl-csr.h`, `iwl-fh.h`) as a `hw::regs!` map, `bitfield!` types, periphery addresses (`iwl-prph.h`, the scheduler of `iwl-scd.h`) |
//! | [`family`] | `struct iwl_mac_cfg` / `iwl_family_base_params` rows and one [`FamilyInfo`](family::FamilyInfo) row of behaviours per family |
//! | [`quirks`] | `iwl_hw_card_ids[]` (7000 and later) and [`board_for`](quirks::board_for) |
//! | [`wire`] | the firmware file, command and packet headers, alive, context info, TFDs, RX descriptors, queue allocation, error tables: pure codecs |
//! | [`queue`] | the command queue, the RX ring, TX queues over caller memory |
//! | [`irq`] | [`Irq`] decode, the ICT table, [`IrqHandle`] |
//! | [`recovery`] | the restart escalation ladder as a pure decision |
//! | [`ctrl`] | the async control path and the command channel: [`Controller`] (the gen1 load, scheduler and queue enable in `ctrl/gen1.rs`) |
//! | [`mvm`] | the op mode of the 8000 family: [`Mvm`](mvm::op::Mvm) owns a [`Controller`] and its TX queues |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0,
//! [`DmaBuffer`](hw::DmaBuffer) over device-reachable memory,
//! [`Barrier`](hw::Barrier) for the data path's fences and
//! [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control path's waits.
//!
//! * one [`Controller<M, D>`](ctrl::Controller): the register handle, the
//!   lifecycle state, the command queue, RX queue 0 (command responses,
//!   notifications and, without RSS, frames), the boot buffer (context
//!   info / periphery scratch; before 22000 the keep-warm buffer), the
//!   address of the scheduler's byte-count tables (before 22000), the
//!   restart history. Driven by one task.
//! * zero or more [`TxQueue<M, D>`](queue::txq::TxQueue)s: TFD ring,
//!   command buffers, byte-count table and a register handle for the
//!   write pointer; each the unit of exclusion on the TX data path,
//!   allocated with the firmware by [`Controller::alloc_txq`] (22000 and
//!   later) or set up on a hardware queue the caller picks by
//!   [`Controller::enable_txq`] (before; its byte-count table is that
//!   queue's slice of the scheduler's tables, which the caller allocates
//!   once and carves).
//! * one [`IrqHandle<M>`](irq::IrqHandle) per interrupt context (`Clone`,
//!   no `hal`), and in MSI mode the [`Ict`](irq::Ict) table it owns.
//! * the firmware file's bytes and the DMA memory its sections are copied
//!   to: the caller's ([`Controller::start_fw`] borrows them; paging
//!   sections stay in use until the device stops; before 22000 the memory
//!   holds the paging blocks and the bounce buffer sections pass through).
//! * frame buffers: the caller maps them and keeps them until
//!   [`TxQueue::reclaim`](queue::txq::TxQueue::reclaim) releases the slot;
//!   received packets are lent to a closure and copied out.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes
//! `&mut self`. The controller is driven from one task; TX queues may be
//! used from other contexts concurrently with it and with each other (they
//! touch only their own memory and the shared write-pointer register,
//! one 32-bit store each); the IRQ handle only reads and acknowledges
//! cause registers. During [`Controller::start_fw`], [`send_cmd`](Controller::send_cmd)
//! and [`stop_device`](Controller::stop_device) the controller reads the
//! cause registers itself; an embedder that takes interrupts masks this
//! device's vector (or leaves its causes alone) for their duration, or
//! drives the sync primitives instead.
//!
//! Memory ordering is the driver's: every write-pointer store and every
//! context-info kick follows a [`Fence::DmaWrite`](hw::Fence), every read of
//! device-written descriptors follows a `Fence::DmaRead` after the status
//! check, with `DmaBuffer::sync_for_*` around the accesses.
//!
//! ## Waiting
//!
//! Data-path methods ([`TxQueue::transmit`](queue::txq::TxQueue::transmit),
//! [`reclaim`](queue::txq::TxQueue::reclaim), [`Controller::poll`],
//! [`Controller::submit_cmd`], [`IrqHandle::take_irq`](irq::IrqHandle::take_irq))
//! never wait. Control-path methods are `async fn` that yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is a labelled
//! `hw::wait` bounded by [`Timeouts`] ([`Timeouts::LINUX`]).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_pci`], [`Controller::new`] (reads `CSR_HW_REV`, `CSR_HW_RF_ID`; writes nothing), [`init_pci`](Controller::init_pci) | `iwl_pci_probe()` up to `iwl_trans_pcie_alloc()` |
//! | handoff | [`prepare_card_hw`](Controller::prepare_card_hw) (`PCI_OWN_SET`, `WAKE_ME` to the ME) | `iwl_pcie_prepare_card_hw()` |
//! | reset | [`start_hw`](Controller::start_hw) (persistence bit, software reset, power gating, APM, MSI-X IVAR) | `_iwl_trans_pcie_start_hw()` |
//! | configure | [`start_fw`](Controller::start_fw) (22000+: queues, context info, IML, CPU start, alive; before: RX DMA, command queue and scheduler, sections through the FH service channel with the secure-boot handshake, alive, scheduler start, paging), [`alloc_txq`](Controller::alloc_txq) / [`enable_txq`](Controller::enable_txq) | `iwl_trans_pcie_gen2_start_fw()` / `iwl_trans_pcie_start_fw()`, `iwl_alive_fn()`, `iwl_trans_pcie_gen2_fw_alive()` / `iwl_trans_pcie_fw_alive()`, `iwl_init_paging()`, `iwl_txq_dyn_alloc()` / `iwl_trans_pcie_txq_enable()` |
//! | start | implicit: interrupts enabled at alive, queues live once allocated | |
//! | stop | [`stop_device`](Controller::stop_device) | `iwl_trans_pcie_gen2_stop_device()` / `iwl_trans_pcie_stop_device()` |
//! | recover | [`on_irq`](Controller::on_irq) reports a [`FwError`], [`read_error_dump`](Controller::read_error_dump), [`escalation`](Controller::escalation) → [`Escalation`]; a software reset is `stop_device` + `start_fw` | `iwl_pcie_irq_handle_error()`, `iwl_fwrt_dump_error_logs()`, `iwl_trans_restart_wk()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?            // iwl_hw_card_ids[] row
//!   cmdq = CmdQueue::new(cfg.mac.info().tfd, tfds, cmd_bufs, cfg.mac.cmd_queue_size(), cfg.mac.base.max_tfd_queue_size, 0)?
//!   rxq  = RxQueue::new(rings, pool, cfg.mac.info().rx, 0, cfg.rx_queue_size, rbs, cfg.rb_size)?
//!   ctrl = Controller::new(bar0, cmdq, rxq, boot, cfg)?;  ctrl.init_pci(&pci)
//!   (before 22000) ctrl.set_byte_count_tables(scd_bc_base)?    // scd_bc_tables_bytes(cfg.mac), 1 KiB aligned
//!   irq  = ctrl.irq_handle()                                     // to the interrupt context
//!   fw   = ctrl.parse_firmware(file_bytes)?                      // the caller's blob
//!   ctrl.start_hw(hal).await?
//! up:
//!   alive = ctrl.start_fw(hal, &fw, UcodeType::Regular, &mut fw_dram, deliver).await?
//!   ctrl.send_cmd(hal, id, payload, &mut resp, deliver).await?   // the op mode's commands
//!   q = TxQueue::new(ctrl.mmio_handle(), tfds, cmds, bc, 256, cfg.mac)?
//!   qid = ctrl.alloc_txq(hal, &mut q, sta_mask, tid, cmd_ver, deliver).await?
//!   (before 22000: bc = scd_bc_base + scd_bc_offset(hw_queue))
//!   ssn = ctrl.enable_txq(hal, &mut q, ScdTxqCfg { scd_queue: hw_queue, tx_fifo, sta_id, tid, .. }, deliver).await?
//! interrupt (MSI-X vector v):
//!   i = irq.take_irq()                                          // read + ack causes
//!   a = ctrl.on_irq(hal, i)                                      // (owner) restock at ALIVE, fw errors
//!   if a.poll_rx { ctrl.poll(hal, deliver)? }  irq.clear_automask(v)
//!   if let Some(e) = a.fw_error { dump = ctrl.read_error_dump(hal).await?; match ctrl.escalation(now, false) { .. } }
//! data path:
//!   s = q.transmit(hal, &tx_cmd, len, &frags)?;  on the TX response: q.reclaim(hal, ssn)
//! down:
//!   ctrl.stop_device(hal).await;  ctrl.into_parts(); q.into_buffers()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "iwlwifi";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod family;
pub mod irq;
pub mod mvm;
pub mod queue;
pub mod quirks;
pub mod recovery;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Config, Controller, Detected, Inbound, IrqAction, Response, Retries, State, Timeouts,
};
pub use error::{Error, Fault, FwError, Invalid, Result, Unsupported, Wait};
pub use family::{Family, MacCfg};
pub use irq::{IntMode, Irq, IrqHandle};
pub use recovery::Escalation;
pub use wire::tlv::{FwFile, UcodeType};
