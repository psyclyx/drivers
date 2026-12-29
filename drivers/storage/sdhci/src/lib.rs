//! # halos-sdhci
//!
//! A pure, verified, `no_std` SD Host Controller (SDHCI) driver with the
//! SD memory card and eMMC card protocol: the hardware knowledge of Linux
//! `drivers/mmc/host/sdhci.c` + `sdhci-pci-core.c` and `drivers/mmc/core`
//! (`core.c`, `sd.c`, `sd_ops.c`, `mmc.c`, `mmc_ops.c`, `block.c`'s
//! request shape), without the kernel. Register layouts, the reset, clock
//! and power sequences, the request state machine, the card bring-up
//! orderings, timeouts and quirks come from Linux (and the SD Host
//! Controller Simplified Specification 4.20, the SD Physical Layer
//! Simplified Specification and JESD84-B51) and are cited where used;
//! nothing of Linux's structure (`struct mmc_host`, the request queue,
//! tasklets, the card bus and its kthread) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the register map (`Reg` consts, `bitfield!` types) and PCI config bits |
//! | [`wire`] | commands and responses, ADMA2 descriptors, CID / CSD / SCR / SD Status / CMD6 status / EXT_CSD, OCR; usable alone |
//! | [`platform`] | static dispatch for conventional slots and integrated SDCC |
//! | [`msm`] | Qualcomm SDCC v5 clocks, power requests, card reset, rate scaling, DLL training and DDR calibration |
//! | [`cqhci`] | eMMC queue, direct commands, recovery and optional inline encryption |
//! | [`io`] | the sync data path: [`Controller::issue`] (`sdhci_send_command`), the interrupt split [`IrqHandle::take_irq`] / [`Controller::on_irq`] (`sdhci_irq`), and the async [`Controller::request`] with Linux's recovery |
//! | [`ctrl`] | attach, reset, init, clock, power, `set_ios`, signal voltage, tuning, card detection |
//! | [`clock`] | the pure clock and timeout arithmetic (`sdhci_calc_clk`, `sdhci_calc_timeout`, `mmc_set_data_timeout`) |
//! | [`card`] | the card protocol: command helpers, SD and eMMC bring-up, block transfer, busy wait, [`card::erase`], [`card::partition`] and [`Controller::retune_if_needed`] |
//! | [`quirks`] | `sdhci-pci`'s table (`board_for` on a `PciKey`, `board_for_id`), `SDHCI_QUIRK*` as `hw::flags!` |
//! | [`ios`] | `struct mmc_ios` as plain data |
//! | [`error`] | `hw::Error` over this crate's vocabulary (`hw::errors!`) |
//!
//! ## Who owns what
//!
//! The caller supplies its `Mmio` over the slot's register BAR, its
//! `DmaBuffer` for memory the controller can reach, and a `hal` with only
//! what each call needs: [`Clock`](hw::Clock) + [`Barrier`](hw::Barrier)
//! for the data path, [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) (+
//! `Barrier` where a request runs) for the control path, nothing for the
//! interrupt handle. Every mutable piece of driver state is a value the
//! caller owns:
//!
//! * one [`Controller<M, D>`] per slot: the register handle, the capability
//!   decisions of `sdhci_setup_host` ([`HostInfo`]), the bus settings in
//!   force ([`Ios`]), the cached interrupt enables, the ADMA descriptor
//!   table (a caller-allocated `DmaBuffer`), and the one request in flight
//!   (the SD bus carries one at a time). Every method that changes the
//!   slot takes `&mut self`.
//! * one [`IrqHandle<M>`] per slot for the interrupt context: a clone of
//!   the register handle. [`take_irq`](IrqHandle::take_irq) reads and
//!   acknowledges `INT_STATUS` whether or not a request is in flight and
//!   returns a plain [`Irq`]; the holder of the controller applies it with
//!   [`Controller::on_irq`].
//! * one [`card::Card`] per card: identity, registers, addressing, the
//!   timing and width it was brought up at. Plain `Copy` data, produced by
//!   [`card::sd::attach`] / [`card::mmc::attach`], read by the block path.
//! * a scratch `DmaBuffer` of at least 512 bytes for the register reads
//!   that travel on the data lines (SCR, SD Status, CMD6, EXT_CSD), lent
//!   per call;
//! * all payload memory, as [`Segment`]s per request; the driver never
//!   sees the bytes.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. The
//! controller is one value and the bus is serial: the caller decides who
//! holds the `&mut Controller` (a spinlock around issue / on_irq, or one
//! task that owns the slot); the interrupt handler needs only its
//! [`IrqHandle`], so it can acknowledge the line while a long control
//! operation (a 2 s ACMD41 poll, a 10 s request) holds the controller.
//! Apply snapshots exactly once, in order. Drain captured interrupts
//! before reusing the slot. During a polling operation (including
//! [`Controller::request`]), let [`Controller::poll`] acknowledge the
//! hardware instead of taking separate snapshots.
//! Slots of a multi-slot function are independent `Controller`s over
//! disjoint register blocks. Memory ordering is the driver's: `issue`
//! fences `DmaWrite` after the ADMA table and before `COMMAND`, and the
//! completion of a read fences `DmaRead` before reporting it; the scratch
//! reads call `sync_for_device` / `sync_for_cpu`.
//!
//! ## Waiting
//!
//! [`Controller::issue`], [`IrqHandle::take_irq`], [`Controller::on_irq`],
//! [`card::io::rw_request`] never wait, format or take a `Duration`. Everything else is `async fn`
//! and yields only through [`Sleep::sleep`](hw::Sleep::sleep), bounded by
//! [`Timeouts`] (`LINUX`: `sdhci_reset` 100 ms, `sdhci_enable_clk`
//! 150 ms, the 10 s software request timeout, ACMD41 2 s / CMD1 1 s,
//! `__mmc_poll_for_busy`'s 32 µs → 32 ms back-off, `MMC_BLK_TIMEOUT_MS`).
//! Bounds computed from the card (CMD6 `GENERIC_CMD6_TIME`, the CSD data
//! timeout) are pure functions in [`clock`] and [`card::ops`].
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `HOST_VERSION`, `CAPABILITIES`, `MAX_CURRENT`; writes nothing; resolves the JMicron ADMA check), [`Config::for_pci`] | `sdhci_pci_probe`, `__sdhci_read_caps`, `sdhci_setup_host` |
//! | handoff | none (the spec has no firmware ownership) | |
//! | reset | [`Controller::reset`], [`reset_for_all`](Controller::reset_for_all), [`reset_for`](Controller::reset_for) | `sdhci_reset`, `sdhci_reset_for_reason` |
//! | configure | [`Controller::add_host`] / [`init`](Controller::init), then [`card::sd::attach`] or [`card::mmc::attach`] (power up, identify, select, speed, width) | `__sdhci_add_host`, `mmc_rescan` → `mmc_attach_sd` / `mmc_attach_mmc` |
//! | start | the data path is live once a card is attached: [`card::io::rw_request`] + [`Controller::issue`] / [`on_irq`](Controller::on_irq), or [`card::io::read`] / [`write`](card::io::write) | `mmc_blk_mq_issue_rq` → `sdhci_request` |
//! | card power | [`Controller::suspend_card`], [`Controller::resume_card`] | `_mmc_suspend`, `_mmc_resume`, `_mmc_sd_suspend` |
//! | stop | [`card::pm::Mode::Shutdown`], [`Controller::remove_host`] | `mmc_poweroff_notify`, `mmc_power_off`, `sdhci_remove_host` |
//! | recover | inside [`Controller::request`]: `CLOCK_BEFORE_RESET`, [`reset_for`](Controller::reset_for)`(RequestError)`, the owed CMD12; after removal [`take_card_event`](Controller::take_card_event) and re-attach | `sdhci_request_done`, `sdhci_card_event`, `mmc_detect_change` |
//!
//! ## Integrated SDCC v5
//!
//! Supply the mapped host, a caller-owned ADMA table and a bounded
//! [`msm::Resources`] implementation to [`Controller::new_msm`]. The
//! ordinary card functions then negotiate UHS-I and high-speed MMC modes
//! from the intersection of card, host and wiring capabilities. Pass
//! debounced card events through [`Controller::set_card_status`].
//! While an eMMC command queue is active, [`cqhci::Queue`] owns the
//! controller, the selected card, the task allocation and optionally an
//! [`qcom_ice::Engine`]. Use [`cqhci::IrqHandle`] during this period.
//! The queue's caller owns and synchronises all payload buffers.
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?              // sdhci_pci_ids row or the class row
//!   (slots, bar) = Config::slot_info(&pci)?                       // PCI_SLOT_INFO
//!   enable bus mastering                                         // sdhci_pci_enable_dma
//!   ctrl = Controller::new(regs, Some(adma_table), cfg)?          // 8-byte aligned, >= 2 descriptors
//!   ctrl.add_host(hal).await?                                     // RESET_ALL, v4 mode, interrupts, card detect
//!
//! card (control task):
//!   card = card::sd::attach(&mut ctrl, hal, &mut scratch).await
//!        .or_else(|_| card::mmc::attach(&mut ctrl, hal, &mut scratch).await)?
//!
//! data path (holder of &mut ctrl):
//!   req = card::io::rw_request(&ctrl, &card, Direction::Read, lba, n, &segments)?
//!   ctrl.issue(hal, &req)?                                        // ADMA table, registers, fence, COMMAND
//!
//! interrupt handler (holds only irq = ctrl.irq_handle()):
//!   let i = irq.take_irq()                                       // read + ack INT_STATUS, always
//!   wake the slot's task with i
//!
//! slot task (holder of &mut ctrl):
//!   if let Poll::Done(c) = ctrl.on_irq(hal, i)?
//!     if c.removed: ctrl.reset_for(hal, ResetReason::CardRemoved).await?
//!     else if c.needs_reset: ctrl.reset_for(hal, ResetReason::RequestError).await?
//!     on successful write: card::io::busy_detect(&mut ctrl, hal, &card).await?
//!     complete(c)
//!   if ctrl.take_card_event(): drain, discard old card, power off, attach if present
//!
//! teardown:
//!   ctrl.suspend_card(hal, &mut card, scratch, card::pm::Mode::Shutdown).await
//!   ctrl.remove_host(hal).await
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "sdhci";

#[cfg(test)]
extern crate std;

pub mod card;
pub mod clock;
pub mod cqhci;
pub mod ctrl;
pub mod error;
pub mod io;
pub mod ios;
pub mod msm;
pub mod platform;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, HostInfo, ResetReason, Retries, State, Timeouts};
pub use error::{
    BadRegister, CmdError, DataError, Error, Fault, Invalid, Result, Unsupported, Vocab, Wait,
};
pub use hw::{PciId, Segment};
pub use io::{Completion, Data, Irq, IrqHandle, Poll, Request};
pub use ios::{BusWidth, DriverType, Ios, PowerMode, SignalVoltage, Timing};
pub use quirks::{Board, Chip, HostCaps, Quirks, Quirks2, board_for, board_for_id};
