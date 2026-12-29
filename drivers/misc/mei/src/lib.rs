//! # halos-mei
//!
//! A pure, verified, `no_std` host-side transport for the Intel Management
//! Engine Interface (MEI, also HECI): the ME hardware layer of Linux
//! `drivers/misc/mei/hw-me.c` (the two circular buffers behind `H_CB_WW`
//! and `ME_CB_RW`, `H_CSR`/`ME_CSR_HA`, the reset and ready handshake,
//! interrupt status, D0i3), the host bus message protocol of `hbm.c`
//! (version, capabilities, enumeration, client properties,
//! connect/disconnect, flow control, notifications), the per-client
//! state, fragmentation and reassembly of `client.c`/`interrupt.c`, and
//! the `pci-me.c` device table, without the kernel: no character device,
//! no `mei_cl_bus`, no workqueues, no runtime PM, no DMA ring.
//!
//! It is the layer an ME client protocol (MKHI, AMTHI, HDCP, ..) talks
//! through: open a connection to a client UUID, send and receive whole
//! messages up to the client's MTU.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | `H_CB_WW`, `H_CSR`, `ME_CB_RW`, `ME_CSR_HA`, `H_HPG_CSR`, `H_D0I3C` with Linux's names; the `PCI_CFG_HFS_*` offsets |
//! | [`wire`] | the message header and slot math, the fragment split rule, HBM requests and messages, extended headers, client UUIDs, address sets, the firmware status registers; pure, usable alone |
//! | [`link`] | the `hw-me.c` register routines (pointer arithmetic, write and read of slots, interrupt acknowledge, reset value) as functions over a register handle |
//! | [`hbm`] | [`Hbm`]: the HBM state machine and the ME client table, pure |
//! | [`client`] | [`Connection`]: one host client's state, credits and reassembly, pure |
//! | [`quirks`] | `mei_me_pci_tbl` and the `struct mei_cfg` rows ([`Board`]) |
//! | [`ctrl`] | [`Config`]/[`Timeouts`]/[`Retries`], [`Controller`]: the link lifecycle, the sync receive step and send primitives, their `async` wrappers, D0i3; [`IrqHandle`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0 and, for the `async`
//! API, [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag). There is no DMA: every
//! byte crosses the circular-buffer window registers.
//!
//! * a [`Controller<M, N>`](Controller): the register handle, the link
//!   state, the HBM state with the table of up to `N` enumerated ME
//!   clients (the caller's choice), the host-address map, and the 512-byte
//!   receive buffer (`rd_msg_buf`) that [`Controller::poll`] lends out.
//! * one [`Connection`] per open client, owned by whoever uses that client:
//!   connection state, send credits, the progress of a fragmented send, the
//!   read grant, and the length of a message being reassembled into the
//!   caller's own buffer. A connection is tied to a link generation; after a
//!   reset it is stale.
//! * an [`IrqHandle`] (`Clone`) for an interrupt context.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux serialises everything
//! under `device_lock`, and so does `&mut Controller`: the circular
//! buffers are one shared resource, so every send and every receive goes
//! through the controller. Connections are separate values, so a caller
//! can keep each with the code that uses its client and bring it to the
//! controller for an operation. The IRQ context only reads and
//! acknowledges `H_CSR` ([`IrqHandle::take_irq`]); the owner applies the
//! result ([`Controller::on_irq`]) and calls [`Controller::poll`].
//!
//! ## Waiting
//!
//! [`Controller::poll`] (one message), [`Controller::write`] (one
//! fragment), [`Controller::connect_start`], [`disconnect_start`](Controller::disconnect_start),
//! [`disconnect_reply`](Controller::disconnect_reply), [`read_start`](Controller::read_start)
//! and [`notify_start`](Controller::notify_start) never wait, never log.
//! Each returns [`Tx::Busy`] when the host buffer has not drained (Linux's
//! `mei_hbuf_acquire()`), and the caller tries again after a `poll`. The
//! `async fn`s ([`start`](Controller::start), [`reset`](Controller::reset),
//! [`connect`](Controller::connect), [`disconnect`](Controller::disconnect),
//! [`send`](Controller::send), [`recv`](Controller::recv),
//! [`d0i3_enter`](Controller::d0i3_enter), [`d0i3_exit`](Controller::d0i3_exit))
//! are thin loops over them, each under one labelled [`hw::Bound`] from
//! [`Timeouts`] (Linux's values in [`Timeouts::LINUX`]). Every message a
//! wait reads that is not its own goes to a `deliver` handler the caller
//! passes, the moment it is read: nothing is buffered or dropped.
//!
//! ## Driving it without an executor
//!
//! ```text
//! let mut c = ctrl.open(&uuid)?;                        // mei_cl_link
//! while ctrl.connect_start(&mut c)? == Tx::Busy { pump() }
//! loop {                                                // the caller's one loop (timer, poll, or after take_irq)
//!     while let Some(ib) = ctrl.poll()? { match ib {
//!         Inbound::Client(ev) => { c.on_event(&ev); }   // connect answers, credits, disconnect requests
//!         Inbound::Data(f) => match c.on_data(&f, &mut buf) { Rx::Complete(n) => handle(&buf[..n]), _ => {} },
//!         Inbound::Bus(e) => bus_news(e),
//!     } }
//!     if c.is_connected() && have_request { ctrl.write(&mut c, &req)?; }      // Done / Partial / NoCredit / Busy
//!     if c.is_connected() && !c.read_pending() { ctrl.read_start(&mut c)?; } // grant the ME one message
//! }
//! ```
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (no I/O); [`Config::for_pci`], [`Board::excluded_by`] | `mei_me_probe()`: `mei_me_get_cfg()`, `mei_me_quirk_probe()`, `mei_me_dev_init()` |
//! | handoff | [`Controller::init_pci`] (firmware status, D0i3 support); the link reset takes the interface from firmware | `mei_me_hw_config()` |
//! | reset | [`Controller::start`] / [`reset`](Controller::reset): `H_RST`, the ME ready interrupt, release, `H_RDY` | `mei_reset()`, `mei_me_hw_reset()`, `mei_me_hw_start()` |
//! | configure | the HBM handshake inside `start`/`reset`: version, capabilities, enumeration, properties | `mei_hbm_start_req()`, `mei_hbm_dispatch()` |
//! | start | [`State::Enabled`]: [`Controller::open`], `connect`, `send`/`recv` | `mei_host_client_init()` |
//! | stop | [`Controller::stop`] (link reset with interrupts off, released, D0i3) | `mei_stop()` |
//! | recover | the [`Escalation`] of an error: [`Controller::reset`], or a disconnect after a connect timeout; disabled after `Retries::consec_reset` resets in a row | `schedule_work(&dev->reset_work)`, `mei_connect_timeout()`, `MEI_MAX_CONSEC_RESET` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI function with a mei_me_pci_tbl id):
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?             // None: not an ME
//!   if cfg.board.excluded_by(&pci_fn0) { return ENODEV }          // SPS / NM firmware
//!   ctrl = Controller::<_, 32>::new(bar0, cfg)
//!   ctrl.init_pci(&pci)                                           // fw status, D0i3 support
//!   version = ctrl.start(hal).await?                              // reset, ready, HBM, enumeration
//!
//! a client (here the fixed-address MKHI client):
//!   c = ctrl.open(&Uuid::MKHIF_FIX)?
//!   ctrl.connect(hal, &mut c, &mut deliver).await?
//!   ctrl.send(hal, &mut c, &[0xff, 0x02, 0, 0], &mut deliver).await?   // MKHI GEN_GET_FW_VERSION
//!   n = ctrl.recv(hal, &mut c, &mut buf, &mut deliver).await?
//!   ctrl.disconnect(hal, &mut c, &mut deliver).await?; ctrl.close(c)
//!
//! interrupt (optional; otherwise call poll from a timer):
//!   irq = handle.take_irq(); if ctrl.on_irq(irq) { while let Some(ib) = ctrl.poll()? { route(ib) } }
//!
//! errors:
//!   match ctrl.escalation(&e) { Escalation::Reset => ctrl.reset(hal).await?, .. }
//! ```
//!
//! ## Not implemented
//!
//! The DMA ring (`dma-ring.c`) and client DMA; GSC/GSCFI heads and their
//! extended headers; legacy (pre-D0i3) power gating through `H_HPG_CSR`;
//! the TXE interface (`hw-txe.c`); `mei_cl_bus` device matching and its
//! fix-ups (`bus-fixup.c`); runtime PM policy. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "mei";

#[cfg(test)]
extern crate std;

pub mod client;
pub mod ctrl;
pub mod error;
pub mod hbm;
pub mod link;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use client::{ConnEvent, ConnState, Connection, Fragment, Rx};
pub use ctrl::{
    Config, Controller, Detected, Escalation, Inbound, Irq, IrqHandle, Retries, State, Timeouts,
    Tx, escalation,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use hbm::{BusEvent, ClientEvent, ClientEventKind, Hbm, HbmState, MeClient, MeClients};
pub use quirks::{Board, Caps, Kind, Probe};
pub use wire::{AddrMap, ClientProperties, Features, FwStatus, MsgHdr, Status, Uuid, Version};
