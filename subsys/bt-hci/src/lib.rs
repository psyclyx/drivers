//! # pure-bt-hci
//!
//! A pure, `no_std`, allocation-free Bluetooth HCI host core: the parts of
//! Linux `net/bluetooth/hci_core.c`, `hci_sync.c` and `hci_event.c` that
//! talk to a controller (packet framing, command and data flow control,
//! the bring-up sequence with its per-quirk deviations, inquiry, LE
//! scanning, connection creation and teardown) without the kernel: no
//! workqueues, no `sk_buff`s, no socket layer, no mgmt, no L2CAP.
//!
//! The controller sits behind a [`Transport`] (Linux's `hdev->send` /
//! `open` / `close` plus `hci_recv_frame`); `pure-btusb` implements it
//! over USB, `pure-bt-hci-model` over a software controller.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | H:4 packet types; command, event, ACL, SCO and ISO headers; command parameter blocks; event and return-parameter decoders; LMP/LE feature and supported-command bit maps. Pure, total, usable alone. |
//! | [`quirks`] | `HCI_QUIRK_*` as a [`hw::flags!`] set with Linux's bit numbers; `hci_broken_table`. |
//! | [`info`] | [`ControllerInfo`]: what bring-up learns, and `apply`, the `hci_cc_*` handlers as one pure function (buffer-size fix-ups, LE MTU check, extended feature pages). |
//! | [`init`] | The decisions of `hci_init1..4_sync` (which command, which parameters: event masks, inquiry mode, link policy, LE event mask, default PHY..) as pure functions. |
//! | [`flow`] | [`CmdFlow`] (command credits, `Num_HCI_Command_Packets`) and [`DataFlow`] (ACL/LE/SCO/ISO buffer credits, Number Of Completed Packets, the connection table). |
//! | [`transport`] | The [`Transport`] trait, [`Packet`], [`XportError`]. |
//! | [`ctrl`] | [`Config`]/[`Timeouts`], [`Controller`]: the command channel, bring-up, discovery and connection procedures, the data path. |
//! | [`error`] | [`Error`] with what was being waited for. |
//!
//! ## Who owns what
//!
//! The caller owns everything:
//!
//! * one [`Controller<X>`](Controller) per controller: the transport `X`,
//!   the configuration, the command credit, the data credits and
//!   connection table, [`ControllerInfo`], a 256-byte reply buffer and a
//!   fixed backlog for packets that arrive while a control-path wait looks
//!   for something else. Every method takes `&mut self`.
//! * outbound data packets: the caller lays out header
//!   ([`wire::AclHeader::to_bytes`], split with
//!   [`wire::data::AclFragments`]) and payload in its own DMA memory and
//!   hands [`Controller::send_data`] a [`hw::Segment`]; the bytes never
//!   pass through this crate.
//! * inbound packets are borrowed from the transport's reassembly buffer
//!   ([`Controller::poll`] → [`Inbound`]) until the next call.
//!
//! [`DataFlow`], [`CmdFlow`] and every [`wire`] codec are usable on their
//! own by a caller with its own event loop.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux serialises commands with
//! `hdev->req_lock` and runs `rx_work`/`cmd_work`/`tx_work` on a
//! workqueue; here one value owns the command channel and the data path,
//! so a caller that wants receive processing on one CPU and transmission
//! on another provides the exclusion (a lock around the `Controller`, or a
//! single task that does both).
//!
//! ## Waiting
//!
//! Data-path methods ([`Controller::poll`], [`Controller::send_data`],
//! [`Controller::take_sent`]) never wait. Control-path methods are `async
//! fn` whose only `Pending` comes from [`hw::Sleep::sleep`]: they send a
//! command, then poll the transport every `event_poll` until the
//! answer arrives, bounded by a field of [`Timeouts`] (`HCI_CMD_TIMEOUT`,
//! `HCI_NCMD_TIMEOUT`, `HCI_ACL_CONN_TIMEOUT`, ..) with Linux's value in
//! [`Timeouts::LINUX`].
//!
//! Escalation follows Linux: a command that gets no answer within `cmd`
//! is forgotten and its credit restored (`hci_cmd_timeout`) and the call
//! returns [`Error::Timeout`]; a controller that keeps
//! `Num_HCI_Command_Packets` at zero for `ncmd` returns
//! `Timeout { waiting_for: Wait::CommandCredit }`, and a Hardware Error
//! event returns [`Error::HardwareError`]; for both Linux resets the
//! device (`hci_reset_dev` → `hci_error_reset`), here
//! [`Controller::recover`].
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (keeps the transport and config; no I/O) | `hci_alloc_dev`, `hci_register_dev` |
//! | handoff | none (a vendor `setup` with [`Controller::command`] between `open` and `init`; `pure-btusb` has the generic ones) | `hdev->setup` |
//! | reset | HCI Reset at the start of [`Controller::init`] (or in [`close`](Controller::close) with `RESET_ON_CLOSE`) | `hci_reset_sync` in `hci_init1_sync` |
//! | configure | [`Controller::init`]: `hci_init1..4` or the unconfigured subset; [`set_le_enabled`](Controller::set_le_enabled) | `hci_dev_init_sync`, `hci_powered_update_sync` |
//! | start | [`Controller::open`] (transport receive path), then [`poll`](Controller::poll) / [`send_data`](Controller::send_data) | `hci_dev_open_sync`, `hdev->open` |
//! | stop | [`Controller::close`] | `hci_dev_close_sync` |
//! | recover | [`Controller::recover`] after [`Error::HardwareError`] or a stuck command credit; a command timeout restores the credit by itself | `hci_error_reset`, `hci_cmd_timeout`, `hci_ncmd_timeout` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   xport = <a Transport: btusb::BtUsb over the USB host, a UART H:4, ..>
//!   hci   = Controller::new(xport, Config::with_quirks(quirks_from_the_transport))
//!   hci.open(hal).await?
//!   <vendor setup, if any: hci.command(hal, op, &params).await?>
//!   info  = hci.init(hal).await?                     // hci_init1..4
//!   log info.bdaddr, info.version
//!
//! rx (interrupt or poll):
//!   while let Some(p) = hci.poll(hal)? { match p {
//!     Inbound::Event(Event::Le(LeEvent::AdvertisingReport(r))) => ..,
//!     Inbound::Acl { header, payload } => l2cap(header.handle, header.pb, payload),
//!     Inbound::Event(Event::HardwareError { .. }) => hci.recover(hal).await?,
//!     _ => {}
//!   } }
//!
//! tx:
//!   for f in AclFragments::new(pdu_len, hci.info().acl_mtu, ACL_START) { lay out header + bytes; hci.send_data(hal, PacketType::Acl, handle, seg, token)? }
//!
//! discovery / connections (control path):
//!   n = hci.inquiry(hal, 8, 0, &mut responses).await?
//!   n = hci.le_scan(hal, true, Duration::from_secs(10), &mut seen).await?
//!   c = hci.create_connection(hal, addr).await?   /   hci.le_create_connection(hal, 0, addr).await?
//!   hci.disconnect_user(hal, c.handle).await?
//! ```
//!
//! ## Not implemented
//!
//! L2CAP and everything above it; mgmt; pairing and security (SSP/SMP
//! events are surfaced, not handled); extended advertising and extended
//! scanning/create connection; ISO/CIS/BIS setup; the codec list
//! (`hci_read_local_codecs_sync`); Read All Local Features and the LE
//! feature octets past 8 (Channel Sounding/Shorter Connection Interval
//! decisions that need them); suspend/resume; the BD address property
//! and `set_bdaddr`; diagnostics. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "bt-hci";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod flow;
pub mod info;
pub mod init;
pub mod quirks;
pub mod transport;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    AdvSummary, Config, Controller, Inbound, LeDefaults, Reply, State, Stats, Timeouts, TxError,
};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use flow::{CmdFlow, DataFlow, LinkType};
pub use info::ControllerInfo;
pub use init::Host;
pub use quirks::Quirks;
pub use transport::{Packet, Transport, XportError};
pub use wire::{BdAddr, Event, LeEvent, Opcode, PacketType};
