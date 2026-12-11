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
//! | [`ctrl`] | [`Config`]/[`Timeouts`]/[`Detected`], [`Control`]: the command channel (sync [`submit`](Control::submit)/[`take_reply`](Control::take_reply) and the `async` wrappers), bring-up, discovery and connection procedures. |
//! | [`data`] | [`Data`]: the data path (credits, connections, send, decode), [`Inbound`]. |
//! | [`demux`] | [`Demux`]: routes each inbound packet to [`Control`] and [`Data`]; [`Link`]: what a control-path wait borrows. |
//! | [`error`] | [`Error`] (`hw::errors!`): [`Wait`], [`Invalid`], [`Unsupported`], [`Fault`]. |
//!
//! ## Who owns what
//!
//! The caller owns everything, as three values it may keep in different
//! contexts:
//!
//! * a [`Control`]: the configuration and [`Detected`] quirks, the
//!   command credit and the outstanding command's reply (256 bytes),
//!   [`ControllerInfo`], the host flags (`HCI_INQUIRY`, `HCI_LE_SCAN`, ..).
//!   No transport, no data-path state, no type parameters.
//! * a [`Data<N>`](Data): the controller's buffer credits and the table of
//!   up to `N` connections (`N` is the caller's choice).
//! * the transport `X: Transport`.
//!
//! Inbound packets meet all three in [`Demux`]: the caller's receive loop
//! takes a packet from the transport ([`Demux::poll`]) or hands one over
//! ([`Demux::push`]), and the packet is accounted for (events to
//! `Control` and `Data`, data to `Data`) and returned decoded, borrowed
//! from the transport's reassembly buffer until its next call. Outbound
//! data never passes through this crate: the caller lays out header
//! ([`wire::AclHeader::to_bytes`], split with [`wire::data::AclFragments`])
//! and payload in its own DMA memory and hands [`Data::send`] a
//! [`hw::Segment`].
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux serialises commands with
//! `hdev->req_lock` and runs `rx_work`/`cmd_work`/`tx_work` on a
//! workqueue; here the command channel ([`Control`]) and the data path
//! ([`Data`]) are separate values, joined only while a packet is routed.
//! The transport is the one shared resource: a caller with receive and
//! transmit on different CPUs provides the exclusion around it.
//!
//! An `async` [`Control`] method borrows a [`Link`] (the transport, the
//! `Data` and a `deliver` handler) while it waits, and routes every packet
//! that arrives through [`Demux`]: whatever it does not consume itself
//! goes to `deliver` the moment it arrives, so a 10 s inquiry or a 20 s
//! page never holds data back and nothing is buffered or dropped. While
//! it runs the caller cannot transmit through the same transport; a
//! caller that must runs the sync primitives from its own loop instead:
//!
//! ```text
//! cmd = ctl.submit(op, &params)?            // encode, take the credit (None: no credit yet)
//! xport.send_command(hal, cmd.bytes()).await // or ctl.unsubmit() on failure
//! loop {                                     // the caller's one loop
//!     while let Some(p) = Demux::new(&mut ctl, &mut data).poll(hal, &mut xport)? { l2cap(p) }
//!     if let Some(r) = ctl.take_reply() { break r }
//!     data.send(hal, &mut xport, PacketType::Acl, handle, seg, token)?;
//!     if past the deadline { ctl.expire(); break }   // hci_cmd_timeout
//! }
//! ```
//!
//! The long procedures have the same split: [`Control::inquiry_start`],
//! [`Control::le_scan_start`]/[`le_scan_stop`](Control::le_scan_stop),
//! [`Control::create_connection_start`] and
//! [`Control::le_create_connection_start`] send their command and
//! return; the events that finish them reach the caller's loop.
//!
//! ## Waiting
//!
//! Data-path methods ([`Demux::push`], [`Demux::poll`], [`Data::send`])
//! never wait, log or format. Control-path methods are `async fn` whose
//! only `Pending` comes from [`hw::Sleep::sleep`]: they send a command,
//! then pump the [`Link`] under a [`hw::Bound`] from [`Timeouts`]
//! (`HCI_CMD_TIMEOUT`, `HCI_NCMD_TIMEOUT`, `HCI_ACL_CONN_TIMEOUT`, ..)
//! with Linux's value in [`Timeouts::LINUX`]; each wait is labelled with a
//! [`Wait`] and reported as an `hw` event.
//!
//! Escalation follows Linux: a command that gets no answer within `cmd`
//! is forgotten and its credit restored (`hci_cmd_timeout`) and the call
//! returns [`Error::Timeout`]; a controller that keeps
//! `Num_HCI_Command_Packets` at zero for `ncmd` returns
//! `Timeout { waiting_for: Wait::CommandCredit }`, and a Hardware Error
//! event returns [`Fault::Hardware`]; for both Linux resets the device
//! (`hci_reset_dev` → `hci_error_reset`), here [`Control::recover`].
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Control::new`], [`Data::new`] (keep the configuration; no I/O) | `hci_alloc_dev`, `hci_register_dev` |
//! | handoff | [`State::Open`]: a vendor setup with [`Control::command`] and [`Control::set_detected`] between `open` and `init`; `pure-btusb` has the generic ones | `hdev->setup` |
//! | reset | HCI Reset at the start of [`Control::init`] (or in [`close`](Control::close) with `RESET_ON_CLOSE`) | `hci_reset_sync` in `hci_init1_sync` |
//! | configure | [`Control::init`]: `hci_init1..4` or the unconfigured subset, then [`Data::configure`]; [`set_le_enabled`](Control::set_le_enabled) | `hci_dev_init_sync`, `hci_powered_update_sync` |
//! | start | [`Control::open`] (transport receive path), then [`Demux::poll`] / [`Data::send`] | `hci_dev_open_sync`, `hdev->open` |
//! | stop | [`Control::close`] | `hci_dev_close_sync` |
//! | recover | [`Control::recover`] after [`Fault::Hardware`] or a stuck command credit; a command timeout restores the credit by itself | `hci_error_reset`, `hci_cmd_timeout`, `hci_ncmd_timeout` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   xport = <a Transport: btusb::BtUsb over the USB host, a UART H:4, ..>
//!   ctl   = Control::new(Config::with_quirks(quirks_from_the_transport))
//!   data  = Data::<8>::new()
//!   ctl.open(hal, &mut xport).await?
//!   link  = Link::new(&mut xport, &mut data, |pkt, inbound| l2cap_or_queue(inbound))
//!   <vendor setup, if any: ctl.command(hal, &mut link, op, &params).await?, ctl.set_detected(..)>
//!   info  = ctl.init(hal, &mut link).await?          // hci_init1..4
//!
//! rx (interrupt or poll):
//!   while let Some(p) = Demux::new(&mut ctl, &mut data).poll(hal, &mut xport)? { match p {
//!     Inbound::Event(Event::Le(LeEvent::AdvertisingReport(r))) => ..,
//!     Inbound::Acl { header, payload } => l2cap(header.handle, header.pb, payload),
//!     Inbound::Event(Event::HardwareError { .. }) => ctl.recover(hal, &mut link).await?,
//!     _ => {}
//!   } }
//!
//! tx:
//!   for f in AclFragments::new(pdu_len, ctl.info().acl_mtu, ACL_START) { lay out header + bytes; data.send(hal, &mut xport, PacketType::Acl, handle, seg, token)? }
//!
//! discovery / connections (control path):
//!   n = ctl.inquiry(hal, &mut link, 8, 0, &mut responses).await?
//!   n = ctl.le_scan(hal, &mut link, true, Duration::from_secs(10), &mut seen).await?
//!   c = ctl.create_connection(hal, &mut link, addr).await?   /   ctl.le_create_connection(hal, &mut link, 0, addr).await?
//!   ctl.disconnect_user(hal, &mut link, c.handle).await?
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
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "bt-hci";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod data;
pub mod demux;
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
    AdvSummary, Command, Config, Connected, Connecting, Control, Detected, LeDefaults, Reply,
    State, Stats, Step, Timeouts,
};
pub use data::{Data, DataStats, Inbound, TxError};
pub use demux::{Demux, Link};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use flow::{CmdFlow, DataFlow, LinkType};
pub use info::ControllerInfo;
pub use init::Host;
pub use quirks::Quirks;
pub use transport::{Packet, Transport, XportError};
pub use wire::{BdAddr, Event, LeEvent, Opcode, PacketType};
