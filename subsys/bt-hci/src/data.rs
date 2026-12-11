//! The data path: [`Data`] owns the controller's buffer credits and the
//! connection table for up to `N` connections, sends ACL/SCO/ISO packets
//! the caller laid out, and decodes the ones that arrive. Everything here
//! is synchronous and never waits, logs or formats.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Data::send`] | `hci_sched_acl`/`_le`/`_sco`/`_iso` for one packet |
//! | [`Data::on_event`] (through [`Demux`](crate::Demux)) | `hci_num_comp_pkts_evt`, the `hci_conn_add`/`hci_conn_del` of the connection events |
//! | [`Data::on_data`] (through [`Demux`](crate::Demux)) | `hci_acldata_packet`, `hci_scodata_packet`, `hci_isodata_packet` up to the L2CAP/SCO/ISO hand-off |
//! | [`Data::configure`] | the `hdev->*_cnt = hdev->*_pkts` of `hci_cc_read_buffer_size` and friends |
//! | [`Data::reset`] | `hci_conn_hash_flush` in `hci_dev_close_sync` |

use hw::{Barrier, Clock, Segment};

use crate::flow::{AddError, DataFlow, LinkType, SendError};
use crate::info::ControllerInfo;
use crate::transport::{Packet, Transport, XportError};
use crate::wire::PacketType;
use crate::wire::data::{AclHeader, IsoHeader, ScoHeader};
use crate::wire::event::{Event, LeEvent};

/// Data-path counters (the data half of `hdev->stat`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct DataStats {
    /// ACL packets sent.
    pub acl_tx: u32,
    /// ACL packets received.
    pub acl_rx: u32,
    /// SCO/ISO packets received.
    pub sync_rx: u32,
    /// Data packets whose header did not decode or whose length disagreed.
    pub err_rx: u32,
    /// Number Of Completed Packets entries that reported more than was in
    /// flight.
    pub nocp_overrun: u32,
    /// Connections the controller reported that did not fit the table
    /// (`N` too small for this controller's use) or repeated a handle.
    pub conn_rejected: u32,
}

/// One inbound packet after the core has accounted for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inbound<'a> {
    /// An event (command completions included).
    Event(Event<'a>),
    /// An ACL data packet.
    Acl {
        /// Its header.
        header: AclHeader,
        /// The payload.
        payload: &'a [u8],
    },
    /// A SCO data packet.
    Sco {
        /// Its header.
        header: ScoHeader,
        /// The payload.
        payload: &'a [u8],
    },
    /// An ISO data packet.
    Iso {
        /// Its header.
        header: IsoHeader,
        /// The payload.
        payload: &'a [u8],
    },
    /// A packet that did not decode (counted in [`DataStats::err_rx`] or
    /// [`Stats::err_rx`](crate::Stats::err_rx)).
    Malformed {
        /// Its type.
        kind: PacketType,
        /// Its bytes.
        bytes: &'a [u8],
    },
}

impl<'a> Inbound<'a> {
    /// Decode a data packet (ACL, SCO or ISO): the header must parse and
    /// its length must match the bytes that follow.
    #[inline]
    #[must_use]
    pub fn data(p: Packet<'a>) -> Self {
        let malformed = Inbound::Malformed {
            kind: p.kind,
            bytes: p.bytes,
        };
        let body = |n: usize, dlen: usize| p.bytes.get(n..).filter(|b| b.len() == dlen);
        let decoded = match p.kind {
            PacketType::Acl => AclHeader::parse(p.bytes).and_then(|header| {
                body(4, usize::from(header.dlen)).map(|payload| Inbound::Acl { header, payload })
            }),
            PacketType::Sco => ScoHeader::parse(p.bytes).and_then(|header| {
                body(3, usize::from(header.dlen)).map(|payload| Inbound::Sco { header, payload })
            }),
            PacketType::Iso => IsoHeader::parse(p.bytes).and_then(|header| {
                body(4, usize::from(header.dlen)).map(|payload| Inbound::Iso { header, payload })
            }),
            PacketType::Event | PacketType::Command => None,
        };
        decoded.unwrap_or(malformed)
    }
}

/// Why a data packet was not sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TxError {
    /// No connection with this handle.
    UnknownHandle,
    /// No controller buffer free: wait for Number Of Completed Packets.
    NoCredit,
    /// The transport refused it (the credit was returned).
    Transport(XportError),
}

impl From<SendError> for TxError {
    #[inline]
    fn from(e: SendError) -> Self {
        match e {
            SendError::UnknownHandle => Self::UnknownHandle,
            SendError::NoCredit => Self::NoCredit,
        }
    }
}

/// The data path of one controller: buffer credits, the table of up to
/// `N` connections, and counters. The caller picks `N` (Linux's
/// `hci_conn_hash` is unbounded; a controller supports a handful of
/// ACL links and its LE limit is in `LE Read Supported States`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Data<const N: usize> {
    flow: DataFlow<N>,
    stats: DataStats,
}

impl<const N: usize> Default for Data<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Data<N> {
    /// No credits, no connections.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            flow: DataFlow::new(),
            stats: DataStats {
                acl_tx: 0,
                acl_rx: 0,
                sync_rx: 0,
                err_rx: 0,
                nocp_overrun: 0,
                conn_rejected: 0,
            },
        }
    }

    /// The credits and connections.
    #[inline]
    #[must_use]
    pub const fn flow(&self) -> &DataFlow<N> {
        &self.flow
    }

    /// Counters.
    #[inline]
    #[must_use]
    pub const fn stats(&self) -> &DataStats {
        &self.stats
    }

    /// Fill the pools from the buffer sizes bring-up read; drops every
    /// connection. [`Control::init`](crate::Control::init) calls it.
    pub fn configure(&mut self, info: &ControllerInfo) {
        self.flow
            .configure(info.acl_pkts, info.le_pkts, info.sco_pkts, info.iso_pkts);
    }

    /// Every connection is gone and no credit is left (the transport was
    /// closed).
    pub fn reset(&mut self) {
        self.flow = DataFlow::new();
    }

    /// Send one data packet laid out at `packet` (header and payload) on
    /// connection `handle`: take a controller buffer credit, then hand it
    /// to the transport. `kind` is `Acl`, `Sco` or `Iso`; `token` comes
    /// back from [`Transport::take_sent`]. Never waits.
    #[inline]
    pub fn send<H: Clock + Barrier, X: Transport>(
        &mut self,
        hal: &H,
        xport: &mut X,
        kind: PacketType,
        handle: u16,
        packet: Segment,
        token: u32,
    ) -> Result<(), TxError> {
        self.flow.try_send(handle, hal.now())?;
        match xport.send_data(hal, kind, packet, token) {
            Ok(()) => {
                if kind == PacketType::Acl {
                    self.stats.acl_tx += 1;
                }
                Ok(())
            }
            Err(e) => {
                self.flow.unsend(handle);
                Err(TxError::Transport(e))
            }
        }
    }

    /// Account for an inbound data packet and decode it for the caller.
    #[inline]
    pub fn on_data<'p>(&mut self, p: Packet<'p>) -> Inbound<'p> {
        let inb = Inbound::data(p);
        match inb {
            Inbound::Acl { .. } => self.stats.acl_rx += 1,
            Inbound::Sco { .. } | Inbound::Iso { .. } => self.stats.sync_rx += 1,
            _ => self.stats.err_rx += 1,
        }
        inb
    }

    /// The data path's share of an event: Number Of Completed Packets
    /// returns credits; a successful (LE) Connection Complete adds the
    /// connection; a successful Disconnection Complete removes it and
    /// returns its in-flight packets to the pool.
    #[inline]
    pub fn on_event(&mut self, ev: &Event<'_>) {
        let added = match ev {
            Event::NumCompPkts(n) => {
                for (h, c) in n.iter() {
                    if !self.flow.completed(h, c) {
                        self.stats.nocp_overrun += 1;
                    }
                }
                return;
            }
            Event::ConnComplete(c) if c.status == 0 => {
                let link = if c.link_type == 0x01 {
                    LinkType::Acl
                } else {
                    LinkType::Sco
                };
                self.flow.add(c.handle, link)
            }
            Event::Le(LeEvent::ConnComplete(c)) if c.status == 0 => {
                self.flow.add(c.handle, LinkType::Le)
            }
            Event::DisconnComplete {
                status: 0, handle, ..
            } => {
                self.flow.remove(*handle);
                return;
            }
            _ => return,
        };
        if let Err(AddError::Full | AddError::Duplicate | AddError::BadHandle) = added {
            self.stats.conn_rejected += 1;
        }
    }
}
