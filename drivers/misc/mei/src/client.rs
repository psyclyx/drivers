//! One host client's connection to one ME client (`struct mei_cl`, the
//! parts of `client.c` that are state rather than I/O), as a plain value
//! the caller owns: its addresses, connection state, flow-control credits,
//! and the progress of the message being sent and the one being received.
//!
//! The [`Controller`](crate::Controller) does the I/O (connect, send a
//! fragment, grant a read credit) on a `&mut Connection`; the events it
//! reads come back as [`ClientEvent`]s and [`Fragment`]s that the owner
//! applies with [`Connection::on_event`] and [`Connection::on_data`].
//! Nothing here touches a register.

use crate::hbm::{ClientEvent, ClientEventKind, MeClient};
use crate::wire::hbm::Status;
use crate::wire::uuid::Uuid;

/// `enum mei_file_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnState {
    /// `MEI_FILE_INITIALIZING`: opened, not connected.
    Initializing,
    /// `MEI_FILE_CONNECTING`: the connect request is out.
    Connecting,
    /// `MEI_FILE_CONNECTED`.
    Connected,
    /// `MEI_FILE_DISCONNECTING`: the host's disconnect request is out.
    Disconnecting,
    /// The ME asked to disconnect; the host owes a disconnect response.
    DisconnectRequested,
    /// `MEI_FILE_DISCONNECT_REPLY`: a connect was refused.
    DisconnectReply,
    /// `MEI_FILE_DISCONNECT_REQUIRED`: a connect timed out on an ME with
    /// `hbm_f_dot_supported`; disconnect before trying again.
    DisconnectRequired,
    /// `MEI_FILE_DISCONNECTED`.
    Disconnected,
}

/// A piece of client data read from the ME buffer, borrowed from the
/// controller until its next read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fragment<'a> {
    /// ME client address.
    pub me_addr: u8,
    /// Host client address (0 for a fixed-address client).
    pub host_addr: u8,
    /// The virtual tag of an extended header, if any.
    pub vtag: Option<u8>,
    /// The last fragment of the message.
    pub complete: bool,
    /// The payload.
    pub bytes: &'a [u8],
}

/// What a connection did with a [`Fragment`] (`mei_cl_irq_read_msg()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// Not for this connection.
    NotMine,
    /// Appended; more to come.
    Partial,
    /// The message is complete: this many bytes of the buffer.
    Complete(usize),
    /// Discarded: no read was pending ("pending read cb not found") or the
    /// connection is not connected.
    Discarded,
    /// The message did not fit the buffer; this, its last fragment, ends
    /// it; the bytes are discarded (`-EMSGSIZE`).
    Overflow {
        /// Bytes the message had reached.
        len: usize,
    },
}

/// What applying a [`ClientEvent`] changed (`mei_hbm_cl_res()` and the
/// rest of `mei_hbm_dispatch()`'s per-client cases).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnEvent {
    /// The connect succeeded.
    Connected,
    /// The connect was refused with this status.
    Refused(Status),
    /// The host's disconnect completed.
    Disconnected,
    /// The ME wants the client disconnected; answer with
    /// [`Controller::disconnect_reply`](crate::Controller::disconnect_reply).
    DisconnectRequested,
    /// A send credit arrived.
    Credit,
    /// Notifications are now on (true) or off, or the request failed.
    Notify {
        /// The outcome.
        status: Status,
        /// Whether notifications are enabled now.
        enabled: bool,
    },
    /// An asynchronous notification.
    Notification,
}

/// A host client's connection to an ME client.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Connection {
    pub(crate) generation: u32,
    pub(crate) host_id: u8,
    pub(crate) me_addr: u8,
    pub(crate) uuid: Uuid,
    pub(crate) fixed: bool,
    pub(crate) single_recv_buf: bool,
    pub(crate) mtu: u32,
    pub(crate) state: ConnState,
    pub(crate) status: Status,
    /// `tx_flow_ctrl_creds`.
    pub(crate) tx_creds: u8,
    /// Bytes of the current outgoing message already written (`cb->buf_idx`).
    pub(crate) tx_sent: usize,
    /// Length of the message being sent (checked on every fragment).
    pub(crate) tx_total: usize,
    /// `rx_flow_ctrl_creds`: a read was granted to the ME.
    pub(crate) rx_pending: bool,
    pub(crate) rx_len: usize,
    pub(crate) rx_overflow: bool,
    pub(crate) vtag: u8,
    pub(crate) notify: bool,
}

impl Connection {
    /// A connection value for `client` with host address `host_id`, on
    /// link generation `generation` (see
    /// [`Controller::open`](crate::Controller::open)).
    #[must_use]
    pub(crate) const fn new(client: &MeClient, host_id: u8, generation: u32) -> Self {
        Self {
            generation,
            host_id,
            me_addr: client.addr,
            uuid: client.props.uuid,
            fixed: client.props.fixed_address != 0,
            single_recv_buf: client.props.single_recv_buf,
            mtu: client.props.max_msg_length,
            state: ConnState::Initializing,
            status: Status::SUCCESS,
            tx_creds: 0,
            tx_sent: 0,
            tx_total: 0,
            rx_pending: false,
            rx_len: 0,
            rx_overflow: false,
            vtag: 0,
            notify: false,
        }
    }

    /// The ME client's address.
    #[must_use]
    pub const fn me_addr(&self) -> u8 {
        self.me_addr
    }
    /// `mei_cl_host_addr()`: the host address on the wire (0 for a
    /// fixed-address client).
    #[must_use]
    pub const fn host_addr(&self) -> u8 {
        if self.fixed { 0 } else { self.host_id }
    }
    /// The host client id allocated for this connection.
    #[must_use]
    pub const fn host_id(&self) -> u8 {
        self.host_id
    }
    /// The ME client's UUID.
    #[must_use]
    pub const fn uuid(&self) -> Uuid {
        self.uuid
    }
    /// `mei_cl_mtu()`.
    #[must_use]
    pub const fn mtu(&self) -> u32 {
        self.mtu
    }
    /// `mei_cl_is_fixed_address()`.
    #[must_use]
    pub const fn is_fixed(&self) -> bool {
        self.fixed
    }
    /// The connection state.
    #[must_use]
    pub const fn state(&self) -> ConnState {
        self.state
    }
    /// `mei_cl_is_connected()`.
    #[must_use]
    pub const fn is_connected(&self) -> bool {
        matches!(self.state, ConnState::Connected)
    }
    /// The last status the ME answered.
    #[must_use]
    pub const fn status(&self) -> Status {
        self.status
    }
    /// Send credits held (per-connection; a single-receive-buffer client's
    /// credits are the controller's).
    #[must_use]
    pub const fn tx_credits(&self) -> u8 {
        self.tx_creds
    }
    /// Bytes of a partly sent message, if one is in flight.
    #[must_use]
    pub const fn tx_in_progress(&self) -> Option<usize> {
        if self.tx_sent == 0 {
            None
        } else {
            Some(self.tx_sent)
        }
    }
    /// A read credit is out (the ME may send one message).
    #[must_use]
    pub const fn read_pending(&self) -> bool {
        self.rx_pending
    }
    /// Notifications are enabled (`cl->notify_en`).
    #[must_use]
    pub const fn notifications(&self) -> bool {
        self.notify
    }
    /// The virtual tag sent with each message (0: none).
    #[must_use]
    pub const fn vtag(&self) -> u8 {
        self.vtag
    }
    /// Send `vtag` in an extended header with each message (needs an ME
    /// granting `HBM_CAP_VT` and a client with `vt_supported`).
    pub const fn set_vtag(&mut self, vtag: u8) {
        self.vtag = vtag;
    }
    /// The link generation this connection belongs to.
    #[must_use]
    pub const fn generation(&self) -> u32 {
        self.generation
    }

    /// `mei_hbm_cl_addr_equal()` / `mei_cl_hbm_equal()`.
    #[must_use]
    pub const fn matches(&self, me_addr: u8, host_addr: u8) -> bool {
        self.me_addr == me_addr && self.host_addr() == host_addr
    }

    /// Forget any message half sent or half received (a link reset, or a
    /// disconnect).
    pub(crate) const fn drop_io(&mut self) {
        self.tx_sent = 0;
        self.tx_total = 0;
        self.rx_pending = false;
        self.rx_len = 0;
        self.rx_overflow = false;
    }

    /// Apply `ev` if it is about this connection: `mei_hbm_cl_connect_res()`,
    /// `mei_hbm_cl_disconnect_res()`, `mei_hbm_fw_disconnect_req()`,
    /// `mei_hbm_cl_tx_flow_ctrl_creds_res()`, the notify responses and
    /// `mei_hbm_cl_notify()`. Returns what changed, or `None` when the event
    /// is someone else's (or does not fit the state).
    pub fn on_event(&mut self, ev: &ClientEvent) -> Option<ConnEvent> {
        // A single-receive-buffer client is credited as a whole (host
        // address 0); the controller keeps the count, every connection to
        // the client may spend it.
        if self.single_recv_buf
            && ev.me_addr == self.me_addr
            && ev.host_addr == 0
            && ev.kind == ClientEventKind::FlowControl
        {
            return Some(ConnEvent::Credit);
        }
        if !self.matches(ev.me_addr, ev.host_addr) {
            return None;
        }
        Some(match ev.kind {
            ClientEventKind::ConnectResponse(status) => {
                if self.state != ConnState::Connecting {
                    return None;
                }
                self.status = status;
                if status.is_ok() {
                    self.state = ConnState::Connected;
                    self.tx_creds = 0;
                    ConnEvent::Connected
                } else {
                    self.state = ConnState::DisconnectReply;
                    ConnEvent::Refused(status)
                }
            }
            ClientEventKind::DisconnectResponse(status) => {
                if self.state != ConnState::Disconnecting {
                    return None;
                }
                self.status = status;
                self.state = ConnState::Disconnected;
                self.drop_io();
                ConnEvent::Disconnected
            }
            ClientEventKind::DisconnectRequest => {
                self.state = ConnState::DisconnectRequested;
                self.drop_io();
                ConnEvent::DisconnectRequested
            }
            ClientEventKind::FlowControl => {
                // Host address 0 credits a single-receive-buffer client as
                // a whole; the controller keeps that count.
                if self.host_addr() != 0 {
                    self.tx_creds = self.tx_creds.saturating_add(1);
                }
                ConnEvent::Credit
            }
            ClientEventKind::NotifyResponse { status, start } => {
                // `mei_hbm_cl_notify_start_res()` / `_stop_res()`.
                let ok = if start {
                    status.is_ok() || status == Status::ALREADY_STARTED
                } else {
                    status.is_ok() || status == Status::NOT_STARTED
                };
                if ok {
                    self.notify = start;
                }
                self.status = status;
                ConnEvent::Notify {
                    status,
                    enabled: self.notify,
                }
            }
            ClientEventKind::Notification => ConnEvent::Notification,
        })
    }

    /// `mei_cl_irq_read_msg()`: append `f` to the message being received
    /// into `buf` (the same buffer for every fragment of a message).
    pub fn on_data(&mut self, f: &Fragment<'_>, buf: &mut [u8]) -> Rx {
        if !self.matches(f.me_addr, f.host_addr) {
            return Rx::NotMine;
        }
        if !self.is_connected() || (!self.rx_pending && !self.fixed) {
            return Rx::Discarded;
        }
        let end = self.rx_len.saturating_add(f.bytes.len());
        if self.rx_overflow || end > buf.len() {
            self.rx_overflow = true;
            self.rx_len = end;
        } else {
            buf[self.rx_len..end].copy_from_slice(f.bytes);
            self.rx_len = end;
        }
        if !f.complete {
            return Rx::Partial;
        }
        let len = self.rx_len;
        let overflow = self.rx_overflow;
        self.rx_len = 0;
        self.rx_overflow = false;
        self.rx_pending = false;
        if overflow {
            Rx::Overflow { len }
        } else {
            Rx::Complete(len)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::hbm::ClientProperties;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn conn(fixed: bool) -> Connection {
        let c = MeClient {
            addr: 4,
            props: ClientProperties {
                fixed_address: u8::from(fixed),
                max_msg_length: 64,
                ..ClientProperties::default()
            },
            tx_creds: 0,
        };
        let mut k = Connection::new(&c, 9, 1);
        k.state = ConnState::Connected;
        k
    }

    fn ev(host: u8, kind: ClientEventKind) -> ClientEvent {
        ClientEvent {
            me_addr: 4,
            host_addr: host,
            kind,
        }
    }

    #[test]
    fn events_follow_mei_hbm_cl_res() {
        let mut c = conn(false);
        c.state = ConnState::Connecting;
        assert_eq!(c.on_event(&ev(8, ClientEventKind::FlowControl)), None);
        assert_eq!(
            c.on_event(&ev(9, ClientEventKind::ConnectResponse(Status::REJECTED))),
            Some(ConnEvent::Refused(Status::REJECTED))
        );
        assert_eq!(c.state(), ConnState::DisconnectReply);
        c.state = ConnState::Connecting;
        assert_eq!(
            c.on_event(&ev(9, ClientEventKind::ConnectResponse(Status::SUCCESS))),
            Some(ConnEvent::Connected)
        );
        c.on_event(&ev(9, ClientEventKind::FlowControl));
        assert_eq!(c.tx_credits(), 1);
        assert_eq!(
            c.on_event(&ev(9, ClientEventKind::DisconnectRequest)),
            Some(ConnEvent::DisconnectRequested)
        );
        // A fixed client is addressed with host 0.
        let mut f = conn(true);
        assert!(f.matches(4, 0));
        assert_eq!(f.on_event(&ev(9, ClientEventKind::Notification)), None);
        assert_eq!(
            f.on_event(&ev(
                0,
                ClientEventKind::NotifyResponse {
                    status: Status::ALREADY_STARTED,
                    start: true
                }
            )),
            Some(ConnEvent::Notify {
                status: Status::ALREADY_STARTED,
                enabled: true
            })
        );
    }

    #[test]
    fn reads_need_a_credit_unless_fixed() {
        let mut c = conn(false);
        let mut buf = [0u8; 8];
        let f = Fragment {
            me_addr: 4,
            host_addr: 9,
            vtag: None,
            complete: true,
            bytes: b"hi",
        };
        assert_eq!(c.on_data(&f, &mut buf), Rx::Discarded);
        c.rx_pending = true;
        assert_eq!(c.on_data(&f, &mut buf), Rx::Complete(2));
        assert!(!c.read_pending());
        let mut k = conn(true);
        let f = Fragment { host_addr: 0, ..f };
        assert_eq!(k.on_data(&f, &mut buf), Rx::Complete(2));
    }

    proptest! {
        /// Reassembly against concatenation: any split of a message into
        /// fragments yields the message, or `Overflow` with its length when
        /// it exceeds the buffer.
        #[test]
        fn reassembles(msg in prop::collection::vec(any::<u8>(), 0..200), cuts in prop::collection::vec(0usize..200, 0..6), cap in 0usize..160) {
            let mut c = conn(false);
            c.rx_pending = true;
            let mut cuts: Vec<usize> = cuts.into_iter().map(|x| x.min(msg.len())).collect();
            cuts.push(0);
            cuts.push(msg.len());
            cuts.sort_unstable();
            cuts.dedup();
            let mut buf = std::vec![0u8; cap];
            let mut last = Rx::Partial;
            let pieces: Vec<_> = cuts.windows(2).map(|w| &msg[w[0]..w[1]]).collect();
            let pieces = if pieces.is_empty() { std::vec![&msg[..]] } else { pieces };
            for (i, p) in pieces.iter().enumerate() {
                let f = Fragment { me_addr: 4, host_addr: 9, vtag: None, complete: i + 1 == pieces.len(), bytes: p };
                last = c.on_data(&f, &mut buf);
            }
            if msg.len() <= cap {
                prop_assert_eq!(last, Rx::Complete(msg.len()));
                prop_assert_eq!(&buf[..msg.len()], &msg[..]);
            } else {
                prop_assert_eq!(last, Rx::Overflow { len: msg.len() });
            }
            prop_assert!(!c.read_pending());
        }
    }
}
