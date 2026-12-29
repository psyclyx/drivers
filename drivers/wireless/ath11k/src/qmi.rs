//! The WLFW QMI client over QRTR (`qmi.c`, `net/qrtr/af_qrtr.c`), as a
//! pure value: it builds the packets the host sends on the MHI `IPCR` up
//! channel and digests the packets the firmware sends down. Transport
//! (which MHI buffers carry the bytes) is the caller's.
//!
//! The QRTR side is what the host needs to talk to one remote node: answer
//! the firmware node's `HELLO`, learn the WLFW server from its
//! `NEW_SERVER` announcement, acknowledge `confirm_rx` with `RESUME_TX`.
//! The QMI side tracks one outstanding request (Linux's `qmi_txn`) and
//! classifies indications.
//!
//! ```text
//! d = client.on_packet(down, &mut reply)?    // d.reply > 0: send reply[..d.reply] up (HELLO, RESUME_TX)
//! d.rx == QmiRx::ServerUp(addr)              // WLFW found
//! n = client.request(&mut up, msg::WLAN_MODE, |b, txn| wire::qmi::wlan_mode(b, txn, mode::NORMAL))?
//! d.rx == QmiRx::Response { msg, result, msg_at }  // matches the txn; down[msg_at.0..msg_at.1] is the message
//! d.rx == QmiRx::Indication { ind: Indication::FwReady, .. }
//! ```

use crate::error::{Fault, Invalid, Result, from_qmi, from_qrtr};
use crate::wire::qmi::{self, Indication};
use ::qmi::{Message, ServiceResult};
use qrtr::{Address, Command, Frame, Header, Kind, Service, Version};

/// Host-side QRTR node id (`qrtr_local_nid`'s default).
pub const HOST_NODE: u32 = 1;
/// The host client's port.
pub const HOST_PORT: u32 = 0x4000;

/// Where a request's QMI message starts: after the v1 header.
const ENVELOPE: usize = Version::V1.size();

/// What a packet from the firmware meant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QmiRx {
    /// The WLFW server announced itself.
    ServerUp(Address),
    /// The WLFW server left (`DEL_SERVER` / `BYE`).
    ServerDown,
    /// The response to the outstanding request.
    Response {
        /// Message id.
        msg: u16,
        /// `Ok`, or the `(result, error)` pair.
        result: core::result::Result<(), (u16, u16)>,
        /// Where the QMI message (header and TLVs) is in the packet.
        msg_at: (usize, usize),
    },
    /// An indication.
    Indication {
        /// Which.
        ind: Indication,
        /// Where the QMI message is in the packet.
        msg_at: (usize, usize),
    },
    /// The answer to the outstanding request does not decode: the request
    /// failed.
    BadResponse {
        /// Message id.
        msg: u16,
        /// What is wrong with it.
        why: Fault,
    },
    /// Linux drops this packet, and so did the client: a QRTR header or
    /// length that is wrong, or a QMI message that does not decode.
    Dropped(Fault),
    /// Nothing for the caller.
    Nothing,
}

/// One digested packet: what it meant, and the length of the reply the
/// host must send up first (zero: none).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Digest {
    /// The meaning.
    pub rx: QmiRx,
    /// `reply[..reply]` goes up before anything else (`HELLO`, `RESUME_TX`).
    pub reply: usize,
}

impl Digest {
    const fn rx(rx: QmiRx) -> Self {
        Self { rx, reply: 0 }
    }
}

/// One WLFW client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QmiClient {
    local: Address,
    service: Service,
    server: Option<Address>,
    remote_node: Option<u32>,
    txn: u16,
    pending: Option<::qmi::Header>,
}

impl QmiClient {
    /// A client for the WLFW instance `service_ins_id` (the chip row's
    /// `qmi_service_ins_id`).
    #[must_use]
    pub const fn new(service_ins_id: u8) -> Self {
        Self {
            local: Address::new(HOST_NODE, HOST_PORT),
            service: qmi::wlfw_service(service_ins_id),
            server: None,
            remote_node: None,
            txn: 0,
            pending: None,
        }
    }

    /// The WLFW server, once announced.
    pub const fn server(&self) -> Option<Address> {
        self.server
    }

    /// Is a request outstanding?
    pub const fn pending(&self) -> Option<u16> {
        match self.pending {
            Some(h) => Some(h.id),
            None => None,
        }
    }

    /// Forget the outstanding request (it timed out).
    pub const fn abandon(&mut self) {
        self.pending = None;
    }

    /// Forget the server and the remote node (the firmware restarted).
    pub const fn reset(&mut self) {
        self.server = None;
        self.remote_node = None;
        self.pending = None;
    }

    /// Build a QMI request for message `msg` with `encode` (which lays the
    /// QMI message for the transaction id it is given) inside a QRTR data
    /// packet to the WLFW server, into `out`. One request at a time.
    pub fn request(
        &mut self,
        out: &mut [u8],
        msg: u16,
        encode: impl FnOnce(&mut [u8], u16) -> ServiceResult<usize>,
    ) -> Result<usize> {
        let Some(server) = self.server else {
            return Err(Invalid::State.into());
        };
        if self.pending.is_some() || out.len() < ENVELOPE {
            return Err(Invalid::State.into());
        }
        self.txn = self.txn.wrapping_add(1).max(1);
        let n = encode(&mut out[ENVELOPE..], self.txn).map_err(from_qmi)?;
        let total = Header::new(Kind::Data, self.local, server)
            .write(out, n)
            .map_err(from_qrtr)?;
        self.pending = Some(::qmi::Header::request(self.txn, msg));
        Ok(total)
    }

    /// Digest one packet from the firmware; a reply the host must send
    /// (before acting on the packet) goes into `reply`. Nothing the
    /// firmware sends is an error here, only a `reply` that is too small.
    pub fn on_packet(&mut self, pkt: &[u8], reply: &mut [u8]) -> Result<Digest> {
        let f = match Frame::parse(pkt) {
            Ok(f) => f,
            // A type nobody knows is queued for a reader that ignores it.
            Err(qrtr::Error::Kind) => return Ok(Digest::rx(QmiRx::Nothing)),
            Err(e) => return Ok(Digest::rx(QmiRx::Dropped(Fault::Qrtr(e)))),
        };
        let (h, payload) = (f.header, f.payload);
        match h.kind {
            Kind::Hello => {
                self.remote_node = Some(h.source.node);
                // `qrtr_node_rx_work()`: answer HELLO with HELLO.
                let up = Header::new(
                    Kind::Hello,
                    Address::control(self.local.node),
                    Address::control(h.source.node),
                );
                Ok(Digest {
                    rx: QmiRx::Nothing,
                    reply: up
                        .encode(reply, &Command::Hello.bytes())
                        .map_err(from_qrtr)?,
                })
            }
            Kind::NewServer => match Command::parse(h.kind, payload) {
                Ok(Command::NewServer(s)) if s.service == self.service => {
                    self.server = Some(s.address);
                    Ok(Digest::rx(QmiRx::ServerUp(s.address)))
                }
                _ => Ok(Digest::rx(QmiRx::Nothing)),
            },
            Kind::DelServer | Kind::Bye => {
                let gone = match (h.kind, Command::parse(h.kind, payload), self.server) {
                    (Kind::Bye, _, Some(s)) => h.source.node == s.node,
                    (_, Ok(Command::DelServer(d)), Some(s)) => d.address == s,
                    _ => false,
                };
                if gone {
                    self.reset();
                    Ok(Digest::rx(QmiRx::ServerDown))
                } else {
                    Ok(Digest::rx(QmiRx::Nothing))
                }
            }
            Kind::Data => {
                let reply = if h.confirm {
                    // `qrtr_node_rx_work()`: the sender wants flow-control
                    // credit back, from the address it wrote to.
                    let from = Address::new(self.local.node, h.destination.port);
                    Header::new(Kind::ResumeTx, from, h.source)
                        .encode(reply, &Command::ResumeTx(h.destination).bytes())
                        .map_err(from_qrtr)?
                } else {
                    0
                };
                let at = h.version.size() + f.options.len();
                let rx = self.on_message(payload, (at, at + payload.len()));
                Ok(Digest { rx, reply })
            }
            _ => Ok(Digest::rx(QmiRx::Nothing)),
        }
    }

    /// Only a message somebody waits for or handles is decoded
    /// (`qmi_handle_message()`); the others are known by their header.
    fn on_message(&mut self, b: &[u8], msg_at: (usize, usize)) -> QmiRx {
        let h = match ::qmi::Header::parse(b) {
            Ok((h, _)) => h,
            // Linux has no handler for such a type.
            Err(::qmi::Error::Type(_)) => return QmiRx::Nothing,
            Err(e) => return QmiRx::Dropped(Fault::Qmi(e.into())),
        };
        match h.kind {
            ::qmi::Kind::Response if self.pending.is_some_and(|req| h.matches(req)) => {
                self.pending = None;
                let m = Message::parse(b).map_err(Into::into);
                match m.and_then(|m| qmi::status(&m)) {
                    Ok(s) => QmiRx::Response {
                        msg: h.id,
                        result: if s.is_ok() {
                            Ok(())
                        } else {
                            Err((s.result, s.error))
                        },
                        msg_at,
                    },
                    Err(e) => QmiRx::BadResponse {
                        msg: h.id,
                        why: Fault::Qmi(e),
                    },
                }
            }
            ::qmi::Kind::Indication => {
                let ind = Indication::of(h.id);
                match Message::parse(b) {
                    Err(e) if !matches!(ind, Indication::Other(_)) => {
                        QmiRx::Dropped(Fault::Qmi(e.into()))
                    }
                    _ => QmiRx::Indication { ind, msg_at },
                }
            }
            // A request, or a late answer to an abandoned one.
            _ => QmiRx::Nothing,
        }
    }

    /// A response's result as this crate's error.
    pub fn check(msg: u16, result: core::result::Result<(), (u16, u16)>) -> Result<()> {
        result.map_err(|(result, error)| Fault::QmiResult { msg, result, error }.into())
    }
}

#[cfg(test)]
#[allow(clippy::many_single_char_names, clippy::single_match_else)]
mod tests {
    use super::*;
    use qrtr::Server;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    fn pkt(kind: Kind, source: Address, payload: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; 128];
        let port = if kind == Kind::Data {
            HOST_PORT
        } else {
            qrtr::CONTROL
        };
        let n = Header::new(kind, source, Address::new(1, port))
            .encode(&mut out, payload)
            .unwrap();
        out.truncate(n);
        out
    }

    #[test]
    fn hello_server_request_response() {
        let mut c = QmiClient::new(1);
        let fw = Address::control(3);
        let mut reply = [0u8; 64];
        assert_eq!(
            c.on_packet(&pkt(Kind::Hello, fw, &[2, 0, 0, 0]), &mut reply)
                .unwrap(),
            Digest {
                rx: QmiRx::Nothing,
                reply: 52
            }
        );
        let s = Command::NewServer(Server {
            service: qmi::wlfw_service(1),
            address: Address::new(3, 9),
        });
        assert_eq!(
            c.on_packet(&pkt(Kind::NewServer, fw, &s.bytes()), &mut reply)
                .unwrap()
                .rx,
            QmiRx::ServerUp(Address::new(3, 9))
        );
        let mut up = [0u8; 128];
        let n = c
            .request(&mut up, qmi::msg::WLAN_MODE, |b, t| {
                qmi::wlan_mode(b, t, qmi::mode::NORMAL)
            })
            .unwrap();
        let f = Frame::parse(&up[..n]).unwrap();
        assert_eq!(f.header.destination, Address::new(3, 9));
        let txn = Message::parse(f.payload).unwrap().header.transaction;
        // The response.
        let mut b = [0u8; 32];
        let req = ::qmi::Header::request(txn, qmi::msg::WLAN_MODE);
        let m = ::qmi::respond(&mut b, req, ::qmi::Status::OK).unwrap();
        let mut p = pkt(Kind::Data, Address::new(3, 9), &b[..m]);
        // The firmware asks for flow-control credit.
        p[16] = 1;
        let d = c.on_packet(&p, &mut reply).unwrap();
        assert_eq!(
            d.rx,
            QmiRx::Response {
                msg: qmi::msg::WLAN_MODE,
                result: Ok(()),
                msg_at: (ENVELOPE, ENVELOPE + m),
            }
        );
        // RESUME_TX back to the sender, from the port it wrote to.
        let r = Frame::parse(&reply[..d.reply]).unwrap();
        assert_eq!(r.header.kind, Kind::ResumeTx);
        assert_eq!(r.header.source, Address::new(1, HOST_PORT));
        assert_eq!(r.header.destination, Address::new(3, 9));
        assert_eq!(&r.payload[4..12], &[1, 0, 0, 0, 0, 0x40, 0, 0]);
        assert_eq!(c.pending(), None);
    }

    /// The compact header (v2) carries the same conversation, its answers
    /// in v1 as Linux writes them; a packet whose size disagrees with its
    /// length is dropped, as is control traffic for another port
    /// (`qrtr_endpoint_post()`).
    #[test]
    fn compact_and_malformed_packets() {
        let v2 = |kind, source, to, options: &[u8], payload: &[u8]| {
            let mut out = vec![0u8; 128];
            let header = Header {
                version: Version::V2,
                confirm: kind == Kind::Data,
                ..Header::new(kind, source, to)
            };
            let f = Frame {
                header,
                options,
                payload,
            };
            let n = f.encode(&mut out).unwrap();
            out.truncate(n);
            out
        };
        let mut c = QmiClient::new(1);
        let mut reply = [0u8; 64];
        let server = Address::new(3, 9);
        let s = Command::NewServer(Server {
            service: qmi::wlfw_service(1),
            address: server,
        });
        let from = Address::control(3);
        let mut stray = pkt(Kind::Data, from, &s.bytes());
        stray[4] = Kind::NewServer as u8;
        let dropped = |e| Ok(Digest::rx(QmiRx::Dropped(Fault::Qrtr(e))));
        assert_eq!(
            c.on_packet(&stray, &mut reply),
            dropped(qrtr::Error::Address)
        );
        let up = v2(Kind::NewServer, from, Address::control(1), &[], &s.bytes());
        assert_eq!(
            c.on_packet(&up, &mut reply),
            Ok(Digest::rx(QmiRx::ServerUp(server)))
        );
        // FW_READY, after four bytes of options.
        let ready = [4, 0, 0, 0x21, 0, 0, 0];
        let p = v2(
            Kind::Data,
            server,
            Address::new(1, HOST_PORT),
            &[0; 4],
            &ready,
        );
        let d = c.on_packet(&p, &mut reply).unwrap();
        let (ind, msg_at) = (Indication::FwReady, (20, 27));
        assert_eq!(d.rx, QmiRx::Indication { ind, msg_at });
        assert_eq!(p[20..27], ready);
        let r = Frame::parse(&reply[..d.reply]).unwrap();
        assert_eq!(
            (r.header.version, r.header.kind),
            (Version::V1, Kind::ResumeTx)
        );

        let good = pkt(Kind::Data, server, &ready);
        assert!(c.on_packet(&good, &mut reply).is_ok());
        for bad in [&good[..good.len() - 1], &[&good[..], &[0; 4]].concat()] {
            assert_eq!(c.on_packet(bad, &mut reply), dropped(qrtr::Error::Length));
        }
    }
}
