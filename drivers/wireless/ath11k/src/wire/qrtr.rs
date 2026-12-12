//! QRTR packet framing (`net/qrtr/af_qrtr.c`, `include/uapi/linux/qrtr.h`):
//! what travels on the MHI `IPCR` channels (20 up, 21 down) between the
//! host's QRTR node and the WLAN firmware's. The QMI messages of
//! [`super::qmi`] are the payload of `QRTR_TYPE_DATA` packets; the name
//! service's control packets (`struct qrtr_ctrl_pkt`) tell the host which
//! node and port serve WLFW.
//!
//! Version 1 header (`struct qrtr_hdr_v1`), eight little-endian words;
//! the payload follows, padded to four bytes (`ALIGN(len, 4)`).

/// `sizeof(struct qrtr_hdr_v1)`.
pub const HDR_LEN: usize = 32;
/// `QRTR_PROTO_VER_1`.
pub const PROTO_VER_1: u32 = 1;
/// `QRTR_PORT_CTRL`: the control port.
pub const PORT_CTRL: u32 = 0xffff_fffe;
/// `QRTR_NODE_BCAST`.
pub const NODE_BCAST: u32 = 0xffff_ffff;
/// `sizeof(struct qrtr_ctrl_pkt)`: command plus four words.
pub const CTRL_LEN: usize = 20;

/// `enum qrtr_pkt_type`.
pub mod ty {
    /// `QRTR_TYPE_DATA`.
    pub const DATA: u32 = 1;
    /// `QRTR_TYPE_HELLO`.
    pub const HELLO: u32 = 2;
    /// `QRTR_TYPE_BYE`.
    pub const BYE: u32 = 3;
    /// `QRTR_TYPE_NEW_SERVER`.
    pub const NEW_SERVER: u32 = 4;
    /// `QRTR_TYPE_DEL_SERVER`.
    pub const DEL_SERVER: u32 = 5;
    /// `QRTR_TYPE_DEL_CLIENT`.
    pub const DEL_CLIENT: u32 = 6;
    /// `QRTR_TYPE_RESUME_TX`.
    pub const RESUME_TX: u32 = 7;
    /// `QRTR_TYPE_EXIT`.
    pub const EXIT: u32 = 8;
    /// `QRTR_TYPE_PING`.
    pub const PING: u32 = 9;
    /// `QRTR_TYPE_NEW_LOOKUP`.
    pub const NEW_LOOKUP: u32 = 10;
    /// `QRTR_TYPE_DEL_LOOKUP`.
    pub const DEL_LOOKUP: u32 = 11;
}

/// An address: node and port.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Addr {
    /// Node id.
    pub node: u32,
    /// Port id.
    pub port: u32,
}

/// `struct qrtr_hdr_v1`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// `type` ([`ty`]).
    pub ty: u32,
    /// Source.
    pub src: Addr,
    /// `confirm_rx`: the sender wants a `RESUME_TX` back.
    pub confirm_rx: bool,
    /// `size`: payload bytes (before padding).
    pub size: u32,
    /// Destination.
    pub dst: Addr,
}

/// Why a packet did not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QrtrError {
    /// Shorter than the header.
    Short(usize),
    /// Not version 1.
    Version(u32),
    /// The payload size runs past the packet.
    Size {
        /// Claimed.
        size: u32,
        /// Bytes after the header.
        have: usize,
    },
    /// The output buffer is too small.
    NoRoom {
        /// Bytes needed.
        need: usize,
        /// Bytes available.
        have: usize,
    },
}

impl core::fmt::Display for QrtrError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::Short(n) => write!(f, "qrtr packet of {n} bytes has no header"),
            Self::Version(v) => write!(f, "qrtr version {v} not supported"),
            Self::Size { size, have } => write!(f, "qrtr payload {size} bytes but {have} present"),
            Self::NoRoom { need, have } => {
                write!(f, "qrtr packet needs {need} bytes, buffer has {have}")
            }
        }
    }
}

const fn w(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]])
}

impl Header {
    /// Encode.
    #[must_use]
    pub const fn encode(&self) -> [u8; HDR_LEN] {
        let words = [
            PROTO_VER_1,
            self.ty,
            self.src.node,
            self.src.port,
            self.confirm_rx as u32,
            self.size,
            self.dst.node,
            self.dst.port,
        ];
        let mut b = [0; HDR_LEN];
        let mut i = 0;
        while i < 8 {
            let x = words[i].to_le_bytes();
            b[4 * i] = x[0];
            b[4 * i + 1] = x[1];
            b[4 * i + 2] = x[2];
            b[4 * i + 3] = x[3];
            i += 1;
        }
        b
    }

    /// Decode a packet: the header and the payload (`size` bytes).
    pub fn parse(b: &[u8]) -> Result<(Self, &[u8]), QrtrError> {
        if b.len() < HDR_LEN {
            return Err(QrtrError::Short(b.len()));
        }
        if w(b, 0) != PROTO_VER_1 {
            return Err(QrtrError::Version(w(b, 0)));
        }
        let h = Self {
            ty: w(b, 1),
            src: Addr {
                node: w(b, 2),
                port: w(b, 3),
            },
            confirm_rx: w(b, 4) != 0,
            size: w(b, 5),
            dst: Addr {
                node: w(b, 6),
                port: w(b, 7),
            },
        };
        let have = b.len() - HDR_LEN;
        if h.size as usize > have {
            return Err(QrtrError::Size { size: h.size, have });
        }
        Ok((h, &b[HDR_LEN..HDR_LEN + h.size as usize]))
    }
}

/// Write a packet (header, payload, padding to four bytes) into `out`;
/// returns its length.
pub fn build(out: &mut [u8], h: &Header, payload: &[u8]) -> Result<usize, QrtrError> {
    let padded = payload.len().next_multiple_of(4);
    let need = HDR_LEN + padded;
    if need > out.len() {
        return Err(QrtrError::NoRoom {
            need,
            have: out.len(),
        });
    }
    let h = Header {
        size: payload.len() as u32,
        ..*h
    };
    out[..HDR_LEN].copy_from_slice(&h.encode());
    out[HDR_LEN..HDR_LEN + payload.len()].copy_from_slice(payload);
    out[HDR_LEN + payload.len()..need].fill(0);
    Ok(need)
}

/// `struct qrtr_ctrl_pkt` for the server and lookup commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Server {
    /// `cmd` (`QRTR_TYPE_NEW_SERVER`, `DEL_SERVER`, `NEW_LOOKUP`, ..).
    pub cmd: u32,
    /// `server.service`.
    pub service: u32,
    /// `server.instance`: `version | instance << 8` (`qmi_add_lookup()`).
    pub instance: u32,
    /// `server.node`.
    pub node: u32,
    /// `server.port`.
    pub port: u32,
}

impl Server {
    /// Encode.
    #[must_use]
    pub fn encode(&self) -> [u8; CTRL_LEN] {
        let mut b = [0; CTRL_LEN];
        for (i, v) in [self.cmd, self.service, self.instance, self.node, self.port]
            .iter()
            .enumerate()
        {
            b[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
        }
        b
    }
    /// Decode a control payload.
    #[must_use]
    pub const fn decode(p: &[u8]) -> Option<Self> {
        if p.len() < CTRL_LEN {
            return None;
        }
        Some(Self {
            cmd: w(p, 0),
            service: w(p, 1),
            instance: w(p, 2),
            node: w(p, 3),
            port: w(p, 4),
        })
    }
}

/// The lookup instance for WLFW on a chip (`qmi_add_lookup(..,
/// ATH11K_QMI_WLFW_SERVICE_VERS_V01, ab->qmi.service_ins_id)`).
#[must_use]
pub const fn wlfw_instance(service_ins_id: u8) -> u32 {
    super::qmi::WLFW_SERVICE_VERS_V01 | (service_ins_id as u32) << 8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    proptest! {
        #[test]
        fn round_trip(t: u32, sn: u32, sp: u32, c: bool, dn: u32, dp: u32, payload in proptest::collection::vec(any::<u8>(), 0..40)) {
            let h = Header { ty: t, src: Addr { node: sn, port: sp }, confirm_rx: c, size: 0, dst: Addr { node: dn, port: dp } };
            let mut out = [0u8; 80];
            let n = build(&mut out, &h, &payload).unwrap();
            prop_assert_eq!(n % 4, 0);
            let (g, p) = Header::parse(&out[..n]).unwrap();
            prop_assert_eq!(g, Header { size: payload.len() as u32, ..h });
            prop_assert_eq!(p, payload.as_slice());
        }
        #[test]
        fn parse_never_panics(b in proptest::collection::vec(any::<u8>(), 0..64)) {
            let _ = Header::parse(&b);
            let _ = Server::decode(&b);
        }
    }
}
