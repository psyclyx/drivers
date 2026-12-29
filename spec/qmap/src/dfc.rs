//! MAP in-band data flow control v1. Multi-byte fields are network order.
//! linux: techpack/datarmnet/core/dfc_qmap.c.
use crate::{
    Checksum, Error, HEADER, Mode, Result, View,
    control::{self, Command, Header, Kind},
    put, short, word,
};
use hw::ByteSource;
/// Protocol revision.
pub const VERSION: u8 = 1;
/// Register for grant indications.
pub const CONFIG: u8 = 10;
/// Flow grant or transmit link indication.
pub const INDICATION: u8 = 11;
/// Read a bearer grant.
pub const QUERY: u8 = 12;
/// End-marker request and confirmation.
pub const END_MARKER: u8 = 13;
/// Bytes of the v5 checksum header.
const CHECK: usize = 4;
/// `next_hdr` of the first MAP byte.
const NEXT: u8 = 64;
/// Largest known DFC command, including both headers.
pub const MAX: usize = HEADER + control::BYTES + 20;

/// Endpoint for grant indications.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Config {
    /// Peripheral type.
    pub endpoint: u32,
    /// Interface number.
    pub interface: u32,
    /// Subscribe to transmit link state.
    pub link: bool,
}
/// Byte grant and optional receive accounting.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Grant {
    /// Available transmit bytes.
    pub bytes: u32,
    /// Modem-reported received bytes.
    pub received: Option<u32>,
    /// Bidirectional TCP bearer.
    pub bidirectional: bool,
}
/// Grant or transmit link status notification.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Indication {
    /// Bearer number.
    pub bearer: u8,
    /// Sequence number used by the end marker.
    pub sequence: u16,
    /// Three-bit bearer status.
    pub status: u8,
    /// Present for a transmit link change. Otherwise apply the grant.
    pub link: Option<bool>,
    /// The modem moved the bearer to the low-latency channel (sm8850
    /// `ll_status`; reserved and zero before).
    pub low_latency: bool,
    /// Grant and traffic value fields.
    pub grant: Grant,
}
/// Command body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Body {
    /// Configure endpoint and interface.
    Configure(Config),
    /// Grant or transmit state notification.
    Indication(Indication),
    /// Query one bearer.
    Query(u8),
    /// Query result. An absent grant indicates an invalid bearer.
    Reply(u8, Option<Grant>),
    /// End marker, carrying bearer and sequence.
    End(u8, u16),
    /// Header-only result carrying the original command number.
    Status(u8),
}
impl Body {
    /// On-wire command number.
    pub const fn code(self) -> u8 {
        match self {
            Self::Configure(_) => CONFIG,
            Self::Indication(_) => INDICATION,
            Self::Query(_) | Self::Reply(..) => QUERY,
            Self::End(..) => END_MARKER,
            Self::Status(code) => code,
        }
    }
    /// Payload size excluding MAP headers.
    pub const fn size(self) -> usize {
        match self {
            Self::Configure(_) | Self::Reply(..) => 16,
            Self::Indication(_) => 20,
            Self::Query(_) => 8,
            Self::End(..) => 12,
            Self::Status(_) => 0,
        }
    }
    fn check(self, kind: Kind) -> Result<()> {
        if let Self::Indication(v) = self
            && v.status >= 8
        {
            return Err(Error::Value);
        }
        let valid = match self {
            Self::Status(_) => kind != Kind::Request,
            Self::Query(_) => kind == Kind::Request,
            Self::Reply(..) => kind == Kind::Ack,
            _ => matches!(kind, Kind::Request | Kind::Ack),
        };
        if valid { Ok(()) } else { Err(Error::Command) }
    }
    fn pack(self, b: &mut [u8]) {
        if b.is_empty() {
            return;
        }
        b.fill(0);
        b[0] = VERSION;
        match self {
            Self::Configure(c) => {
                b[1] = INDICATION;
                b[3] = u8::from(c.link);
                put(b, 4, c.endpoint);
                put(b, 8, c.interface);
            }
            Self::Indication(v) => {
                b[2..4].copy_from_slice(&v.sequence.to_be_bytes());
                b[5] = u8::from(v.link.is_some())
                    | u8::from(v.link == Some(true)) << 1
                    | u8::from(v.grant.received.is_some()) << 2;
                b[6] = v.bearer;
                b[7] =
                    u8::from(v.grant.bidirectional) | v.status << 1 | u8::from(v.low_latency) << 4;
                put(b, 8, v.grant.bytes);
                put(b, 12, v.grant.received.unwrap_or_default());
            }
            Self::Query(id) => b[2] = id,
            Self::Reply(id, grant) => {
                b[1] = id;
                if let Some(v) = grant {
                    b[2] = u8::from(v.bidirectional) | u8::from(v.received.is_some()) << 1;
                    put(b, 4, v.bytes);
                    put(b, 8, v.received.unwrap_or_default());
                } else {
                    b[3] = 1;
                }
            }
            Self::End(id, sequence) => {
                b[2] = id;
                b[6..8].copy_from_slice(&sequence.to_be_bytes());
            }
            Self::Status(_) => {}
        }
    }
    fn unpack(h: Header, b: &[u8]) -> Result<Self> {
        if h.kind != Kind::Request && (b.is_empty() || h.kind != Kind::Ack) {
            return Ok(Self::Status(h.code));
        }
        if b.first() != Some(&VERSION) {
            return Err(Error::Value);
        }
        let result = match (h.code, h.kind, b.len()) {
            (CONFIG, _, 16) if b[1] == INDICATION => Self::Configure(Config {
                endpoint: word(b, 4),
                interface: word(b, 8),
                link: b[3] & 1 != 0,
            }),
            (INDICATION, _, 20) => Self::Indication(Indication {
                sequence: short(b, 2),
                link: (b[5] & 1 != 0).then_some(b[5] & 2 != 0),
                status: (b[7] >> 1) & 7,
                low_latency: b[7] & 16 != 0,
                bearer: b[6],
                grant: Grant {
                    bytes: word(b, 8),
                    received: (b[5] & 4 != 0).then(|| word(b, 12)),
                    bidirectional: b[7] & 1 != 0,
                },
            }),
            (QUERY, Kind::Request, 8) => Self::Query(b[2]),
            (QUERY, Kind::Ack, 16) => Self::Reply(
                b[1],
                (b[3] & 1 == 0).then(|| Grant {
                    bytes: word(b, 4),
                    received: (b[2] & 2 != 0).then(|| word(b, 8)),
                    bidirectional: b[2] & 1 != 0,
                }),
            ),
            (END_MARKER, _, 12) => Self::End(b[2], short(b, 6)),
            _ => return Err(Error::Command),
        };
        result.check(h.kind)?;
        Ok(result)
    }
}
/// Complete logical DFC packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    /// MAP interface identifier.
    pub mux: u8,
    /// Transaction ID in host representation.
    pub transaction: u32,
    /// Command or result type.
    pub kind: Kind,
    /// DFC fields.
    pub body: Body,
}
impl Packet {
    /// New request. The caller chooses a non-conflicting transaction number.
    pub const fn request(mux: u8, transaction: u32, body: Body) -> Self {
        Self {
            mux,
            transaction,
            kind: Kind::Request,
            body,
        }
    }
    /// Total wire bytes including both headers.
    pub const fn size(self) -> usize {
        HEADER + control::BYTES + self.body.size()
    }
    /// Write an unpadded request, reply or indication.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        self.body.check(self.kind)?;
        let h = Header {
            kind: self.kind,
            ..Header::request(self.body.code(), self.transaction)
        };
        self.body.pack(h.prepare(self.mux, self.body.size(), dst)?);
        Ok(self.size())
    }
    /// Bytes of [`Self::write_v5`].
    pub const fn size_v5(self) -> usize {
        self.size() + CHECK
    }
    /// Write the packet with a v5 checksum header between the MAP and the
    /// command header, for an uplink data channel in v5 format. The length
    /// field leaves the extra header out. Only the uplink has such commands:
    /// a received command never carries an extension.
    /// linux: sm8850 dfc_qmap.c struct qmapv5_dfc_end_marker_cnf.
    pub fn write_v5(self, dst: &mut [u8]) -> Result<usize> {
        let n = self.size_v5();
        let dst = dst.get_mut(..n).ok_or(Error::Space)?;
        self.write(dst)?;
        dst.copy_within(HEADER..n - CHECK, HEADER + CHECK);
        dst[0] |= NEXT;
        dst[HEADER..HEADER + CHECK].copy_from_slice(&Checksum::default().bytes());
        Ok(n)
    }
    /// Decode what [`Self::write_v5`] wrote, as the modem does.
    pub fn parse_v5(src: &(impl ByteSource + ?Sized)) -> Result<Self> {
        let src = View::new(src);
        let head = src.field::<HEADER>(0)?;
        if head[0] & NEXT == 0 {
            return Err(Error::Mode);
        }
        Checksum::read(src.field(HEADER)?)?;
        let mut b = [0; MAX];
        let body = src.slice(HEADER + CHECK, src.len() - HEADER - CHECK)?;
        let out = b.get_mut(..HEADER + body.len()).ok_or(Error::Length)?;
        out[..HEADER].copy_from_slice(&head);
        out[0] &= !NEXT;
        body.copy(&mut out[HEADER..])?;
        Self::parse(Command::parse(Mode::Plain.parse(&*out)?)?)
    }
    /// Decode a DFC command. The payload is at most twenty bytes.
    pub fn parse<S: ByteSource + ?Sized>(command: Command<'_, S>) -> Result<Self> {
        let mut b = [0; 20];
        let n = command.data().copy(&mut b).map_err(|_| Error::Length)?;
        let header = command.header();
        let body = Body::unpack(header, &b[..n])?;
        Ok(Self {
            mux: command.mux(),
            transaction: header.transaction,
            kind: header.kind,
            body,
        })
    }
    /// Require the same mux, transaction and command, and for a successful
    /// query or end-marker confirmation the correct target bearer.
    pub fn answers(self, request: Self) -> bool {
        if self.kind == Kind::Request
            || request.kind != Kind::Request
            || self.mux != request.mux
            || self.transaction != request.transaction
            || self.body.code() != request.body.code()
        {
            return false;
        }
        match (request.body, self.body) {
            (_, Body::Status(_)) => {
                self.kind != Kind::Ack || !matches!(request.body, Body::Query(_) | Body::End(..))
            }
            (Body::Query(id), Body::Reply(got, _)) => id == got,
            _ => request.body == self.body,
        }
    }
}

/// Threshold and end-of-data message on a link using QMI DFC.
pub const ACK: u8 = 4;
/// A QMI-driven flow reports a threshold crossing or exhausted grant over MAP.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Trigger {
    /// No grant remains.
    Disable = 1,
    /// Remaining data reached the configured threshold.
    Threshold = 2,
}
/// Version 2 MAP command paired with the QMI DFC service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Logical link.
    pub mux: u8,
    /// Uplink transaction number.
    pub transaction: u32,
    /// Bearer whose grant changed.
    pub bearer: u8,
    /// Modem flow sequence.
    pub sequence: u16,
    /// Condition that triggered this acknowledgement.
    pub trigger: Trigger,
}
impl Event {
    /// Complete MAP size, with no v4 trailer.
    pub const SIZE: usize = HEADER + control::BYTES + 8;
    /// Write a request with command number four and version two.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let [a, b] = self.sequence.to_be_bytes();
        Header::request(ACK, self.transaction).write(
            self.mux,
            &[2, self.trigger as u8, a, b, 0, 0, 0, self.bearer],
            dst,
        )
    }
    /// Decode an acknowledgement sent on behalf of a QMI DFC connection.
    pub fn parse<S: ByteSource + ?Sized>(c: Command<'_, S>) -> Result<Self> {
        let h = c.header();
        if h.code != ACK || h.kind != Kind::Request {
            return Err(Error::Command);
        }
        if c.data().len() != 8 {
            return Err(Error::Length);
        }
        let b = c.data().field::<8>(0)?;
        if b[0] & 3 != 2 {
            return Err(Error::Value);
        }
        let trigger = match b[1] & 3 {
            1 => Trigger::Disable,
            2 => Trigger::Threshold,
            _ => return Err(Error::Value),
        };
        Ok(Self {
            mux: c.mux(),
            transaction: h.transaction,
            bearer: b[7],
            sequence: short(&b, 2),
            trigger,
        })
    }
}
