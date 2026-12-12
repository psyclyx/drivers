//! Control-channel packets (Linux `tb_msgs.h`, `ctl.c`).
//!
//! A control packet is a sequence of dwords sent big-endian, followed by
//! the big-endian [`super::crc::tb_crc`] of those bytes. Its
//! type is not in the packet: the NHI carries it in the ring
//! descriptor's `sof`/`eof` fields (Linux `tb_ctl_tx()` sets both to the
//! type; a received frame's `eof` is the type and its `sof` is zero).
//!
//! Every packet starts with the two-dword [`Header`] naming a router by
//! its [`Route`]. Configuration reads and writes add an [`Address`]
//! dword. The other packets are [`ErrorPkg`] (a failed request, an
//! asynchronous notification, or the host's acknowledgement of a plug
//! event), [`EventPkg`] (a hot plug or unplug), the notification
//! acknowledgement and the TBT1 router reset.
//!
//! [`encode`] and [`decode`] move between dwords and frame bytes;
//! [`Request`] builds what the host sends; [`Packet`] is what it receives,
//! with typed views; [`Expect`] is Linux's `tb_cfg_match()` +
//! `tb_cfg_copy()` + `check_config_address()`: what a pending request
//! accepts as its answer.

use super::crc::tb_crc;
use super::route::Route;

/// Bytes in a control frame buffer (`TB_FRAME_SIZE`).
pub const FRAME_SIZE: usize = 256;
/// Dwords a frame holds before its checksum.
pub const MAX_DWORDS: usize = FRAME_SIZE / 4 - 1;
/// Most dwords one configuration read or write moves
/// (`TB_MAX_CONFIG_RW_LENGTH`).
pub const MAX_RW_DWORDS: usize = 60;

/// `enum tb_cfg_pkg_type`: the frame type, carried in `sof`/`eof`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum PkgType {
    /// `TB_CFG_PKG_READ`: a configuration read, or the answer to a write.
    Read = 1,
    /// `TB_CFG_PKG_WRITE`: a configuration write, or the answer to a read.
    Write = 2,
    /// `TB_CFG_PKG_ERROR`: an error answer, a notification, or a plug ack.
    Error = 3,
    /// `TB_CFG_PKG_NOTIFY_ACK`: the host acknowledging a notification.
    NotifyAck = 4,
    /// `TB_CFG_PKG_EVENT`: a hot plug event.
    Event = 5,
    /// `TB_CFG_PKG_XDOMAIN_REQ`.
    XdomainReq = 6,
    /// `TB_CFG_PKG_XDOMAIN_RESP`.
    XdomainResp = 7,
    /// `TB_CFG_PKG_OVERRIDE`.
    Override = 8,
    /// `TB_CFG_PKG_RESET`: reset a Thunderbolt 1 router.
    Reset = 9,
    /// `TB_CFG_PKG_ICM_EVENT`: firmware connection manager event (no CRC).
    IcmEvent = 10,
    /// `TB_CFG_PKG_ICM_CMD`.
    IcmCmd = 11,
    /// `TB_CFG_PKG_ICM_RESP`.
    IcmResp = 12,
}

impl PkgType {
    /// The type for a descriptor's `eof` value.
    #[must_use]
    pub const fn from_raw(v: u8) -> Option<Self> {
        Some(match v {
            1 => Self::Read,
            2 => Self::Write,
            3 => Self::Error,
            4 => Self::NotifyAck,
            5 => Self::Event,
            6 => Self::XdomainReq,
            7 => Self::XdomainResp,
            8 => Self::Override,
            9 => Self::Reset,
            10 => Self::IcmEvent,
            11 => Self::IcmCmd,
            12 => Self::IcmResp,
            _ => return None,
        })
    }

    /// Is the frame checksummed? Every type but the firmware CM's events
    /// (`tb_ctl_rx_callback()` skips the check for `TB_CFG_PKG_ICM_EVENT`).
    #[must_use]
    pub const fn has_crc(self) -> bool {
        !matches!(self, Self::IcmEvent)
    }
}

/// `enum tb_cfg_space`: which configuration space an access targets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Space {
    /// `TB_CFG_HOPS`: an adapter's path (hop) table.
    Hops = 0,
    /// `TB_CFG_PORT`: an adapter's configuration space.
    Port = 1,
    /// `TB_CFG_SWITCH`: the router's configuration space (adapter 0).
    Switch = 2,
    /// `TB_CFG_COUNTERS`: an adapter's counters.
    Counters = 3,
}

impl Space {
    /// From the two-bit field.
    #[must_use]
    pub const fn from_bits(v: u32) -> Self {
        match v & 3 {
            0 => Self::Hops,
            1 => Self::Port,
            2 => Self::Switch,
            _ => Self::Counters,
        }
    }
}

/// `enum tb_cfg_error`: the code of an [`ErrorPkg`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CfgError {
    /// `TB_CFG_ERROR_PORT_NOT_CONNECTED` (0).
    PortNotConnected,
    /// `TB_CFG_ERROR_LINK_ERROR` (1, notification).
    LinkError,
    /// `TB_CFG_ERROR_INVALID_CONFIG_SPACE` (2): no such space or offset
    /// (for an adapter: not implemented).
    InvalidConfigSpace,
    /// `TB_CFG_ERROR_NO_SUCH_PORT` (4).
    NoSuchPort,
    /// `TB_CFG_ERROR_ACK_PLUG_EVENT` (7): what the host sends to
    /// acknowledge a plug event.
    AckPlugEvent,
    /// `TB_CFG_ERROR_LOOP` (8).
    Loop,
    /// `TB_CFG_ERROR_HEC_ERROR_DETECTED` (12, notification).
    HecErrorDetected,
    /// `TB_CFG_ERROR_FLOW_CONTROL_ERROR` (13, notification).
    FlowControlError,
    /// `TB_CFG_ERROR_LOCK` (15): the downstream adapter is locked.
    Lock,
    /// `TB_CFG_ERROR_DP_BW` (32, notification).
    DpBw,
    /// `TB_CFG_ERROR_ROP_CMPLT` (33, notification).
    RopCmplt,
    /// `TB_CFG_ERROR_POP_CMPLT` (34, notification).
    PopCmplt,
    /// `TB_CFG_ERROR_PCIE_WAKE` (35, notification).
    PcieWake,
    /// `TB_CFG_ERROR_DP_CON_CHANGE` (36, notification).
    DpConChange,
    /// `TB_CFG_ERROR_DPTX_DISCOVERY` (37, notification).
    DptxDiscovery,
    /// `TB_CFG_ERROR_LINK_RECOVERY` (38, notification).
    LinkRecovery,
    /// `TB_CFG_ERROR_ASYM_LINK` (39, notification).
    AsymLink,
    /// Any other code ("5,6,7,9 and 11 are also valid error codes").
    Other(u8),
}

impl CfgError {
    /// From the 8-bit field.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::PortNotConnected,
            1 => Self::LinkError,
            2 => Self::InvalidConfigSpace,
            4 => Self::NoSuchPort,
            7 => Self::AckPlugEvent,
            8 => Self::Loop,
            12 => Self::HecErrorDetected,
            13 => Self::FlowControlError,
            15 => Self::Lock,
            32 => Self::DpBw,
            33 => Self::RopCmplt,
            34 => Self::PopCmplt,
            35 => Self::PcieWake,
            36 => Self::DpConChange,
            37 => Self::DptxDiscovery,
            38 => Self::LinkRecovery,
            39 => Self::AsymLink,
            v => Self::Other(v),
        }
    }

    /// The 8-bit field.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::PortNotConnected => 0,
            Self::LinkError => 1,
            Self::InvalidConfigSpace => 2,
            Self::NoSuchPort => 4,
            Self::AckPlugEvent => 7,
            Self::Loop => 8,
            Self::HecErrorDetected => 12,
            Self::FlowControlError => 13,
            Self::Lock => 15,
            Self::DpBw => 32,
            Self::RopCmplt => 33,
            Self::PopCmplt => 34,
            Self::PcieWake => 35,
            Self::DpConChange => 36,
            Self::DptxDiscovery => 37,
            Self::LinkRecovery => 38,
            Self::AsymLink => 39,
            Self::Other(v) => v,
        }
    }

    /// Is an error packet with this code an asynchronous notification
    /// rather than the answer to a request (`tb_async_error()`)?
    #[must_use]
    pub const fn is_notification(self) -> bool {
        matches!(
            self,
            Self::LinkError
                | Self::HecErrorDetected
                | Self::FlowControlError
                | Self::DpBw
                | Self::RopCmplt
                | Self::PopCmplt
                | Self::PcieWake
                | Self::DpConChange
                | Self::DptxDiscovery
                | Self::LinkRecovery
                | Self::AsymLink
        )
    }

    /// Does the software connection manager acknowledge this notification
    /// (`tb_handle_notification()`: PCIe wake, DP connector change, DPTX
    /// discovery and DP bandwidth)?
    #[must_use]
    pub const fn is_acked(self) -> bool {
        matches!(
            self,
            Self::PcieWake | Self::DpConChange | Self::DptxDiscovery | Self::DpBw
        )
    }
}

/// `struct tb_cfg_header`: the route, and the reply marker (the top bit of
/// the ten "unknown" bits, `1 << 9`, set on every reply).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// The router.
    pub route: Route,
    /// The `unknown:10` bits above `route_hi`.
    pub unknown: u16,
}

/// The `unknown` value of a reply (`check_header()`).
pub const REPLY: u16 = 1 << 9;

impl Header {
    /// A request header for `route`.
    #[must_use]
    pub const fn request(route: Route) -> Self {
        Self { route, unknown: 0 }
    }

    /// A reply header for `route` (what a router sends back).
    #[must_use]
    pub const fn reply(route: Route) -> Self {
        Self {
            route,
            unknown: REPLY,
        }
    }

    /// The two dwords.
    #[must_use]
    pub const fn encode(self) -> [u32; 2] {
        [
            (self.route.hi() & 0x3f_ffff) | ((self.unknown as u32 & 0x3ff) << 22),
            self.route.lo(),
        ]
    }

    /// From the first two dwords.
    #[must_use]
    pub const fn decode(w: [u32; 2]) -> Self {
        Self {
            route: Route::from_halves(w[0], w[1]),
            unknown: (w[0] >> 22) as u16,
        }
    }
}

/// `struct tb_cfg_address`: dword 2 of a read or write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Address {
    /// Dword offset into the space (13 bits).
    pub offset: u16,
    /// Dwords to move (6 bits).
    pub length: u8,
    /// Adapter (6 bits). In a reply to a router-space read this is the
    /// adapter the request arrived on: the router's upstream adapter
    /// (`tb_cfg_get_upstream_port()`).
    pub port: u8,
    /// Which space.
    pub space: Space,
    /// Sequence number (2 bits): Linux numbers retries 0..=3.
    pub seq: u8,
    /// The three `zero` bits (must read 0 in a reply).
    pub zero: u8,
}

impl Address {
    /// An address with `zero` clear and `seq` 0. `None` if a field does
    /// not fit its bits.
    #[must_use]
    pub const fn new(space: Space, port: u8, offset: u16, length: u8) -> Option<Self> {
        if offset >= 1 << 13 || length >= 1 << 6 || port >= 1 << 6 {
            return None;
        }
        Some(Self {
            offset,
            length,
            port,
            space,
            seq: 0,
            zero: 0,
        })
    }

    /// With sequence number `seq` (low two bits).
    #[must_use]
    pub const fn with_seq(self, seq: u8) -> Self {
        Self {
            seq: seq & 3,
            ..self
        }
    }

    /// The dword.
    #[must_use]
    pub const fn encode(self) -> u32 {
        (self.offset as u32 & 0x1fff)
            | (self.length as u32 & 0x3f) << 13
            | (self.port as u32 & 0x3f) << 19
            | (self.space as u32) << 25
            | (self.seq as u32 & 3) << 27
            | (self.zero as u32 & 7) << 29
    }

    /// From the dword.
    #[must_use]
    pub const fn decode(w: u32) -> Self {
        Self {
            offset: (w & 0x1fff) as u16,
            length: ((w >> 13) & 0x3f) as u8,
            port: ((w >> 19) & 0x3f) as u8,
            space: Space::from_bits(w >> 25),
            seq: ((w >> 27) & 3) as u8,
            zero: ((w >> 29) & 7) as u8,
        }
    }
}

/// `TB_CFG_ERROR_PG_HOT_PLUG`.
pub const PG_HOT_PLUG: u8 = 2;
/// `TB_CFG_ERROR_PG_HOT_UNPLUG`.
pub const PG_HOT_UNPLUG: u8 = 3;

/// `struct cfg_error_pkg`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ErrorPkg {
    /// Header.
    pub header: Header,
    /// The code.
    pub error: CfgError,
    /// The adapter (6 bits).
    pub port: u8,
    /// The two `pg` bits (plug acknowledgement: [`PG_HOT_PLUG`] or
    /// [`PG_HOT_UNPLUG`]).
    pub pg: u8,
}

impl ErrorPkg {
    /// The three dwords.
    #[must_use]
    pub const fn encode(self) -> [u32; 3] {
        let h = self.header.encode();
        [
            h[0],
            h[1],
            self.error.raw() as u32 | (self.port as u32 & 0x3f) << 8 | (self.pg as u32 & 3) << 30,
        ]
    }

    /// From three dwords.
    #[must_use]
    pub const fn decode(w: [u32; 3]) -> Self {
        Self {
            header: Header::decode([w[0], w[1]]),
            error: CfgError::from_raw(w[2] as u8),
            port: ((w[2] >> 8) & 0x3f) as u8,
            pg: (w[2] >> 30) as u8,
        }
    }
}

/// `struct cfg_event_pkg`: a router reporting a hot plug or unplug on one
/// of its adapters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EventPkg {
    /// Header (the reporting router).
    pub header: Header,
    /// The adapter.
    pub port: u8,
    /// Unplug (bit 31) or plug.
    pub unplug: bool,
}

impl EventPkg {
    /// The three dwords.
    #[must_use]
    pub const fn encode(self) -> [u32; 3] {
        let h = self.header.encode();
        [
            h[0],
            h[1],
            (self.port as u32 & 0x3f) | if self.unplug { 1 << 31 } else { 0 },
        ]
    }

    /// From three dwords.
    #[must_use]
    pub const fn decode(w: [u32; 3]) -> Self {
        Self {
            header: Header::decode([w[0], w[1]]),
            port: (w[2] & 0x3f) as u8,
            unplug: w[2] & (1 << 31) != 0,
        }
    }
}

/// Why received bytes are not a packet (`tb_ctl_rx_callback()` drops
/// them with a log line; here the caller sees which).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    /// Shorter than a checksum, longer than a frame, or not whole dwords
    /// ("RX: invalid size").
    Size(usize),
    /// The checksum does not match ("RX: checksum mismatch").
    Crc,
    /// A type the descriptor's `eof` cannot carry.
    Type(u8),
}

/// Serialise `words` big-endian into `out`, append the checksum, and
/// return the frame length. `None` if `words` is longer than
/// [`MAX_DWORDS`] or `out` is too short (`tb_ctl_tx()`'s "packet too
/// large").
#[must_use]
pub fn encode(words: &[u32], out: &mut [u8]) -> Option<usize> {
    let n = words.len();
    let len = n * 4 + 4;
    if n > MAX_DWORDS || out.len() < len {
        return None;
    }
    for (i, w) in words.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&w.to_be_bytes());
    }
    let crc = tb_crc(&out[..n * 4]);
    out[n * 4..len].copy_from_slice(&crc.to_be_bytes());
    Some(len)
}

/// A received control packet: its type and dwords (checksum removed and
/// verified).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Packet {
    kind: PkgType,
    words: [u32; MAX_DWORDS],
    len: u8,
}

impl core::fmt::Debug for Packet {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Packet")
            .field("kind", &self.kind)
            .field("words", &self.words())
            .field("len", &self.len)
            .finish()
    }
}

/// Parse a received frame of type `eof`: check its size and (except for
/// firmware CM events) its checksum, and convert the dwords to CPU order
/// (`tb_ctl_rx_callback()`).
pub fn decode(bytes: &[u8], eof: u8) -> Result<Packet, FrameError> {
    let size = bytes.len();
    if size < 4 || !size.is_multiple_of(4) || size > FRAME_SIZE {
        return Err(FrameError::Size(size));
    }
    let kind = PkgType::from_raw(eof).ok_or(FrameError::Type(eof))?;
    let body = size - 4;
    if kind.has_crc() {
        let want = tb_crc(&bytes[..body]);
        let got = u32::from_be_bytes([
            bytes[body],
            bytes[body + 1],
            bytes[body + 2],
            bytes[body + 3],
        ]);
        if want != got {
            return Err(FrameError::Crc);
        }
    }
    let mut words = [0u32; MAX_DWORDS];
    for (i, w) in words.iter_mut().enumerate().take(body / 4) {
        *w = u32::from_be_bytes([
            bytes[i * 4],
            bytes[i * 4 + 1],
            bytes[i * 4 + 2],
            bytes[i * 4 + 3],
        ]);
    }
    Ok(Packet {
        kind,
        words,
        len: (body / 4) as u8,
    })
}

impl Packet {
    /// A packet from dwords (for a model or a test). `None` if too long.
    #[must_use]
    pub fn from_words(kind: PkgType, w: &[u32]) -> Option<Self> {
        if w.len() > MAX_DWORDS {
            return None;
        }
        let mut words = [0u32; MAX_DWORDS];
        words[..w.len()].copy_from_slice(w);
        Some(Self {
            kind,
            words,
            len: w.len() as u8,
        })
    }

    /// The type.
    #[must_use]
    pub const fn kind(&self) -> PkgType {
        self.kind
    }

    /// The dwords (without the checksum).
    #[must_use]
    pub fn words(&self) -> &[u32] {
        &self.words[..self.len as usize]
    }

    /// Length in bytes without the checksum (Linux `frame->size` after
    /// `-= 4`).
    #[must_use]
    pub const fn size(&self) -> usize {
        self.len as usize * 4
    }

    /// The header, if the packet has one.
    #[must_use]
    pub const fn header(&self) -> Option<Header> {
        if self.len < 2 {
            None
        } else {
            Some(Header::decode([self.words[0], self.words[1]]))
        }
    }

    /// The address dword of a read or write.
    #[must_use]
    pub const fn address(&self) -> Option<Address> {
        if self.len < 3 || !matches!(self.kind, PkgType::Read | PkgType::Write) {
            None
        } else {
            Some(Address::decode(self.words[2]))
        }
    }

    /// The data dwords of a read reply or write request (after the
    /// address).
    #[must_use]
    pub fn data(&self) -> &[u32] {
        if self.len <= 3 {
            &[]
        } else {
            &self.words[3..self.len as usize]
        }
    }

    /// As an error packet.
    #[must_use]
    pub const fn error(&self) -> Option<ErrorPkg> {
        if self.len < 3 || !matches!(self.kind, PkgType::Error) {
            None
        } else {
            Some(ErrorPkg::decode([
                self.words[0],
                self.words[1],
                self.words[2],
            ]))
        }
    }

    /// As a plug event.
    #[must_use]
    pub const fn event(&self) -> Option<EventPkg> {
        if self.len < 3 || !matches!(self.kind, PkgType::Event) {
            None
        } else {
            Some(EventPkg::decode([
                self.words[0],
                self.words[1],
                self.words[2],
            ]))
        }
    }

    /// Serialise to frame bytes (what a router model sends). `None` if
    /// `out` is too short.
    #[must_use]
    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        encode(self.words(), out)
    }
}

/// What the host sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request<'a> {
    /// `struct cfg_read_pkg`: read `addr.length` dwords.
    Read {
        /// The router.
        route: Route,
        /// What to read.
        addr: Address,
    },
    /// `struct cfg_write_pkg`: write `data` (`addr.length` dwords).
    Write {
        /// The router.
        route: Route,
        /// Where.
        addr: Address,
        /// The dwords.
        data: &'a [u32],
    },
    /// `struct cfg_reset_pkg` (Thunderbolt 1 routers).
    Reset {
        /// The router.
        route: Route,
    },
    /// `struct cfg_ack_pkg`: acknowledge a notification
    /// (`tb_cfg_ack_notification()`).
    NotifyAck {
        /// The router that notified.
        route: Route,
    },
    /// The error packet acknowledging a plug event (`tb_cfg_ack_plug()`).
    AckPlug {
        /// The router that reported it.
        route: Route,
        /// Its adapter.
        port: u8,
        /// Whether it was an unplug.
        unplug: bool,
    },
}

impl Request<'_> {
    /// The frame type.
    #[must_use]
    pub const fn kind(&self) -> PkgType {
        match self {
            Self::Read { .. } => PkgType::Read,
            Self::Write { .. } => PkgType::Write,
            Self::Reset { .. } => PkgType::Reset,
            Self::NotifyAck { .. } => PkgType::NotifyAck,
            Self::AckPlug { .. } => PkgType::Error,
        }
    }

    /// The router addressed.
    #[must_use]
    pub const fn route(&self) -> Route {
        match *self {
            Self::Read { route, .. }
            | Self::Write { route, .. }
            | Self::Reset { route }
            | Self::NotifyAck { route }
            | Self::AckPlug { route, .. } => route,
        }
    }

    /// The dwords into `out`; returns how many. `None` if a write's data
    /// does not match its length or does not fit.
    #[must_use]
    pub fn words(&self, out: &mut [u32; MAX_DWORDS]) -> Option<usize> {
        let h = Header::request(self.route()).encode();
        out[..2].copy_from_slice(&h);
        Some(match *self {
            Self::Read { addr, .. } => {
                out[2] = addr.encode();
                3
            }
            Self::Write { addr, data, .. } => {
                if data.len() != addr.length as usize || data.len() > MAX_RW_DWORDS {
                    return None;
                }
                out[2] = addr.encode();
                out[3..3 + data.len()].copy_from_slice(data);
                3 + data.len()
            }
            Self::Reset { .. } | Self::NotifyAck { .. } => 2,
            Self::AckPlug {
                route,
                port,
                unplug,
            } => {
                let e = ErrorPkg {
                    header: Header::request(route),
                    error: CfgError::AckPlugEvent,
                    port,
                    pg: if unplug { PG_HOT_UNPLUG } else { PG_HOT_PLUG },
                };
                out[..3].copy_from_slice(&e.encode());
                3
            }
        })
    }

    /// What the answer must look like, or `None` for a request that has
    /// no answer (the acknowledgements).
    #[must_use]
    pub const fn expect(&self) -> Option<Expect> {
        match *self {
            // A read is answered by a READ packet carrying the data
            // (`response_size = 12 + 4 * length`).
            Self::Read { route, addr } => Some(Expect {
                kind: PkgType::Read,
                route,
                dwords: 3 + addr.length,
                addr: Some(addr),
            }),
            // A write is answered by a WRITE packet of the bare address.
            Self::Write { route, addr, .. } => Some(Expect {
                kind: PkgType::Write,
                route,
                dwords: 3,
                addr: Some(addr),
            }),
            Self::Reset { route } => Some(Expect {
                kind: PkgType::Reset,
                route,
                dwords: 2,
                addr: None,
            }),
            Self::NotifyAck { .. } | Self::AckPlug { .. } => None,
        }
    }
}

/// What a pending request accepts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Expect {
    /// Reply type.
    pub kind: PkgType,
    /// The router asked.
    pub route: Route,
    /// Reply length in dwords.
    pub dwords: u8,
    /// The request's address (reads and writes).
    pub addr: Option<Address>,
}

/// How a received packet relates to a pending request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    /// Not for this request (`tb_cfg_match()` false).
    NoMatch,
    /// The request's answer, well formed.
    Ok,
    /// An error packet: the request failed with this code on this adapter
    /// (`decode_error()`).
    Failed(ErrorPkg),
    /// The request's answer, malformed (`check_header()` or
    /// `check_config_address()` would return `-EIO`).
    Malformed,
}

impl Expect {
    /// Linux `tb_cfg_match()` then `tb_cfg_copy()`/`parse_header()` and,
    /// for reads and writes, `check_config_address()`.
    ///
    /// Every error packet matches the pending request (Linux: "if
    /// (pkg->frame.eof == TB_CFG_PKG_ERROR) return true"); the caller has
    /// already taken out the notifications. Anything else matches on
    /// type, route, length and (reads and writes) sequence number.
    #[must_use]
    pub fn answer(&self, p: &Packet) -> Answer {
        if p.kind == PkgType::Error {
            return match p.error() {
                Some(e) if e.header.unknown == REPLY => Answer::Failed(e),
                _ => Answer::Malformed,
            };
        }
        if p.kind != self.kind || p.len != self.dwords {
            return Answer::NoMatch;
        }
        let Some(h) = p.header() else {
            return Answer::NoMatch;
        };
        if h.route != self.route {
            return Answer::NoMatch;
        }
        if let Some(want) = self.addr {
            match p.address() {
                Some(got) if got.seq == want.seq => {
                    if h.unknown != REPLY
                        || got.zero != 0
                        || got.space != want.space
                        || got.offset != want.offset
                        || got.length != want.length
                    {
                        return Answer::Malformed;
                    }
                }
                _ => return Answer::NoMatch,
            }
        } else if h.unknown != REPLY {
            return Answer::Malformed;
        }
        Answer::Ok
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn route() -> impl Strategy<Value = Route> {
        (0u64..1 << 54).prop_map(|r| Route::new(r).unwrap())
    }

    fn space() -> impl Strategy<Value = Space> {
        (0u32..4).prop_map(Space::from_bits)
    }

    #[test]
    fn linux_layouts() {
        // tb_cfg_address: offset:13 length:6 port:6 space:2 seq:2 zero:3.
        let a = Address::new(Space::Switch, 0, 0, 5).unwrap().with_seq(1);
        assert_eq!(a.encode(), 5 << 13 | 2 << 25 | 1 << 27);
        // A plug acknowledgement for port 3, unplug.
        let mut w = [0u32; MAX_DWORDS];
        let n = Request::AckPlug {
            route: Route::new(1).unwrap(),
            port: 3,
            unplug: true,
        }
        .words(&mut w)
        .unwrap();
        assert_eq!(&w[..n], &[0, 1, 7 | 3 << 8 | 3 << 30]);
        // The reply marker is bit 31 of dword 0.
        assert_eq!(Header::reply(Route::ROOT).encode(), [1 << 31, 0]);
    }

    #[test]
    fn notifications_are_linuxs() {
        let asyncs = [1u8, 12, 13, 32, 33, 34, 35, 36, 37, 38, 39];
        for v in 0..=255u8 {
            assert_eq!(
                CfgError::from_raw(v).is_notification(),
                asyncs.contains(&v),
                "{v}"
            );
            assert_eq!(CfgError::from_raw(v).raw(), v);
        }
    }

    #[test]
    fn read_answer_matching() {
        let route = Route::new(0x301).unwrap();
        let addr = Address::new(Space::Port, 3, 0x10, 2).unwrap().with_seq(2);
        let req = Request::Read { route, addr };
        let e = req.expect().unwrap();
        let mut reply = [0u32; 5];
        reply[..2].copy_from_slice(&Header::reply(route).encode());
        reply[2] = addr.encode();
        let p = Packet::from_words(PkgType::Read, &reply).unwrap();
        assert_eq!(e.answer(&p), Answer::Ok);
        // An older retry's answer (other seq) is not ours.
        reply[2] = addr.with_seq(1).encode();
        let p = Packet::from_words(PkgType::Read, &reply).unwrap();
        assert_eq!(e.answer(&p), Answer::NoMatch);
        // Ours, but for another offset: malformed.
        reply[2] = Address {
            offset: 0x11,
            ..addr
        }
        .encode();
        let p = Packet::from_words(PkgType::Read, &reply).unwrap();
        assert_eq!(e.answer(&p), Answer::Malformed);
        // Any error reply fails the request.
        let err = ErrorPkg {
            header: Header::reply(route),
            error: CfgError::Lock,
            port: 3,
            pg: 0,
        };
        let p = Packet::from_words(PkgType::Error, &err.encode()).unwrap();
        assert_eq!(e.answer(&p), Answer::Failed(err));
    }

    proptest! {
        #[test]
        fn address_round_trips(offset in 0u16..1 << 13, length in 0u8..64, port in 0u8..64,
                               space in space(), seq in 0u8..4) {
            let a = Address::new(space, port, offset, length).unwrap().with_seq(seq);
            prop_assert_eq!(Address::decode(a.encode()), a);
        }

        #[test]
        fn packets_round_trip_through_frames(route in route(), port in 0u8..64, unplug: bool,
                                             data in proptest::collection::vec(any::<u32>(), 0..=MAX_RW_DWORDS)) {
            let addr = Address::new(Space::Port, port, 0, data.len() as u8).unwrap();
            let mut w = [0u32; MAX_DWORDS];
            let n = Request::Write { route, addr, data: &data }.words(&mut w).unwrap();
            let mut bytes = [0u8; FRAME_SIZE];
            let len = encode(&w[..n], &mut bytes).unwrap();
            prop_assert_eq!(len, n * 4 + 4);
            let p = decode(&bytes[..len], PkgType::Write as u8).unwrap();
            prop_assert_eq!(p.words(), &w[..n]);
            prop_assert_eq!(p.address(), Some(addr));
            prop_assert_eq!(p.data(), &data[..]);
            prop_assert_eq!(p.header().unwrap().route, route);

            let ev = EventPkg { header: Header::reply(route), port, unplug };
            prop_assert_eq!(EventPkg::decode(ev.encode()), ev);
        }

        #[test]
        fn a_flipped_bit_fails_the_checksum(words in proptest::collection::vec(any::<u32>(), 2..MAX_DWORDS),
                                            bit in 0usize..32) {
            let mut bytes = [0u8; FRAME_SIZE];
            let len = encode(&words, &mut bytes).unwrap();
            let i = bit % len;
            bytes[i] ^= 1 << (bit % 8);
            prop_assert_eq!(decode(&bytes[..len], PkgType::Read as u8), Err(FrameError::Crc));
        }

        #[test]
        fn decode_is_total(bytes in proptest::collection::vec(any::<u8>(), 0..300), eof: u8) {
            let _ = decode(&bytes, eof);
        }
    }
}
