//! Host bus messages (HBM): the control protocol between the host's bus
//! layer and the ME's, carried as messages with address pair `(0, 0)`.
//! Structures and command numbers from `drivers/misc/mei/hw.h`; the
//! version-to-feature rules from `hbm.c` `mei_hbm_config_features()`.
//!
//! [`Request`] is what the host sends, [`Message`] what the ME sends; both
//! encode and decode (the model uses the other direction). Decoding is
//! total: a message shorter than its structure is
//! [`DecodeError::Short`], an unknown command [`DecodeError::Unknown`].

use core::fmt;

use super::addr::AddrMap;
use super::uuid::Uuid;

/// HBM command numbers (`hw.h` "MEI Bus Message Command IDs").
pub mod cmd {
    /// `MEI_HBM_CMD_RES_MSK`: set in every response.
    pub const RES: u8 = 0x80;
    /// `HOST_START_REQ_CMD`.
    pub const HOST_START_REQ: u8 = 0x01;
    /// `HOST_START_RES_CMD`.
    pub const HOST_START_RES: u8 = 0x81;
    /// `HOST_STOP_REQ_CMD`.
    pub const HOST_STOP_REQ: u8 = 0x02;
    /// `HOST_STOP_RES_CMD`.
    pub const HOST_STOP_RES: u8 = 0x82;
    /// `ME_STOP_REQ_CMD`.
    pub const ME_STOP_REQ: u8 = 0x03;
    /// `HOST_ENUM_REQ_CMD`.
    pub const HOST_ENUM_REQ: u8 = 0x04;
    /// `HOST_ENUM_RES_CMD`.
    pub const HOST_ENUM_RES: u8 = 0x84;
    /// `HOST_CLIENT_PROPERTIES_REQ_CMD`.
    pub const HOST_CLIENT_PROPERTIES_REQ: u8 = 0x05;
    /// `HOST_CLIENT_PROPERTIES_RES_CMD`.
    pub const HOST_CLIENT_PROPERTIES_RES: u8 = 0x85;
    /// `CLIENT_CONNECT_REQ_CMD`.
    pub const CLIENT_CONNECT_REQ: u8 = 0x06;
    /// `CLIENT_CONNECT_RES_CMD`.
    pub const CLIENT_CONNECT_RES: u8 = 0x86;
    /// `CLIENT_DISCONNECT_REQ_CMD` (either direction).
    pub const CLIENT_DISCONNECT_REQ: u8 = 0x07;
    /// `CLIENT_DISCONNECT_RES_CMD` (either direction).
    pub const CLIENT_DISCONNECT_RES: u8 = 0x87;
    /// `MEI_FLOW_CONTROL_CMD` (either direction).
    pub const FLOW_CONTROL: u8 = 0x08;
    /// `MEI_PG_ISOLATION_ENTRY_REQ_CMD`.
    pub const PG_ISOLATION_ENTRY_REQ: u8 = 0x0a;
    /// `MEI_PG_ISOLATION_ENTRY_RES_CMD`.
    pub const PG_ISOLATION_ENTRY_RES: u8 = 0x8a;
    /// `MEI_PG_ISOLATION_EXIT_REQ_CMD` (from the ME).
    pub const PG_ISOLATION_EXIT_REQ: u8 = 0x0b;
    /// `MEI_PG_ISOLATION_EXIT_RES_CMD`.
    pub const PG_ISOLATION_EXIT_RES: u8 = 0x8b;
    /// `MEI_HBM_ADD_CLIENT_REQ_CMD` (from the ME).
    pub const ADD_CLIENT_REQ: u8 = 0x0f;
    /// `MEI_HBM_ADD_CLIENT_RES_CMD`.
    pub const ADD_CLIENT_RES: u8 = 0x8f;
    /// `MEI_HBM_NOTIFY_REQ_CMD`.
    pub const NOTIFY_REQ: u8 = 0x10;
    /// `MEI_HBM_NOTIFY_RES_CMD`.
    pub const NOTIFY_RES: u8 = 0x90;
    /// `MEI_HBM_NOTIFICATION_CMD`.
    pub const NOTIFICATION: u8 = 0x11;
    /// `MEI_HBM_DMA_SETUP_REQ_CMD`.
    pub const DMA_SETUP_REQ: u8 = 0x12;
    /// `MEI_HBM_DMA_SETUP_RES_CMD`.
    pub const DMA_SETUP_RES: u8 = 0x92;
    /// `MEI_HBM_CAPABILITIES_REQ_CMD`.
    pub const CAPABILITIES_REQ: u8 = 0x13;
    /// `MEI_HBM_CAPABILITIES_RES_CMD`.
    pub const CAPABILITIES_RES: u8 = 0x93;
    /// `MEI_HBM_CLIENT_DMA_MAP_RES_CMD`.
    pub const CLIENT_DMA_MAP_RES: u8 = 0x94;
    /// `MEI_HBM_CLIENT_DMA_UNMAP_RES_CMD`.
    pub const CLIENT_DMA_UNMAP_RES: u8 = 0x95;
}

/// `HBM_CAP_*`: capability bits of the first byte of
/// `capability_requested`/`capability_granted`.
pub mod cap {
    /// `HBM_CAP_VT`: virtual tags.
    pub const VT: u8 = 1 << 0;
    /// `HBM_CAP_GSC`: GSC extended headers.
    pub const GSC: u8 = 1 << 1;
    /// `HBM_CAP_CD`: client DMA.
    pub const CD: u8 = 1 << 2;
}

/// `enum hbm_host_enum_flags`.
pub mod enum_flags {
    /// `MEI_HBM_ENUM_F_ALLOW_ADD`: the ME may add clients later.
    pub const ALLOW_ADD: u8 = 1 << 0;
    /// `MEI_HBM_ENUM_F_IMMEDIATE_ENUM`: answer at once.
    pub const IMMEDIATE_ENUM: u8 = 1 << 1;
}

/// `enum mei_stop_reason_types`: `DRIVER_STOP_REQUEST`.
pub const DRIVER_STOP_REQUEST: u8 = 0x00;

/// `struct hbm_version`, ordered major-then-minor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct Version {
    /// `major_version`.
    pub major: u8,
    /// `minor_version`.
    pub minor: u8,
}

impl Version {
    /// A version.
    #[must_use]
    pub const fn new(major: u8, minor: u8) -> Self {
        Self { major, minor }
    }
    /// `HBM_MAJOR_VERSION`.`HBM_MINOR_VERSION`: what the host speaks.
    pub const HOST: Self = Self::new(2, 2);
    /// `*_PGI`: power-gating isolation.
    pub const PGI: Self = Self::new(1, 1);
    /// `*_DC`/`_IE`/`_DOT`/`_EV`/`_FA`/`_OS`: dynamic clients, immediate
    /// enumeration, disconnect on connection timeout, notifications, fixed
    /// addresses, OS version.
    pub const DC: Self = Self::new(2, 0);
    /// `*_DR`: DMA ring.
    pub const DR: Self = Self::new(2, 1);
    /// `*_VT`/`_GSC`/`_CAP`/`_CD`.
    pub const CAP: Self = Self::new(2, 2);

    /// `mei_hbm_version_is_supported()`: at most what the host speaks.
    #[must_use]
    pub const fn is_supported(self) -> bool {
        self.major < Self::HOST.major
            || (self.major == Self::HOST.major && self.minor <= Self::HOST.minor)
    }

    const fn at_least(self, v: Self) -> bool {
        self.major > v.major || (self.major == v.major && self.minor >= v.minor)
    }
}

impl fmt::Display for Version {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}.{}", self.major, self.minor)
    }
}

hw::flags! {
    /// The `hbm_f_*_supported` feature set of a negotiated version
    /// (`mei_hbm_config_features()`), narrowed by the capabilities
    /// response. Bit numbers are this crate's.
    pub struct Features(u16) {
        /// Power-gating isolation.
        PG = 0, "hbm_f_pg_supported";
        /// Dynamic clients (`MEI_HBM_ADD_CLIENT_REQ_CMD`).
        DC = 1, "hbm_f_dc_supported";
        /// Immediate enumeration reply.
        IE = 2, "hbm_f_ie_supported";
        /// Disconnect on connection timeout instead of a link reset.
        DOT = 3, "hbm_f_dot_supported";
        /// Notification events.
        EV = 4, "hbm_f_ev_supported";
        /// Fixed-address clients.
        FA = 5, "hbm_f_fa_supported";
        /// OS version message.
        OS = 6, "hbm_f_os_supported";
        /// DMA ring.
        DR = 7, "hbm_f_dr_supported";
        /// Virtual tags.
        VT = 8, "hbm_f_vt_supported";
        /// GSC extended headers.
        GSC = 9, "hbm_f_gsc_supported";
        /// The capabilities message.
        CAP = 10, "hbm_f_cap_supported";
        /// Client DMA.
        CD = 11, "hbm_f_cd_supported";
    }
}

impl Features {
    /// `mei_hbm_config_features()`: what the negotiated version `v` allows.
    #[must_use]
    pub const fn for_version(v: Version) -> Self {
        let mut f = Self::NONE;
        if v.at_least(Version::PGI) {
            f = f.with(Self::PG);
        }
        if v.major >= Version::DC.major {
            f = f
                .with(Self::DC)
                .with(Self::IE)
                .with(Self::DOT)
                .with(Self::EV)
                .with(Self::FA)
                .with(Self::OS);
        }
        if v.at_least(Version::DR) {
            f = f.with(Self::DR);
        }
        if v.at_least(Version::CAP) {
            f = f
                .with(Self::VT)
                .with(Self::GSC)
                .with(Self::CAP)
                .with(Self::CD);
        }
        f
    }

    /// The capabilities response: drop what was not granted (`VT`, `CD`,
    /// `GSC`).
    #[must_use]
    pub const fn granted(self, granted: u8) -> Self {
        let mut f = self;
        if granted & cap::VT == 0 {
            f = f.without(Self::VT);
        }
        if granted & cap::CD == 0 {
            f = f.without(Self::CD);
        }
        if granted & cap::GSC == 0 {
            f = f.without(Self::GSC);
        }
        f
    }
}

/// `enum mei_hbm_status` (also `enum mei_cl_connect_status`, whose values
/// are the same numbers).
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Status(pub u8);

impl Status {
    /// `MEI_HBMS_SUCCESS`.
    pub const SUCCESS: Self = Self(0);
    /// `MEI_HBMS_CLIENT_NOT_FOUND` (`MEI_CL_CONN_NOT_FOUND`).
    pub const CLIENT_NOT_FOUND: Self = Self(1);
    /// `MEI_HBMS_ALREADY_EXISTS` (`MEI_CL_CONN_ALREADY_STARTED`).
    pub const ALREADY_EXISTS: Self = Self(2);
    /// `MEI_HBMS_REJECTED` (`MEI_CL_CONN_OUT_OF_RESOURCES`).
    pub const REJECTED: Self = Self(3);
    /// `MEI_HBMS_INVALID_PARAMETER` (`MEI_CL_CONN_MESSAGE_SMALL`).
    pub const INVALID_PARAMETER: Self = Self(4);
    /// `MEI_HBMS_NOT_ALLOWED` (`MEI_CL_CONN_NOT_ALLOWED`).
    pub const NOT_ALLOWED: Self = Self(5);
    /// `MEI_HBMS_ALREADY_STARTED`.
    pub const ALREADY_STARTED: Self = Self(6);
    /// `MEI_HBMS_NOT_STARTED`.
    pub const NOT_STARTED: Self = Self(7);

    /// Success?
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// `mei_hbm_status_str()`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self.0 {
            0 => "SUCCESS",
            1 => "CLIENT_NOT_FOUND",
            2 => "ALREADY_EXISTS",
            3 => "REJECTED",
            4 => "INVALID_PARAMETER",
            5 => "NOT_ALLOWED",
            6 => "ALREADY_STARTED",
            7 => "NOT_STARTED",
            _ => "unknown",
        }
    }
}

impl fmt::Display for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({})", self.name(), self.0)
    }
}

impl fmt::Debug for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

/// `struct mei_client_properties` (24 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct ClientProperties {
    /// `protocol_name`: the client's UUID.
    pub uuid: Uuid,
    /// `protocol_version`.
    pub protocol_version: u8,
    /// `max_number_of_connections`.
    pub max_connections: u8,
    /// `fixed_address`: non-zero for a fixed-address client.
    pub fixed_address: u8,
    /// `single_recv_buf`: all connections share one receive buffer (one
    /// flow-control credit for the client, not per connection).
    pub single_recv_buf: bool,
    /// `vt_supported`: the client takes virtual tags.
    pub vt_supported: bool,
    /// `max_msg_length`: the client's MTU in bytes.
    pub max_msg_length: u32,
}

impl ClientProperties {
    /// Bytes on the wire.
    pub const SIZE: usize = 24;

    /// Decode 24 bytes.
    #[must_use]
    pub fn decode(b: &[u8; Self::SIZE]) -> Self {
        let mut uuid = [0u8; 16];
        uuid.copy_from_slice(&b[..16]);
        Self {
            uuid: Uuid(uuid),
            protocol_version: b[16],
            max_connections: b[17],
            fixed_address: b[18],
            single_recv_buf: b[19] & 1 != 0,
            vt_supported: b[19] & 2 != 0,
            max_msg_length: u32::from_le_bytes([b[20], b[21], b[22], b[23]]),
        }
    }

    /// Encode as 24 bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[..16].copy_from_slice(&self.uuid.0);
        b[16] = self.protocol_version;
        b[17] = self.max_connections;
        b[18] = self.fixed_address;
        b[19] = u8::from(self.single_recv_buf) | u8::from(self.vt_supported) << 1;
        b[20..24].copy_from_slice(&self.max_msg_length.to_le_bytes());
        b
    }
}

/// Why bytes did not decode as an HBM message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    /// Fewer bytes than the command's structure.
    Short {
        /// The command byte (0 for an empty message).
        cmd: u8,
        /// Bytes present.
        len: usize,
    },
    /// A command this side never receives.
    Unknown {
        /// The command byte.
        cmd: u8,
    },
}

impl fmt::Display for DecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Short { cmd, len } => write!(f, "hbm command {cmd:#04x} short ({len} bytes)"),
            Self::Unknown { cmd } => write!(f, "hbm: wrong command {cmd:#04x}"),
        }
    }
}

/// The largest request: `struct hbm_flow_control`.
pub const MAX_REQUEST: usize = 8;
/// The largest message decoded: `struct hbm_host_enum_response`.
pub const MAX_MESSAGE: usize = 36;

/// A host bus message the host sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// `hbm_host_version_request` (`HOST_START_REQ_CMD`).
    HostVersion(Version),
    /// `hbm_host_stop_request` with a reason.
    HostStop {
        /// `enum mei_stop_reason_types`.
        reason: u8,
    },
    /// `hbm_capability_request`: the `HBM_CAP_*` bits wanted.
    Capabilities(u8),
    /// `hbm_host_enum_request` with `enum hbm_host_enum_flags`.
    Enumerate(u8),
    /// `hbm_props_request` for one ME address.
    Properties(u8),
    /// `hbm_add_client_response`.
    AddClientResponse {
        /// The ME address added.
        me_addr: u8,
        /// The outcome.
        status: Status,
    },
    /// `CLIENT_CONNECT_REQ_CMD`.
    Connect {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
    },
    /// `CLIENT_DISCONNECT_REQ_CMD` from the host.
    Disconnect {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
    },
    /// `CLIENT_DISCONNECT_RES_CMD`: the host's answer to the ME's
    /// disconnect request.
    DisconnectResponse {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
    },
    /// `MEI_FLOW_CONTROL_CMD`: the host can take one more message.
    FlowControl {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
    },
    /// `hbm_notification_request`.
    Notify {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
        /// Start (true) or stop notifications.
        start: bool,
    },
    /// `MEI_PG_ISOLATION_ENTRY_REQ_CMD`.
    PgIsolationEntry,
    /// `MEI_PG_ISOLATION_EXIT_RES_CMD`.
    PgIsolationExitResponse,
}

impl Request {
    /// The command byte.
    #[must_use]
    pub const fn cmd(&self) -> u8 {
        match self {
            Self::HostVersion(_) => cmd::HOST_START_REQ,
            Self::HostStop { .. } => cmd::HOST_STOP_REQ,
            Self::Capabilities(_) => cmd::CAPABILITIES_REQ,
            Self::Enumerate(_) => cmd::HOST_ENUM_REQ,
            Self::Properties(_) => cmd::HOST_CLIENT_PROPERTIES_REQ,
            Self::AddClientResponse { .. } => cmd::ADD_CLIENT_RES,
            Self::Connect { .. } => cmd::CLIENT_CONNECT_REQ,
            Self::Disconnect { .. } => cmd::CLIENT_DISCONNECT_REQ,
            Self::DisconnectResponse { .. } => cmd::CLIENT_DISCONNECT_RES,
            Self::FlowControl { .. } => cmd::FLOW_CONTROL,
            Self::Notify { .. } => cmd::NOTIFY_REQ,
            Self::PgIsolationEntry => cmd::PG_ISOLATION_ENTRY_REQ,
            Self::PgIsolationExitResponse => cmd::PG_ISOLATION_EXIT_RES,
        }
    }

    /// The structure's size in bytes (the header's `length`).
    #[must_use]
    pub const fn len(&self) -> usize {
        match self {
            Self::FlowControl { .. } => 8,
            _ => 4,
        }
    }

    /// Never empty.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }

    /// Encode; the first [`len`](Self::len) bytes are the message.
    #[must_use]
    pub const fn encode(&self) -> [u8; MAX_REQUEST] {
        let mut b = [0u8; MAX_REQUEST];
        b[0] = self.cmd();
        match *self {
            Self::HostVersion(v) => {
                b[2] = v.minor;
                b[3] = v.major;
            }
            Self::HostStop { reason } => b[1] = reason,
            Self::Capabilities(c) | Self::Enumerate(c) => b[1] = c,
            Self::Properties(a) => b[1] = a,
            Self::AddClientResponse { me_addr, status } => {
                b[1] = me_addr;
                b[2] = status.0;
            }
            Self::Connect { me_addr, host_addr }
            | Self::Disconnect { me_addr, host_addr }
            | Self::DisconnectResponse { me_addr, host_addr }
            | Self::FlowControl { me_addr, host_addr } => {
                b[1] = me_addr;
                b[2] = host_addr;
            }
            Self::Notify {
                me_addr,
                host_addr,
                start,
            } => {
                b[1] = me_addr;
                b[2] = host_addr;
                b[3] = start as u8;
            }
            Self::PgIsolationEntry | Self::PgIsolationExitResponse => {}
        }
        b
    }

    /// Decode what a host sent (the ME's side).
    pub fn decode(b: &[u8]) -> Result<Self, DecodeError> {
        let Some(&c) = b.first() else {
            return Err(DecodeError::Short { cmd: 0, len: 0 });
        };
        let need = if c == cmd::FLOW_CONTROL { 8 } else { 4 };
        if b.len() < need {
            return Err(DecodeError::Short {
                cmd: c,
                len: b.len(),
            });
        }
        let (me_addr, host_addr) = (b[1], b.get(2).copied().unwrap_or(0));
        Ok(match c {
            cmd::HOST_START_REQ => Self::HostVersion(Version::new(b[3], b[2])),
            cmd::HOST_STOP_REQ => Self::HostStop { reason: b[1] },
            cmd::CAPABILITIES_REQ => Self::Capabilities(b[1]),
            cmd::HOST_ENUM_REQ => Self::Enumerate(b[1]),
            cmd::HOST_CLIENT_PROPERTIES_REQ => Self::Properties(b[1]),
            cmd::ADD_CLIENT_RES => Self::AddClientResponse {
                me_addr,
                status: Status(b[2]),
            },
            cmd::CLIENT_CONNECT_REQ => Self::Connect { me_addr, host_addr },
            cmd::CLIENT_DISCONNECT_REQ => Self::Disconnect { me_addr, host_addr },
            cmd::CLIENT_DISCONNECT_RES => Self::DisconnectResponse { me_addr, host_addr },
            cmd::FLOW_CONTROL => Self::FlowControl { me_addr, host_addr },
            cmd::NOTIFY_REQ => Self::Notify {
                me_addr,
                host_addr,
                start: b[3] != 0,
            },
            cmd::PG_ISOLATION_ENTRY_REQ => Self::PgIsolationEntry,
            cmd::PG_ISOLATION_EXIT_RES => Self::PgIsolationExitResponse,
            c => return Err(DecodeError::Unknown { cmd: c }),
        })
    }
}

/// A host bus message the ME sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Message {
    /// `hbm_host_version_response`.
    VersionResponse {
        /// `host_version_supported`.
        supported: bool,
        /// `me_max_version`.
        me_max: Version,
    },
    /// `hbm_host_stop_response`.
    StopResponse,
    /// `hbm_me_stop_request`.
    MeStopRequest {
        /// `reason`.
        reason: u8,
    },
    /// `hbm_capability_response`: the `HBM_CAP_*` bits granted.
    CapabilitiesResponse(u8),
    /// `hbm_dma_setup_response`.
    DmaSetupResponse(Status),
    /// `hbm_host_enum_response`: the valid ME addresses.
    EnumResponse(AddrMap),
    /// `hbm_props_response`.
    PropertiesResponse {
        /// The ME address asked about.
        me_addr: u8,
        /// The outcome.
        status: Status,
        /// The client's properties (meaningful on success).
        props: ClientProperties,
    },
    /// `hbm_add_client_request`: a client appeared after enumeration.
    AddClientRequest {
        /// Its ME address.
        me_addr: u8,
        /// Its properties.
        props: ClientProperties,
    },
    /// `CLIENT_CONNECT_RES_CMD`.
    ConnectResponse {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
        /// `enum mei_cl_connect_status`.
        status: Status,
    },
    /// `CLIENT_DISCONNECT_RES_CMD`: the ME's answer to the host's request.
    DisconnectResponse {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
        /// The outcome.
        status: Status,
    },
    /// `CLIENT_DISCONNECT_REQ_CMD`: the ME disconnects a client.
    DisconnectRequest {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
    },
    /// `MEI_FLOW_CONTROL_CMD`: the ME can take one more message (host
    /// address 0: for a single-receive-buffer client as a whole).
    FlowControl {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
    },
    /// `hbm_notification_response`.
    NotifyResponse {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
        /// The outcome.
        status: Status,
        /// Answering a start (true) or a stop.
        start: bool,
    },
    /// `hbm_notification`: an event for a client.
    Notification {
        /// ME client address.
        me_addr: u8,
        /// Host client address.
        host_addr: u8,
    },
    /// `MEI_PG_ISOLATION_ENTRY_RES_CMD`.
    PgIsolationEntryResponse,
    /// `MEI_PG_ISOLATION_EXIT_REQ_CMD`.
    PgIsolationExitRequest,
    /// `MEI_HBM_CLIENT_DMA_MAP_RES_CMD` / `_UNMAP_RES_CMD` (never asked
    /// for here; decoded so it is not a protocol error).
    ClientDmaResponse {
        /// Map (true) or unmap.
        map: bool,
        /// The status byte.
        status: u8,
    },
}

/// The size of each message's structure, by command.
const fn message_len(c: u8) -> Option<usize> {
    Some(match c {
        cmd::HOST_ENUM_RES => 36,
        cmd::HOST_CLIENT_PROPERTIES_RES | cmd::ADD_CLIENT_REQ => 4 + ClientProperties::SIZE,
        cmd::FLOW_CONTROL | cmd::NOTIFY_RES => 8,
        cmd::CLIENT_DMA_MAP_RES | cmd::CLIENT_DMA_UNMAP_RES => 2,
        cmd::HOST_START_RES
        | cmd::HOST_STOP_RES
        | cmd::ME_STOP_REQ
        | cmd::CAPABILITIES_RES
        | cmd::DMA_SETUP_RES
        | cmd::CLIENT_CONNECT_RES
        | cmd::CLIENT_DISCONNECT_RES
        | cmd::CLIENT_DISCONNECT_REQ
        | cmd::NOTIFICATION
        | cmd::PG_ISOLATION_ENTRY_RES
        | cmd::PG_ISOLATION_EXIT_REQ => 4,
        _ => return None,
    })
}

impl Message {
    /// The command byte.
    #[must_use]
    pub const fn cmd(&self) -> u8 {
        match self {
            Self::VersionResponse { .. } => cmd::HOST_START_RES,
            Self::StopResponse => cmd::HOST_STOP_RES,
            Self::MeStopRequest { .. } => cmd::ME_STOP_REQ,
            Self::CapabilitiesResponse(_) => cmd::CAPABILITIES_RES,
            Self::DmaSetupResponse(_) => cmd::DMA_SETUP_RES,
            Self::EnumResponse(_) => cmd::HOST_ENUM_RES,
            Self::PropertiesResponse { .. } => cmd::HOST_CLIENT_PROPERTIES_RES,
            Self::AddClientRequest { .. } => cmd::ADD_CLIENT_REQ,
            Self::ConnectResponse { .. } => cmd::CLIENT_CONNECT_RES,
            Self::DisconnectResponse { .. } => cmd::CLIENT_DISCONNECT_RES,
            Self::DisconnectRequest { .. } => cmd::CLIENT_DISCONNECT_REQ,
            Self::FlowControl { .. } => cmd::FLOW_CONTROL,
            Self::NotifyResponse { .. } => cmd::NOTIFY_RES,
            Self::Notification { .. } => cmd::NOTIFICATION,
            Self::PgIsolationEntryResponse => cmd::PG_ISOLATION_ENTRY_RES,
            Self::PgIsolationExitRequest => cmd::PG_ISOLATION_EXIT_REQ,
            Self::ClientDmaResponse { map: true, .. } => cmd::CLIENT_DMA_MAP_RES,
            Self::ClientDmaResponse { map: false, .. } => cmd::CLIENT_DMA_UNMAP_RES,
        }
    }

    /// `mei_hbm_dispatch()`'s view of `b` (the message after its header).
    pub fn decode(b: &[u8]) -> Result<Self, DecodeError> {
        let Some(&c) = b.first() else {
            return Err(DecodeError::Short { cmd: 0, len: 0 });
        };
        let Some(need) = message_len(c) else {
            return Err(DecodeError::Unknown { cmd: c });
        };
        if b.len() < need {
            return Err(DecodeError::Short {
                cmd: c,
                len: b.len(),
            });
        }
        let (me_addr, host_addr) = (b[1], b.get(2).copied().unwrap_or(0));
        let props = || {
            let mut p = [0u8; ClientProperties::SIZE];
            p.copy_from_slice(&b[4..4 + ClientProperties::SIZE]);
            ClientProperties::decode(&p)
        };
        Ok(match c {
            cmd::HOST_START_RES => Self::VersionResponse {
                supported: b[1] != 0,
                me_max: Version::new(b[3], b[2]),
            },
            cmd::HOST_STOP_RES => Self::StopResponse,
            cmd::ME_STOP_REQ => Self::MeStopRequest { reason: b[1] },
            cmd::CAPABILITIES_RES => Self::CapabilitiesResponse(b[1]),
            cmd::DMA_SETUP_RES => Self::DmaSetupResponse(Status(b[1])),
            cmd::HOST_ENUM_RES => {
                let mut m = [0u8; 32];
                m.copy_from_slice(&b[4..36]);
                Self::EnumResponse(AddrMap(m))
            }
            cmd::HOST_CLIENT_PROPERTIES_RES => Self::PropertiesResponse {
                me_addr,
                status: Status(b[2]),
                props: props(),
            },
            cmd::ADD_CLIENT_REQ => Self::AddClientRequest {
                me_addr,
                props: props(),
            },
            cmd::CLIENT_CONNECT_RES => Self::ConnectResponse {
                me_addr,
                host_addr,
                status: Status(b[3]),
            },
            cmd::CLIENT_DISCONNECT_RES => Self::DisconnectResponse {
                me_addr,
                host_addr,
                status: Status(b[3]),
            },
            cmd::CLIENT_DISCONNECT_REQ => Self::DisconnectRequest { me_addr, host_addr },
            cmd::FLOW_CONTROL => Self::FlowControl { me_addr, host_addr },
            cmd::NOTIFY_RES => Self::NotifyResponse {
                me_addr,
                host_addr,
                status: Status(b[3]),
                start: b[4] != 0,
            },
            cmd::NOTIFICATION => Self::Notification { me_addr, host_addr },
            cmd::PG_ISOLATION_ENTRY_RES => Self::PgIsolationEntryResponse,
            cmd::PG_ISOLATION_EXIT_REQ => Self::PgIsolationExitRequest,
            cmd::CLIENT_DMA_MAP_RES | cmd::CLIENT_DMA_UNMAP_RES => Self::ClientDmaResponse {
                map: c == cmd::CLIENT_DMA_MAP_RES,
                status: b[1],
            },
            c => return Err(DecodeError::Unknown { cmd: c }),
        })
    }

    /// Encode (the ME's side); returns the buffer and the length used.
    #[must_use]
    pub fn encode(&self) -> ([u8; MAX_MESSAGE], usize) {
        let mut b = [0u8; MAX_MESSAGE];
        let c = self.cmd();
        b[0] = c;
        let len = message_len(c).unwrap_or(4);
        match *self {
            Self::VersionResponse { supported, me_max } => {
                b[1] = u8::from(supported);
                b[2] = me_max.minor;
                b[3] = me_max.major;
            }
            Self::StopResponse | Self::PgIsolationEntryResponse | Self::PgIsolationExitRequest => {}
            Self::MeStopRequest { reason } => b[1] = reason,
            Self::CapabilitiesResponse(g) => b[1] = g,
            Self::DmaSetupResponse(s) => b[1] = s.0,
            Self::EnumResponse(m) => b[4..36].copy_from_slice(&m.0),
            Self::PropertiesResponse {
                me_addr,
                status,
                props,
            } => {
                b[1] = me_addr;
                b[2] = status.0;
                b[4..28].copy_from_slice(&props.encode());
            }
            Self::AddClientRequest { me_addr, props } => {
                b[1] = me_addr;
                b[4..28].copy_from_slice(&props.encode());
            }
            Self::ConnectResponse {
                me_addr,
                host_addr,
                status,
            }
            | Self::DisconnectResponse {
                me_addr,
                host_addr,
                status,
            } => {
                b[1] = me_addr;
                b[2] = host_addr;
                b[3] = status.0;
            }
            Self::DisconnectRequest { me_addr, host_addr }
            | Self::FlowControl { me_addr, host_addr }
            | Self::Notification { me_addr, host_addr } => {
                b[1] = me_addr;
                b[2] = host_addr;
            }
            Self::NotifyResponse {
                me_addr,
                host_addr,
                status,
                start,
            } => {
                b[1] = me_addr;
                b[2] = host_addr;
                b[3] = status.0;
                b[4] = u8::from(start);
            }
            Self::ClientDmaResponse { status, .. } => b[1] = status,
        }
        (b, len)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn features_follow_linux() {
        assert_eq!(Features::for_version(Version::new(1, 0)), Features::NONE);
        assert_eq!(Features::for_version(Version::new(1, 1)), Features::PG);
        let f20 = Features::for_version(Version::new(2, 0));
        assert!(f20.contains(Features::DOT) && f20.contains(Features::FA));
        assert!(!f20.contains(Features::DR) && !f20.contains(Features::CAP));
        assert!(Features::for_version(Version::new(2, 1)).contains(Features::DR));
        let f22 = Features::for_version(Version::HOST);
        assert!(f22.contains(Features::CAP) && f22.contains(Features::VT));
        let g = f22.granted(cap::VT);
        assert!(
            g.contains(Features::VT) && !g.contains(Features::CD) && !g.contains(Features::GSC)
        );
        assert!(Version::new(2, 2).is_supported());
        assert!(Version::new(1, 9).is_supported());
        assert!(!Version::new(2, 3).is_supported());
        assert!(!Version::new(3, 0).is_supported());
    }

    #[test]
    fn layouts_match_hw_h() {
        assert_eq!(
            Request::HostVersion(Version::HOST).encode()[..4],
            [0x01, 0, 2, 2]
        );
        let fc = Request::FlowControl {
            me_addr: 7,
            host_addr: 3,
        };
        assert_eq!(fc.len(), 8);
        assert_eq!(fc.encode(), [0x08, 7, 3, 0, 0, 0, 0, 0]);
        let m = Message::decode(&[0x86, 7, 3, 1]).unwrap();
        assert_eq!(
            m,
            Message::ConnectResponse {
                me_addr: 7,
                host_addr: 3,
                status: Status::CLIENT_NOT_FOUND
            }
        );
        assert_eq!(
            Message::decode(&[0x84, 0, 0]),
            Err(DecodeError::Short { cmd: 0x84, len: 3 })
        );
        assert_eq!(
            Message::decode(&[0x55, 0, 0, 0]),
            Err(DecodeError::Unknown { cmd: 0x55 })
        );
        assert_eq!(
            Message::decode(&[]),
            Err(DecodeError::Short { cmd: 0, len: 0 })
        );
    }

    fn arb_props() -> impl Strategy<Value = ClientProperties> {
        (
            any::<[u8; 16]>(),
            any::<u8>(),
            any::<u8>(),
            any::<u8>(),
            any::<bool>(),
            any::<bool>(),
            any::<u32>(),
        )
            .prop_map(|(u, pv, mc, fa, srb, vt, mtu)| ClientProperties {
                uuid: Uuid(u),
                protocol_version: pv,
                max_connections: mc,
                fixed_address: fa,
                single_recv_buf: srb,
                vt_supported: vt,
                max_msg_length: mtu,
            })
    }

    fn arb_message() -> impl Strategy<Value = Message> {
        let addr = (any::<u8>(), any::<u8>());
        prop_oneof![
            (any::<bool>(), any::<u8>(), any::<u8>()).prop_map(|(s, a, b)| {
                Message::VersionResponse {
                    supported: s,
                    me_max: Version::new(a, b),
                }
            }),
            Just(Message::StopResponse),
            any::<u8>().prop_map(|r| Message::MeStopRequest { reason: r }),
            any::<u8>().prop_map(Message::CapabilitiesResponse),
            any::<u8>().prop_map(|s| Message::DmaSetupResponse(Status(s))),
            any::<[u8; 32]>().prop_map(|m| Message::EnumResponse(AddrMap(m))),
            (any::<u8>(), any::<u8>(), arb_props()).prop_map(|(a, s, p)| {
                Message::PropertiesResponse {
                    me_addr: a,
                    status: Status(s),
                    props: p,
                }
            }),
            (any::<u8>(), arb_props()).prop_map(|(a, p)| Message::AddClientRequest {
                me_addr: a,
                props: p
            }),
            (addr, any::<u8>()).prop_map(|((m, h), s)| Message::ConnectResponse {
                me_addr: m,
                host_addr: h,
                status: Status(s)
            }),
            (addr, any::<u8>()).prop_map(|((m, h), s)| Message::DisconnectResponse {
                me_addr: m,
                host_addr: h,
                status: Status(s)
            }),
            addr.prop_map(|(m, h)| Message::DisconnectRequest {
                me_addr: m,
                host_addr: h
            }),
            addr.prop_map(|(m, h)| Message::FlowControl {
                me_addr: m,
                host_addr: h
            }),
            (addr, any::<u8>(), any::<bool>()).prop_map(|((m, h), s, st)| {
                Message::NotifyResponse {
                    me_addr: m,
                    host_addr: h,
                    status: Status(s),
                    start: st,
                }
            }),
            addr.prop_map(|(m, h)| Message::Notification {
                me_addr: m,
                host_addr: h
            }),
            Just(Message::PgIsolationEntryResponse),
            Just(Message::PgIsolationExitRequest),
            (any::<bool>(), any::<u8>())
                .prop_map(|(m, s)| Message::ClientDmaResponse { map: m, status: s }),
        ]
    }

    fn arb_request() -> impl Strategy<Value = Request> {
        let addr = (any::<u8>(), any::<u8>());
        prop_oneof![
            (any::<u8>(), any::<u8>()).prop_map(|(a, b)| Request::HostVersion(Version::new(a, b))),
            any::<u8>().prop_map(|r| Request::HostStop { reason: r }),
            any::<u8>().prop_map(Request::Capabilities),
            any::<u8>().prop_map(Request::Enumerate),
            any::<u8>().prop_map(Request::Properties),
            (any::<u8>(), any::<u8>()).prop_map(|(a, s)| Request::AddClientResponse {
                me_addr: a,
                status: Status(s)
            }),
            addr.prop_map(|(m, h)| Request::Connect {
                me_addr: m,
                host_addr: h
            }),
            addr.prop_map(|(m, h)| Request::Disconnect {
                me_addr: m,
                host_addr: h
            }),
            addr.prop_map(|(m, h)| Request::DisconnectResponse {
                me_addr: m,
                host_addr: h
            }),
            addr.prop_map(|(m, h)| Request::FlowControl {
                me_addr: m,
                host_addr: h
            }),
            (addr, any::<bool>()).prop_map(|((m, h), s)| Request::Notify {
                me_addr: m,
                host_addr: h,
                start: s
            }),
            Just(Request::PgIsolationEntry),
            Just(Request::PgIsolationExitResponse),
        ]
    }

    proptest! {
        #[test]
        fn messages_round_trip(m in arb_message()) {
            let (b, n) = m.encode();
            prop_assert_eq!(Message::decode(&b[..n]), Ok(m));
            // One byte short never decodes.
            prop_assert!(Message::decode(&b[..n - 1]).is_err());
        }

        #[test]
        fn requests_round_trip(r in arb_request()) {
            let b = r.encode();
            prop_assert_eq!(Request::decode(&b[..r.len()]), Ok(r));
        }

        /// Decoding arbitrary bytes never panics, and whatever decodes
        /// re-encodes to the same prefix (modulo reserved bytes).
        #[test]
        fn decode_is_total(b in prop::collection::vec(any::<u8>(), 0..64)) {
            if let Ok(m) = Message::decode(&b) {
                let (e, n) = m.encode();
                prop_assert!(n <= b.len());
                prop_assert_eq!(e[0], b[0]);
            }
            let _ = Request::decode(&b);
        }
    }
}
