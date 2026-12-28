//! Mailbox layout, commands and response records. Linux `ucsi.h`.

/// Version word offset.
pub const VERSION: usize = 0;
/// Connector change indication offset.
pub const CCI: usize = 4;
/// Command offset.
pub const CONTROL: usize = 8;
/// Response data offset.
pub const MESSAGE_IN: usize = 16;
/// Mailbox size through version 1.2.
pub const SIZE_V1: usize = 48;
/// Mailbox size from version 2.0.
pub const SIZE_V2: usize = 528;

/// BCD interface version.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Version(pub u16);
impl Version {
    /// 1.0.
    pub const V1_0: Self = Self(0x100);
    /// 1.1.
    pub const V1_1: Self = Self(0x110);
    /// 1.2.
    pub const V1_2: Self = Self(0x120);
    /// 2.0.
    pub const V2_0: Self = Self(0x200);
    /// 2.1.
    pub const V2_1: Self = Self(0x210);
    /// 3.0.
    pub const V3_0: Self = Self(0x300);
    /// Whether this crate knows the mailbox layout.
    pub const fn known(self) -> bool {
        matches!(self.0 >> 8, 1..=3)
    }
    /// Total mailbox length.
    pub const fn mailbox(self) -> usize {
        if self.0 < Self::V2_0.0 {
            SIZE_V1
        } else {
            SIZE_V2
        }
    }
    /// Largest response, UCSI_MAX_DATA_LENGTH.
    pub const fn data(self) -> usize {
        if self.0 < Self::V2_0.0 { 16 } else { 256 }
    }
}

/// Command status and connector change indication.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Cci(pub u32);
impl Cci {
    /// Command not supported.
    pub const NOT_SUPPORTED: u32 = 1 << 25;
    /// Cancel finished.
    pub const CANCELLED: u32 = 1 << 26;
    /// Platform reset finished.
    pub const RESET: u32 = 1 << 27;
    /// Firmware still working.
    pub const BUSY: u32 = 1 << 28;
    /// Acknowledgement accepted.
    pub const ACK: u32 = 1 << 29;
    /// Command failed.
    pub const ERROR: u32 = 1 << 30;
    /// Command finished.
    pub const COMPLETE: u32 = 1 << 31;
    /// Connector with a pending change. Zero means none.
    pub const fn connector(self) -> u8 {
        ((self.0 >> 1) & 0x7f) as u8
    }
    /// Response length in bytes.
    pub const fn length(self) -> usize {
        (self.0 >> 8 & 0xff) as usize
    }
    /// All bits in `mask` are set.
    pub const fn has(self, mask: u32) -> bool {
        self.0 & mask == mask
    }
}

/// Failure bits from GET_ERROR_STATUS.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ErrorStatus(pub u16);
impl ErrorStatus {
    /// Unknown command.
    pub const UNRECOGNIZED: u16 = 1;
    /// Unknown connector.
    pub const CONNECTOR: u16 = 1 << 1;
    /// Bad argument.
    pub const ARGUMENT: u16 = 1 << 2;
    /// Partner cannot do it.
    pub const PARTNER: u16 = 1 << 3;
    /// CC communication failed.
    pub const COMMUNICATION: u16 = 1 << 4;
    /// Dead battery.
    pub const DEAD_BATTERY: u16 = 1 << 5;
    /// Contract negotiation failed.
    pub const CONTRACT: u16 = 1 << 6;
    /// Overcurrent.
    pub const OVERCURRENT: u16 = 1 << 7;
    /// Unspecified.
    pub const UNDEFINED: u16 = 1 << 8;
    /// Partner rejected the swap.
    pub const PARTNER_REJECTED: u16 = 1 << 9;
    /// A hard reset occurred.
    pub const HARD_RESET: u16 = 1 << 10;
    /// Policy conflict.
    pub const POLICY: u16 = 1 << 11;
    /// Swap rejected.
    pub const SWAP: u16 = 1 << 12;
    /// Reverse current protection.
    pub const REVERSE_CURRENT: u16 = 1 << 13;
    /// Sink path rejected.
    pub const SINK_PATH: u16 = 1 << 14;
    /// Every bit in `mask` is set.
    pub const fn has(self, mask: u16) -> bool {
        self.0 & mask == mask
    }
}

/// Data role requested on a port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataRole {
    /// Downstream facing port.
    Host,
    /// Upstream facing port.
    Device,
}
/// Power role requested on a port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerRole {
    /// Provide VBUS.
    Source,
    /// Consume VBUS.
    Sink,
}
/// Whose alternate modes to list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Recipient {
    /// This connector.
    Connector = 0,
    /// Port partner.
    Sop = 1,
    /// Near cable plug.
    SopPrime = 2,
    /// Far cable plug.
    SopDoublePrime = 3,
}

/// Notification enable bits, already shifted to their command position.
pub mod notify {
    /// Command completion.
    pub const COMMAND: u64 = 1 << 16;
    /// External supply change.
    pub const SUPPLY: u64 = 1 << 17;
    /// Attention VDO.
    pub const ATTENTION: u64 = 1 << 19;
    /// Port controller update request.
    pub const FIRMWARE: u64 = 1 << 20;
    /// Capability change.
    pub const CAPABILITY: u64 = 1 << 21;
    /// Negotiated power level.
    pub const POWER_LEVEL: u64 = 1 << 22;
    /// PD reset complete.
    pub const PD_RESET: u64 = 1 << 23;
    /// Alternate mode change.
    pub const ALT_MODE: u64 = 1 << 24;
    /// Security request.
    pub const SECURITY: u64 = 1 << 26;
    /// Retimer mode.
    pub const RETIMER: u64 = 1 << 29;
    /// Connector change.
    pub const CONNECTOR: u64 = 1 << 30;
    /// Error.
    pub const ERROR: u64 = 1 << 31;
    /// Sink path change.
    pub const SINK_PATH: u64 = 1 << 32;
    /// UCSI_ENABLE_NTFY_ALL.
    pub const ALL: u64 = 0xdbe7_0000;
    /// Bits enabled before the capability is known.
    pub const BASIC: u64 = COMMAND | ERROR;
    /// Every command bit that belongs to the enable mask.
    pub const MASK: u64 = 0x1_ffff_0000;
}

/// One 64-bit command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Command(u64);
impl Command {
    /// PPM_RESET.
    pub const RESET: Self = Self(1);
    /// CANCEL.
    pub const CANCEL: Self = Self(2);
    /// GET_CAPABILITY.
    pub const CAPABILITY: Self = Self(6);
    /// Raw register value.
    pub const fn raw(self) -> u64 {
        self.0
    }
    /// Command number.
    pub const fn opcode(self) -> u8 {
        self.0 as u8
    }
    const fn connector(op: u8, n: u8) -> Self {
        Self(op as u64 | ((n & 0x7f) as u64) << 16)
    }
    /// CONNECTOR_RESET. The meaning of bit 23 changed twice between
    /// versions. Linux `ucsi_reset_connector`.
    pub const fn reset_connector(v: Version, n: u8, hard: bool) -> Self {
        let bit = if v.0 < Version::V1_1.0 {
            hard
        } else {
            v.0 >= Version::V2_0.0 && !hard
        };
        Self(Self::connector(3, n).0 | (bit as u64) << 23)
    }
    /// ACK_CC_CI for a command, and optionally a connector change.
    pub const fn acknowledge(change: bool) -> Self {
        Self(4 | 1 << 17 | (change as u64) << 16)
    }
    /// SET_NOTIFICATION_ENABLE with bits from [`notify`].
    pub const fn notifications(mask: u64) -> Self {
        Self(5 | mask & notify::MASK)
    }
    /// GET_CONNECTOR_CAPABILITY.
    pub const fn connector_capability(n: u8) -> Self {
        Self::connector(7, n)
    }
    /// SET_UOR, accepting swaps from the partner.
    pub const fn data_role(n: u8, role: DataRole) -> Self {
        let bits = match role {
            DataRole::Host => 1u64,
            DataRole::Device => 2,
        };
        Self(Self::connector(9, n).0 | bits << 23 | 1 << 25)
    }
    /// SET_PDR, accepting swaps from the partner.
    pub const fn power_role(n: u8, role: PowerRole) -> Self {
        let bits = match role {
            PowerRole::Source => 1u64,
            PowerRole::Sink => 2,
        };
        Self(Self::connector(0xb, n).0 | bits << 23 | 1 << 25)
    }
    /// GET_ALTERNATE_MODES for one mode at `offset`.
    pub const fn alt_modes(n: u8, recipient: Recipient, offset: u8) -> Self {
        Self(0xc | (recipient as u64) << 16 | ((n & 0x7f) as u64) << 24 | (offset as u64) << 32)
    }
    /// GET_PDOS. Return none for an empty window or one outside the
    /// seven objects, or longer than the four that fit a response.
    pub const fn pdos(
        n: u8,
        partner: bool,
        role: PowerRole,
        offset: u8,
        count: u8,
    ) -> Option<Self> {
        if count == 0 || count > 4 || offset > 7 - count {
            return None;
        }
        let source = matches!(role, PowerRole::Source) as u64;
        Some(Self(
            Self::connector(0x10, n).0
                | (partner as u64) << 23
                | (offset as u64) << 24
                | ((count - 1) as u64) << 32
                | source << 34,
        ))
    }
    /// GET_CABLE_PROPERTY.
    pub const fn cable(n: u8) -> Self {
        Self::connector(0x11, n)
    }
    /// GET_CONNECTOR_STATUS.
    pub const fn status(n: u8) -> Self {
        Self::connector(0x12, n)
    }
    /// GET_ERROR_STATUS. Before version 2.0 the connector is reserved.
    pub const fn error(n: u8) -> Self {
        Self::connector(0x13, n)
    }
    /// Connector to name in GET_ERROR_STATUS. Linux
    /// `ucsi_send_command_common`.
    pub const fn failed_connector(self, v: Version) -> u8 {
        if v.0 <= Version::V1_2.0 {
            return 0;
        }
        match self.opcode() {
            0xc => (self.0 >> 24 & 0x7f) as u8,
            1 | 2 | 4 | 5 | 6 => 0,
            _ => (self.0 >> 16 & 0x7f) as u8,
        }
    }
}

/// Little-endian bit field of at most 32 bits. Bits past the end read
/// as zero.
pub(crate) fn bits(b: &[u8], offset: usize, size: usize) -> u32 {
    let mut v = 0;
    for i in 0..size.min(32) {
        let at = offset + i;
        let byte = b.get(at / 8).copied().unwrap_or(0);
        v |= u32::from(byte >> (at % 8) & 1) << i;
    }
    v
}

/// Platform capability, 16 bytes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Capability {
    /// Attribute bits.
    pub attributes: u32,
    /// Number of connectors, with the reserved top bit cleared as Linux
    /// does for buggy firmware.
    pub connectors: u8,
    /// Optional features.
    pub features: u16,
    /// Alternate modes per connector.
    pub alt_modes: u8,
    /// Battery charging version, BCD.
    pub bc: u16,
    /// USB PD version, BCD.
    pub pd: u16,
    /// Type-C version, BCD.
    pub type_c: u16,
}
impl Capability {
    /// Encoded length.
    pub const LEN: usize = 16;
    /// Alternate mode details are available.
    pub const ALT_MODES: u16 = 1 << 2;
    /// Power objects are available.
    pub const PDOS: u16 = 1 << 4;
    /// Cable properties are available.
    pub const CABLE: u16 = 1 << 5;
    /// External supply notifications.
    pub const SUPPLY: u16 = 1 << 6;
    /// PD reset notifications.
    pub const PD_RESET: u16 = 1 << 7;
    /// Decode a response.
    pub fn decode(b: &[u8; Self::LEN]) -> Self {
        Self {
            attributes: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            connectors: b[4] & 0x7f,
            features: u16::from_le_bytes([b[5], b[6]]),
            alt_modes: b[8],
            bc: u16::from_le_bytes([b[10], b[11]]),
            pd: u16::from_le_bytes([b[12], b[13]]),
            type_c: u16::from_le_bytes([b[14], b[15]]),
        }
    }
    /// Notifications to enable. Linux `ucsi_get_supported_notifications`.
    pub const fn notifications(&self, v: Version) -> u64 {
        let f = self.features;
        let mut n = notify::ALL;
        if f & Self::ALT_MODES == 0 {
            n &= !notify::ALT_MODE;
        }
        if f & Self::PDOS == 0 {
            n &= !(notify::POWER_LEVEL | notify::CAPABILITY);
        }
        if f & Self::SUPPLY == 0 {
            n &= !notify::SUPPLY;
        }
        if f & Self::PD_RESET == 0 {
            n &= !notify::PD_RESET;
        }
        if v.0 <= Version::V1_2.0 {
            return n;
        }
        n |= notify::SINK_PATH;
        if f & 1 << 9 != 0 {
            n |= notify::ATTENTION;
        }
        if f & 1 << 10 != 0 {
            n |= notify::FIRMWARE;
        }
        if f & 1 << 12 != 0 {
            n |= notify::SECURITY;
        }
        if f & 1 << 13 != 0 {
            n |= notify::RETIMER;
        }
        n
    }
}

/// Capability of one connector.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ConnectorCapability(pub [u8; 4]);
impl ConnectorCapability {
    /// Supported operation modes. Bit 0 DFP, 1 UFP, 2 DRP, 3 audio,
    /// 4 debug, 5 USB 2, 6 USB 3, 7 alternate mode.
    pub const fn modes(self) -> u8 {
        self.0[0]
    }
    /// Can provide power.
    pub const fn provider(self) -> bool {
        self.0[1] & 1 != 0
    }
    /// Can consume power.
    pub const fn consumer(self) -> bool {
        self.0[1] & 2 != 0
    }
}

/// How the port is powered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerMode {
    /// No operation.
    None,
    /// USB default current.
    Default,
    /// Battery charging.
    Bc,
    /// USB Power Delivery contract.
    Pd,
    /// Type-C 1.5 A.
    C1500,
    /// Type-C 3 A.
    C3000,
    /// Reserved value.
    Other(u8),
}
/// Attached device kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Partner {
    /// Nothing.
    None,
    /// Host.
    Dfp,
    /// Device.
    Ufp,
    /// Powered cable without a device.
    Cable,
    /// Powered cable and device.
    CableAndUfp,
    /// Debug accessory.
    Debug,
    /// Audio accessory.
    Audio,
    /// Reserved.
    Other(u8),
}
/// Raw connector status with version-checked fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ConnectorStatus {
    version: Version,
    raw: [u8; Self::LEN],
}
impl ConnectorStatus {
    /// Encoded length from version 2.0. Older firmware returns less.
    pub const LEN: usize = 19;
    /// Wrap a response, zero-extended.
    pub const fn new(version: Version, raw: [u8; Self::LEN]) -> Self {
        Self { version, raw }
    }
    fn get(&self, offset: usize, size: usize) -> u32 {
        bits(&self.raw, offset, size)
    }
    fn since(&self, v: Version, offset: usize, size: usize) -> Option<u32> {
        (self.version >= v).then(|| self.get(offset, size))
    }
    /// Change bits. See [`change`].
    pub fn changes(&self) -> u16 {
        self.get(0, 16) as u16
    }
    /// Power operation mode.
    pub fn power(&self) -> PowerMode {
        match self.get(16, 3) as u8 {
            0 => PowerMode::None,
            1 => PowerMode::Default,
            2 => PowerMode::Bc,
            3 => PowerMode::Pd,
            4 => PowerMode::C1500,
            5 => PowerMode::C3000,
            n => PowerMode::Other(n),
        }
    }
    /// A partner is attached.
    pub fn connected(&self) -> bool {
        self.get(19, 1) != 0
    }
    /// Current power role.
    pub fn role(&self) -> PowerRole {
        if self.get(20, 1) != 0 {
            PowerRole::Source
        } else {
            PowerRole::Sink
        }
    }
    /// Partner flags. Bit 0 USB, 1 alternate mode.
    pub fn flags(&self) -> u8 {
        self.get(21, 8) as u8
    }
    /// Partner kind.
    pub fn partner(&self) -> Partner {
        match self.get(29, 3) as u8 {
            0 => Partner::None,
            1 => Partner::Dfp,
            2 => Partner::Ufp,
            3 => Partner::Cable,
            4 => Partner::CableAndUfp,
            5 => Partner::Debug,
            6 => Partner::Audio,
            n => Partner::Other(n),
        }
    }
    /// Request data object of the present contract.
    pub fn request(&self) -> u32 {
        self.get(32, 32)
    }
    /// Battery charging status. Zero not charging, 1 nominal, 2 slow, 3 trickle.
    pub fn battery(&self) -> u8 {
        self.get(64, 2) as u8
    }
    /// Reversed plug, from version 2.0.
    pub fn reversed(&self) -> Option<bool> {
        self.since(Version::V2_0, 86, 1).map(|v| v != 0)
    }
    /// Sink path enabled, from version 2.0.
    pub fn sink_path(&self) -> Option<bool> {
        self.since(Version::V2_0, 87, 1).map(|v| v != 0)
    }
    /// Average current in mA and VBUS in mV, from version 2.1 when the
    /// firmware marks its reading ready.
    pub fn measured(&self) -> Option<(u32, u32)> {
        if self.since(Version::V2_1, 89, 1)? == 0 {
            return None;
        }
        Some((
            5 * self.get(90, 3) * self.get(109, 16),
            5 * self.get(125, 4) * self.get(129, 16),
        ))
    }
}
/// Bits of [`ConnectorStatus::changes`].
pub mod change {
    /// External supply.
    pub const SUPPLY: u16 = 1 << 1;
    /// Power operation mode.
    pub const POWER_MODE: u16 = 1 << 2;
    /// Partner power objects.
    pub const PDOS: u16 = 1 << 5;
    /// Negotiated level.
    pub const POWER_LEVEL: u16 = 1 << 6;
    /// PD reset complete.
    pub const PD_RESET: u16 = 1 << 7;
    /// Alternate mode.
    pub const ALT_MODE: u16 = 1 << 8;
    /// Battery charging status.
    pub const BATTERY: u16 = 1 << 9;
    /// Partner.
    pub const PARTNER: u16 = 1 << 11;
    /// Power direction.
    pub const POWER_ROLE: u16 = 1 << 12;
    /// Sink path.
    pub const SINK_PATH: u16 = 1 << 13;
    /// Attach or detach.
    pub const CONNECT: u16 = 1 << 14;
    /// Error.
    pub const ERROR: u16 = 1 << 15;
}
/// One alternate mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AltMode {
    /// Standard or vendor ID. Zero ends the list.
    pub svid: u16,
    /// Mode VDO.
    pub vdo: u32,
}
impl AltMode {
    /// Decode a six-byte record.
    pub const fn decode(b: [u8; 6]) -> Self {
        Self {
            svid: u16::from_le_bytes([b[0], b[1]]),
            vdo: u32::from_le_bytes([b[2], b[3], b[4], b[5]]),
        }
    }
}
