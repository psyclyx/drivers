//! Error record fields. linux: bookerci.c parseErrorXP, parseErrorHNI,
//! parseErrorHNF, parseErrorSBSX and parseErrorMTSX.
use crate::{Interrupt, Kind, Node};

/// CHI transaction class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    /// Request.
    Request,
    /// Response.
    Response,
    /// Snoop.
    Snoop,
    /// Data.
    Data,
}

/// Crosspoint link metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crosspoint {
    /// Physical port.
    pub port: u8,
    /// Transaction class.
    pub channel: Channel,
    /// Source ID.
    pub source: u16,
    /// CHI opcode.
    pub opcode: u8,
    /// Target ID.
    pub target: u16,
    /// Transaction-layer packet message.
    pub tlp: bool,
}

/// I/O home node response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IoCause {
    /// Coherent read.
    Read,
    /// Coherent write.
    Write,
    /// Clean or make unique.
    Unique,
    /// Atomic transaction.
    Atomic,
    /// Illegal configuration read.
    ConfigRead,
    /// Illegal configuration write.
    ConfigWrite,
    /// Incomplete byte enable.
    ByteEnable,
    /// Corrupt configuration payload.
    ConfigPoison,
    /// Write response error.
    Response,
    /// Poisoned data.
    Poison,
    /// Both response and poison.
    ResponsePoison,
    /// Unassigned encoding.
    Reserved(u8),
}

impl IoCause {
    /// Low four bits of the HNI report.
    #[must_use]
    pub const fn parse(v: u64) -> Self {
        match v as u8 & 15 {
            0 => Self::Read,
            1 => Self::Write,
            2 => Self::Unique,
            3 => Self::Atomic,
            4 => Self::ConfigRead,
            5 => Self::ConfigWrite,
            6 => Self::ByteEnable,
            7 => Self::ConfigPoison,
            8 => Self::Response,
            9 => Self::Poison,
            10 => Self::ResponsePoison,
            other => Self::Reserved(other),
        }
    }
}
/// Memory request fields common to HNI and SBSX.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Request initiator.
    pub source: u16,
    /// CHI memory attributes.
    pub attributes: u8,
    /// Encoded transfer size.
    pub size: u8,
}

/// I/O home node report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Io {
    /// Reported status.
    pub cause: IoCause,
    /// Access attributes.
    pub request: Request,
    /// Operation.
    pub opcode: u8,
    /// Ordering.
    pub order: u8,
    /// Logical processor ID.
    pub partition: u8,
}

/// Cache or memory-tag array condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArrayCause {
    /// Single-bit data ECC.
    Single,
    /// Double-bit data ECC.
    Double,
    /// Correctable data count overflow.
    Overflow,
    /// Single-bit tag ECC.
    TagSingle,
    /// Double-bit tag ECC.
    TagDouble,
    /// Single-bit snoop filter ECC.
    SnoopSingle,
    /// Double-bit snoop filter ECC.
    SnoopDouble,
    /// Data parity error.
    Parity,
    /// Data parity with poison.
    Poison,
    /// Non-data error.
    Nde,
    /// Single-bit control ECC.
    ControlSingle,
    /// Double-bit control ECC.
    ControlDouble,
    /// AXI read response error.
    ReadTarget,
    /// AXI read decode error.
    ReadDecode,
    /// AXI poisoned read.
    ReadPoison,
    /// AXI read data check.
    ReadCheck,
    /// AXI write response error.
    WriteTarget,
    /// AXI write decode error.
    WriteDecode,
    /// Physical address range.
    Physical,
    /// Unassigned hardware encoding.
    Reserved(u8),
}

/// Operation associated with the array fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Write, clean, atomic or stash with an invalid destination.
    InvalidTarget,
    /// Writeback, eviction or stash with valid destination.
    Writeback,
    /// Memory read or prefetch.
    Read,
    /// Memory write.
    Write,
    /// Cache maintenance.
    Maintenance,
    /// Any other transaction.
    Other,
}

/// Cache or memory-tag error location and correction counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Array {
    /// Hardware condition.
    pub cause: ArrayCause,
    /// Request class.
    pub operation: Operation,
    /// Source of a home node request.
    pub source: Option<u16>,
    /// Corrected error count.
    pub corrected: u16,
    /// Set identifier.
    pub set: u16,
    /// Set matched.
    pub matched: bool,
    /// Corrected error counter overflow.
    pub overflow: bool,
}

impl Array {
    const fn parse(raw: u64, mtsx: bool) -> Self {
        let cause = match (mtsx, raw as u8 & 15) {
            (_, 1) => ArrayCause::Single,
            (_, 2) => ArrayCause::Double,
            (_, 3) => ArrayCause::Overflow,
            (false, 4) => ArrayCause::TagSingle,
            (false, 5) => ArrayCause::TagDouble,
            (false, 7) => ArrayCause::SnoopSingle,
            (false, 8) => ArrayCause::SnoopDouble,
            (false, 10) => ArrayCause::Parity,
            (false, 11) => ArrayCause::Poison,
            (false, 12) => ArrayCause::Nde,
            (true, 5) => ArrayCause::ControlSingle,
            (true, 6) => ArrayCause::ControlDouble,
            (true, 8) => ArrayCause::ReadTarget,
            (true, 9) => ArrayCause::ReadDecode,
            (true, 10) => ArrayCause::ReadPoison,
            (true, 11) => ArrayCause::ReadCheck,
            (true, 12) => ArrayCause::WriteTarget,
            (true, 13) => ArrayCause::WriteDecode,
            (true, 14) => ArrayCause::Physical,
            (_, n) => ArrayCause::Reserved(n),
        };
        let operation = match (mtsx, (raw >> 16) & 3) {
            (false, 0) => Operation::InvalidTarget,
            (false, 1) => Operation::Writeback,
            (true, 0) => Operation::Read,
            (true, 1) => Operation::Write,
            (_, 2) => Operation::Maintenance,
            _ => Operation::Other,
        };
        Self {
            cause,
            operation,
            source: if mtsx {
                None
            } else {
                Some((raw >> 4) as u16 & 0x7ff)
            },
            corrected: (raw >> 32) as u16,
            set: (raw >> 48) as u16 & 0x1fff,
            matched: raw & (1 << 62) != 0,
            overflow: raw >> 63 != 0,
        }
    }
}
/// Node-specific ERRMISC value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Detail {
    /// Crosspoint.
    Xp(Crosspoint),
    /// I/O home node.
    Hni(Io),
    /// Fully coherent home node.
    Hnf(Array),
    /// Bridge.
    Sbsx(Bridge),
    /// Memory tag extension.
    Mtsx(Array),
}

/// Non-snoop bridge write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bridge {
    /// Access attributes.
    pub request: Request,
    /// Partial write.
    pub partial: bool,
}

impl Detail {
    /// Decode only on nodes defining an error record.
    #[must_use]
    pub const fn parse(kind: Kind, raw: u64) -> Option<Self> {
        let request = Request {
            source: (raw >> 4) as u16 & 0x7ff,
            attributes: (raw >> 24) as u8 & 15,
            size: (raw >> 28) as u8 & 7,
        };
        Some(match kind {
            Kind::Xp => Self::Xp(Crosspoint {
                port: raw as u8 & 7,
                channel: match (raw >> 3) & 3 {
                    0 => Channel::Request,
                    1 => Channel::Response,
                    2 => Channel::Snoop,
                    _ => Channel::Data,
                },
                source: (raw >> 5) as u16 & 0x7ff,
                opcode: (raw >> 16) as u8 & 127,
                target: (raw >> 48) as u16 & 0x7ff,
                tlp: raw >> 63 != 0,
            }),
            Kind::Hni => Self::Hni(Io {
                cause: IoCause::parse(raw),
                request,
                opcode: (raw >> 16) as u8 & 63,
                order: (raw >> 48) as u8 & 3,
                partition: (raw >> 52) as u8 & 31,
            }),
            Kind::Hnf => Self::Hnf(Array::parse(raw, false)),
            Kind::Mtsx => Self::Mtsx(Array::parse(raw, true)),
            Kind::Sbsx => Self::Sbsx(Bridge {
                request,
                partial: raw & (1 << 16) != 0,
            }),
            _ => return None,
        })
    }
}
/// Common error flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flags {
    /// Deferred error.
    pub deferred: bool,
    /// Corrected error.
    pub corrected: bool,
    /// A second error was recorded.
    pub overflow: bool,
    /// Uncorrected error.
    pub uncorrected: bool,
}

/// Complete error captured before the write-one-to-clear operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// Reporting security state and line.
    pub interrupt: Interrupt,
    /// Reporting node.
    pub node: Node,
    /// Raw error status.
    pub status: u64,
    /// Valid physical address if provided.
    pub address: Option<u64>,
    /// Valid hardware details.
    pub misc: Option<u64>,
}

impl Record {
    /// A summary may be stale by the time its status is read.
    #[must_use]
    pub const fn valid(&self) -> bool {
        self.status & (1 << 30) != 0
    }
    /// Return flags only on valid records.
    #[must_use]
    pub const fn flags(&self) -> Option<Flags> {
        if !self.valid() {
            return None;
        }
        Some(Flags {
            deferred: self.status & (1 << 23) != 0,
            corrected: self.status & (1 << 24) != 0,
            overflow: self.status & (1 << 27) != 0,
            uncorrected: self.status & (1 << 29) != 0,
        })
    }
    /// Node-specific interpretation of the valid misc word.
    #[inline]
    #[must_use]
    pub const fn detail(&self) -> Option<Detail> {
        if let Some(raw) = self.misc {
            Detail::parse(self.node.kind(), raw)
        } else {
            None
        }
    }
}
