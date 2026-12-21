//! ITMON v2 fault records and timeout RAM. Linux zuma-itmon.c,
//! itmon_parse_traceinfo, itmon_parse_cpuinfo and _itmon_report_timeout.
use crate::{Group, Node, Path, zuma};
/// AXI channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Read request.
    Read,
    /// Write request.
    Write,
}

impl Direction {
    /// Depth of the timeout buffer on this channel.
    #[must_use]
    pub const fn depth(self) -> u8 {
        match self {
            Self::Read => 128,
            Self::Write => 64,
        }
    }
}
/// Hardware fault classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    /// Target error response.
    Target,
    /// Unmapped address.
    Decode,
    /// Unsupported transaction.
    Unsupported,
    /// Access while powered down.
    Power,
    /// Intended-access detector.
    Address,
    /// Target response timeout.
    Timeout,
    /// Read ID mismatch.
    ReadId,
    /// Write ID mismatch.
    WriteId,
    /// Read burst ended early.
    ReadEarly,
    /// Missing read last.
    ReadMissing,
    /// Write burst ended early.
    WriteEarly,
    /// Missing write last.
    WriteMissing,
    /// Intended access on initiator, timeout freeze on target.
    Freeze,
    /// Reserved status.
    Unknown(u8),
}

impl Cause {
    /// Decode the low nibble of ERR_LOG_INFO_0.
    #[must_use]
    pub const fn parse(raw: u32) -> Self {
        match (raw & 15) as u8 {
            0 => Self::Target,
            1 => Self::Decode,
            2 => Self::Unsupported,
            3 => Self::Power,
            4 => Self::Address,
            6 => Self::Timeout,
            8 => Self::ReadId,
            9 => Self::WriteId,
            10 => Self::ReadEarly,
            11 => Self::ReadMissing,
            12 => Self::WriteEarly,
            13 => Self::WriteMissing,
            15 => Self::Freeze,
            code => Self::Unknown(code),
        }
    }
}
/// Normalized fields shared by fault and timeout records.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transfer {
    /// Target bus address.
    pub address: u64,
    /// Transaction identifier.
    pub id: u32,
    /// AXI user bits.
    pub user: u64,
    /// Number of transfers.
    pub beats: u8,
    /// Bytes in one transfer.
    pub beat_bytes: u8,
    /// Burst encoding.
    pub burst: u8,
    /// Protection bits.
    pub protection: u8,
    /// AXI domain flag.
    pub shareable: bool,
}

impl Transfer {
    /// AXI burst length in bytes.
    #[must_use]
    pub const fn bytes(self) -> u16 {
        (self.beats as u16) * (self.beat_bytes as u16)
    }
    /// Address window redirection markers (itmon_invalid_addr).
    #[must_use]
    pub const fn redirected(self) -> bool {
        matches!(self.address, 0x0300_0000 | 0x0400_0000)
    }
}
/// CPU complex request origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// Physical CPU identifier.
    Core(u8),
    /// Accelerator coherency port.
    Acp,
    /// Clean line eviction.
    CleanEviction,
    /// Cache line writeback.
    DirtyWriteback,
}

/// CPU transaction type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Instruction fetch.
    Instruction,
    /// Data access.
    Data,
    /// Page table walk.
    Walk,
    /// Unassigned source encoding.
    Reserved,
}

/// CPU-specific sideband metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cpu {
    /// Configuration access by this CPU.
    Config(u8),
    /// Coherent data path.
    Data(Coherent),
}

/// Coherent request attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Coherent {
    /// Source.
    pub origin: Origin,
    /// Access class.
    pub access: Access,
    /// Prefetch instead of demand fetch.
    pub prefetch: bool,
    /// Write eviction.
    pub eviction: bool,
}

impl Cpu {
    /// Decode USER for an initiator in the CPU complex.
    #[must_use]
    pub const fn parse(path: Path, user: u32) -> Option<Self> {
        if matches!(path, Path::Config) {
            return Some(Self::Config(((user >> 3) & 15) as u8));
        }
        if user & (1 << 25) == 0 {
            return None;
        }
        let eviction = user & (1 << 26) != 0;
        let origin = match (user >> 20) as u8 & 15 {
            14 => Origin::Acp,
            15 if eviction => Origin::CleanEviction,
            15 => Origin::DirtyWriteback,
            n => Origin::Core(n),
        };
        let access = match (user >> 27) & 3 {
            0 => Access::Instruction,
            1 => Access::Data,
            2 => Access::Walk,
            _ => Access::Reserved,
        };
        Some(Self::Data(Coherent {
            origin,
            access,
            prefetch: user & (1 << 29) != 0,
            eviction,
        }))
    }
}
fn cpu_port(name: &str) -> bool {
    matches!(name, "BOOKER" | "CPU0" | "CPU1" | "CPU2" | "CPU3")
}
const fn address(lo: u32, hi: u32) -> u64 {
    (lo as u64) | (((hi & 0xffff) as u64) << 32)
}
const fn pair(lo: u32, hi: u32) -> u64 {
    (lo as u64) | ((hi as u64) << 32)
}
/// One unmodified FIFO record, including reserved bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// Reporting network.
    pub group: Group,
    /// Error log words in register order.
    pub raw: [u32; 7],
    /// Enabled nodes at the time of capture.
    pub enabled: u32,
}

impl Record {
    /// Initiator error ID.
    #[inline]
    #[must_use]
    pub const fn source_id(&self) -> u8 {
        (self.raw[0] >> 24) as u8
    }
    /// Detector error ID.
    #[inline]
    #[must_use]
    pub const fn detector_id(&self) -> u8 {
        (self.raw[0] >> 16) as u8
    }
    /// Source of the transaction on this path.
    #[inline]
    pub fn source(&self) -> Option<&'static Node> {
        self.group.path().lookup(self.source_id())
    }
    /// Node reporting this error. May be another initiator.
    #[inline]
    pub fn detector(&self) -> Option<&'static Node> {
        self.group.path().lookup(self.detector_id())
    }
    /// Functional client encoded in the USER field.
    #[inline]
    pub fn client(&self) -> Option<&'static str> {
        zuma::client(self.source()?.name, (self.raw[5] >> 19) & 63)
    }
    /// CPU attributes where available.
    pub fn cpu(&self) -> Option<Cpu> {
        if !cpu_port(self.source()?.name) {
            return None;
        }
        Cpu::parse(self.group.path(), self.raw[5])
    }
    /// Fault classification.
    #[inline]
    #[must_use]
    pub const fn cause(&self) -> Cause {
        Cause::parse(self.raw[0])
    }
    /// Read or write direction.
    #[inline]
    #[must_use]
    pub const fn direction(&self) -> Direction {
        if self.raw[0] & (1 << 12) == 0 {
            Direction::Read
        } else {
            Direction::Write
        }
    }
    /// AXI transaction attributes.
    #[inline]
    #[must_use]
    pub const fn transfer(&self) -> Transfer {
        let [_, id, lo, hi, attrs, user, upper] = self.raw;
        Transfer {
            address: address(lo, hi),
            id,
            user: pair(user, upper),
            beats: 1 + ((hi >> 16) & 15) as u8,
            beat_bytes: 1 << ((hi >> 28) & 7),
            burst: ((attrs >> 2) & 3) as u8,
            protection: (attrs & 3) as u8,
            shareable: hi >> 31 != 0,
        }
    }
    /// AXI cache bits.
    #[must_use]
    pub const fn cache(&self) -> u8 {
        (self.raw[3] >> 24) as u8 & 15
    }
    /// Quality-of-service field.
    #[must_use]
    pub const fn qos(&self) -> u8 {
        (self.raw[3] >> 20) as u8 & 15
    }
}
/// Valid transaction from optional hardware timeout capture RAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frozen {
    /// Register group.
    pub group: Group,
    /// Freeze status bit.
    pub bank: u8,
    /// Read or write section.
    pub direction: Direction,
    /// Entry within the section.
    pub index: u8,
    /// ID followed by six payload words.
    pub raw: [u32; 7],
}

impl Frozen {
    /// Linux freeze status bit to target timeout control offset.
    pub fn target(&self) -> Option<&'static Node> {
        let offset = 1u32.checked_shl(self.bank.into())? >> 1;
        self.group.timer(u8::try_from(offset).ok()?)
    }
    /// Initiator port from return path ID.
    pub fn port(&self) -> Option<&'static str> {
        self.group
            .path()
            .port(self.raw[0] & 63, self.target()?.name)
    }
    /// Functional client of a frozen non-CPU request.
    pub fn client(&self) -> Option<&'static str> {
        zuma::client(self.port()?, self.raw[6])
    }
    /// Decode the configuration-side core number and privilege
    /// attributes. Use the total number of possible CPUs.
    pub fn cpu(&self, cpus: u8) -> Option<FrozenCpu> {
        if self.group.path() != Path::Config || !cpu_port(self.port()?) {
            return None;
        }
        let user = self.raw[6] as u8;
        let core = if cpus > 8 {
            (user >> 2) & 15
        } else {
            (user >> 1) & 7
        };
        (core < cpus).then_some(FrozenCpu {
            core,
            el2: user & 1 != 0,
            strong: cpus > 8 && user & 2 == 0,
        })
    }
    /// Timeout progress nibble.
    #[must_use]
    pub const fn progress(&self) -> u8 {
        (self.raw[1] >> 4) as u8 & 15
    }
    /// Capture RAM uses a different field order from the error FIFO.
    #[inline]
    #[must_use]
    pub const fn transfer(&self) -> Transfer {
        let [id, _, hi, lo, attrs, upper, user] = self.raw;
        Transfer {
            address: address(lo, hi),
            id,
            user: pair(user, upper),
            beats: 1 + ((attrs >> 4) & 15) as u8,
            beat_bytes: 1 << ((attrs >> 16) & 7),
            burst: (attrs & 3) as u8,
            protection: ((attrs >> 2) & 3) as u8,
            shareable: attrs & (1 << 19) != 0,
        }
    }
}
/// CPU metadata in configuration timeout entries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrozenCpu {
    /// Physical core.
    pub core: u8,
    /// Hypervisor attribution.
    pub el2: bool,
    /// Strongly ordered request.
    pub strong: bool,
}
