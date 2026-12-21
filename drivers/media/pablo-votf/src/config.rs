//! Module-specific service maps. These follow the individual SFR
//! tables in `pablo-votf-reg.h` and Linux `get_offset`.
use crate::{
    Invalid, Result, Unsupported,
    regs::{FIRST_READER, Port, READ_STRIDE},
};
use hw::{
    Bound, Reg,
    time::{ms, us},
};

/// Hardware port arrangement. Counts refer to write services first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Module {
    /// C2SERV with four readers.
    Server0x4,
    /// C2SERV with two writers and two readers.
    Server2x2,
    /// C2SERV with three writers and one reader.
    Server3x1,
    /// C2SERV with sixteen writers and sixteen readers.
    Server16x16,
    /// C2AGENT with six writers and four readers.
    Agent6x4,
}
impl Module {
    /// Byte-counted transfer variant.
    #[must_use]
    pub const fn agent(self) -> bool {
        matches!(self, Self::Agent6x4)
    }
    /// Number of available transmit services.
    #[must_use]
    pub const fn writers(self) -> u8 {
        match self {
            Self::Server0x4 => 0,
            Self::Server2x2 => 2,
            Self::Server3x1 => 3,
            Self::Server16x16 => 16,
            Self::Agent6x4 => 6,
        }
    }
    /// Number of available receive services.
    #[must_use]
    pub const fn readers(self) -> u8 {
        match self {
            Self::Server0x4 | Self::Agent6x4 => 4,
            Self::Server2x2 => 2,
            Self::Server3x1 => 1,
            Self::Server16x16 => 16,
        }
    }
    /// Transmit-service base. The ninth large-server writer ends on
    /// a partial page. Agent writer five begins on a fresh page.
    #[must_use]
    pub const fn writer(self, id: u8) -> Option<Port> {
        if id >= self.writers() {
            return None;
        }
        let i = id as usize;
        let offset = if self.agent() {
            if i == 5 { 0x300 } else { 0x200 + i * 0x30 }
        } else {
            0x100 + i * 0x1c + if i >= 9 { 4 } else { 0 }
        };
        Some(Port(Reg::new(offset)))
    }
    /// Receive-service base. Large-server readers are grouped five per page.
    #[must_use]
    pub const fn reader(self, id: u8) -> Option<Port> {
        if id >= self.readers() {
            return None;
        }
        let i = id as usize;
        let base = match self {
            Self::Server0x4 | Self::Agent6x4 => 0x100,
            Self::Server2x2 | Self::Server3x1 => 0x200,
            Self::Server16x16 => FIRST_READER.0.offset + (i / 5) * 0x24,
        };
        let pitch = if self.agent() { 0x38 } else { READ_STRIDE };
        Some(Port(Reg::new(base + i * pitch)))
    }
}
/// Legacy field descriptions use four-bit IP addresses. Newer Linux
/// users program the complete upper half of the interconnect address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Addressing {
    /// Four-bit IP.
    Short,
    /// Sixteen-bit IP.
    Extended,
}
impl Addressing {
    pub(crate) const fn check(self, ip: u16) -> Result<()> {
        if matches!(self, Self::Short) && ip > 15 {
            return Err(crate::Error::Invalid(Invalid::Address(ip)));
        }
        Ok(())
    }
}
/// One independently mapped IP. Address and wrapper presence are
/// supplied by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Node {
    /// Ring address, independent of the MMIO window.
    pub ip: u16,
    /// Register layout and service counts.
    pub module: Module,
    /// Hardware IP field width.
    pub addressing: Addressing,
    /// Reset the optional wrapper before creating the ring.
    pub wrapper: bool,
}
impl Node {
    /// Addressable server or agent using the extended IP convention.
    #[must_use]
    pub const fn new(ip: u16, module: Module) -> Self {
        Self {
            ip,
            module,
            addressing: Addressing::Extended,
            wrapper: false,
        }
    }
}
/// Bounds for wrapper reset, module reset and service flush.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Wrapper and module reset completion.
    pub reset: Bound,
    /// Maximum busy interval after a flush.
    pub flush: Bound,
}
impl Timeouts {
    /// Linux `votfitf_set_flush` waits up to 10000 × 10 µs.
    /// Wrapper reset uses a paced 10000-poll budget.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(10), us(1)),
        flush: Bound::new(ms(100), us(10)),
    };
}
/// Immutable mapping order and timing policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<const N: usize> {
    /// One entry per MMIO mapping. A ring holds up to 16 local IPs.
    pub nodes: [Node; N],
    /// Bounded reset and service waits.
    pub timeouts: Timeouts,
}
impl<const N: usize> Config<N> {
    /// Linux timing defaults.
    #[must_use]
    pub const fn new(nodes: [Node; N]) -> Self {
        Self {
            nodes,
            timeouts: Timeouts::LINUX,
        }
    }
    pub(crate) fn validate(&self) -> Result<()> {
        if N == 0 || N > 16 {
            return Err(Invalid::Topology.into());
        }
        if self.timeouts.reset.poll.is_zero() || self.timeouts.flush.poll.is_zero() {
            return Err(Invalid::Bound.into());
        }
        for (i, &node) in self.nodes.iter().enumerate() {
            node.addressing.check(node.ip)?;
            if node.wrapper && node.module.agent() {
                return Err(Unsupported::Module.into());
            }
            if self.nodes[..i].iter().any(|n| n.ip == node.ip) {
                return Err(Invalid::Topology.into());
            }
        }
        Ok(())
    }
    pub(crate) fn locate(&self, ip: u16) -> Option<usize> {
        self.nodes.iter().position(|n| n.ip == ip)
    }
}
