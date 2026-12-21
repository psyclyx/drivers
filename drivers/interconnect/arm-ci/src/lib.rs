//! Common Arm coherent interconnect node fields.
//!
//! ## Layers
//!
//! [NodeInfo] decodes node identity. [address] checks component offsets.
//!
//! ## Who owns what
//!
//! The fabric driver owns the mapping and supplies each register value.
//! NODE_INFO keeps the fabric routing ID and the per-class logical ID
//! separate. RAS summaries use the logical ID. PMU event filters can
//! instead select an endpoint by routing ID. See arm-cmn.c and bookerci.c.
//!
//! ## Concurrency contract
//!
//! The decoders are pure. The fabric owner serializes hardware access.
//!
//! ## Lifecycle
//!
//! Discover and decode nodes after the fabric is powered. Discard the
//! cached identities if the topology changes.
//!
//! ## Wiring it into a kernel
//!
//! Read the node information word from the mapped component. Pass
//! the decoded IDs to the relevant fabric monitor and PMU owners.
//! Keep the powered mapping under their control.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(kani)]
mod proofs;

/// Diagnostic name.
pub const DEVICE: &str = "arm-ci";
/// Bytes per node in a CI-700 configuration aperture.
pub const SIZE: u32 = 0x4000;

/// Arm coherent mesh node class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Distributed virtual memory node.
    Dn,
    /// Configuration node.
    Config,
    /// Debug and trace.
    Trace,
    /// I/O home node.
    Hni,
    /// Fully coherent home node.
    Hnf,
    /// Crosspoint.
    Xp,
    /// Subordinate bridge.
    Sbsx,
    /// Secure partitioning node.
    MpamSecure,
    /// Non-secure partitioning node.
    MpamNonSecure,
    /// I/O requester.
    Rni,
    /// DVM-capable requester.
    Rnd,
    /// RN-F address map (RNSAM in arm-cmn, RNF in bookerci).
    Rnf,
    /// Memory tag extension.
    Mtsx,
    /// Home node with paired HN-I functionality.
    Hnp,
    /// CCIX request agent.
    Cxra,
    /// CCIX home agent.
    Cxha,
    /// CCIX link agent.
    Cxla,
    /// CML request agent.
    Ccra,
    /// CML home agent.
    Ccha,
    /// CML link agent.
    Ccla,
    /// CML link agent with paired RN-I functionality.
    CclaRni,
    /// Unrecognized hardware class.
    Other(u16),
}

impl Kind {
    /// Low halfword of NODE_INFO.
    pub const fn parse(value: u16) -> Self {
        match value {
            1 => Self::Dn,
            2 => Self::Config,
            3 => Self::Trace,
            4 => Self::Hni,
            5 => Self::Hnf,
            6 => Self::Xp,
            7 => Self::Sbsx,
            8 => Self::MpamSecure,
            9 => Self::MpamNonSecure,
            10 => Self::Rni,
            13 => Self::Rnd,
            15 => Self::Rnf,
            16 => Self::Mtsx,
            17 => Self::Hnp,
            0x100 => Self::Cxra,
            0x101 => Self::Cxha,
            0x102 => Self::Cxla,
            0x103 => Self::Ccra,
            0x104 => Self::Ccha,
            0x105 => Self::Ccla,
            0x106 => Self::CclaRni,
            id => Self::Other(id),
        }
    }
    /// Numeric hardware class, including any unknown values.
    #[must_use]
    pub const fn code(self) -> u16 {
        match self {
            Self::Dn => 1,
            Self::Config => 2,
            Self::Trace => 3,
            Self::Hni => 4,
            Self::Hnf => 5,
            Self::Xp => 6,
            Self::Sbsx => 7,
            Self::MpamSecure => 8,
            Self::MpamNonSecure => 9,
            Self::Rni => 10,
            Self::Rnd => 13,
            Self::Rnf => 15,
            Self::Mtsx => 16,
            Self::Hnp => 17,
            Self::Cxra => 0x100,
            Self::Cxha => 0x101,
            Self::Cxla => 0x102,
            Self::Ccra => 0x103,
            Self::Ccha => 0x104,
            Self::Ccla => 0x105,
            Self::CclaRni => 0x106,
            Self::Other(id) => id,
        }
    }
    /// Global summary index. Index four is reserved.
    pub const fn bank(self) -> Option<u8> {
        match self {
            Self::Xp => Some(0),
            Self::Hni => Some(1),
            Self::Hnf => Some(2),
            Self::Sbsx => Some(3),
            Self::Mtsx => Some(5),
            _ => None,
        }
    }
    /// Nodes on which the host programs ERRCTRL.
    #[must_use]
    pub const fn managed(self) -> bool {
        matches!(self, Self::Hni | Self::Hnf | Self::Mtsx)
    }
}

/// Node identity. No host-side address or topology is implied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NodeInfo {
    /// Hardware type before resolving combined node functions.
    pub kind: Kind,
    /// Fabric routing ID.
    pub id: u16,
    /// Per-class logical number.
    pub logical: u16,
}

impl NodeInfo {
    /// linux: arm_cmn_init_node_info()
    #[must_use]
    pub const fn parse(info: u64) -> Self {
        Self {
            kind: Kind::parse(info as u16),
            id: (info >> 16) as u16,
            logical: (info >> 32) as u16,
        }
    }
    /// NODE_INFO identity fields without implementation-defined bits.
    #[must_use]
    pub const fn bits(self) -> u64 {
        self.kind.code() as u64 | ((self.id as u64) << 16) | ((self.logical as u64) << 32)
    }
}
/// Validate a node frame in a caller-supplied physical address space.
/// Reject truncation even when the first register would still fit.
#[must_use]
pub const fn address(base: u64, offset: u32) -> Option<u32> {
    let last = u32::MAX - SIZE + 1;
    if base <= last as u64
        && base.is_multiple_of(SIZE as u64)
        && offset.is_multiple_of(SIZE)
        && offset as u64 <= last as u64 - base
    {
        Some(base as u32 + offset)
    } else {
        None
    }
}
