//! Page faults: what the SMMU recorded, joined with which unit of the GPU
//! asked (`gen8_iommu_fault_block()`, `gen8_fault_block_uche()`).
use gpu::{Access, Cause, Fault, Scope};

/// The context bank's fault registers, copied by whoever owns the SMMU.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SmmuFault {
    /// `FSR`.
    pub fsr: u32,
    /// `FAR`: the address.
    pub far: u64,
    /// `FSYNR0`.
    pub fsynr0: u32,
    /// `FSYNR1`: who asked.
    pub fsynr1: u32,
    /// The table in use *when this was read*. After a fault that stalled it
    /// is the one the fault happened under. After any other it is a hint and
    /// no more: the GPU runs on, and may have changed to another space.
    pub ttbr0: u64,
    /// The [tag](crate::Table::tag) that goes with it. The same applies.
    pub contextidr: u32,
}

impl SmmuFault {
    /// `ARM_SMMU_FSR_SS`: the transaction waits for the SMMU's owner.
    #[must_use]
    pub const fn is_stalled(&self) -> bool {
        self.fsr & 1 << 30 != 0
    }

    /// How the address was used. `FSYNR0`: bit 4 is write, bit 6 an
    /// instruction fetch.
    #[must_use]
    pub const fn access(&self) -> Access {
        if self.fsynr0 & 1 << 6 != 0 {
            Access::Execute
        } else if self.fsynr0 & 1 << 4 != 0 {
            Access::Write
        } else {
            Access::Read
        }
    }

    /// Does the decode need `UCHE_CLIENT_PF`?
    #[must_use]
    pub const fn is_cache(&self) -> bool {
        matches!(self.fsynr1 & 0xff, 3 | 8)
    }

    /// The fault in the family's words. After one that did not stall the GPU
    /// has read zeros or dropped a write and gone on, and the submission ends
    /// as done.
    #[must_use]
    pub const fn fault(&self) -> Fault {
        Fault {
            cause: Cause::Translation {
                va: self.far,
                access: self.access(),
            },
            scope: if self.is_stalled() {
                Scope::Device
            } else {
                Scope::Work
            },
            code: (self.fsynr1 as u64) << 32 | self.fsr as u64,
        }
    }

    /// The unit that asked. `client` is `UCHE_CLIENT_PF`.
    #[must_use]
    pub const fn block(&self, client: u32) -> Block {
        match self.fsynr1 & 0xff {
            0 => Block::CommandProcessor,
            1 | 2 | 9 => Block::Cache,
            3 | 8 => Block::client(client & 0x7f),
            4 => Block::Ccu,
            5 => Block::FlagCache,
            6 => Block::Prefetch,
            7 => Block::Gmu,
            _ => Block::Unknown,
        }
    }
}

/// A block behind the shared cache.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Client {
    /// Vertex fetch.
    Vfd,
    /// Shader core.
    Sp,
    /// Visibility streams.
    Vsc,
    /// Varyings.
    Vpc,
    /// Shader dispatch.
    Hlsq,
    /// Primitive control.
    Pc,
    /// Low-resolution depth.
    Lrz,
    /// Texture unit.
    Tp,
}

/// Units that load and store, as finely as the hardware tells them apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Block {
    /// Ring, streams and packet writes.
    CommandProcessor,
    /// Stream prefetch.
    Prefetch,
    /// Colour and depth cache.
    Ccu,
    /// Compression flags.
    FlagCache,
    /// The GMU.
    Gmu,
    /// The shared cache, for nobody in particular.
    Cache,
    /// The shared cache, for a block of the rendering pipe.
    Render(Client),
    /// The same for the visibility pipe.
    Binning(Client),
    /// The cache of the stage tables.
    StageCache,
    /// An id Linux does not list for this chip.
    Unknown,
}

impl Block {
    /// `gen8_fault_block_uche()`.
    const fn client(id: u32) -> Self {
        let client = match id & 7 {
            0 => Client::Vfd,
            1 => Client::Sp,
            2 => Client::Vsc,
            3 => Client::Vpc,
            4 => Client::Hlsq,
            5 => Client::Pc,
            6 => Client::Lrz,
            _ => Client::Tp,
        };
        match id {
            0..=7 => Self::Render(client),
            8..=15 => Self::Binning(client),
            16 => Self::StageCache,
            _ => Self::Unknown,
        }
    }
}

/// What the registers said when the GPU was stopped
/// ([`Controller::abort`](crate::Controller::abort)).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capture {
    /// `RBBM_STATUS`.
    pub status: u32,
    /// `CP_RB_RPTR_BR`, `CP_RB_RPTR_BV` and `CP_RB_WPTR`.
    pub ring: (u32, u32, u32),
    /// `CP_RB_BASE`: which ring, for [`Rings::settle`](crate::Rings::settle).
    pub base: u64,
    /// Where the streams were.
    pub progress: Progress,
}

/// Where the two threads are in their streams. Two equal values some time
/// apart mean the GPU is stuck.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Progress {
    /// The rendering thread.
    pub br: Position,
    /// The visibility thread.
    pub bv: Position,
}

/// Where one thread is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Position {
    /// Address of the first-level stream.
    pub ib1: u64,
    /// Words of it still to fetch.
    pub ib1_left: u32,
    /// Address of the second-level stream.
    pub ib2: u64,
    /// Words of it still to fetch.
    pub ib2_left: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn units() {
        let f = |mid: u32| SmmuFault {
            fsynr1: 0xabcd_ef00 | mid,
            ..SmmuFault::default()
        };
        for (mid, client, want) in [
            (0, 5, Block::CommandProcessor),
            (1, 0, Block::Cache),
            (3, 0x80, Block::Render(Client::Vfd)),
            (3, 7, Block::Render(Client::Tp)),
            (8, 9, Block::Binning(Client::Sp)),
            (3, 16, Block::StageCache),
            (3, 17, Block::Unknown),
            (4, 0, Block::Ccu),
            (5, 0, Block::FlagCache),
            (6, 0, Block::Prefetch),
            (7, 0, Block::Gmu),
            (10, 0, Block::Unknown),
        ] {
            assert_eq!(f(mid).block(client), want, "mid {mid} client {client}");
            assert_eq!(f(mid).is_cache(), mid == 3 || mid == 8);
        }
    }

    #[test]
    fn a_stalled_write() {
        let f = SmmuFault {
            fsr: 1 << 30 | 2,
            far: 0x1234_5000,
            fsynr0: 1 << 4,
            ..SmmuFault::default()
        }
        .fault();
        assert_eq!(f.scope, Scope::Device);
        let write = Access::Write;
        assert_eq!(
            f.cause,
            Cause::Translation {
                va: 0x1234_5000,
                access: write
            }
        );
    }
}
