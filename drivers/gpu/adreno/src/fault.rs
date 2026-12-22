//! Page faults: what the SMMU recorded, joined with which unit of the GPU
//! asked (`a6xx_iommu_fault_block()`).
use crate::regs::RbbmStatus3;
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
    /// no more: the GPU runs on, and may have changed to another space, and
    /// back, before the handler got to look.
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
        matches!(self.fsynr1 & 0xff, 1..=3)
    }

    /// The fault in the family's words. After one that did not stall the GPU
    /// has read zeros or dropped a write and gone on, and the submission ends
    /// as done. That a fault happened is a fact worth reporting; whose it
    /// was is not known. Who wants to know, turns stalling on.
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
        match (self.fsynr1 & 0xff, client & 7) {
            (0, _) => Block::CommandProcessor,
            (1, 0) => Block::NotVfdOrTexture,
            (1, 1) => Block::NotShader,
            (1, 2..=6) => Block::NotGeometry,
            (2, 0) => Block::Texture,
            (2, 1..=6) => Block::TextureOrVfd,
            (3, 0) => Block::Vfd,
            (3, 1) => Block::Shader,
            (3, 2..=6) => Block::Geometry,
            (4, _) => Block::Ccu,
            (6, _) => Block::Prefetch,
            _ => Block::Unknown,
        }
    }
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
    /// Texture unit.
    Texture,
    /// Texture unit or vertex fetch.
    TextureOrVfd,
    /// Vertex fetch.
    Vfd,
    /// Shader core.
    Shader,
    /// VSC, VPC, HLSQ, PC or LRZ.
    Geometry,
    /// Through the shared cache, but not vertex fetch or texture.
    NotVfdOrTexture,
    /// Through the shared cache, but not the shader core.
    NotShader,
    /// Through the shared cache, but none of [`Geometry`](Self::Geometry).
    NotGeometry,
    /// An id Linux does not list for this chip.
    Unknown,
}

/// What the registers said when the ring was stopped
/// ([`Controller::abort`](crate::Controller::abort)).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capture {
    /// `RBBM_STATUS`.
    pub status: u32,
    /// `RBBM_STATUS3`.
    pub status3: RbbmStatus3,
    /// `CP_RB_RPTR` and `CP_RB_WPTR`.
    pub ring: (u32, u32),
    /// `CP_SCRATCH_REG(2)`: the last submission the ring announced. User
    /// streams can write it.
    pub announced: u32,
    /// Where the streams were.
    pub progress: Progress,
}

/// Where the command processor is in its streams. Two equal values some
/// time apart mean it is stuck.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Progress {
    /// Address of the first-level stream.
    pub ib1: u64,
    /// Words of it still to execute.
    pub ib1_left: u32,
    /// Address of the second-level stream.
    pub ib2: u64,
    /// Words of it still to fetch.
    pub ib2_left: u32,
}

/// Kernel log text for a unit is the embedder's; the decode is checked
/// against the vendor's tables.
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
            (1, 0, Block::NotVfdOrTexture),
            (2, 0, Block::Texture),
            (3, 0, Block::Vfd),
            (1, 1, Block::NotShader),
            (2, 1, Block::TextureOrVfd),
            (3, 0xff01, Block::Shader),
            (3, 6, Block::Geometry),
            (3, 7, Block::Unknown),
            (4, 0, Block::Ccu),
            (6, 0, Block::Prefetch),
            (7, 0, Block::Unknown),
        ] {
            assert_eq!(f(mid).block(client), want, "mid {mid} client {client}");
            assert_eq!(f(mid).is_cache(), (1..=3).contains(&mid));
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
        assert!(matches!(
            f.cause,
            Cause::Translation {
                va: 0x1234_5000,
                access: Access::Write
            }
        ));
    }
}
