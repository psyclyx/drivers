//! Division of the inline engine's AES cores between the two directions.
//! linux: `ufs_qcom_config_shared_ice()` and `ufs-qcom.h`
//! `alg2_config[]`. The register block is lost on every host reset.

use super::{read, regs as r};
use crate::{Invalid, Result};
use hw::{Barrier, Fence, Mmio};

/// Minimum cores per direction while the queued tasks are in range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Floor {
    /// Cores reserved for transmission.
    pub tx_cores: u8,
    /// Cores reserved for reception.
    pub rx_cores: u8,
    /// Most and fewest write tasks (the enable bit takes the top bit of
    /// the core word, not of this one).
    pub writes: (u8, u8),
    /// Most and fewest read tasks.
    pub reads: (u8, u8),
}

impl Floor {
    const fn new(tx_cores: u8, rx_cores: u8, writes: (u8, u8), reads: (u8, u8)) -> Self {
        Self {
            tx_cores,
            rx_cores,
            writes,
            reads,
        }
    }
    /// The core and task words (`__get_alg2_grp_params()`).
    #[must_use]
    pub const fn words(self) -> (u32, u32) {
        (
            (1 << 31) | ((self.tx_cores as u32) << 8) | self.rx_cores as u32,
            u32::from_be_bytes([self.writes.0, self.writes.1, self.reads.0, self.reads.1]),
        )
    }
}

/// How the cores are shared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SharedIce {
    /// Algorithm 1: a fixed percentage for reception.
    Static {
        /// `rx-alloc-percent`, at most 100.
        rx_percent: u8,
    },
    /// Algorithm 2: floors per load group.
    Floors([Floor; 10]),
    /// Algorithm 3: follow the instantaneous load (`num-core`).
    Instantaneous([u8; 4]),
}

impl SharedIce {
    /// `alg2_config[]`, which Linux uses when the device tree selects
    /// nothing.
    pub const LINUX: Self = Self::Floors([
        Floor::new(5, 12, (0, 0), (32, 0)),
        Floor::new(12, 5, (32, 0), (0, 0)),
        Floor::new(6, 11, (4, 1), (32, 1)),
        Floor::new(6, 11, (7, 1), (32, 1)),
        Floor::new(7, 10, (11, 1), (32, 1)),
        Floor::new(7, 10, (14, 1), (32, 1)),
        Floor::new(8, 9, (18, 1), (32, 1)),
        Floor::new(9, 8, (21, 1), (32, 1)),
        Floor::new(10, 7, (24, 1), (32, 1)),
        Floor::new(10, 7, (32, 1), (32, 1)),
    ]);
    /// `shared_ice/alg3` in the OnePlus 15 device tree.
    pub const SM8850: Self = Self::Instantaneous([0x1c, 0x1c, 0x0f, 0x0d]);

    pub(super) fn validate(&self) -> Result<()> {
        match self {
            Self::Static { rx_percent: 101.. } => Err(Invalid::SharedIce.into()),
            _ => Ok(()),
        }
    }

    pub(super) fn program<M: Mmio, B: Barrier + ?Sized>(&self, m: &M, b: &B) -> Result<()> {
        match *self {
            Self::Static { rx_percent } => {
                let total = read(m, r::REG_UFS_MEM_ICE_NUM_AES_CORES)?;
                m.write(r::REG_UFS_MEM_SHARED_ICE_CONFIG, 0);
                m.write(
                    r::REG_UFS_MEM_SHARED_ICE_ALG1_NUM_CORE,
                    split(total, rx_percent),
                );
            }
            Self::Floors(groups) => {
                m.write(r::REG_UFS_MEM_SHARED_ICE_CONFIG, 1);
                for (i, g) in groups.into_iter().enumerate() {
                    let (cores, tasks) = g.words();
                    m.write(r::REG_UFS_MEM_SHARED_ICE_ALG2_NUM_CORE_0.at(i, 8), cores);
                    m.write(r::REG_UFS_MEM_SHARED_ICE_ALG2_NUM_TASK_0.at(i, 8), tasks);
                }
            }
            Self::Instantaneous(cores) => {
                m.write(r::REG_UFS_MEM_SHARED_ICE_CONFIG, 2);
                m.write(
                    r::REG_UFS_MEM_SHARED_ICE_ALG3_NUM_CORE,
                    u32::from_le_bytes(cores),
                );
            }
        }
        b.fence(Fence::Full);
        Ok(())
    }
}

/// Reception cores in the low byte, the rest above, rounded to nearest.
/// `total` is an eight-bit count in the hardware.
#[must_use]
pub const fn split(total: u32, rx_percent: u8) -> u32 {
    let total = total & 0xff;
    let rx = (total * rx_percent as u32 + 50) / 100;
    rx | (total.saturating_sub(rx) << 8)
}
