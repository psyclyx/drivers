//! The chip, board and firmware a model stands for.

use crate::image;
use core::time::Duration;
use hw::time::{ms, us};
use mali_csf::regs::{GpuId, L2Features, MemFeatures, MmuFeatures};

/// How long the chip takes.
#[derive(Clone, Copy, Debug)]
pub struct Latency {
    /// Soft or hard reset.
    pub reset: Duration,
    /// L2, shader core or tiler power transition.
    pub power: Duration,
    /// Cache flush.
    pub flush: Duration,
    /// Address space command.
    pub mmu: Duration,
    /// From `MCU_CONTROL` to the boot interrupt.
    pub boot: Duration,
    /// From a doorbell to the firmware's answer.
    pub firmware: Duration,
    /// Saving a group.
    pub suspend: Duration,
    /// From a queue's user doorbell to an up-to-date `EXTRACT`. It is written
    /// at no other time then, except when the group leaves its slot. `None`:
    /// it always is up to date.
    ///
    /// linux: kbase `kbase_csf_csg_update_status()` rings "for FW to update
    /// the Extract offset", and gives it 100 ms
    pub extract: Option<Duration>,
}

/// What to build.
#[derive(Clone, Debug)]
pub struct ModelConfig {
    /// `GPU_ID`.
    pub gpu_id: GpuId,
    /// `GPU_L2_FEATURES`. The line size must stay 64.
    pub l2_features: L2Features,
    /// `GPU_MEM_FEATURES`.
    pub mem_features: MemFeatures,
    /// `GPU_MMU_FEATURES`.
    pub mmu_features: MmuFeatures,
    /// `GPU_AS_PRESENT`.
    pub as_present: u32,
    /// `GPU_SHADER_PRESENT`.
    pub shader_present: u64,
    /// `GPU_TILER_PRESENT`.
    pub tiler_present: u64,
    /// `GPU_L2_PRESENT`.
    pub l2_present: u64,
    /// Other registers' reset values, by offset: configuration, features.
    pub reset_values: Vec<(usize, u32)>,
    /// Register bits this silicon lacks, by offset: they read as zero and
    /// writes to them are dropped.
    pub unimplemented: Vec<(usize, u32)>,
    /// The slice hash the board needs before every L2 power-on.
    pub l2_hash: Option<[u32; 3]>,
    /// The firmware image a loader is expected to load.
    pub firmware: Vec<u8>,
    /// `GROUP_SUSPEND_SIZE` after boot.
    pub suspend_size: u32,
    /// `GROUP_PROTM_SUSPEND_SIZE` after boot.
    pub protm_suspend_size: u32,
    /// Work registers per queue.
    pub work_registers: u8,
    /// Scoreboard entries per queue.
    pub scoreboards: u8,
    /// Bit per PBHA value that may appear in a leaf entry.
    pub pbha_allowed: u16,
    /// System timestamp frequency.
    pub timestamp_hz: u64,
    /// GPU clock.
    pub gpu_hz: u64,
    /// Durations.
    pub latency: Latency,
}

impl ModelConfig {
    /// Zuma Pro's tTUx, r1p3, with a synthetic firmware image.
    #[must_use]
    pub fn zuma_pro() -> Self {
        Self {
            gpu_id: GpuId(0)
                .with(GpuId::ARCH_MAJOR, 11)
                .with(GpuId::ARCH_MINOR, 8)
                .with(GpuId::PROD_MAJOR, 2)
                .with(GpuId::VER_MAJOR, 1)
                .with(GpuId::VER_MINOR, 3),
            l2_features: L2Features(0)
                .with(L2Features::LINE_SIZE, 6)
                .with(L2Features::CACHE_SIZE, 20),
            mem_features: MemFeatures(0)
                .with(MemFeatures::COHERENT_CORE_GROUP, 1)
                .with(MemFeatures::L2_SLICES, 3),
            mmu_features: MmuFeatures(0)
                .with(MmuFeatures::VA_BITS, 48)
                .with(MmuFeatures::PA_BITS, 40),
            as_present: 0xff,
            shader_present: 0x0111_1111,
            tiler_present: 1,
            l2_present: 1,
            reset_values: vec![
                (0xf00, 0x1000_0001),
                (0xf04, 0x0000_0200),
                (0xf08, 0x0000_0008),
                (0xf0c, 0x0f80_0000),
                (0x300, 1 << 31),
            ],
            unimplemented: Vec::new(),
            l2_hash: Some([0x36_db6d, 0x5b_6db6, 0]),
            firmware: image::Builder::default().build(),
            suspend_size: 0x3000,
            protm_suspend_size: 0x3000,
            work_registers: 96,
            scoreboards: 8,
            pbha_allowed: 1,
            timestamp_hz: 24_576_000,
            gpu_hz: 850_000_000,
            latency: Latency {
                reset: us(200),
                power: us(50),
                flush: us(30),
                mmu: us(5),
                boot: ms(2),
                firmware: us(10),
                suspend: us(200),
                extract: None,
            },
        }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::zuma_pro()
    }
}
