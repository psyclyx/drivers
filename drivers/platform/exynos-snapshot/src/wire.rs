//! Little-endian GS firmware interface. Linux debug-snapshot-def.h,
//! debug-snapshot-local.h and debug-snapshot.c.
use crate::{Invalid, Result};
use hw::{BusAddr, DmaBuffer};
/// Reserved memory granule.
pub const PAGE: usize = 4096;
/// DSS_HEADER_SIZE.
pub const HEADER: usize = 0x1_0000;
/// DSS_HDR_SJTAG_EXCHG_BUFF_OFFS, immediately after the 8 KiB DPM area.
pub const SJTAG_EXCHANGE: usize = 0x6f00;
/// SMC_CMD_GET_SJTAG_STATUS.
pub const SJTAG_STATUS: smccc::Function = smccc::Function::parse(0x8200_012e).unwrap();
/// Bytes retained during dbg_snapshot_fixmap.
pub const KEEP: usize = 0x300;
/// DSS_CORE_NUM, including the spare slot on eight-core variants.
pub const CPUS: usize = 9;
/// Per-CPU system and core register image size.
pub const BLOCK: usize = 512;
/// Combined length of enabled snapshot regions.
pub const SIZE: usize = 0;
/// Header virtual address.
pub const VADDR: usize = 0x08;
/// Header physical address.
pub const PADDR: usize = 0x10;
/// Publication flag.
pub const ENABLED: usize = 0x18;
/// ABI revision.
pub const VERSION: usize = 0x1c;
/// Optional kernel-private interface.
pub const PARAM: usize = 0x20;
/// Scratch latch.
pub const SCRATCH: usize = 0x100;
/// Firmware policy marker.
pub const DPM_NONE: usize = 0x108;
/// SLC region validity marker.
pub const SLC_MAGIC: usize = 0x270;
/// Firmware SLC status.
pub const SLC_STATUS: usize = 0x274;
/// SLC physical address.
pub const SLC_BASE: usize = 0x278;
/// Pre-SLC physical address.
pub const PRE_SLC_BASE: usize = 0x27c;
/// PMIC reset reason.
pub const PMIC: usize = 0x290;
/// Secondary PMIC reason.
pub const SUB_PMIC: usize = 0x2a0;
/// Bootloader status.
pub const ABL_STATUS: usize = 0x2c8;
/// Emergency reason.
pub const REASON: usize = 0x300;
/// Watchdog caller tag.
pub const WDT_CALLER: usize = 0x310;
/// Core power state array.
pub const POWER: usize = 0x400;
/// Per-core DBGC progress words.
pub const PMU: usize = 0x440;
/// Per-core DBGC status.
pub const EHLD: usize = 0x480;
/// Saved context indicators.
pub const PANIC: usize = 0x500;
/// Cache-flush status.
pub const FLUSH: usize = 0x524;
/// Firmware last-PC array.
pub const LAST_PC: usize = 0x600;
/// Quick-dump table physical address.
pub const QD_ENTRY: usize = 0x660;
/// Panic message.
pub const STRING: usize = 0xc00;
/// Message capacity including NUL.
pub const MESSAGE: usize = 1024;
/// System register images.
pub const SYSTEM: usize = 0x1000;
/// Core register images.
pub const CORE: usize = 0x2200;
/// DSS_LOG_ITMON_SIZE.
pub const ITMON_SIZE: usize = 0x1_0000;
/// DSS_VERSION.
pub const REVISION: u32 = 0x8000_0000;
/// DSS_SIGN_SCRATCH.
pub const SCRATCH_SIGN: u32 = 0xd;
/// DSS_SIGN_MAGIC.
pub const MAGIC: u32 = 0x0db9_0000;
/// DSS_SLCDUMP_MAGIC.
pub const SLC_SIGN: u32 = 0x1337_cace;
/// Powered core.
pub const ALIVE: u32 = 0xface;
/// Offline core.
pub const DEAD: u32 = 0xdead;
/// Panic or context saved.
pub const SAVED: u32 = 0xbaba;
/// Unexpected reset.
pub const UNKNOWN: u32 = 0xcaca;
/// Emergency restart.
pub const EMERGENCY: u32 = 0xcacb;
/// Warm restart.
pub const WARM: u32 = 0xcacc;
/// Orderly restart or power off.
pub const NORMAL: u32 = 0xcafe;
/// Interconnect buffer initialized.
pub const ITMON_READY: u32 = 0x494d_4d49;
/// Interconnect error received.
pub const ITMON_IRQ: u32 = 0x494d_4952;
/// Reservation role in DSS item order followed by auxiliary storage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Item {
    /// Main header.
    Header,
    /// Kernel events.
    Events,
    /// Bus monitor.
    Bcm,
    /// Scan-to-DRAM.
    S2d,
    /// Reset time array dump.
    ArrayReset,
    /// Panic time array dump.
    ArrayPanic,
    /// System level cache.
    Slc,
    /// Previous system level cache.
    PreSlc,
    /// Interconnect monitor.
    Itmon,
    /// Optional quick-dump region list.
    Quick,
    /// Dedicated kernel-prepared lockup parameter page.
    Lockup,
}

/// Order required for the quick-dump directory.
pub const ITEMS: [Item; 9] = [
    Item::Header,
    Item::Events,
    Item::Bcm,
    Item::S2d,
    Item::ArrayReset,
    Item::ArrayPanic,
    Item::Slc,
    Item::PreSlc,
    Item::Itmon,
];
impl Item {
    /// Stable names from debug-snapshot-def.h. Auxiliary storage is outside the directory.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Header => "header",
            Self::Events => "log_kevents",
            Self::Bcm => "log_bcm",
            Self::S2d => "log_s2d",
            Self::ArrayReset => "log_array_reset",
            Self::ArrayPanic => "log_array_panic",
            Self::Slc => "log_slcdump",
            Self::PreSlc => "log_preslcdump",
            Self::Itmon => "log_itmon",
            Self::Quick | Self::Lockup => "",
        }
    }
    /// Regions whose payloads survive the fixmap step.
    pub const fn persistent(self) -> bool {
        matches!(
            self,
            Self::Header | Self::Bcm | Self::S2d | Self::Itmon | Self::Lockup
        )
    }
}

/// One complete, uncached physical allocation. The virtual address is a
/// firmware tag for this allocation, never dereferenced.
pub struct Region<D> {
    /// Role of this allocation.
    pub item: Item,
    /// Stable virtual address exported to firmware.
    pub virt: u64,
    /// Entire reservation.
    pub memory: D,
}
impl<D> Region<D> {
    /// Reclaim after the firmware has released all reservations.
    pub fn into_buffer(self) -> D {
        self.memory
    }
}

/// A validated region in both address spaces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    /// Physical address.
    pub phys: BusAddr,
    /// Virtual tag.
    pub virt: u64,
    /// Byte count.
    pub bytes: usize,
}

impl Span {
    /// Check page alignment and both inclusive ends before any access.
    pub fn new(phys: BusAddr, virt: u64, bytes: usize) -> Result<Self> {
        if bytes == 0 || !bytes.is_multiple_of(PAGE) {
            return Err(Invalid::Size.into());
        }
        for addr in [phys.0, virt] {
            if addr == 0
                || !addr.is_multiple_of(PAGE as u64)
                || addr.checked_add(bytes as u64 - 1).is_none()
            {
                return Err(Invalid::Address.into());
            }
        }
        Ok(Self { phys, virt, bytes })
    }
    pub(crate) fn overlaps(self, other: Self) -> bool {
        let intersects = |a: u64, b: u64| {
            if a <= b {
                b - a < self.bytes as u64
            } else {
                a - b < other.bytes as u64
            }
        };
        intersects(self.phys.0, other.phys.0) || intersects(self.virt, other.virt)
    }
}
/// Retained handoff fields read before starting a new snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Previous {
    /// Prior emergency reason.
    pub reason: u32,
    /// Whether the scratch latch was set.
    pub scratch: bool,
    /// Policy value with valid DSS magic.
    pub no_dump: Option<u16>,
    /// Main PMIC reason.
    pub pmic: u32,
    /// Secondary PMIC reason.
    pub sub_pmic: u32,
    /// ABL dump status.
    pub bootloader: u32,
    /// SLC status.
    pub slc: u32,
    /// Bit per CPU with a recorded context.
    pub saved: u16,
}

/// Get the low half of a well-formed policy request.
#[inline]
pub const fn policy(word: u32) -> Option<u16> {
    if word & 0xffff_0000 == MAGIC {
        Some(word as u16)
    } else {
        None
    }
}
pub(crate) fn previous(d: &impl DmaBuffer) -> Previous {
    let mut saved = 0;
    for i in 0..CPUS {
        if d.read_u32_le(PANIC + i * 4) == SAVED {
            saved |= 1 << i;
        }
    }
    Previous {
        reason: d.read_u32_le(REASON),
        scratch: d.read_u32_le(SCRATCH) == SCRATCH_SIGN,
        no_dump: policy(d.read_u32_le(DPM_NONE)),
        pmic: d.read_u32_le(PMIC),
        sub_pmic: d.read_u32_le(SUB_PMIC),
        bootloader: d.read_u32_le(ABL_STATUS),
        slc: d.read_u32_le(SLC_STATUS),
        saved,
    }
}
