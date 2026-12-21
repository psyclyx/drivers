//! TMC identity, capture geometry and hardware encodings.
use crate::{
    Fault, Invalid, Result, Unsupported,
    regs::{ARCACHE, AXI_MASK, FULL, MEMERR, READY, SCT_GAT_MODE, TRIGGERED},
};
use hw::{AmbaId, Bound, time::us};

/// Memory integration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Embedded trace buffer.
    Etb,
    /// Embedded trace router with an AXI master.
    Etr,
    /// Embedded trace FIFO with a circular buffer mode.
    Etf,
}

/// Capabilities from the peripheral ID and DEVID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Caps {
    /// Memory integration.
    pub kind: Kind,
    /// Memory bus width in bytes.
    pub width: u8,
    /// ETR address size, or zero for on-chip memory.
    pub address_bits: u8,
    /// Hardware supports native scatter/gather tables.
    pub scatter: bool,
    /// Program both pointers and clear FULL before capture.
    pub restore: bool,
    /// Separate read cache field.
    pub arcache: bool,
}

impl Caps {
    /// linux: tmc_probe, tmc_get_memwidth and tmc_etr_setup_caps.
    pub fn decode(id: AmbaId, devid: u32) -> Result<Self> {
        let kind = match (devid >> 6) & 3 {
            0 => Kind::Etb,
            1 => Kind::Etr,
            2 => Kind::Etf,
            _ => return Err(Unsupported::Identity.into()),
        };
        let soc600 = id.matches(0x000b_b9e8, 0x000f_ffff);
        let family = id.matches(0x000b_b961, 0x000f_ffff);
        if !(family
            || soc600 && kind == Kind::Etr
            || id.matches(0x000b_b9e9, 0x000f_ffff) && kind == Kind::Etb
            || id.matches(0x000b_b9ea, 0x000f_ffff) && kind == Kind::Etf)
        {
            return Err(Unsupported::Identity.into());
        }
        let width = match (devid >> 8) & 7 {
            v @ 2..=5 => 1u8 << v,
            _ => return Err(Unsupported::Width.into()),
        };
        let aw = (devid >> 17) & 127;
        let address_bits = if kind != Kind::Etr {
            0
        } else if devid & (1 << 16) != 0 && matches!(aw, 32 | 40 | 44 | 48 | 52) {
            aw as u8
        } else {
            40
        };
        Ok(Self {
            kind,
            width,
            address_bits,
            scatter: kind == Kind::Etr && devid & (1 << 24) == 0,
            restore: soc600,
            arcache: soc600,
        })
    }
    /// A whole formatter frame or a complete memory beat on a larger bus.
    #[must_use]
    pub fn alignment(self) -> usize {
        usize::from(self.width.max(16))
    }
}
/// TMC operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Capture to SRAM or an ETR ring.
    Circular,
    /// Route ATB input to the ETF output.
    Fifo,
}

/// Formatter and memory attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    /// Standard CoreSight formatter, triggers and write-back AXI.
    Linux,
    /// Qualcomm trace sink, stop on an external formatter flush.
    Qdss,
    /// Exynos ETM formatter and AXI defaults for a flat ring or a FIFO.
    Zuma,
    /// Exynos bus debug unit with no formatter and a dedicated FIFO.
    Bdu,
}
impl Profile {
    pub(crate) const fn exynos(self) -> bool {
        matches!(self, Self::Zuma | Self::Bdu)
    }
}

/// Poll bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// TMC ready.
    pub ready: Bound,
    /// Manual flush.
    pub flush: Bound,
}

impl Timeouts {
    /// linux: coresight_timeout and TIMEOUT_US.
    pub const LINUX: Self = Self {
        ready: Bound::new(us(100), us(1)),
        flush: Bound::new(us(100), us(1)),
    };
}
/// Integration choices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Sink or hardware FIFO.
    pub mode: Mode,
    /// Formatter and AXI setup.
    pub profile: Profile,
    /// Words after trigger in circular mode.
    pub trigger_words: u32,
    /// Encoded maximum AXI write burst, beats minus one for the Linux profile.
    pub burst: u8,
    /// Optional firmware-supplied PrimeCell ID.
    pub identity: Option<AmbaId>,
    /// Polling limits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Standard kernel circular capture.
    pub const CIRCULAR: Self = Self {
        mode: Mode::Circular,
        profile: Profile::Linux,
        trigger_words: 0,
        burst: 15,
        identity: None,
        timeouts: Timeouts::LINUX,
    };
    /// Linux QDSS circular capture with stop on external flush.
    pub const QDSS: Self = Self {
        profile: Profile::Qdss,
        ..Self::CIRCULAR
    };
    /// Forward ETF input to another sink.
    pub const FIFO: Self = Self {
        mode: Mode::Fifo,
        ..Self::CIRCULAR
    };
    /// Exynos circular ETR capture. linux: exynos_etm_etr_enable.
    pub const ZUMA: Self = Self {
        profile: Profile::Zuma,
        trigger_words: 4,
        burst: 0,
        ..Self::CIRCULAR
    };
    /// Exynos ETF hardware link. linux: exynos_etm_etf_enable.
    pub const ZUMA_FIFO: Self = Self {
        profile: Profile::Zuma,
        burst: 0,
        ..Self::FIFO
    };
    /// Unformatted flat ETR for bus traces. linux: bdu_etr_enable.
    pub const BDU: Self = Self {
        profile: Profile::Bdu,
        trigger_words: 0,
        burst: 1,
        ..Self::CIRCULAR
    };
    /// Dedicated bus trace link. linux: bdu_etf_enable.
    pub const BDU_FIFO: Self = Self {
        mode: Mode::Fifo,
        ..Self::BDU
    };
    /// linux: __tmc_etb_enable_hw, __tmc_etf_enable_hw and exynos_etm_etf_enable.
    #[must_use]
    pub const fn formatter(self) -> u32 {
        match (self.mode, self.profile) {
            (Mode::Circular, Profile::Linux) => 0x133,
            (Mode::Circular, Profile::Qdss) => 0x1133,
            (Mode::Fifo, Profile::Linux | Profile::Qdss) => 3,
            (Mode::Circular, Profile::Zuma) => 0x2001,
            (Mode::Fifo, Profile::Zuma) | (_, Profile::Bdu) => 0,
        }
    }
    /// linux: __tmc_etr_enable_hw. Preserve reserved fields.
    pub fn axi(self, caps: Caps, current: u32, table: bool) -> Result<u32> {
        if self.burst > 15 {
            return Err(Invalid::Burst.into());
        }
        if table && (!caps.scatter || self.profile.exynos()) {
            return Err(Unsupported::Scatter.into());
        }
        let mut word = current & !AXI_MASK;
        if caps.arcache {
            word &= !ARCACHE;
        }
        if self.profile == Profile::Bdu {
            word |= 8 | (u32::from(self.burst) << 8);
        } else if self.profile != Profile::Zuma {
            word |= 0x3e | (u32::from(self.burst) << 8);
            if caps.arcache {
                word |= ARCACHE;
            }
            if table {
                word |= SCT_GAT_MODE;
            }
        }
        Ok(word)
    }
}

/// Live status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// TMC ready.
    pub ready: bool,
    /// Buffer has wrapped.
    pub full: bool,
    /// Trigger observed.
    pub triggered: bool,
    /// AXI error.
    pub memory_error: bool,
}

impl Status {
    /// Decode TMC_STS.
    #[must_use]
    pub const fn decode(word: u32) -> Self {
        Self {
            ready: word & READY != 0,
            full: word & FULL != 0,
            triggered: word & TRIGGERED != 0,
            memory_error: word & MEMERR != 0,
        }
    }
}
/// Frozen capture before consuming any words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capture {
    /// Total storage in bytes.
    pub capacity: usize,
    /// Exact ETR byte count, on-chip length is known at the RRD sentinel.
    pub bytes: Option<usize>,
    /// Wrapped data, insert a decoder discontinuity before the first frame.
    pub lost: bool,
    /// Trigger observed.
    pub triggered: bool,
}

/// Length of an ETR snapshot from offsets into a byte ring.
/// linux: tmc_etr_sync_flat_buf, tmc_etr_sync_sg_buf.
pub fn captured(capacity: usize, read: usize, write: usize, full: bool) -> Result<usize> {
    if read >= capacity || write >= capacity || ((read | write | capacity) & 3) != 0 {
        return Err(Fault::Pointer.into());
    }
    if full {
        Ok(capacity)
    } else if write >= read {
        Ok(write - read)
    } else {
        Ok((capacity - read) + write)
    }
}
/// 4 KiB TMC SG hardware granule, independent of CPU page size.
pub const PAGE: usize = 4096;
/// Number of bytes of physically contiguous table storage.
/// Each non-final table dedicates its last word to a link.
pub fn table_size(pages: usize) -> Result<usize> {
    if pages == 0 {
        return Err(Invalid::Size.into());
    }
    let tables = (pages - 1).div_ceil(PAGE / 4 - 1).max(1);
    tables.checked_mul(PAGE).ok_or_else(|| Invalid::Size.into())
}
/// TMC native scatter gather entry type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Entry {
    /// Final data page.
    Last = 1,
    /// Data page.
    Normal = 2,
    /// Link to next 4 KiB table.
    Link = 3,
}

/// linux: ETR_SG_ENTRY. The address field carries bits 39 through 12.
pub fn entry(addr: u64, kind: Entry) -> Result<u32> {
    if addr >= 1u64 << 40 || addr & 0xfff != 0 {
        return Err(Invalid::Address.into());
    }
    Ok(((addr >> 12) as u32) << 4 | kind as u32)
}
/// Linux uses four such words to mark a discontinuity at a wrapped ring.
pub const BARRIER: [u8; 16] = [
    0xff, 0xff, 0xff, 0x7f, 0xff, 0xff, 0xff, 0x7f, 0xff, 0xff, 0xff, 0x7f, 0xff, 0xff, 0xff, 0x7f,
];
