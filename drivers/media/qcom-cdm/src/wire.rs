//! FIFO words, counts and static setup. Linux
//! `cam_hw_cdm_set_cdm_core_cfg`, `cam_hw_cdm_set_cdm_blfifo_cfg`,
//! `cam_hw_cdm_bl_write` and `cam_hw_cdm_bl_fifo_pending_bl_rb_in_fifo`.
use crate::{Invalid, Result};
use core::time::Duration;
use hw::{
    Bound,
    time::{ms, us},
};

/// Dispatcher context and FIFO number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Fifo {
    /// Context zero.
    F0,
    /// Context one.
    F1,
    /// Context two.
    F2,
    /// Context three.
    F3,
}
impl Fifo {
    /// In bank order.
    pub const ALL: [Self; 4] = [Self::F0, Self::F1, Self::F2, Self::F3];
    /// IRQ summary and active-context bit.
    #[must_use]
    pub const fn bit(self) -> u32 {
        1 << (self as u8)
    }
    /// Decode one of two packed pending counts.
    #[must_use]
    #[inline]
    pub const fn pending(self, word: u32) -> u16 {
        ((word >> ((self as u8 & 1) * 16)) & 0x1ff) as u16
    }
    /// Decode one FIFO's byte of the shared inline result.
    #[must_use]
    #[inline]
    pub const fn tag(self, data: u32) -> u8 {
        (data >> (self as u8 * 8)) as u8
    }
}
hw::flags! {
    /// Per-context IRQ status from cam_cdm.h.
    pub struct Status(u32) {
        /// Reset acknowledged.
        RESET=0,"RST_DONE";
        /// Inline interrupt with user data.
        INLINE=1,"INLINE_IRQ";
        /// Command list consumed.
        DONE=2,"BL_DONE";
        /// Invalid instruction.
        INVALID=16,"ERROR_INV_CMD";
        /// List FIFO overflow.
        OVERFLOW=17,"ERROR_OVER_FLOW";
        /// AHB access error.
        AHB=18,"ERROR_AHB_BUS";
    }
}

impl Status {
    /// Fatal conditions.
    pub const ERRORS: Self = Self(0x0007_0000);
    /// Linux default per-context mask.
    pub const DEFAULT: Self = Self(Self::RESET.0 | Self::INLINE.0 | Self::ERRORS.0);
}

/// Arbitration at command list boundaries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Arbitration {
    /// Round-robin among ready contexts, used on CPAS.
    RoundRobin,
    /// Priority with optional implicit waits, used on OPE.
    Priority {
        /// Permit the hardware to insert waits between contexts.
        implicit_wait: bool,
    },
}
/// Bounded reset and completion polling.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Pause interval before issuing reset.
    pub pause: Duration,
    /// Pause acknowledgment of a 2.2 core. Expiry does not fail the reset.
    pub paused: Bound,
    /// Reset-done wait across all IRQ banks.
    pub reset: Bound,
    /// Publication ring space and command retirements.
    pub list: Bound,
}
impl Timeouts {
    /// Linux pause, reset and FIFO time limits with polling in place of
    /// kernel completions.
    pub const LINUX: Self = Self {
        pause: ms(1),
        // CAM_CDM_PAUSE_CORE_US_TIMEOUT
        paused: Bound::new(ms(10), us(50)),
        reset: Bound::new(ms(900), us(100)),
        list: Bound::new(ms(2000), us(100)),
    };
}

/// Per-controller command arena and scheduling parameters.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Zero disables the corresponding FIFO. Active depths are 2..=256.
    pub depths: [u16; 4],
    /// Dword-aligned bytes per slot including the final two IRQ words.
    pub slot_bytes: usize,
    /// Ready-context arbitration.
    pub arbitration: Arbitration,
    /// Hardware priority-group byte.
    pub priority_group: u8,
    /// Control timing.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux default depths and timing.
    #[must_use]
    pub const fn new(arbitration: Arbitration, slot_bytes: usize) -> Self {
        Self {
            depths: [64; 4],
            slot_bytes,
            arbitration,
            priority_group: 0,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Validate the complete configuration and return arena size.
    #[inline]
    pub fn bytes(&self) -> Result<usize> {
        if !(12..=List::MAX_BYTES).contains(&self.slot_bytes) || !self.slot_bytes.is_multiple_of(4)
        {
            return Err(Invalid::Slot.into());
        }
        for b in [
            self.timeouts.paused,
            self.timeouts.reset,
            self.timeouts.list,
        ] {
            if b.poll.is_zero() && !b.limit.is_zero() {
                return Err(Invalid::Interval.into());
            }
        }
        let mut n = 0;
        for d in self.depths {
            if d == 1 || d > 256 {
                return Err(Invalid::Depth.into());
            }
            n += usize::from(d);
        }
        if n == 0 {
            return Err(Invalid::Depth.into());
        }
        Ok(self.slot_bytes * n)
    }
    /// 16-beat AHB bursts, stop on error and arbitration settings.
    #[must_use]
    pub const fn core(&self) -> u32 {
        let mode = match self.arbitration {
            Arbitration::RoundRobin => 1 << 16,
            Arbitration::Priority {
                implicit_wait: true,
            } => 1 << 17,
            Arbitration::Priority {
                implicit_wait: false,
            } => 0,
        };
        0x11f | mode | ((self.priority_group as u32) << 20)
    }
    /// Core reset and a flush bit for each active context.
    #[must_use]
    pub fn reset(&self) -> u32 {
        let mut cmd = 1;
        for f in Fifo::ALL {
            if self.depths[f as usize] != 0 {
                cmd |= f.bit() << 3;
            }
        }
        cmd
    }
}

/// Register pair for a list ready to publish.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct List {
    /// DMA base.
    pub base: u32,
    /// Length, arbitration and tag fields.
    pub word: u32,
}
impl List {
    /// Inclusive 20-bit byte range.
    pub const MAX_BYTES: usize = 1 << 20;
    /// Validate the entire DMA interval.
    #[inline]
    pub fn new(addr: u64, bytes: usize, tag: u8, arbitrate: bool) -> Result<Self> {
        if bytes == 0 || bytes > Self::MAX_BYTES || !bytes.is_multiple_of(4) {
            return Err(Invalid::Slot.into());
        }
        let base = address(addr, bytes)?;
        Ok(Self {
            base,
            word: (bytes as u32 - 1) | (u32::from(arbitrate) << 20) | (u32::from(tag) << 24),
        })
    }
    /// Decode actual byte length.
    #[must_use]
    pub const fn bytes(self) -> usize {
        ((self.word & 0x000f_ffff) + 1) as usize
    }
}

pub(crate) fn address(addr: u64, bytes: usize) -> Result<u32> {
    let base = u32::try_from(addr).map_err(|_| Invalid::Buffer)?;
    let last = bytes
        .checked_sub(1)
        .and_then(|v| u32::try_from(v).ok())
        .ok_or(Invalid::Buffer)?;
    if !base.is_multiple_of(4) || base.checked_add(last).is_none() {
        return Err(Invalid::Buffer.into());
    }
    Ok(base)
}
