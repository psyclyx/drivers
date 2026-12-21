//! Read-only firmware observations.
use crate::{
    Error, Fault, Interval, Invalid, Mark, Record, Result, Resume, Route, Suspend, Timestamp,
    Unsupported,
    regs::{BOOT_METRICS_MAX, INDEX, MAXIMUM, METRIC},
};
use hw::{Mmio, Window};
/// Placement of the record within the SRAM mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Byte offset from the base.
    pub offset: usize,
    /// Size of the entire mapping in bytes.
    pub bytes: usize,
}

impl Config {
    /// Number of complete event slots available after the header.
    #[must_use]
    pub const fn slots(self) -> Option<usize> {
        if self.offset & 3 != 0 {
            return None;
        }
        match self.bytes.checked_sub(self.offset) {
            Some(n) if n >= METRIC.offset => Some((n - METRIC.offset) / 4),
            _ => None,
        }
    }
}

/// Non-secure SRAM observation window.
pub struct Controller<M> {
    regs: Window<M>,
    slots: usize,
}
impl<M: Mmio> Controller<M> {
    /// Validate the caller's mapping without accessing SRAM.
    pub fn new(sram: M, cfg: Config) -> Result<Self> {
        let slots = cfg.slots().ok_or(Invalid::Mapping)?;
        Ok(Self {
            regs: Window::new(sram, cfg.offset),
            slots,
        })
    }
    fn maximum(&self) -> Result<u32> {
        let value = self.regs.read(MAXIMUM);
        if value == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(value)
    }
    /// Read up to the first zero or the advertised limit. Verify every
    /// consumed word, including the terminator, before returning it.
    /// linux: boot_metrics_get() searches from slot zero and does not
    /// treat the firmware write index as the live length.
    #[inline]
    pub fn snapshot(&self) -> Result<Snapshot> {
        let maximum = self.maximum()?;
        if maximum > BOOT_METRICS_MAX as u32 {
            return Err(Unsupported::Maximum(maximum).into());
        }
        if maximum as usize > self.slots {
            return Err(Invalid::Mapping.into());
        }
        let index = self.regs.read(INDEX);
        let mut words = [Record(0); BOOT_METRICS_MAX];
        let mut len = 0;
        let mut read = 0;
        for (i, item) in words.iter_mut().take(maximum as usize).enumerate() {
            *item = Record(self.regs.read(METRIC.at(i, 4)));
            read += 1;
            if item.0 == 0 {
                break;
            }
            len += 1;
        }
        let mut changed = false;
        for (i, word) in words[..read].iter().enumerate() {
            changed |= self.regs.read(METRIC.at(i, 4)) != word.0;
        }
        changed |= self.regs.read(INDEX) != index;
        // The final length read disambiguates all-ones data and removal.
        if self.maximum()? != maximum || changed {
            return Err(Fault::Changed.into());
        }
        Ok(Snapshot {
            index,
            maximum: maximum as u8,
            len,
            words,
        })
    }
}

/// Owned copy of a stable prefix of the SRAM record.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Snapshot {
    index: u32,
    maximum: u8,
    len: u8,
    words: [Record; BOOT_METRICS_MAX],
}
impl Snapshot {
    /// Firmware's raw write index, independent of zero termination.
    #[must_use]
    pub const fn index(&self) -> u32 {
        self.index
    }
    /// Number of slots advertised by firmware.
    #[must_use]
    pub const fn maximum(&self) -> u8 {
        self.maximum
    }
    /// Published entries in storage order.
    #[inline]
    #[must_use]
    pub fn records(&self) -> &[Record] {
        &self.words[..usize::from(self.len)]
    }
    /// First matching timestamp even if its value is zero.
    #[inline]
    #[must_use]
    pub fn find(&self, mark: Mark) -> Option<Timestamp> {
        self.records()
            .iter()
            .find(|r| r.mark() == mark)
            .map(|r| r.timestamp())
    }
    /// Return no interval if either endpoint is missing.
    #[inline]
    #[must_use]
    pub fn interval(&self, from: Mark, to: Mark, method: Interval) -> Option<u32> {
        Some(method.between(self.find(from)?, self.find(to)?))
    }
    /// linux: pixel-boot-metrics.c suspend_attrs.
    #[inline]
    #[must_use]
    pub fn suspend(&self, method: Interval) -> Suspend {
        Suspend {
            psci: self.interval(Mark::PSCI_SUSPEND, Mark::SLEEP_START, method),
            sleep: self.interval(Mark::SLEEP_START, Mark::SLEEP_END, method),
            total: self.interval(Mark::PSCI_SUSPEND, Mark::SLEEP_END, method),
        }
    }
    /// linux: pixel-boot-metrics.c resume_attrs.
    #[inline]
    #[must_use]
    pub fn resume(&self, route: Route, method: Interval) -> Resume {
        let (next, el3, bl2) = match route {
            Route::Direct => (Mark::WARMBOOT_START, None, None),
            Route::ViaBl2 => (
                Mark::EL3_SLEEP_GO,
                self.interval(Mark::EL3_SLEEP_GO, Mark::BL2_WARMBOOT, method),
                self.interval(Mark::BL2_WARMBOOT, Mark::WARMBOOT_START, method),
            ),
        };
        Resume {
            bl1: self.interval(Mark::BL1_SLEEP_GO, Mark::PBL_SLEEP_GO, method),
            pbl: self.interval(Mark::PBL_SLEEP_GO, next, method),
            el3,
            bl2,
            warmboot: self.interval(Mark::WARMBOOT_START, Mark::WARMBOOT_END, method),
            total: self.interval(Mark::BL1_SLEEP_GO, Mark::WARMBOOT_END, method),
        }
    }
}
