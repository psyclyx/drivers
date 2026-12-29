//! linux: get_batches_from_sgl. Always consume the first section.
//! A second section reaching the byte threshold starts a new call.
use crate::{
    Error, Invalid, Result,
    error::{self, SCRATCH, SECTIONS},
};
use hw::DmaBuffer;
use scm::memory::{self, Grant, Region};

/// Physical page and secure monitor batch limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Physical page granularity.
    pub page: u64,
    /// Maximum sections per assignment, up to 32.
    pub sections: u8,
    /// Exclusive aggregation threshold in bytes.
    pub bytes: u64,
    /// Use read-only access for protected camera preview.
    pub preview_read_only: bool,
}

impl Config {
    /// Standard 4-KiB pages, 32 sections and a 2-MiB aggregation threshold.
    pub const LINUX: Self = Self {
        page: 4096,
        sections: 32,
        bytes: 2 << 20,
        preview_read_only: false,
    };
    /// SM8850. linux: `qcom,secure-buffer` of canoe carries
    /// `qcom,vmid-cp-camera-preview-ro`.
    pub const SM8850: Self = Self {
        preview_read_only: true,
        ..Self::LINUX
    };
    fn valid(self) -> Result<()> {
        if self.page < 4096
            || !self.page.is_power_of_two()
            || self.bytes < self.page
            || self.bytes > Self::LINUX.bytes
            || self.sections == 0
            || self.sections > Self::LINUX.sections
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(())
    }
    pub(crate) fn validate(self, regions: &[Region]) -> Result<()> {
        self.valid()?;
        if regions.is_empty() {
            return Err(SECTIONS);
        }
        let mut sorted = true;
        let mut previous = 0;
        for (i, &region) in regions.iter().enumerate() {
            let end = region.end().ok_or(SECTIONS)?;
            if !region.base.is_multiple_of(self.page) || !region.size.is_multiple_of(self.page) {
                return Err(SECTIONS);
            }
            if region.base < previous {
                sorted = false;
            }
            if !sorted && regions[..i].iter().any(|p| region.intersects(*p)) {
                return Err(SECTIONS);
            }
            previous = end;
        }
        Ok(())
    }
    /// Validate all physical sections and iterate over request boundaries.
    pub fn batches(self, regions: &[Region]) -> Result<Batches<'_>> {
        self.validate(regions)?;
        Ok(Batches {
            cfg: self,
            regions,
            offset: 0,
        })
    }
    /// Upper bound for descriptors for both directions, including rollback.
    /// Use the largest result among all planned source and target lists.
    pub fn scratch_bytes(self, count: usize, source: &[Grant], target: &[Grant]) -> Result<usize> {
        self.valid()?;
        let a = memory::owner_mask(source).map_err(error::from_scm)?;
        let b = memory::owner_mask(target).map_err(error::from_scm)?;
        let n = count.min(usize::from(self.sections));
        let forward = memory::scratch_bytes(a, n, target.len()).ok_or(SECTIONS)?;
        let back = memory::scratch_bytes(b, n, source.len()).ok_or(SECTIONS)?;
        Ok(forward.max(back))
    }
    pub(crate) fn scratch(
        self,
        d: &impl DmaBuffer,
        regions: &[Region],
        source: &[Grant],
        target: &[Grant],
    ) -> Result<()> {
        let n = self.scratch_bytes(regions.len(), source, target)?;
        if n > d.len() || !d.bus_addr().is_aligned(64) {
            return Err(SCRATCH);
        }
        Ok(())
    }
    pub(crate) fn batch(self, regions: &[Region], at: usize, reverse: bool) -> Option<Batch> {
        let n = if reverse {
            at
        } else {
            regions.len().checked_sub(at)?
        };
        if n == 0 || at > regions.len() {
            return None;
        }
        let mut bytes = 0;
        let mut count = 0;
        for step in 0..n.min(usize::from(self.sections)) {
            let index = if reverse { at - 1 - step } else { at + step };
            let Some(total) = regions[index].size.checked_add(bytes) else {
                break;
            };
            if step != 0 && total >= self.bytes {
                break;
            }
            bytes = total;
            count += 1;
        }
        let start = if reverse { at - count } else { at };
        Some(Batch {
            start,
            end: start + count,
            bytes,
            reverse,
        })
    }
}
/// One contiguous index range in the original scatter list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Batch {
    /// First section index.
    pub start: usize,
    /// End-exclusive section index.
    pub end: usize,
    /// Combined physical length.
    pub bytes: u64,
    /// Rolling a confirmed prefix back to its previous owners.
    pub reverse: bool,
}

/// Assignment batches in the caller's physical list order.
#[derive(Debug, Clone)]
pub struct Batches<'a> {
    cfg: Config,
    regions: &'a [Region],
    offset: usize,
}
impl Iterator for Batches<'_> {
    type Item = Batch;
    fn next(&mut self) -> Option<Self::Item> {
        let b = self.cfg.batch(self.regions, self.offset, false)?;
        self.offset = b.end;
        Some(b)
    }
}
