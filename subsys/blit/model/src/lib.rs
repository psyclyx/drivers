//! DMA spans and linear pixel access for two-dimensional device models.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use blit::Planes;
use hw::{BusAddr, DmaBuffer, Segment};

mod raster;
pub use raster::{Alignment, Format, Raster, Sample};

/// A malformed operation observed by the simulated engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Unknown mapping or out-of-range DMA.
    Address,
    /// Unsupported packing or invalid component.
    Format,
    /// Extent, coordinate or stride overflow.
    Extent,
}
/// Checked model operation.
pub type Result<T> = core::result::Result<T, Error>;

/// Simulator IOVA whitelist. Register buffers after allocating them on
/// the simulated bus. A plane cannot straddle distinct mappings.
#[derive(Debug, Default)]
pub struct Mappings {
    regions: Vec<Segment>,
}
impl Mappings {
    /// Register a simulator buffer that stays allocated for this run.
    pub fn map(&mut self, buffer: &impl DmaBuffer) -> Result<()> {
        let region = Self::region(buffer)?;
        if self.regions.contains(&region) {
            return Ok(());
        }
        self.insert(region)
    }
    fn region(buffer: &impl DmaBuffer) -> Result<Segment> {
        let len = u32::try_from(buffer.len()).map_err(|_| Error::Address)?;
        let start = buffer.bus_addr();
        if len == 0 || start.0.checked_add(u64::from(len)).is_none() {
            return Err(Error::Address);
        }
        Ok(Segment::new(start, len))
    }
    fn insert(&mut self, region: Segment) -> Result<()> {
        if self
            .regions
            .iter()
            .any(|r| region.addr.0 < r.end() && r.addr.0 < region.end())
        {
            return Err(Error::Address);
        }
        self.regions.push(region);
        Ok(())
    }
    /// Reject zero-length, wrapped or out-of-range spans.
    pub fn range(&self, base: u64, bytes: u64) -> Result<Segment> {
        let end = base.checked_add(bytes).ok_or(Error::Address)?;
        if bytes == 0
            || !self
                .regions
                .iter()
                .any(|s| s.addr.0 <= base && end <= s.end())
        {
            return Err(Error::Address);
        }
        Ok(Segment::new(BusAddr(base), bytes as u32))
    }
    /// Bind active row bytes only. Last-line padding may be absent.
    pub fn plane(&self, base: u64, pitch: u32, bytes: u32, rows: u32) -> Result<Segment> {
        if pitch < bytes || bytes == 0 || rows == 0 {
            return Err(Error::Extent);
        }
        self.range(
            base,
            u64::from(rows - 1) * u64::from(pitch) + u64::from(bytes),
        )
    }
    /// Check up to four planes using register-order size and pitch fields.
    pub fn planes(&self, addresses: [u64; 4], pitch: [u32; 4], bytes: [u32; 4]) -> Result<Planes> {
        let mut segments = [Segment::default(); 4];
        for (i, s) in segments.iter_mut().enumerate() {
            if bytes[i] != 0 {
                *s = self.range(addresses[i], u64::from(bytes[i]))?;
            }
        }
        Ok(Planes { pitch, segments })
    }
}

/// Separate DMA tables for command, ordinary image and protected image
/// storage. Re-registering an identical mapping is allowed only within
/// its original domain. A command must never alias an image.
#[derive(Debug, Default)]
pub struct Domains {
    all: Mappings,
    commands: Mappings,
    normal: Mappings,
    protected: Mappings,
}
impl Domains {
    fn add(all: &mut Mappings, table: &mut Mappings, buffer: &impl DmaBuffer) -> Result<()> {
        let region = Mappings::region(buffer)?;
        if !table.regions.contains(&region) {
            all.insert(region)?;
            table.regions.push(region);
        }
        Ok(())
    }
    /// Register command storage.
    pub fn map_command(&mut self, buffer: &impl DmaBuffer) -> Result<()> {
        Self::add(&mut self.all, &mut self.commands, buffer)
    }
    /// Register image storage in exactly one domain.
    pub fn map(&mut self, buffer: &impl DmaBuffer, protected: bool) -> Result<()> {
        let table = if protected {
            &mut self.protected
        } else {
            &mut self.normal
        };
        Self::add(&mut self.all, table, buffer)
    }
    /// Command fetches only.
    pub const fn commands(&self) -> &Mappings {
        &self.commands
    }
    /// Image accesses for the selected hardware domain.
    pub const fn image(&self, protected: bool) -> &Mappings {
        if protected {
            &self.protected
        } else {
            &self.normal
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    #[test]
    fn registration_is_idempotent_only_in_the_same_domain() {
        let mut d = Domains::default();
        let d0 = HostDma::new([0; 16], BusAddr(0x1000));
        let d1 = HostDma::new([0; 16], BusAddr(0x1008));
        assert_eq!(d.map(&d0, true), Ok(()));
        assert_eq!(d.map(&d0, true), Ok(()));
        for page in [&d0, &d1] {
            assert_eq!(d.map(page, false), Err(Error::Address));
            assert_eq!(d.map_command(page), Err(Error::Address));
        }
        assert_eq!(d.map(&d1, true), Err(Error::Address));
        assert_eq!(d.commands().range(0x1000, 4), Err(Error::Address));
        assert_eq!(d.image(false).range(0x1000, 4), Err(Error::Address));
        assert!(d.image(true).range(0x1000, 4).is_ok());
    }
}
