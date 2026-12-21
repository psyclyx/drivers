//! DMA staging for peripherals with independent transmit and receive channels.
use crate::{Invalid, Result, distinct};
use hw::{DmaBuffer, Segment};
/// Two disjoint DMA payload mappings. Capacities may differ.
#[derive(Debug)]
pub struct Payloads<D> {
    /// Transmit scratch.
    pub tx: D,
    /// Receive scratch.
    pub rx: D,
}
fn checked(buffer: &impl DmaBuffer, len: usize) -> Result<Segment> {
    if len == 0 {
        return Err(Invalid::Empty.into());
    }
    if len > buffer.len() {
        return Err(Invalid::Capacity.into());
    }
    let n = u32::try_from(len).map_err(|_| Invalid::Overflow)?;
    let segment = Segment::new(buffer.bus_addr(), n);
    super::end(segment)?;
    Ok(segment)
}
impl<D: DmaBuffer> Payloads<D> {
    /// Validate both entire mappings before programming either channel.
    pub fn validate(&self) -> Result<()> {
        distinct(
            checked(&self.tx, self.tx.len())?,
            checked(&self.rx, self.rx.len())?,
        )
    }
    /// Shorter of the two buffers, in bytes.
    pub fn capacity(&self) -> usize {
        self.tx.len().min(self.rx.len())
    }
    /// Publish a transmit prefix for device access. The provider owns the
    /// DMA write fence at submission.
    pub fn source(&self, len: usize) -> Result<Segment> {
        let s = checked(&self.tx, len)?;
        self.tx.sync_for_device(0, len);
        Ok(s)
    }
    /// Prepare a receive prefix for device access. Wait for completion
    /// and synchronize for the CPU before reading the resulting bytes.
    pub fn target(&self, len: usize) -> Result<Segment> {
        let s = checked(&self.rx, len)?;
        self.rx.sync_for_device(0, len);
        Ok(s)
    }
}
