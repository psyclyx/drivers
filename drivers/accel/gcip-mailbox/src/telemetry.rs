//! Cache maintenance and ownership for one coherent GCIP log or trace.
use crate::{Error, Fault, Invalid, Result};
use gcip::telemetry::{self as wire, Record, Snapshot};
use hw::{Barrier, DmaBuffer, DmaBytes, Fence, Segment};

/// One firmware producer and a private host consumer cursor.
pub struct Telemetry<D> {
    dma: D,
    mapping: Segment,
    head: Option<u32>,
}
impl<D: DmaBuffer> Telemetry<D> {
    /// The DMA extent must equal the ring size, including the header.
    pub fn new(dma: D) -> Result<Self> {
        let size = u32::try_from(dma.len()).map_err(|_| Invalid::Mapping)?;
        wire::header(size).map_err(Invalid::Command)?;
        let addr = dma.bus_addr();
        if addr.0 == 0 || !addr.is_aligned(64) || addr.0 > (1 << 36) - u64::from(size) {
            return Err(Invalid::Mapping.into());
        }
        Ok(Self {
            dma,
            mapping: Segment::new(addr, size),
            head: None,
        })
    }
    /// Device-visible mapping suitable for a KCI map request.
    pub const fn mapping(&self) -> Segment {
        self.mapping
    }
    /// Clear the host and firmware cursors before making the ring visible.
    /// Only call while firmware is quiescent.
    pub fn initialize<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        let header = wire::header(self.mapping.len).map_err(Invalid::Command)?;
        self.dma.write_bytes(0, &header);
        self.dma.sync_for_device(0, wire::HEADER);
        h.fence(Fence::DmaWrite);
        self.head = Some(0);
        Ok(())
    }
    /// Inspect the published producer cursor and drop counter.
    #[inline]
    pub fn snapshot<H: Barrier + ?Sized>(&self, h: &H) -> Result<Snapshot> {
        let head = self.head.ok_or(Invalid::State)?;
        self.dma.sync_for_cpu(0, wire::HEADER);
        let snapshot = Snapshot::parse(&DmaBytes(&self.dma)).map_err(Fault::Data)?;
        if head != snapshot.head() {
            return Err(Fault::Ownership.into());
        }
        h.fence(Fence::DmaRead);
        Ok(snapshot)
    }
    fn payload(&self, s: Snapshot) {
        let start = (s.head() & (self.mapping.len - 1)) as usize + wire::HEADER;
        let len = s.available() as usize;
        let first = len.min(self.dma.len() - start);
        if first > 0 {
            self.dma.sync_for_cpu(start, first);
        }
        if first < len {
            self.dma.sync_for_cpu(wire::HEADER, len - first);
        }
    }
    fn publish<H: Barrier + ?Sized>(&mut self, h: &H, s: Snapshot) {
        h.fence(Fence::Full);
        self.dma.write_u32_le(0, s.head());
        self.dma.sync_for_device(0, 4);
        h.fence(Fence::DmaWrite);
        self.head = Some(s.head());
    }
    /// Consume a single log record. Truncation and insufficient output
    /// capacity both leave the consumer cursor unchanged.
    pub fn log<H: Barrier + ?Sized>(&mut self, h: &H, dst: &mut [u8]) -> Result<Option<Record>> {
        let mut s = self.snapshot(h)?;
        self.payload(s);
        let result = s.log(&DmaBytes(&self.dma), dst).map_err(|e| match e {
            gcip::Error::Space => Error::Invalid(Invalid::Space),
            _ => Fault::Data(e).into(),
        })?;
        if result.is_some() {
            self.publish(h, s);
        }
        Ok(result)
    }
    /// Copy up to the available number of raw trace bytes.
    pub fn read<H: Barrier + ?Sized>(&mut self, h: &H, dst: &mut [u8]) -> Result<usize> {
        let mut s = self.snapshot(h)?;
        let n = dst.len().min(s.available() as usize);
        if n != 0 {
            self.payload(s);
            s.read(&DmaBytes(&self.dma), &mut dst[..n])
                .map_err(Fault::Data)?;
            self.publish(h, s);
        }
        Ok(n)
    }
    /// Explicitly drop all currently published records.
    pub fn discard<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        let mut s = self.snapshot(h)?;
        s.discard();
        self.publish(h, s);
        Ok(())
    }
    /// Return the ring once the firmware mapping is no longer in use.
    pub fn into_buffer(self) -> D {
        self.dma
    }
}
