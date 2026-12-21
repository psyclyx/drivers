//! Gamut table staging through CPU writes or the dedicated DMA channel.
//! linux: exynos_set_cgc_dma, cgc_reg_set_config_internal.
use crate::{
    Error, Fault, Invalid, Result, Wait, read,
    regs::{
        CGC_BASE_ADDR_SET_0, CGC_DEADLOCK_CTRL, CGC_ENABLE, CGC_IN_CTRL_1, CGC_IRQ, DQE_CGC_CON,
        DQE_CGC_LUT_B, DQE_CGC_LUT_G, DQE_CGC_LUT_R,
    },
    update,
};
use hw::{Barrier, Bound, Diag, Fence, Hal, Mmio, Segment, Sleep, time::us, wait};
use scanout::Plane;
/// Number of RGB vertices in a 17 by 17 by 17 cube.
pub const ENTRIES: usize = 4913;
/// Bytes in the interleaved sixteen-bit RGB DMA table.
pub const BYTES: u32 = ENTRIES as u32 * 6;
const STATUS: u32 = 0x002b_0000;
/// Gamut RAM and transfer engine.
pub struct Gamut<M> {
    color: M,
    dma: M,
    bound: Bound,
    pending: bool,
    fault: Option<Fault>,
}
impl<M: Mmio> Gamut<M> {
    /// exynos_set_cgc_dma uses a 300 us maximum with 2 us polling.
    pub const LINUX: Bound = Bound::new(us(300), us(2));
    /// Bind the CGC and DMA windows.
    pub fn new(color: M, dma: M, bound: Bound) -> Result<Self> {
        if bound.poll.is_zero() {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            color,
            dma,
            bound,
            pending: false,
            fault: None,
        })
    }
    /// The table must stay mapped until ownership returns.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Stage 2457 packed register pairs per channel, or bypass the block.
    pub fn table(&mut self, values: Option<&[[u32; 2457]; 3]>) -> Result<()> {
        if self.pending {
            return Err(Error::Invalid(Invalid::Pending));
        }
        read(&self.color, DQE_CGC_CON)?;
        if let Some(table) = values {
            for (base, channel) in [DQE_CGC_LUT_R, DQE_CGC_LUT_G, DQE_CGC_LUT_B]
                .into_iter()
                .zip(table)
            {
                for (i, value) in channel.iter().enumerate() {
                    self.color.write(base.at(i, 4), *value);
                }
            }
        }
        update(
            &self.color,
            DQE_CGC_CON,
            0x1101,
            if values.is_some() { 0x1001 } else { 0 },
        )
    }
    /// Start reading a packed `cgc_dma_lut` payload. Supply an IOVA
    /// that remains valid through completion or external engine reset.
    pub fn submit(&mut self, h: &impl Barrier, table: Segment) -> Result<()> {
        if self.pending {
            return Err(Error::Invalid(Invalid::Pending));
        }
        Plane::new(table, 0)
            .check(u64::from(BYTES), u64::from(u32::MAX))
            .map_err(|e| Error::Invalid(Invalid::Mapping(e)))?;
        if !table.addr.is_aligned(2) {
            return Err(Error::Invalid(Invalid::Color));
        }
        if read(&self.color, DQE_CGC_CON)? & 16 != 0 {
            return Err(Error::Invalid(Invalid::Pending));
        }
        read(&self.dma, CGC_IRQ)?;
        update(&self.color, DQE_CGC_CON, 0x1101, 0x1101)?;
        self.dma.write(CGC_IRQ, STATUS | 1);
        self.dma.write(CGC_BASE_ADDR_SET_0, table.addr.0 as u32);
        self.dma.write(CGC_DEADLOCK_CTRL, u32::MAX);
        h.fence(Fence::DmaWrite);
        update(&self.color, DQE_CGC_CON, 16, 16)?;
        self.pending = true;
        update(&self.dma, CGC_IN_CTRL_1, 1, 1)?;
        update(&self.dma, CGC_ENABLE, 1, 1)
    }
    /// Check for transport errors and completion of the coefficient request.
    pub fn poll(&mut self) -> Result<bool> {
        if !self.pending {
            return Err(Error::Invalid(Invalid::State));
        }
        if let Some(fault) = self.fault {
            return Err(Error::Device(fault));
        }
        let busy = read(&self.color, DQE_CGC_CON)? & 16 != 0;
        let status = read(&self.dma, CGC_IRQ)? & STATUS;
        if status != 0 {
            self.dma.write(CGC_IRQ, status | 1);
        }
        if status & 0x002a_0000 != 0 {
            self.fault = Some(Fault::Cgc(status));
            return Err(Error::Device(Fault::Cgc(status)));
        }
        if busy {
            return Ok(false);
        }
        self.pending = false;
        Ok(true)
    }
    /// Wait for a pending upload, including after cancellation.
    pub async fn finish(&mut self, h: &(impl Sleep + Diag)) -> Result<()> {
        wait::until(h, Wait::Cgc, self.bound, || match self.poll() {
            Ok(false) => None,
            Ok(true) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await?
    }
    /// Start a DMA upload and wait for the shadow table.
    pub async fn upload(&mut self, h: &impl Hal, table: Segment) -> Result<()> {
        self.submit(h, table)?;
        self.finish(h).await
    }
    /// Disable interrupts and gamut DMA after idle. On an engine fault
    /// quiesce the hardware externally first. A live request refuses release.
    pub fn disable(&mut self) -> Result<()> {
        if read(&self.color, DQE_CGC_CON)? & 16 != 0 {
            return Err(Error::Invalid(Invalid::Pending));
        }
        self.dma.write(CGC_IRQ, STATUS | (STATUS >> 15));
        update(&self.color, DQE_CGC_CON, 0x1101, 0)?;
        self.pending = false;
        self.fault = None;
        Ok(())
    }
}
