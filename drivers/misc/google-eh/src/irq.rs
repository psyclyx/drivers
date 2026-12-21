//! Error interrupt collection. linux: eh_error_irq.
//! Normal page completions use the FIFO consumer index and DCMD status.
use crate::{
    Result,
    regs::{
        ERR_ADDR, ERR_CMD, ERR_CNT, ERR_COND, INTRP_STS_CMP, INTRP_STS_DCMP, INTRP_STS_ERROR,
        status,
    },
};
use hw::Mmio;
/// Error and completion interrupt snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Latched error causes.
    pub error: u64,
    /// Compression status.
    pub compress: u64,
    /// Decompression status.
    pub decompress: u64,
    /// Error condition and vector.
    pub condition: u64,
    /// Logged bus address with flags.
    pub address: u64,
    /// Command and direction flags.
    pub command: u64,
    /// Error count register.
    pub count: u64,
}

impl Irq {
    /// Hardware reported an uncorrectable, fatal or queue halt indication.
    pub const fn fatal(self) -> bool {
        self.error != 0 && self.condition & 0x47 != 0
    }
    /// Valid address once logging has finished.
    pub const fn bus_address(self) -> Option<hw::BusAddr> {
        if self.address & 3 == 2 {
            Some(hw::BusAddr(self.address & 0x00ff_ffff_ffc0))
        } else {
            None
        }
    }
}
/// A cloneable handle with no queue or DMA access. Only one reader
/// acknowledges an error interrupt.
#[derive(Clone)]
pub struct IrqHandle<M>(pub(crate) M);
impl<M: Mmio> IrqHandle<M> {
    /// Capture details before clearing the reported error flags.
    pub fn take_irq(&self) -> Result<Irq> {
        let m = &self.0;
        let compress = status(m, INTRP_STS_CMP)?;
        let decompress = status(m, INTRP_STS_DCMP)?;
        let error = status(m, INTRP_STS_ERROR)?;
        let mut irq = Irq {
            error,
            compress,
            decompress,
            condition: 0,
            address: 0,
            command: 0,
            count: 0,
        };
        if error != 0 {
            irq.condition = status(m, ERR_COND)?;
            irq.address = m.read(ERR_ADDR);
            irq.command = m.read(ERR_CMD);
            irq.count = m.read(ERR_CNT);
            status(m, INTRP_STS_ERROR)?;
            m.write(INTRP_STS_ERROR, error);
        }
        Ok(irq)
    }
}
