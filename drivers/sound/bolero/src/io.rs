//! AHB register access. linux: bolero_cdc_reg_read, bolero_cdc_reg_write.
use crate::{
    Error, Fault, Result, Unsupported,
    regs::{RX_BASE, RX_MCLK_MODE_MUXSEL, VA_BASE},
};
use hw::{Mmio, Reg};
/// Independently mapped LPASS register regions.
pub struct Windows<M> {
    /// TX register window.
    pub tx: M,
    /// Receive register window.
    pub rx: M,
    /// Voice-activation register window.
    pub va: M,
    /// Optional GFMUX for the receive core.
    pub rx_mux: Option<M>,
}
impl<M: Mmio> Windows<M> {
    fn split(&self, r: Reg<u32>) -> (&M, Reg<u32>) {
        let (io, base) = match r.offset {
            VA_BASE.. => (&self.va, VA_BASE),
            RX_BASE.. => (&self.rx, RX_BASE),
            _ => (&self.tx, 0),
        };
        (io, Reg::new(r.offset - base))
    }
    pub(crate) fn read(&self, r: Reg<u32>) -> Result<u8> {
        let (io, w) = self.split(r);
        // An 0xff data byte is valid. A missing AHB device returns
        // all ones across the entire bus word.
        match io.read(w) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v as u8),
        }
    }
    // Stable read/write controls only, never reset or LUT strobes.
    // linux: bolero-cdc-tables.c.
    pub(crate) fn expect(&self, r: Reg<u32>, mask: u8, v: u8) -> Result<()> {
        if (self.read(r)? ^ v) & mask != 0 {
            return Err(Error::Device(Fault::Readback(r.offset)));
        }
        Ok(())
    }
    pub(crate) fn write(&self, r: Reg<u32>, v: u8) {
        let (io, w) = self.split(r);
        io.write(w, u32::from(v));
    }
    fn update(&self, r: Reg<u32>, mask: u8, v: u8, check: bool) -> Result<()> {
        let old = self.read(r)?;
        let next = old & !mask | (v & mask);
        if old != next {
            self.write(r, next);
            if check {
                self.expect(r, mask, next)?;
            }
        }
        Ok(())
    }
    pub(crate) fn set(&self, r: Reg<u32>, mask: u8, v: u8) -> Result<()> {
        self.update(r, mask, v, false)
    }
    pub(crate) fn latch(&self, r: Reg<u32>, mask: u8, v: u8) -> Result<()> {
        self.update(r, mask, v, true)
    }
    pub(crate) fn bits(&self, r: Reg<u32>, mask: u8, on: bool) -> Result<()> {
        self.set(r, mask, if on { mask } else { 0 })
    }
    pub(crate) fn steps(&self, s: &[(Reg<u32>, u8, u8)]) -> Result<()> {
        for &(r, m, v) in s {
            self.set(r, m, v)?;
        }
        Ok(())
    }
    pub(crate) fn source(&self, rx: bool) -> Result<()> {
        let mux = self
            .rx_mux
            .as_ref()
            .ok_or(Error::Unsupported(Unsupported::Mux))?;
        mux.write(RX_MCLK_MODE_MUXSEL, u32::from(rx));
        match mux.read(RX_MCLK_MODE_MUXSEL) {
            u32::MAX => Err(Error::Gone),
            v if v & 1 == u32::from(rx) => Ok(()),
            _ => Err(Error::Device(Fault::Source)),
        }
    }
}
