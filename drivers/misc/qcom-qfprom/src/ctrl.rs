//! Byte accesses from qfprom_reg_read. QFPROM has no status word.
use crate::{
    Cell, Error, Invalid, Result, oem,
    regs::{CONFIG, CORR},
    wire,
};
use hw::{Diag, Mmio, Sleep};
/// Mapped corrected window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Valid byte count.
    pub span: u32,
    /// Optional offset of a known non-0xff byte.
    pub presence: Option<u32>,
}

impl Config {
    /// Default Holi aperture.
    pub const HOLI: Self = Self {
        span: wire::holi::SPAN,
        presence: None,
    };
}
/// Read-only QFPROM provider.
pub struct Controller<M> {
    m: M,
    cfg: Config,
}
impl<M: Mmio> Controller<M> {
    /// Validate mapped length and optional presence byte before I/O.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if cfg.span == 0 || cfg.presence.is_some_and(|off| off >= cfg.span) {
            return Err(Invalid::Range.into());
        }
        Ok(Self { m, cfg })
    }
    /// Read bytes without widening accesses to adjacent cells. Discard
    /// partial output on removal.
    pub fn read(&self, offset: u32, out: &mut [u8]) -> Result<()> {
        let range = wire::range(self.cfg.span, offset, out.len()).ok_or(Invalid::Range)?;
        if out.is_empty() {
            return Ok(());
        }
        for (index, byte) in range.zip(out) {
            *byte = self.m.read(CORR.at(index, 1));
        }
        self.presence()
    }
    fn presence(&self) -> Result<()> {
        if let Some(check) = self.cfg.presence
            && self.m.read(CORR.at(check as usize, 1)) == u8::MAX
        {
            return Err(Error::Gone);
        }
        Ok(())
    }
    /// Sample two corrected OEM cells with aligned word reads. Validate
    /// both offsets before I/O and check presence after the last word.
    pub fn oem_stage(&self, words: oem::Words) -> Result<oem::Stage> {
        if !words.valid(self.cfg.span) {
            return Err(Invalid::Range.into());
        }
        let config = self.m.read(CONFIG.at(words.config as usize, 1));
        let anti = self.m.read(CONFIG.at(words.anti as usize, 1));
        self.presence()?;
        Ok(oem::Stage::decode(config, anti))
    }
    /// Direct, synchronous scalar read.
    pub fn cell(&self, cell: Cell) -> Result<u64> {
        let mut value = [0; nvmem::MAX_BYTES];
        self.read(cell.offset(), &mut value[..cell.size()])?;
        cell.extract(&value).ok_or_else(|| Invalid::Range.into())
    }
}
impl<M: Mmio> nvmem::Reader for Controller<M> {
    type Error = Error;
    fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        offset: u32,
        out: &mut [u8],
    ) -> impl core::future::Future<Output = Result<()>> {
        core::future::ready(self.read(offset, out))
    }
}
