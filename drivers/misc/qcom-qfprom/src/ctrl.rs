//! Byte or word accesses from qfprom_reg_read. QFPROM has no status word.
use crate::{
    Cell, Error, Invalid, Result, oem,
    regs::{CONFIG, CORR},
    wire,
};
use core::ops::Range;
use hw::{Diag, Mmio, Sleep};
/// Bus width of a fuse read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Single bytes, as in the kernel of SM4350.
    Byte,
    /// Aligned words, as in the kernel of SM8850.
    Word,
}
/// Mapped corrected window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Valid byte count.
    pub span: u32,
    /// Optional offset of a known non-0xff byte.
    pub presence: Option<u32>,
    /// Width of each access.
    pub access: Access,
    /// Start and end of areas that must not be read. [`Access::Word`]
    /// expects them on word boundaries.
    pub keepout: &'static [(u32, u32)],
}

impl Config {
    /// Default Holi aperture.
    pub const HOLI: Self = Self {
        span: wire::holi::SPAN,
        presence: None,
        access: Access::Byte,
        keepout: &[],
    };
    /// `qcom,canoe-qfprom` of SM8850.
    pub const CANOE: Self = Self {
        span: wire::canoe::SPAN,
        presence: None,
        access: Access::Word,
        keepout: wire::canoe::KEEPOUT,
    };
    fn check(&self, offset: u32, len: usize) -> Result<Range<usize>> {
        wire::range(self.span, offset, len)
            .filter(|r| !wire::blocked(self.keepout, r))
            .ok_or_else(|| Invalid::Range.into())
    }
}
/// Read-only QFPROM provider.
pub struct Controller<M> {
    m: M,
    cfg: Config,
}
impl<M: Mmio> Controller<M> {
    /// Validate mapped length and optional presence byte before I/O.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if cfg.span == 0 || (cfg.access == Access::Word && !cfg.span.is_multiple_of(4)) {
            return Err(Invalid::Range.into());
        }
        if let Some(off) = cfg.presence {
            cfg.check(off, 1)?;
        }
        Ok(Self { m, cfg })
    }
    /// Read bytes without widening accesses to adjacent cells, except to
    /// the enclosing words with [`Access::Word`]. An interval that touches a
    /// kept out area is refused. Discard partial output on removal.
    pub fn read(&self, offset: u32, out: &mut [u8]) -> Result<()> {
        let range = self.cfg.check(offset, out.len())?;
        if out.is_empty() {
            return Ok(());
        }
        let mut last = None;
        for (index, byte) in range.zip(out) {
            *byte = match self.cfg.access {
                Access::Byte => self.m.read(CORR.at(index, 1)),
                Access::Word => {
                    let word = match last {
                        Some(word) if index & 3 != 0 => word,
                        _ => self.word(index),
                    };
                    last = Some(word);
                    word[index & 3]
                }
            };
        }
        self.presence()
    }
    fn word(&self, index: usize) -> [u8; 4] {
        self.m.read(CONFIG.at(index & !3, 1)).to_le_bytes()
    }
    fn presence(&self) -> Result<()> {
        if let Some(check) = self.cfg.presence {
            let at = check as usize;
            let byte = match self.cfg.access {
                Access::Byte => self.m.read(CORR.at(at, 1)),
                Access::Word => self.word(at)[at & 3],
            };
            if byte == u8::MAX {
                return Err(Error::Gone);
            }
        }
        Ok(())
    }
    /// Sample two corrected OEM cells with aligned word reads. Validate
    /// both offsets before I/O and check presence after the last word.
    pub fn oem_stage(&self, words: oem::Words) -> Result<oem::Stage> {
        if !words.valid(self.cfg.span) {
            return Err(Invalid::Range.into());
        }
        self.cfg.check(words.config, 4)?;
        self.cfg.check(words.anti, 4)?;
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
