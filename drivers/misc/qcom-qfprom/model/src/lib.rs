//! Immutable corrected fuse storage after initialization.
#![forbid(unsafe_code)]
use qcom_qfprom::holi;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Mapped bytes and initial contents.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Number of bytes.
    pub span: usize,
    /// Default corrected value.
    pub fill: u8,
    /// Accept only aligned word reads.
    pub words: bool,
    /// Start and end of areas that must not be read.
    pub keepout: &'static [(u32, u32)],
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            span: holi::SPAN as usize,
            fill: 0,
            words: false,
            keepout: &[],
        }
    }
}
/// Read-only byte array.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    rom: Vec<u8>,
    corrupt: Option<usize>,
    /// Reads the hardware does not allow, by width or by place.
    pub forbidden: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Allocate the mapped bytes.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(cfg.span),
            rom: vec![cfg.fill; cfg.span],
            corrupt: None,
            forbidden: 0,
        }
    }
    /// Initial setup.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Load simulated factory data.
    pub fn load(&mut self, offset: usize, data: &[u8]) -> bool {
        let Some(dst) = self
            .rom
            .get_mut(offset..)
            .and_then(|tail| tail.get_mut(..data.len()))
        else {
            return false;
        };
        dst.copy_from_slice(data);
        true
    }
    /// Force a byte to read all ones.
    pub fn inject(&mut self, offset: Option<usize>) {
        self.corrupt = offset;
    }
    /// Surprise removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        let bytes = core::array::from_fn(|i| {
            if self.corrupt == Some(o + i) {
                u8::MAX
            } else {
                self.rom.get(o + i).copied().unwrap_or(u8::MAX)
            }
        });
        u32::from_le_bytes(bytes)
    }
    fn write_dword(&mut self, _: &mut Ctx, _: usize, _: u32) {}
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        let hole = |&(start, end): &(u32, u32)| (start as usize..end as usize).contains(&o);
        if (self.cfg.words && w != Width::W32) || self.cfg.keepout.iter().any(hole) {
            self.forbidden += 1;
            return u64::MAX;
        }
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
