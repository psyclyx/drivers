//! Read-only silicon identity with synthetic calibration fields.
#![forbid(unsafe_code)]
use gs_chipid::{
    Product,
    regs::{AP_HW_TUNE, ASV_TABLE, CHIPID_REV, HPM_ASV, PRODUCT_ID, UNIQUE_ID},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Firmware-independent factory values.
#[derive(Clone, Copy)]
pub struct ModelConfig {
    /// PRODUCT_ID, including its low 12 bits.
    pub product: u32,
    /// CHIPID_REV.
    pub revision: u32,
    /// Synthetic unique value.
    pub unique: u64,
    /// ASV_TABLE.
    pub asv: [u8; 64],
    /// HPM_ASV.
    pub hpm: [u8; 64],
    /// AP_HW_TUNE.
    pub tuning: [u8; 32],
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            product: Product::ZumaPro as u32 | 2,
            revision: 0x0103_0000,
            unique: 0,
            asv: core::array::from_fn(|i| i as u8),
            hpm: [0xab; 64],
            tuning: [0xcd; 32],
        }
    }
}
/// CHIPID device.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    replace: Option<u32>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Bind all register banks.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0xd000),
            cfg,
            replace: None,
        }
    }
    /// Current factory values.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Replace the product word after its next read.
    pub const fn inject(&mut self, product: u32) {
        self.replace = Some(product);
    }
    /// Disconnect the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == PRODUCT_ID.offset {
            let before = self.cfg.product;
            if let Some(next) = self.replace.take() {
                self.cfg.product = next;
            }
            return before;
        }
        if o == CHIPID_REV.offset {
            return self.cfg.revision;
        }
        if o == UNIQUE_ID.offset {
            return self.cfg.unique as u32;
        }
        if o == UNIQUE_ID.offset + 4 {
            return (self.cfg.unique >> 32) as u32;
        }
        for (base, data) in [
            (ASV_TABLE, &self.cfg.asv[..]),
            (HPM_ASV, &self.cfg.hpm[..]),
            (AP_HW_TUNE, &self.cfg.tuning[..]),
        ] {
            if let Some(start) = o.checked_sub(base.offset)
                && let Some(bytes) = data.get(start..start + 4)
            {
                return u32::from_le_bytes(bytes.try_into().unwrap());
            }
        }
        panic!("undocumented CHIPID register {o:#x}")
    }
    fn write_dword(&mut self, _: &mut Ctx, _: usize, _: u32) {
        panic!("CHIPID is read-only")
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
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
