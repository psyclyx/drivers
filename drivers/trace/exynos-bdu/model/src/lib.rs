//! TREX selector and Exynos BDU register model. Accept caller-supplied
//! bus events and emit logical matching words for downstream tests.
#![forbid(unsafe_code)]
use exynos_bdu::regs::{
    BDU_AMASK0, BDU_AMASK1, BDU_AMATCH_CTRL, BDU_AMATCH0, BDU_AMATCH1, BDU_ATID, BDU_ENABLE,
    BDU_MUX_CTRL, MAP, MATCH_CONTROL,
};
use hw::Reg;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

hw::regs! {
    /// Selector in the synthetic system bank.
    pub map BANK{
        /// TREX debug selection.
        DEBUG:u32=0x40, unordered;
    }
}
/// All mappings in this model, for audit.
pub static AUDIT: [hw::regmap::RegInfo; MAP.len() + 1] = {
    let mut all = [BANK[0]; MAP.len() + 1];
    let mut i = 0;
    while i < MAP.len() {
        all[i] = MAP[i];
        i += 1;
    }
    all
};
/// Model reset image.
#[derive(Default, Clone, Copy, Debug, Eq, PartialEq)]
pub struct ModelConfig {
    /// Initial bus monitor enable.
    pub active: bool,
    /// Existing upstream route.
    pub selector: u32,
}
/// Synthetic bus transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transfer {
    /// Bus address.
    pub address: u64,
    /// ARPATH.
    pub path: u8,
    /// RDWR bit.
    pub rdwr: bool,
}

/// Logical trace sample, before ATB packetization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Selected trace ID.
    pub id: u8,
    /// Bus identifier.
    pub mux: u32,
    /// Match field image.
    pub words: [u32; 2],
}

/// One hardware event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Drop next write at this offset.
    Ignore(usize),
    /// Replace the selector externally.
    Select(u32),
    /// Restore reset state.
    PowerLoss,
}

/// One monitor with one synthetic upstream register.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: [u32; 17],
    ignore: Option<usize>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Reset all words.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 17];
        regs[0] = u32::from(cfg.active);
        regs[DEBUG.offset / 4] = cfg.selector;
        Self {
            cfg,
            presence: Presence::new(0x44),
            regs,
            ignore: None,
        }
    }
    /// Reset settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove both windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Apply a fault or reset.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Ignore(o) => self.ignore = Some(o),
            Fault::PowerLoss => {
                self.regs = Self::new(self.cfg).regs;
                self.ignore = None;
            }
            Fault::Select(v) => self.regs[DEBUG.offset / 4] = v,
        }
    }
    /// Observe a monitor or selector register without bus access.
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs.get(reg.offset / 4).copied().unwrap_or(0)
    }
    /// Test one logical transfer against the configured masks.
    pub fn offer(&self, t: Transfer) -> Option<Sample> {
        if !self.presence.is_present()
            || self.word(BDU_ENABLE) != 1
            || self.word(BDU_AMATCH_CTRL) != MATCH_CONTROL
            || self.word(DEBUG) & 1 == 0
            || t.address >> 36 != 0
        {
            return None;
        }
        let rw = u32::from(t.rdwr);
        let path = u32::from(t.path);
        let words = if self.word(DEBUG) & 0x100 == 0 {
            [
                (rw << 30) | ((t.address >> 6) as u32),
                (path << 17) | (t.address as u32 & 63),
            ]
        } else {
            [(rw << 24) | (path << 8), 0]
        };
        if (words[0] ^ self.word(BDU_AMATCH0)) & !self.word(BDU_AMASK0) != 0
            || (words[1] ^ self.word(BDU_AMATCH1)) & !self.word(BDU_AMASK1) != 0
        {
            return None;
        }
        Some(Sample {
            id: self.word(BDU_ATID) as u8,
            mux: self.word(BDU_MUX_CTRL),
            words,
        })
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.regs.get(o / 4).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        if o == BDU_ENABLE.offset
            || o == DEBUG.offset
            || (self.word(BDU_ENABLE) == 0 && hw::regmap::lookup(MAP, o).is_some())
        {
            self.regs[o / 4] = v;
        }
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
