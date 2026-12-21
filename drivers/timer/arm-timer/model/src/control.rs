//! Control register frame with independently restricted timer frames.
use arm_timer::regs::control as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Properties of the control frame.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Mask of frames with virtual timer support.
    pub virtual_frames: u8,
    /// Writable CNTACR bits per frame.
    pub writable: [u32; r::FRAMES],
}
/// Memory timer control frame.
pub struct Control {
    presence: Presence,
    cfg: ModelConfig,
    access: [u32; r::FRAMES],
    blocked: u8,
}
impl Control {
    /// Begin with no access granted.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x1000),
            cfg,
            access: [0; r::FRAMES],
            blocked: 0,
        }
    }
    /// Initial implementation information.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Revoke access and ignore subsequent grants to frames in the mask.
    pub fn inject(&mut self, blocked: u8) {
        self.blocked = blocked;
        for (i, v) in self.access.iter_mut().enumerate() {
            if blocked & (1 << i) != 0 {
                *v = 0;
            }
        }
    }
    /// Drop the control frame.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Access controls after probing.
    #[must_use]
    pub const fn access(&self) -> [u32; r::FRAMES] {
        self.access
    }
}
impl DwordRegs for Control {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        if offset == r::CNTTIDR.offset {
            let mut result = 0;
            for i in 0..r::FRAMES {
                if self.cfg.virtual_frames & (1 << i) != 0 {
                    result |= 2 << (4 * i);
                }
            }
            return result;
        }
        if offset >= r::CNTACR.offset {
            return self
                .access
                .get((offset - r::CNTACR.offset) / 4)
                .copied()
                .unwrap_or(0);
        }
        0
    }
    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        if offset >= r::CNTACR.offset {
            let i = (offset - r::CNTACR.offset) / 4;
            if i < r::FRAMES && self.blocked & (1 << i) == 0 {
                self.access[i] = value & 0x3f & self.cfg.writable[i];
            }
        }
    }
}
impl Device for Control {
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
