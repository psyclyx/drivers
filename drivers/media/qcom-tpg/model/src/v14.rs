//! TPG 1.0.4 model: decodes the channel slots, counts frames, latches the
//! takeover of a new program at the next frame boundary.

use core::time::Duration;
use csi2::{DataType, PacketId, Phy};
use hw::{Instant, Reg, time::us};
use qcom_tpg::v14::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated aperture.
pub const SIZE: usize = 0x400;

/// One stream the generator sends, decoded from the registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Channel and data type of its packets.
    pub packet: PacketId,
    /// Samples per line.
    pub width: u16,
    /// Lines per frame.
    pub height: u16,
    /// Bits per sample.
    pub bits: u8,
    /// Payload mode.
    pub pattern: u8,
}

/// Generator.
pub struct V14Model {
    presence: Presence,
    regs: Vec<u32>,
    frame: Duration,
    /// End of the current frame while sending.
    boundary: Option<Instant>,
    pending: bool,
    stuck: bool,
    left: u32,
    frames: u64,
}
impl V14Model {
    /// Idle, `version` readable, one frame every `frame`.
    #[must_use]
    pub fn new(version: u32, frame: Duration) -> Self {
        let mut regs = vec![0; SIZE / 4];
        regs[0] = version;
        Self {
            presence: Presence::new(SIZE),
            regs,
            frame,
            boundary: None,
            pending: false,
            stuck: false,
            left: 0,
            frames: 0,
        }
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Never take over an update.
    pub fn stick(&mut self, stuck: bool) {
        self.stuck = stuck;
    }
    /// Frames sent since construction.
    #[must_use]
    pub const fn frames(&self) -> u64 {
        self.frames
    }
    /// Any register.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }
    /// Phase mode and lanes in use.
    #[must_use]
    pub fn link(&self) -> (Phy, u8) {
        let ctrl = self.word(r::CTRL);
        let phy = if ctrl & 8 != 0 { Phy::Cphy } else { Phy::Dphy };
        (phy, ((ctrl >> 4) & 3) as u8 + 1)
    }
    /// The streams being sent, in slot order.
    #[must_use]
    pub fn streams(&self) -> Vec<Stream> {
        if self.boundary.is_none() {
            return Vec::new();
        }
        let mut out = Vec::new();
        for vc in 0..=(self.word(r::CTRL) >> 30) as usize {
            let base = 0x68 + vc * 0x60;
            let cfg = self.regs[base / 4];
            for dt in 0..=((cfg >> 8) & 3) as usize {
                let at = base / 4 + 5 + dt * 3;
                let id = DataType::new(self.regs[at + 1] as u8)
                    .and_then(|t| PacketId::new((cfg & 0x3f) as u8, t));
                let bits = match self.regs[at + 2] >> 28 {
                    n @ 1..=5 => 6 + 2 * n as u8,
                    _ => continue,
                };
                if let Some(packet) = id {
                    out.push(Stream {
                        packet,
                        width: (self.regs[at] >> 16) as u16,
                        height: self.regs[at] as u16,
                        bits,
                        pattern: self.regs[at + 2] as u8 & 15,
                    });
                }
            }
        }
        out
    }
    fn status(&mut self, bits: u32) {
        self.regs[r::TOP_IRQ_STATUS.offset / 4] |= bits;
    }
}
impl DwordRegs for V14Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off == 0 || off == 4 || off == r::TOP_IRQ_STATUS.offset {
            return;
        }
        self.regs[off / 4] = v;
        if off == r::IRQ_CMD.offset && v & 1 != 0 {
            let clear = self.word(r::TOP_IRQ_CLEAR);
            self.regs[r::TOP_IRQ_STATUS.offset / 4] &= !clear;
        }
        if off == r::CTRL_CMD.offset {
            if v & r::HW_RESET != 0 {
                let version = self.regs[0];
                self.regs.fill(0);
                self.regs[0] = version;
                self.boundary = None;
                self.pending = false;
            } else if v & r::TEST_EN != 0 {
                self.left = self.word(r::VC_CFG0) >> 16;
                if self.boundary.is_none() {
                    self.boundary = Some(cx.now() + self.frame);
                }
                self.pending = false;
            } else if self.boundary.is_some() {
                self.pending = true;
            }
        }
    }
}
impl Device for V14Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let at = self.boundary?;
        if !self.presence.is_present() {
            return None;
        }
        if cx.now() < at {
            return Some(at);
        }
        self.frames += 1;
        self.boundary = None;
        if self.pending {
            if !self.stuck {
                self.status(r::RUP_DONE);
            }
            return None;
        }
        if self.left == 1 {
            self.status(r::TPG_DONE);
            return None;
        }
        self.left = self.left.saturating_sub(1);
        self.boundary = Some(at + self.frame.max(us(1)));
        self.boundary
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.word(r::TOP_IRQ_STATUS) & self.word(r::TOP_IRQ_MASK) != 0
    }
}
