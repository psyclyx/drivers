//! Dual-bank mailbox with shared data, W1C, masking and coalesced doorbells.
#![forbid(unsafe_code)]
use gs_mailbox::{Config, Half, Side};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Model geometry and loopback behavior.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Interrupt direction and payload count.
    pub port: Config,
    /// Local receive bank.
    pub half: Half,
    /// Generate replies immediately.
    pub echo: bool,
}
/// Whitechapel mailbox state.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    bank: usize,
    masks: [u16; 2],
    pending: [u16; 2],
    /// Shared register file.
    pub data: [u32; 16],
    /// Loop back each outgoing interrupt immediately.
    pub echo: bool,
}
impl Model {
    /// Port starts with both directions masked.
    pub fn new(cfg: Config) -> Self {
        Self::with_config(ModelConfig {
            port: cfg,
            half: Half::Low,
            echo: false,
        })
    }
    /// Initialize with custom receive bank and loopback setting.
    pub fn with_config(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0xc0),
            bank: usize::from(cfg.port.receive == Side::One),
            masks: [u16::MAX; 2],
            pending: [0; 2],
            data: [0; 16],
            echo: cfg.echo,
        }
    }
    /// Current device configuration.
    pub const fn config(&self) -> ModelConfig {
        ModelConfig {
            echo: self.echo,
            ..self.cfg
        }
    }
    /// Inject replies from the peer.
    pub fn inject(&mut self, echo: bool) {
        self.echo = echo;
    }
    /// Suppress both register and interrupt responses.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn half(&self, bank: usize) -> Half {
        if bank == self.bank {
            self.cfg.half
        } else {
            Half::Low
        }
    }
    /// Peer-generated interrupt.
    pub fn raise(&mut self, mask: u16) {
        self.pending[self.bank] |= mask;
    }
    /// Peer observes and consumes posted channels.
    pub fn drain(&mut self) -> u16 {
        self.consume(u16::MAX)
    }
    /// Claim independent doorbells, retaining all other pending bits.
    pub fn consume(&mut self, mask: u16) -> u16 {
        let flags = &mut self.pending[1 - self.bank];
        let taken = *flags & mask;
        *flags &= !mask;
        taken
    }
    /// Unconsumed doorbells.
    pub fn posted(&self) -> u16 {
        self.pending[1 - self.bank]
    }
    /// Local interrupt line.
    pub fn irq(&self) -> bool {
        self.pending[self.bank] & !self.masks[self.bank] != 0
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        let i = usize::from(o >= 0x40);
        match o {
            0x28 | 0x48 => self.half(i).place(self.masks[i]),
            0x2c | 0x4c => self.half(i).place(self.pending[i]),
            0x30 | 0x50 => self.half(i).place(self.pending[i] & !self.masks[i]),
            0x80..0xc0 => self.data[(o - 0x80) / 4],
            _ => 0,
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        let i = usize::from(o >= 0x40);
        let mask = self.half(i).extract(v);
        match o {
            0x20 | 0x40 => {
                self.pending[i] |= mask;
                if self.echo && i != self.bank {
                    let flags = self.drain();
                    self.raise(flags);
                }
            }
            0x24 | 0x44 => self.pending[i] &= !mask,
            0x28 | 0x48 => self.masks[i] = mask,
            0x80..0xc0 => self.data[(o - 0x80) / 4] = v,
            _ => {}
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
        self.presence.is_present() && (self.irq())
    }
}
