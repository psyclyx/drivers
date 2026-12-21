//! STM control page and byte-addressed stimulus aperture.
#![forbid(unsafe_code)]
use coresight_model::{Management, ModelConfig as ManagementConfig};
use coresight_stm::{
    Packet, Port, Timing,
    regs::{BUSY, STMHEBSR, STMHEER, STMHEMCR, STMHETER, STMSPER, STMSPFEAT2R, STMTCSR},
};
use hw::{AmbaId, Reg};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Model-only offset of the independent stimulus aperture.
pub const STIMULUS: usize = 4096;
/// STM reset identity and output behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// CoreSight identity.
    pub management: ManagementConfig,
    /// Native 64-bit transfers.
    pub wide: bool,
    /// Number of polls before draining the disabled source.
    pub busy_reads: u8,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            management: ManagementConfig {
                pid: AmbaId(0x000b_b962),
                kind: 0x63,
                ..ManagementConfig::default()
            },
            wide: true,
            busy_reads: 2,
        }
    }
}
/// Accepted stimulus transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stimulus {
    /// Channel and timing decoded from the address.
    pub port: Port,
    /// Packet flags decoded from the low byte.
    pub packet: Packet,
    /// Actual bus width.
    pub width: Width,
    /// Payload in the low bits.
    pub value: u64,
}

/// Hardware event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Disturb a shared register.
    Management(coresight_model::Fault),
    /// Prevent queued packets from draining.
    Stuck(bool),
    /// Ignore one selected write.
    Ignore(usize),
    /// Leave global enable set.
    Busy,
}

/// One STM with a separate stimulus window at [`STIMULUS`].
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// Lock and claim state.
    pub block: Management,
    regs: [u32; 944],
    remaining: u8,
    stuck: bool,
    ignore: Option<usize>,
    /// Trace records accepted at the port aperture.
    pub trace: Vec<Stimulus>,
    /// Hardware event bank and masked events.
    pub events: Vec<(u32, u32)>,
}
impl Model {
    /// Construct an idle STM.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 944];
        regs[STMSPFEAT2R.offset / 4] = u32::from(cfg.wide) << 12;
        let ports = match cfg.management.devid[0] & 0x1ffff {
            0 => 32,
            n => n.min(65536),
        };
        Self {
            presence: Presence::new(STIMULUS + ports as usize * 256),
            cfg,
            block: Management::new(cfg.management),
            regs,
            remaining: 0,
            stuck: false,
            ignore: None,
            trace: vec![],
            events: vec![],
        }
    }
    /// Configuration supplied to the constructor.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Disturb control state or drain progress.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Management(e) => self.block.inject(e),
            Fault::Stuck(on) => self.stuck = on,
            Fault::Ignore(off) => self.ignore = Some(off),
            Fault::Busy => self.regs[STMTCSR.offset / 4] |= 1,
        }
    }
    /// Remove both apertures.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Side-effect-free read of a control register.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs.get(r.offset / 4).copied().unwrap_or(0)
    }
    /// Inject hardware events. Return the subset wired as triggers.
    pub fn hardware(&mut self, bank: u32, events: u32) -> u32 {
        if !self.presence.is_present()
            || self.word(STMTCSR) & 1 == 0
            || self.word(STMHEMCR) & 1 == 0
            || self.word(STMHEBSR) != bank
        {
            return 0;
        }
        let enabled = events & self.word(STMHEER);
        if enabled != 0 {
            self.events.push((bank, enabled));
        }
        enabled & self.word(STMHETER)
    }
    fn send(&mut self, off: usize, width: Width, v: u64) {
        let channel = (off >> 8) as u16;
        if self.word(STMTCSR) & 1 == 0
            || self.word(STMSPER) & (1 << (channel & 31)) == 0
            || off & 7 != 0
            || width == Width::W64 && !self.cfg.wide
        {
            return;
        }
        let timestamped = off & 8 == 0;
        let timing = if off & 128 == 0 {
            Timing::Guaranteed
        } else {
            Timing::Invariant
        };
        let packet = match off & 0x70 {
            0 | 0x10 => Packet::Data {
                timestamped,
                marked: off & 16 == 0,
            },
            0x60 => Packet::Flag { timestamped },
            0x70 => Packet::Trigger { timestamped },
            _ => return,
        };
        self.trace.push(Stimulus {
            port: Port { channel, timing },
            packet,
            width,
            value: v & width.mask(),
        });
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if let Some(v) = self.block.read(o) {
            return v;
        }
        if o == STMTCSR.offset && self.remaining != 0 {
            if !self.stuck {
                self.remaining -= 1;
            }
            return self.word(STMTCSR) | BUSY;
        }
        self.regs.get(o / 4).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.block.write(o, v) {
            return;
        }
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        if o == STMTCSR.offset {
            if self.word(STMTCSR) & 1 != 0 && v & 1 == 0 {
                self.remaining = self.cfg.busy_reads;
            }
            self.regs[o / 4] = v & !BUSY;
        } else if let Some(r) = self.regs.get_mut(o / 4) {
            *r = v;
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if o >= STIMULUS {
            return w.mask();
        }
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if !self.presence.accepts(o, w) {
            return;
        }
        if o >= STIMULUS {
            self.send(o - STIMULUS, w, v);
        } else {
            self.write_dwords(cx, o, w, v);
        }
    }
}
