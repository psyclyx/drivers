//! Traffic shaper registers, backpressure and virtual-channel timeouts.
#![forbid(unsafe_code)]
use exynos_bts::{
    Ip, Limits, Pair, Urgent,
    regs::{
        CON, RBLK_UPPER, RBLK_UPPER_BUSY, RBLK_UPPER_FULL, RBLK_UPPER_MAX, RCON, TIMEOUT_R0,
        TIMEOUT_W0, WBLK_UPPER, WBLK_UPPER_BUSY, WBLK_UPPER_FULL, WBLK_UPPER_MAX, WCON,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Core QoS mapping offset in the SCI fixture.
pub const CORE: usize = 0x80;
/// Sample priorities and asymmetric blocking limits.
pub const PROFILE: Ip = Ip {
    qos: Some(Pair { read: 10, write: 7 }),
    outstanding: Pair {
        read: 80,
        write: 42,
    },
    urgent: Urgent {
        enabled: true,
        external: true,
        threshold: Pair {
            read: 45,
            write: u8::MAX,
        },
    },
    blocking: Some(Pair {
        read: Limits {
            full: 2,
            busy: 4,
            max: [8, 16],
        },
        write: Limits::OPEN,
    }),
};
/// Modeled register layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bank {
    /// Peripheral initiator.
    Ip,
    /// Core thresholds.
    Trex,
    /// Processor interface.
    Sci,
    /// Memory scheduler.
    Smc,
    /// Maximum queue depths.
    Busc,
    /// Virtual channel table.
    Internal,
}

/// Physical register block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Register layout.
    pub bank: Bank,
    /// Register reset fill.
    pub reset: u32,
}

impl ModelConfig {
    /// All implemented fields start clear.
    pub const fn new(bank: Bank) -> Self {
        Self { bank, reset: 0 }
    }
}
/// Runtime changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Make one offset read-only.
    Lock(Option<usize>),
    /// Turn the aperture on or off, resetting registers at collapse.
    Power(bool),
}

/// Memory pressure inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pressure {
    /// No pressure.
    Normal,
    /// Queue busy.
    Busy,
    /// Queue full.
    Full,
    /// Scheduler threshold zero.
    Max0,
    /// Scheduler threshold one.
    Max1,
}

/// Read or write request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transfer {
    /// Operation direction.
    pub write: bool,
    /// Original AXI priority.
    pub priority: u8,
    /// Elapsed bus clocks.
    pub elapsed: u32,
    /// External urgency.
    pub external: bool,
    /// Scheduler input.
    pub pressure: Pressure,
}

/// Service assigned to a transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decision {
    /// Output AXI priority.
    pub priority: u8,
    /// Urgent service requested.
    pub urgent: bool,
    /// Effective outstanding limit.
    pub limit: u16,
}

/// A single hardware bank.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    powered: bool,
    words: [u32; 34],
    lock: Option<usize>,
    /// Successful register writes.
    pub writes: Vec<(usize, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::new(Bank::Ip))
    }
}
impl Model {
    /// Build one shaper.
    pub fn new(cfg: ModelConfig) -> Self {
        let bytes = match cfg.bank {
            Bank::Ip => 0x58,
            Bank::Trex => 0x2c,
            Bank::Sci => CORE + 8,
            Bank::Smc | Bank::Internal => 4,
            Bank::Busc => 8,
        };
        Self {
            cfg,
            presence: Presence::new(bytes),
            powered: true,
            words: [cfg.reset; 34],
            lock: None,
            writes: vec![],
        }
    }
    /// Hardware type and reset values.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove the MMIO target.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Apply a runtime event.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Lock(v) => self.lock = v,
            Injection::Power(on) => {
                self.powered = on;
                if !on {
                    self.words.fill(self.cfg.reset);
                }
            }
        }
    }
    /// Peek a register without bus traffic.
    pub fn peek(&self, r: hw::Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    /// Apply the threshold of one virtual channel to a prospective transfer.
    pub fn classify(&self, vc: u8, tx: Transfer) -> Option<Decision> {
        if self.cfg.bank != Bank::Ip || !self.powered || !self.presence.is_present() || vc >= 4 {
            return None;
        }
        let [ctrl, upper, full, busy, max, timeout] = if tx.write {
            [
                WCON,
                WBLK_UPPER,
                WBLK_UPPER_FULL,
                WBLK_UPPER_BUSY,
                WBLK_UPPER_MAX,
                TIMEOUT_W0,
            ]
        } else {
            [
                RCON,
                RBLK_UPPER,
                RBLK_UPPER_FULL,
                RBLK_UPPER_BUSY,
                RBLK_UPPER_MAX,
                TIMEOUT_R0,
            ]
        };
        let con = self.peek(CON);
        let side = self.peek(ctrl);
        let mut limit = self.peek(upper) as u16;
        if side & 1 != 0 {
            limit = limit.min(match tx.pressure {
                Pressure::Normal => u16::MAX,
                Pressure::Busy => self.peek(busy) as u16,
                Pressure::Full => self.peek(full) as u16,
                Pressure::Max0 => self.peek(max) as u16,
                Pressure::Max1 => (self.peek(max) >> 16) as u16,
            });
        }
        let priority = if con & 1 != 0 && side & 0x100 != 0 {
            (side >> 12) as u8 & 15
        } else {
            tx.priority & 15
        };
        let threshold = self.peek(timeout) >> (8 * vc) & 255;
        let urgent = (con & (1 << 23) != 0 && tx.elapsed >= threshold * 16)
            || (con & 128 != 0 && tx.external);
        Some(Decision {
            priority,
            urgent,
            limit,
        })
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if self.powered {
            self.words[o / 4]
        } else {
            u32::MAX
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, value: u32) {
        if self.powered && self.lock != Some(o) {
            self.writes.push((o, value));
            self.words[o / 4] = value;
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
