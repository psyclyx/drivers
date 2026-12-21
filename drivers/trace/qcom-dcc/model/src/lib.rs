//! DCC v2 model. The interpreter reads only explicitly supplied
//! simulated peripheral counters. No host memory is mapped into DCC.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::us};
use qcom_dcc::{
    Bus, Config,
    regs::{self, compact, extended},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Simulated SRAM mapping begins after the control aperture.
pub const RAM: usize = 0x1000;

/// Independent hardware identity and partition placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Compact devices always expose eight lists.
    pub extended: bool,
    /// Reported count in the extended layout.
    pub lists: u8,
    /// Advertise a transaction watchdog.
    pub timer: bool,
    /// Mapped slice base in bytes.
    pub offset: u32,
    /// Mapped slice length in words.
    pub words: u16,
    /// Response latency seen by the idle poll.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            extended: true,
            lists: 8,
            timer: true,
            offset: 0x400,
            words: 1024,
            latency: us(2),
        }
    }
}
impl ModelConfig {
    /// Host settings for this slice.
    pub fn host(self) -> Config {
        Config::linux(self.offset, u32::from(self.words) * 4)
    }
}
/// Failure and ownership control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Hold the shared engine busy.
    Busy(bool),
    /// Silently drop the next write to one modeled offset.
    Drop(usize),
    /// Set or clear a lock as another owner.
    Lock(u8, bool),
    /// Inject a bus exception on a slot.
    Bus(u8, u32),
}

/// A register aperture with a separate SRAM and two peripheral fabrics.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    ctl: [u32; RAM / 4],
    ram: Vec<u32>,
    counters: BTreeMap<(bool, u32), u32>,
    busy_until: Instant,
    busy: bool,
    skip: Option<usize>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Power-on, all lists free.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut ctl = [0; RAM / 4];
        ctl[extended::DCC_HW_VERSION.offset / 4] = 0x20000;
        ctl[extended::DCC_HW_INFO.offset / 4] = if cfg.extended {
            63 | (u32::from(cfg.timer) << 7)
        } else {
            7
        };
        if cfg.extended {
            ctl[extended::DCC_LL_NUM_INFO.offset / 4] = u32::from(cfg.lists);
        }
        Self {
            presence: Presence::new(RAM + usize::from(cfg.words) * 4),
            cfg,
            ctl,
            ram: vec![0; usize::from(cfg.words)],
            counters: BTreeMap::new(),
            busy_until: Instant::ZERO,
            busy: false,
            skip: None,
        }
    }
    /// Original device configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Register a simulated peripheral counter value at a byte address.
    pub fn counter(&mut self, bus: Bus, reg: u32, value: u32) {
        self.counters.insert((bus == Bus::Apb, reg), value);
    }
    /// Simulated SRAM for readback checks.
    pub fn ram(&self) -> &[u32] {
        &self.ram
    }
    /// Inject device-side state.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Busy(v) => self.busy = v,
            Fault::Drop(o) => self.skip = Some(o),
            Fault::Lock(id, v) => self.set(id, extended::DCC_LL_LOCK.offset, u32::from(v)),
            Fault::Bus(id, v) => self.set(id, extended::DCC_LL_BUS_ACCESS_STATUS.offset, v),
        }
    }
    /// Remove both apertures.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn offset(&self, id: u8, reg: usize) -> usize {
        let gap = if self.cfg.extended {
            0
        } else if reg >= 0x44 {
            0x14
        } else {
            0x10
        };
        usize::from(id) * regs::STRIDE + reg - gap
    }
    fn get(&self, id: u8, reg: usize) -> u32 {
        let idx = self.offset(id, reg) / 4;
        self.ctl.get(idx).copied().unwrap_or(u32::MAX)
    }
    fn set(&mut self, id: u8, reg: usize, v: u32) {
        let idx = self.offset(id, reg) / 4;
        if let Some(w) = self.ctl.get_mut(idx) {
            *w = v;
        }
    }
    fn run(&mut self, id: u8) -> Option<()> {
        let off = self.cfg.offset / 4;
        let first = self
            .get(id, extended::DCC_LL_BASE.offset)
            .checked_sub(off)? as usize;
        let data = self
            .get(id, extended::DCC_FD_BASE.offset)
            .checked_sub(off)? as usize;
        let mut dest = data;
        let mut bus = false;
        let mut cursor = None;
        for pc in first..data {
            let instr = *self.ram.get(pc)?;
            match instr >> 30 {
                0 if instr & (1 << 28) == 0 => {
                    bus = instr & (1 << 29) != 0;
                    cursor = Some((instr & 0x0fff_ffff) << 4);
                }
                3 if instr == 0xc000_0000 => return (pc + 1 == data).then_some(()),
                3 => {
                    for shift in [0, 15] {
                        let link = instr >> shift;
                        let n = (link >> 8) & 127;
                        if n == 0 {
                            break;
                        }
                        let start = cursor?.checked_add((link & 255) * 4)?;
                        for k in 0..n {
                            let addr = start.checked_add(k * 4)?;
                            *self.ram.get_mut(dest)? = *self.counters.get(&(bus, addr))?;
                            dest += 1;
                            cursor = Some(addr);
                        }
                    }
                }
                _ => return None,
            }
        }
        None
    }
    fn trigger(&mut self, id: u8, now: Instant) {
        if self.get(id, extended::DCC_LL_LOCK.offset) != 1 {
            return;
        }
        self.busy_until = now + self.cfg.latency;
        if self.run(id).is_none() {
            self.set(id, extended::DCC_LL_BUS_ACCESS_STATUS.offset, 1);
        }
        self.set(id, extended::DCC_LL_INT_STATUS.offset, 1);
    }
    /// Deliver an external edge to every list selecting that input.
    pub fn edge(&mut self, cti: bool, now: Instant) {
        if !self.presence.is_present() {
            return;
        }
        let n = if self.cfg.extended {
            self.cfg.lists.min(32)
        } else {
            8
        };
        for id in 0..n {
            let cfg = self.get(id, extended::DCC_LL_CFG.offset);
            if cfg & regs::TRIGGER != 0 && (cfg & regs::CTI != 0) == cti {
                self.trigger(id, now);
            }
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        let status = if self.cfg.extended {
            extended::DCC_STATUS
        } else {
            compact::DCC_STATUS
        };
        if o == status.offset {
            return if self.busy || cx.now() < self.busy_until {
                3
            } else {
                0
            };
        }
        if o >= RAM {
            self.ram[(o - RAM) / 4]
        } else {
            self.ctl[o / 4]
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.skip == Some(o) {
            self.skip = None;
            return;
        }
        if o >= RAM {
            self.ram[(o - RAM) / 4] = v;
            return;
        }
        let id = (o / regs::STRIDE) as u8;
        if o == self.offset(id, extended::DCC_LL_LOCK.offset) {
            self.ctl[o / 4] = v & 1;
        } else if self.get(id, extended::DCC_LL_LOCK.offset) == 1 {
            if o == self.offset(id, extended::DCC_LL_SW_TRIGGER.offset) {
                if v & 1 != 0 {
                    self.trigger(id, cx.now());
                }
            } else if o == self.offset(id, extended::DCC_LL_BUS_ACCESS_STATUS.offset)
                || o == self.offset(id, extended::DCC_LL_INT_STATUS.offset)
            {
                self.ctl[o / 4] &= !v;
            } else {
                self.ctl[o / 4] = v;
            }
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
