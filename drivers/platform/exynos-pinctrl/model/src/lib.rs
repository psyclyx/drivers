//! Zuma Pro bank window with external levels and interrupt delivery.
#![forbid(unsafe_code)]
use exynos_pinctrl::{
    Group, Pin,
    regs::{CON, DAT, ECON, EMASK, EPEND, SVC},
};
use gpio::Trigger;
use hw::Reg;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Register-bank selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Mapped port.
    pub group: Group,
}
/// Asynchronous pin activity.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Drop the next write to this byte offset.
    Ignore(Reg<u32>),
    /// Drive the wire.
    Input(Pin, bool),
    /// Latch a pending interrupt irrespective of the trigger.
    Pending(Pin),
}
/// One controller's pins and interrupt latches.
pub struct PinModel {
    group: Group,
    presence: Presence,
    ignore: Option<usize>,
    words: Box<[u32; 1024]>,
    levels: [u8; 18],
    latches: [u8; 18],
}
impl PinModel {
    /// GPIO input at reset with delivery masked.
    pub fn new(group: Group) -> Self {
        let mut words = Box::new([0; 1024]);
        for i in 0..group.bank_count() {
            words[EMASK.offset / 4 + i as usize] = 255;
        }
        Self {
            group,
            presence: Presence::new(4096),
            ignore: None,
            words,
            levels: [0; 18],
            latches: [0; 18],
        }
    }
    /// Build from a fixture configuration.
    pub fn with_config(cfg: ModelConfig) -> Self {
        Self::new(cfg.group)
    }
    /// Port selection.
    pub const fn config(&self) -> ModelConfig {
        ModelConfig { group: self.group }
    }
    /// External activity, including a stale pending edge.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Ignore(r) => self.ignore = Some(r.offset),
            Injection::Input(pin, level) => self.input(pin, level),
            Injection::Pending(pin) => {
                assert_eq!(pin.group(), self.group);
                self.words[EPEND.offset / 4 + usize::from(pin.bank())] |= 1 << pin.bit();
            }
        }
    }
    /// Drop power to a switchable GPIO island and reset its interrupt
    /// masks. External levels and always-on state survive.
    pub fn power_cycle(&mut self) {
        if self.group.has_sleep() {
            self.words.fill(0);
            self.latches.fill(0);
            for i in 0..usize::from(self.group.bank_count()) {
                self.words[EMASK.at(i, 4).offset / 4] = 255;
                self.refresh(i);
            }
        }
    }
    /// Remove the controller.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Read the backing store.
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    /// Set a stable external level, after any filter delay.
    pub fn input(&mut self, p: Pin, high: bool) {
        assert_eq!(self.group, p.group());
        let i = usize::from(p.bank());
        self.levels[i] = (self.levels[i] & !(1 << p.bit())) | (u8::from(high) << p.bit());
        self.refresh(i);
    }
    fn refresh(&mut self, i: usize) {
        let mode = self.reg(CON.at(i, 32));
        let dat = DAT.at(i, 32).offset / 4;
        let old = self.words[dat];
        let sense = self.reg(ECON.at(i, 4));
        for bit in 0..8 {
            let function = mode >> (4 * bit) & 15;
            let source = if function == 1 {
                self.latches[i]
            } else {
                self.levels[i]
            };
            let mask = 1 << bit;
            let next = u32::from(source) & mask;
            self.words[dat] = (self.words[dat] & !mask) | next;
            if function != 15 {
                continue;
            }
            let trigger = match sense >> (4 * bit) & 15 {
                0 => Trigger::Low,
                1 => Trigger::High,
                2 => Trigger::Falling,
                3 => Trigger::Rising,
                4 => Trigger::Both,
                _ => continue,
            };
            if trigger.asserted(old & mask != 0, next != 0) {
                self.words[EPEND.offset / 4 + i] |= mask;
            }
        }
    }
    fn pending(&self, svc: bool) -> u32 {
        for i in 0..usize::from(self.group.bank_count()) {
            if svc && self.group.pin(i as u8, 0).is_ok_and(Pin::wake_bank) {
                continue;
            }
            let active = self.reg(EPEND.at(i, 4)) & !self.reg(EMASK.at(i, 4));
            if active != 0 {
                return ((i as u32 + 1) << 3) | active.trailing_zeros();
            }
        }
        0
    }
}
impl DwordRegs for PinModel {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == SVC.offset {
            self.pending(true)
        } else {
            self.words[o / 4]
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        let i = if o < ECON.offset {
            o / 32
        } else {
            (o & 255) / 4
        };
        if (EPEND.offset..SVC.offset).contains(&o) {
            self.words[o / 4] &= !v;
        } else if o < ECON.offset && o % 32 == DAT.offset && i < 18 {
            self.latches[i] = v as u8;
        } else {
            self.words[o / 4] = v;
        }
        if i < usize::from(self.group.bank_count()) {
            self.refresh(i);
        }
    }
}
impl Device for PinModel {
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
        self.presence.is_present() && (self.pending(false) != 0)
    }
}
