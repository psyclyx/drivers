//! MAX77779 targets for an I²C model. No firmware or pack data required.
#![forbid(unsafe_code)]
pub mod firmware;
use i2c::Addr;
use i2c_model::{Indexed, Registers, TargetBus};
use max77779::{Config, Input, Limits, Model, gauge::Learned};

/// Main PMIC fixture.
pub const PMIC: Config = Config {
    addr: Addr::new(0x66),
    enabled: 0x26,
};
/// Fuel-gauge target.
pub const FG: Addr = Addr::new(0x36);
/// Fuel gauge parameter shadow.
pub const NV: Addr = Addr::new(0x37);
/// Scratch target.
pub const SP: Addr = Addr::new(0x60);
/// Battery voltage and current target.
pub const VI: Addr = Addr::new(0x28);
/// Charger target.
pub const CHG: Addr = Addr::new(0x69);
/// Synthetic operating point.
pub const LIMITS: Limits = Limits {
    input: Input::Wired,
    input_ua: 500_000,
    charge_ua: 400_000,
    voltage_uv: 4_100_000,
};
/// Synthetic settings using different routes and debounce for each channel.
pub const DETECTORS: max77779::droop::Detectors = {
    use max77779::droop::{Debounce, Detectors, Limit, Oilo, Uvlo};
    let first = Oilo {
        limit: Limit {
            base_ma: 3700,
            ma: 6100,
            open: 2,
        },
        battery: Debounce {
            detect: 4,
            release: 5,
        },
        interrupt: Debounce {
            detect: 6,
            release: 7,
        },
        line1: false,
        line2: true,
    };
    Detectors {
        voltage: [
            Uvlo {
                mv: 3000,
                hysteresis: 1,
                fast: false,
                release: 3,
                line: true,
            },
            Uvlo {
                mv: 2750,
                hysteresis: 2,
                fast: true,
                release: 0,
                line: false,
            },
        ],
        current: [
            first,
            Oilo {
                limit: Limit {
                    base_ma: 4000,
                    ma: 7200,
                    open: 5,
                },
                battery: first.interrupt,
                interrupt: first.battery,
                line1: true,
                line2: false,
            },
        ],
    }
};
/// Synthetic seed values for programming tests.
pub fn pack() -> Model {
    Model {
        ocv: core::array::from_fn(|i| 0x1020 + i as u16 * 3),
        learned: Learned {
            residual: [1, 2, 3, 4],
            rcomp0: 0x59,
            tempco: 0x2469,
            full_nom: 1987,
            full_rep: 1950,
            cycles: 125,
        },
        design: 2000,
        dpacc: 0xc80,
        termination: 100,
        empty: 0xa301,
        learn: 0x40,
        relax: 0x6821,
        config: 0xe0,
        config2: 0x10,
        full_soc: 0x5f00,
        misc: 0x246,
        therm: 0x98,
        nv: 0x955,
        filter: 20,
    }
}
/// Startup conditions.
#[derive(Debug, Default, Clone, Copy)]
pub struct ModelConfig {
    /// Receiver firmware needs a battery model.
    pub por: bool,
    /// Initial top-level pending bits.
    pub pending: u8,
    /// Initial GPIO IRQ bits.
    pub gpio: u8,
}
impl ModelConfig {
    /// Attach the independent function targets.
    pub fn bus(self) -> TargetBus {
        TargetBus::new()
            .with(PMIC.addr, Indexed::new(Bytes::main(self)))
            .with(CHG, Indexed::new(Bytes::charger()))
            .with(FG, Indexed::new(Words::gauge(self.por)))
            .with(NV, Indexed::new(Words::shadow()))
            .with(VI, Indexed::new(Monitor::default()))
            .with(SP, Indexed::new(Memory::default()))
    }
}
/// Bus target type for the two byte banks.
pub type ByteBank = Indexed<Bytes>;

/// Connect child outputs to the sticky parent status in [`ModelConfig::bus`].
/// Sample at each level change and again after a parent acknowledgement.
/// SGPIO and the droop comparators are already part of the main target.
pub fn intb(bus: &mut TargetBus) -> bool {
    let mut status = 0;
    for (addr, wire) in [(FG, 1), (CHG, 2), (VI, 4)] {
        status |= u8::from(bus.irq_asserted(addr)) << wire;
    }
    if let Some(parent) = bus.target_mut::<ByteBank>(PMIC.addr) {
        parent.device.reg[0x22] |= status;
        parent.device.irq_asserted()
    } else {
        false
    }
}

/// Bus target type for the two word banks.
pub type WordBank = Indexed<Words, 2>;
/// Register model for PMIC or charger.
pub struct Bytes {
    /// Registers and live input fields.
    pub reg: [u8; 256],
    /// Write log.
    pub writes: Vec<(u8, u8)>,
    charger: bool,
    pads: [Option<bool>; 8],
    discard: Option<u8>,
}
impl Bytes {
    fn main(cfg: ModelConfig) -> Self {
        let mut reg = [0; 256];
        reg[..3].copy_from_slice(&[0x79, 2, 0x32]);
        reg[0x62..=0x63].copy_from_slice(&[3, 8]);
        reg[0x22] = cfg.pending;
        reg[0x24] = 0xff;
        reg[0x27] = 0xff;
        reg[0xe8] = cfg.gpio;
        Self {
            reg,
            writes: Vec::new(),
            charger: false,
            pads: [None; 8],
            discard: None,
        }
    }
    fn charger() -> Self {
        let mut reg = [0; 256];
        reg[0xb6..=0xb8].copy_from_slice(&[0xff, 0xf0, 0x18]);
        reg[0xbc] = 4;
        reg[0xc8] = 0x88;
        Self {
            reg,
            writes: Vec::new(),
            charger: true,
            pads: [None; 8],
            discard: None,
        }
    }
    /// Drive one debounced SGPIO input and latch a selected edge. The
    /// external drive persists across input reconfiguration.
    pub fn pad(&mut self, pin: max77779::Pin, high: bool) {
        self.drive(pin, Some(high));
    }
    /// Stop driving an input. An internal pull-up makes a released line
    /// high. Unbiased floating inputs default low in this model.
    pub fn release_pad(&mut self, pin: max77779::Pin) {
        self.drive(pin, None);
    }
    fn drive(&mut self, pin: max77779::Pin, value: Option<bool>) {
        assert!(!self.charger);
        let i = pin.bit().trailing_zeros() as usize;
        assert_eq!(self.reg[0xed + i] & 0x0c, 4);
        self.pads[i] = value;
        self.sample_pad(i, true);
    }
    fn sample_pad(&mut self, i: usize, notify: bool) {
        let mask = 1 << i;
        let high = self.pads[i].unwrap_or(self.reg[0xe9] & mask != 0 && self.reg[0xea] & mask == 0);
        let cfg = &mut self.reg[0xed + i];
        if *cfg & 0x0c != 4 {
            return;
        }
        let old = (*cfg & 1) != 0;
        *cfg = *cfg & !1 | u8::from(high);
        if notify && old != high && *cfg & (if high { 0x80 } else { 0x40 }) != 0 {
            self.reg[0xe8] |= mask;
            self.reg[0x22] |= 1 << 5;
        }
    }
    /// Latch simultaneous OILO1, OILO2, UVLO1 and UVLO2 events.
    pub fn droop(&mut self, events: [bool; 4]) {
        assert!(!self.charger);
        for (i, (fire, mask)) in events.into_iter().zip([0x20, 0x10, 0x80, 0x40]).enumerate() {
            if fire {
                self.reg[0x23] |= mask;
                if self.reg[0x30] & 1 != 0 {
                    let n = self.reg[0x35 + i].saturating_add(1);
                    self.reg[0x35 + i] = n;
                    if n == self.reg[0x31 + i] {
                        self.reg[0x23] |= mask >> 4;
                    }
                }
            }
        }
        self.route_droop();
    }
    fn route_droop(&mut self) {
        if self.reg[0x23] & !self.reg[0x27] != 0 {
            self.reg[0x22] |= 1 << 6;
        }
    }
    /// One simultaneous ADC snapshot. Only latch INLIM on a change.
    pub fn supply(&mut self, usb: [u16; 2], wireless: [u16; 2], limited: bool) {
        assert!(self.charger);
        for (dst, v) in self.reg[..8]
            .as_chunks_mut::<2>()
            .0
            .iter_mut()
            .zip(usb.into_iter().chain(wireless))
        {
            *dst = v.to_le_bytes();
        }
        if limited == (self.reg[0xb6] & 4 != 0) {
            self.reg[0xb6] ^= 4;
            self.reg[0xb0] |= 4;
        }
    }
    /// Change a charger input validity indication. Latch the edge
    /// independently of its interrupt mask.
    pub fn input(&mut self, input: Input, valid: bool) {
        assert!(self.charger);
        let (ok, shift) = match input {
            Input::Wired => (0x40, 5),
            Input::Wireless => (0x20, 3),
        };
        self.reg[0xb7] = (self.reg[0xb7] & !(3 << shift)) | (u8::from(valid) << (shift + 1));
        if (self.reg[0xb6] & ok != 0) != valid {
            self.reg[0xb6] ^= ok;
            self.reg[0xb0] |= ok;
        }
    }
    /// Complete a simulated charge. Watchdog servicing does not end DONE.
    pub fn finish_charge(&mut self) {
        assert!(self.charger && matches!(self.reg[0xbc] & 15, 5 | 13 | 15));
        self.reg[0xb8] = (self.reg[0xb8] & 0xf0) | 4;
        self.reg[0xb1] |= 1;
    }
    /// Drive charge current into the overcurrent comparator model.
    pub fn current(&mut self, ua: u32) {
        assert!(self.charger);
        let threshold =
            |r: usize| u32::from(u16::from_le_bytes([self.reg[r], self.reg[r + 1]])) * 500;
        let enabled = self.reg[0x20] & 1 != 0;
        let warning = enabled && ua >= threshold(0x22);
        let alert = enabled && ua >= threshold(0x24);
        self.reg[0x20] = (self.reg[0x20] & 0x3f) | u8::from(warning) << 6 | u8::from(alert) << 7;
        self.reg[0xb1] |= u8::from(warning) << 4 | u8::from(alert) << 5;
    }
    /// Discard the next write to this location.
    pub fn ignore_next(&mut self, reg: u8) {
        self.discard = Some(reg);
    }
}
impl Registers<1> for Bytes {
    fn read(&mut self, r: u8) -> [u8; 1] {
        let slot = &mut self.reg[usize::from(r)];
        if !self.charger && (0x35..=0x38).contains(&r) {
            [core::mem::take(slot)]
        } else {
            [*slot]
        }
    }
    fn write(&mut self, r: u8, [v]: [u8; 1]) -> bool {
        self.writes.push((r, v));
        if self.discard == Some(r) {
            self.discard = None;
            return true;
        }
        let i = usize::from(r);
        match (self.charger, r) {
            (false, 0x22 | 0x23 | 0xe8) | (true, 0xb0 | 0xb1) => self.reg[i] &= !v,
            (true, 0xbd | 0xbf | 0xc3..=0xc4 | 0xc9..=0xd9) if self.reg[0xc2] & 0x0c != 0x0c => {
                return false;
            }
            (true, 0x20) => self.reg[i] = (self.reg[i] & 0xc0) | (v & 0x3f),
            (true, 0xbc) => {
                if self.reg[i] & 0xf != v & 0xf {
                    self.reg[0xb8] =
                        (self.reg[0xb8] & 0xf0) | if matches!(v & 15, 5 | 13 | 15) { 1 } else { 8 };
                }
                self.reg[i] = v & 0x3f;
            }
            _ => self.reg[i] = v,
        }
        if !self.charger {
            if matches!(r, 0x22 | 0x23 | 0x27) {
                self.route_droop();
            }
            match r {
                // Unacknowledged SGPIO causes keep the parent asserted.
                0x22 if self.reg[0xe8] != 0 => self.reg[0x22] |= 1 << 5,
                0xe9 | 0xea => {
                    for pin in 0..8 {
                        self.sample_pad(pin, true);
                    }
                }
                0xed..=0xf4 => self.sample_pad(i - 0xed, false),
                _ => {}
            }
        }
        true
    }
    fn irq_asserted(&self) -> bool {
        if self.charger {
            self.reg[0xb0] & !self.reg[0xb3] != 0 || self.reg[0xb1] & !self.reg[0xb4] != 0
        } else {
            self.reg[0x22] & !self.reg[0x24] != 0
        }
    }
}
/// Gauge fault injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Hold DNR asserted.
    Busy,
    /// NAK a single register write.
    Reject(u8),
    /// Acknowledge a single write without changing the gauge register.
    Ignore(u8),
    /// Flip one OCV word during verification.
    Corrupt,
    /// Keep the model loading bit set.
    Loading,
    /// Leave POR latched.
    Reset,
    /// Remove the battery at a QH read.
    Remove,
}
/// Stateful 16-bit gauge or nonvolatile shadow.
pub struct Words {
    /// Little-endian register values in host order.
    pub reg: [u16; 256],
    /// Number of accepted user lock transitions.
    pub locks: u32,
    shadow: bool,
    latch: Option<u16>,
    now: hw::Instant,
    delay: core::time::Duration,
    alarm_until: hw::Instant,
    fault: Option<Fault>,
}
impl Words {
    /// Drive the live battery status and latch insertion or removal.
    pub fn battery(&mut self, present: bool) {
        use max77779::ctrl::alarm::Alerts;
        assert!(!self.shadow);
        let absent = Alerts::ABSENT.0;
        if present == (self.reg[0] & absent == 0) {
            return;
        }
        let edge = if present {
            Alerts::INSERTED
        } else {
            Alerts::REMOVED
        };
        for r in [0, 0xe0] {
            let status = &mut self.reg[r];
            *status = (*status & !absent) | edge.0 | if present { 0 } else { absent };
        }
    }
    /// Model the ALRM1 release time following a gauge acknowledgement.
    pub fn stretch_alarm(&mut self, delay: core::time::Duration) {
        self.delay = delay;
    }
    fn shadow() -> Self {
        let mut reg = [0; 256];
        reg[0x9e] = 0x8001;
        Self {
            reg,
            shadow: true,
            latch: None,
            now: hw::Instant::ZERO,
            delay: core::time::Duration::ZERO,
            alarm_until: hw::Instant::ZERO,
            fault: None,
            locks: 0,
        }
    }
    fn gauge(por: bool) -> Self {
        let mut bank = Self::shadow();
        bank.shadow = false;
        let r = &mut bank.reg;
        r[0] = if por { 2 } else { 0 };
        r[0xe0] = r[0];
        r[2] = 0x901;
        r[6] = 1250;
        r[7] = 0x3e80;
        r[0x10] = 2000;
        r[0x11] = 240;
        r[0x17..=0x1d].copy_from_slice(&[56, 2000, 50_000, 51_200, 0xfd80, 0xff80, 0xffc0]);
        r[0x20] = 0xffff;
        r[0x23] = 1987;
        r[0x26] = 1260;
        r[0x37] = 52_000;
        r[0x40] = 0x82;
        r[0x4d] = 65532;
        r[0xff] = 0x10e;
        bank
    }
    /// Select a fault until cleared. Write refusal consumes itself.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
}
impl Registers<2> for Words {
    fn read(&mut self, r: u8) -> [u8; 2] {
        let mut v = self.reg[usize::from(r)];
        match (self.fault, r) {
            (Some(Fault::Busy), 0x3d) => v |= 1,
            (Some(Fault::Corrupt), 0x9c) => v ^= 1,
            (Some(Fault::Remove), 0x4d) => self.battery(false),
            _ => {}
        }
        v.to_le_bytes()
    }
    fn write(&mut self, r: u8, bytes: [u8; 2]) -> bool {
        if self.fault == Some(Fault::Ignore(r)) {
            self.fault = None;
            return true;
        }
        if self.fault == Some(Fault::Reject(r)) {
            self.fault = None;
            return false;
        }
        let mut v = u16::from_le_bytes(bytes);
        if !self.shadow {
            if r == 0xff {
                if self.latch == Some(v) {
                    self.locks += 1;
                    self.reg[0xff] = v;
                    self.latch = None;
                } else {
                    self.latch = Some(v);
                }
                return true;
            }
            let lock = if r >= 0xe0 { 8 } else { 4 };
            if self.reg[0xff] & lock != 0 {
                return false;
            }
            if r == 0xe0 {
                if self.reg[0xe0] & !self.reg[0xe1] & v != 0 {
                    self.alarm_until = self.now + self.delay;
                }
                if self.fault == Some(Fault::Reset) {
                    v &= !2;
                }
                self.reg[0] &= !v;
                self.reg[0xe0] &= !v;
                return true;
            }
            if r == 0xab && v & 0x8000 != 0 && self.fault != Some(Fault::Loading) {
                v &= 0x7fff;
            }
        }
        self.reg[usize::from(r)] = v;
        true
    }
    fn irq_asserted(&self) -> bool {
        !self.shadow && (self.now < self.alarm_until || self.reg[0xe0] & !self.reg[0xe1] != 0)
    }
    fn tick(&mut self, now: hw::Instant) -> Option<hw::Instant> {
        self.now = now;
        (now < self.alarm_until).then_some(self.alarm_until)
    }
}
/// Paged scratchpad.
pub struct Memory {
    data: [u16; 512],
    page: u8,
}
impl Default for Memory {
    fn default() -> Self {
        Self {
            data: [0x55aa; 512],
            page: 0,
        }
    }
}
impl Registers<2> for Memory {
    fn read(&mut self, r: u8) -> [u8; 2] {
        if r < 0x80 {
            return [self.page, 0];
        }
        self.data[usize::from(self.page) * 128 + usize::from(r & 127)].to_le_bytes()
    }
    fn write(&mut self, r: u8, b: [u8; 2]) -> bool {
        match r {
            0x70 if b[0] < 4 && b[1] == 0 => self.page = b[0],
            0x80..=0xff => {
                self.data[usize::from(self.page) * 128 + usize::from(r & 127)] =
                    u16::from_le_bytes(b);
            }
            _ => return false,
        }
        true
    }
}

/// Monitor with a ring of 496 words and a sample-ready latch.
/// One capture freezes the ring until another trigger is armed.
pub struct Monitor {
    /// First readable word of the completed burst.
    pub first: u16,
    /// Result register with count and trigger reason.
    pub result: u16,
    /// Hardware trigger mask.
    pub triggers: u16,
    /// Measurement RAM, indexed by word.
    pub words: [u16; 496],
    /// CTRL start writes accepted.
    pub starts: usize,
    cfg: u16,
    page: u16,
    masked: bool,
    armed: bool,
    ready: bool,
    discard: Option<u8>,
}
impl Default for Monitor {
    fn default() -> Self {
        Self {
            first: 126,
            result: 0,
            triggers: 0,
            words: core::array::from_fn(|i| i as u16),
            starts: 0,
            cfg: 0,
            page: 0,
            masked: true,
            armed: false,
            ready: false,
            discard: None,
        }
    }
}
impl Monitor {
    /// Apply a stimulus in logical trigger order, independently of INTB.
    pub fn fire(&mut self, reason: u8) -> bool {
        if !self.armed || self.ready || reason > 12 {
            return false;
        }
        let shift = if reason < 7 { reason } else { reason + 1 };
        if self.triggers & (1 << shift) == 0 {
            return false;
        }
        self.result = (u16::from(reason) << 9) | (self.cfg & 0xff);
        self.ready = true;
        self.armed = false;
        true
    }
    /// Sample-ready independent of interrupt masking.
    pub const fn latched(&self) -> bool {
        self.ready
    }
    /// Acknowledge but drop the next write at this address.
    pub fn ignore_next(&mut self, r: u8) {
        self.discard = Some(r);
    }
}
impl Registers<2> for Monitor {
    fn read(&mut self, r: u8) -> [u8; 2] {
        let value = match r {
            0 => u16::from(self.ready),
            1 => u16::from(self.masked),
            0x10 => u16::from(self.armed),
            0x60 => self.cfg,
            0x62 => self.triggers,
            0x6d => self.result,
            0x6f => self.first,
            0x70 => self.page,
            0x80..=0xff => self
                .words
                .get(usize::from(self.page) * 128 + usize::from(r - 128))
                .copied()
                .unwrap_or(u16::MAX),
            _ => 0,
        };
        value.to_le_bytes()
    }
    fn write(&mut self, r: u8, b: [u8; 2]) -> bool {
        if self.discard == Some(r) {
            self.discard = None;
            return true;
        }
        let v = u16::from_le_bytes(b);
        match r {
            0 if v & 1 != 0 => self.ready = false,
            1 => self.masked = v & 1 != 0,
            0x10 => {
                self.armed = v & 1 != 0;
                if self.armed {
                    self.starts += 1;
                    self.fire(0);
                }
            }
            0x60 => self.cfg = v,
            0x62 => self.triggers = v,
            0x70 if v < 4 => self.page = v,
            _ => return false,
        }
        true
    }
    fn irq_asserted(&self) -> bool {
        !self.masked && self.ready
    }
}
