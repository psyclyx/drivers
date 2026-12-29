//! Standalone QPNP function pages for ideal SPMI and the arbiter.
#![forbid(unsafe_code)]
mod timer;
use hw::error::Kind;
use spmi::{Data, Peripheral};
use spmi_model::{Injection, Page as Registers, Target, TargetBus};
pub use timer::clock_pair;

/// PM6350 PON.
pub const PON: Peripheral = Peripheral::new(0, 8).unwrap();
/// Example PON settings.
pub const KEYS: qpnp::Config = qpnp::Config {
    page: PON,
    power_pull: true,
    resin_pull: true,
    debounce_us: 15625,
};
/// Nine GPIOs beginning at peripheral C0.
pub const BANK: qpnp::pins::Bank = qpnp::pins::Bank {
    first: Peripheral::new(0, 0xc0).unwrap(),
    count: 9,
};
/// PM6350 GPIO2.
pub const KEY: Peripheral = BANK.page(2).unwrap();
/// PMK8350 RTC.
pub const RTC: Peripheral = Peripheral::new(6, 0x61).unwrap();
/// PMK8350 comparator.
pub const ALARM: Peripheral = Peripheral::new(6, 0x62).unwrap();
/// PM7250B motor LDO.
pub const MOTOR: Peripheral = Peripheral::new(3, 0x53).unwrap();
/// PM6350 thermal sensor.
pub const THERMAL: Peripheral = Peripheral::new(0, 0x24).unwrap();
/// First PMK8350 SDAM.
pub const SDAM: Peripheral = Peripheral::new(6, 0x71).unwrap();
/// Second PMK8850 SDAM, with the restart reason and the voltage adjustment record.
pub const SDAM2: Peripheral = Peripheral::new(0, 0x71).unwrap();
/// Pages in the test fixture.
pub const PAGES: [Peripheral; 7] = [PON, KEY, RTC, ALARM, MOTOR, THERMAL, SDAM];

/// PMIC page initialization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Peripheral address in the fixture.
    pub addr: Peripheral,
    /// Thermal page subtype, 8 for Gen1, 9 for Gen2 or 0xc0 for Lite.
    pub thermal_type: u8,
    /// Digital major and minor revision.
    pub thermal_rev: u16,
}
impl ModelConfig {
    /// Standard page with a Gen2 v1 alarm.
    #[must_use]
    pub const fn new(addr: Peripheral) -> Self {
        Self {
            addr,
            thermal_type: 9,
            thermal_rev: 0x100,
        }
    }
}
/// Simulate a rollover, an unready LDO or a register transaction fault.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Counter rolls between sampling the first and second bytes.
    Rollover,
    /// Motor LDO never becomes ready.
    Stuck,
    /// Fail or ignore a matching register access.
    Register(Injection),
}
/// Page-specific effects in addition to ordinary register storage.
pub struct Page {
    cfg: ModelConfig,
    ram: Registers,
    timer: Option<timer::Timer>,
    rollover: bool,
    stuck: bool,
    signals: u16,
}
impl Page {
    /// Initial register state for the test fixture.
    pub fn new(addr: Peripheral) -> Self {
        Self::with_config(ModelConfig::new(addr))
    }
    /// Explicit hardware version.
    pub fn with_config(cfg: ModelConfig) -> Self {
        let mut ram = Registers::default();
        match cfg.addr {
            PON => ram[5] = 4,
            KEY => {
                ram[4] = 16;
                ram[5] = 16;
            }
            SDAM => {
                ram[4] = 0x2e;
                ram[0x44] = 4;
            }
            THERMAL => {
                let [lo, hi] = cfg.thermal_rev.to_le_bytes();
                ram[0] = lo;
                ram[1] = hi;
                ram[4] = 9;
                ram[5] = cfg.thermal_type;
            }
            _ => {}
        }
        Self {
            cfg,
            ram,
            timer: (cfg.addr == RTC).then(timer::Timer::new),
            rollover: false,
            stuck: false,
            signals: 0,
        }
    }
    /// Supply sampled inputs or firmware registers.
    pub fn set(&mut self, reg: u8, value: u8) {
        self.ram[reg] = value;
        if reg == 0x10 && self.ram[4] == 0x10 {
            self.signals = (self.signals & !1) | u16::from(value & 1);
        }
    }
    /// GPIO page at a caller-supplied address, with the specified subtype.
    pub fn gpio(addr: Peripheral, subtype: u8) -> Self {
        let mut dev = Self::new(addr);
        dev.ram[4] = 0x10;
        dev.ram[5] = subtype;
        dev
    }
    /// Drive the external wire (zero) or a hardware output source
    /// identified by the encoded mux number.
    pub fn signal(&mut self, code: u8, high: bool) {
        assert!(code < 16 && self.ram[4] == 0x10);
        self.signals = (self.signals & !(1 << code)) | (u16::from(high) << code);
        self.refresh_pin();
    }
    fn refresh_pin(&mut self) {
        let modern = matches!(self.reg(5), 0x10..=0x15);
        let mode = self.reg(0x40);
        let (dir, code, invert) = if modern {
            let output = self.reg(0x44);
            (mode & 3, output & 15, output & 128 != 0)
        } else {
            ((mode >> 4) & 7, (mode >> 1) & 7, mode & 1 != 0)
        };
        let outside = self.signals & 1 != 0;
        let driven = (code != 0 && (self.signals >> code) & 1 != 0) ^ invert;
        let released = matches!((self.reg(0x45) >> 4 & 3, driven), (1, true) | (2, false));
        let level = if self.reg(0x46) & 128 == 0 || !matches!(dir, 1 | 2) || released {
            outside
        } else {
            driven
        };
        self.ram[0x10] = (self.ram[0x10] & !1) | u8::from(level);
    }
    /// Observe a register.
    pub fn reg(&self, reg: u8) -> u8 {
        self.ram[reg]
    }
    /// Set RTC seconds.
    pub fn clock(&mut self, secs: u32) {
        if let Some(t) = &mut self.timer {
            t.set(secs, self.ram[0x46] & 128 != 0);
        }
        for (r, v) in (0x48..0x4c).zip(secs.to_le_bytes()) {
            self.ram[r] = v;
        }
    }
    /// Initial hardware configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Float the page off the bus.
    pub fn vanish(&mut self) {
        self.ram.vanish();
    }
    /// Set the digital alarm state and update the interrupt level.
    pub fn thermal_state(&mut self, code: u8) -> bool {
        if self.cfg.addr != THERMAL {
            return false;
        }
        if self.reg(5) == 0xc0 && code <= 1 {
            // The Lite alarm only reports its interrupt level.
            self.set(0x10, code);
            return true;
        }
        let bits = match self.reg(5) {
            8 if code <= 3 => code,
            9 if code <= 7 => code << 4,
            _ => return false,
        };
        self.set(8, bits);
        self.set(0x10, u8::from(code != 0));
        true
    }
    /// Inject a hardware condition.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Rollover => self.rollover = true,
            Fault::Stuck => self.stuck = true,
            Fault::Register(f) => self.ram.inject(f),
        }
    }
}
impl Target for Page {
    fn transfer(&mut self, off: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.cfg.addr == RTC
            && off == 0x48
            && self.rollover
            && data.len() == 4
            && let Data::Read(out) = data
        {
            self.ram.access(off, Data::Read(out))?;
            let old = u32::from_le_bytes(out.try_into().map_err(|_| Kind::Invalid)?);
            self.clock(old.wrapping_add(1));
            for (v, r) in out[1..].iter_mut().zip(0x49..0x4c) {
                *v = self.ram[r];
            }
            self.rollover = false;
            return Ok(());
        }
        if self.ram.access(off, data)? {
            self.timer_write(off);
            match self.cfg.addr {
                MOTOR => self.set(8, if self.stuck { 0 } else { self.reg(0x46) & 128 }),
                ALARM if off == 0x48 && self.reg(0x48) & 1 != 0 => {
                    self.set(0x10, 0);
                    self.set(0x48, 0);
                }
                _ if self.ram[4] == 0x10 => self.refresh_pin(),
                _ => {}
            }
        }
        Ok(())
    }
    fn tick(&mut self, now: hw::Instant) -> Option<hw::Instant> {
        if self.ram.present() {
            self.advance(now)
        } else {
            None
        }
    }
    fn pending(&self) -> u8 {
        if self.ram.present() {
            self.reg(0x10)
        } else {
            0
        }
    }
}
/// A fully populated ideal bus.
pub fn bus() -> TargetBus {
    let mut bus = TargetBus::default();
    let (clock, alarm) = clock_pair();
    bus.attach(RTC, clock);
    bus.attach(ALARM, alarm);
    for page in PAGES {
        if page != RTC && page != ALARM {
            bus.attach(page, Page::new(page));
        }
    }
    bus
}
/// PMK8850 of SM8850 phones with an empty second SDAM. The model does not
/// act on the voltage record: no source says what the firmware does.
pub fn pmk8850() -> TargetBus {
    TargetBus::default().with(SDAM2, Registers::default())
}
