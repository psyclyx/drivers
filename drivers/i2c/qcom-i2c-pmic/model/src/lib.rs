//! An I²C target exposing a set of QPNP peripheral models.
//! Each index and data byte arrives separately, including from a GENI FIFO.
#![forbid(unsafe_code)]
use i2c_model::Target;
use qcom_i2c_pmic::{
    Config, IrqConfig, Retries, Source, Timeouts,
    regs::{
        I2C_INTR_STATUS_BASE, I2C_INTR_STATUS_PAGE, INT_TEST, INT_TEST_MODE_EN_BIT, INT_TEST_VAL,
    },
};
use sim::Presence;
use spmi::{Data, Peripheral};
use spmi_model::{Interrupts, TargetBus};
/// One logical address and its optional interrupt layout.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// Client index.
    pub sid: u8,
    /// Page order for the summary.
    pub pages: &'static [u8],
}
/// Target-level disturbances.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// NAK the next addressed START.
    NoAck,
    /// ACK and discard the next write to this 16-bit address.
    Ignore(u16),
    /// Force one latched interrupt independently of its sense.
    Latch(Source),
    /// Change selected physical inputs.
    Levels {
        /// Peripheral number.
        page: u8,
        /// Present high inputs.
        levels: u8,
    },
}
#[derive(Default)]
struct Irq {
    lines: Interrupts,
    input: u8,
    test: u8,
    value: u8,
}
impl Irq {
    fn sample(&mut self, external: u8) {
        let new = if self.test & INT_TEST_MODE_EN_BIT != 0 {
            self.value
        } else {
            self.input | external
        };
        self.lines.input(new);
    }
    fn pending(&self) -> u8 {
        self.lines.pending()
    }
    fn read(&self, reg: u8) -> Option<u8> {
        Some(match reg {
            INT_TEST => self.test,
            INT_TEST_VAL => self.value,
            _ => return self.lines.read(reg),
        })
    }
    fn write(&mut self, reg: u8, value: u8) -> bool {
        match reg {
            INT_TEST => self.test = value,
            INT_TEST_VAL => self.value = value,
            _ => return self.lines.write(reg, value),
        }
        true
    }
}
/// Register bridge with optional concentrator.
pub struct Pmic {
    /// Models for all non-interrupt registers on this slave.
    pub bus: TargetBus,
    cfg: ModelConfig,
    presence: Presence,
    nak: bool,
    ignore: Option<u16>,
    index: u16,
    address_bytes: u8,
    irq: Vec<Irq>,
    /// Successfully delivered data bytes, with true for writes.
    pub log: Vec<(u16, bool, u8)>,
}
impl Pmic {
    /// Attach a group of peripheral models.
    pub fn new(cfg: ModelConfig, bus: TargetBus) -> Self {
        assert!(cfg.sid < 16 && cfg.pages.len() <= 256);
        Self {
            bus,
            cfg,
            presence: Presence::new(65536),
            nak: false,
            ignore: None,
            index: 0,
            address_bytes: 0,
            irq: cfg.pages.iter().map(|_| Irq::default()).collect(),
            log: Vec::new(),
        }
    }
    /// How the device was attached.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove this target. The parent adapter remains present.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Apply a fault or pin change.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::NoAck => self.nak = true,
            Fault::Ignore(addr) => self.ignore = Some(addr),
            Fault::Latch(s) => self.irq_mut(s.page).unwrap().lines.latch(1 << s.bit),
            Fault::Levels { page, levels } => self.irq_mut(page).unwrap().input = levels,
        }
        self.sample();
    }
    fn irq_mut(&mut self, page: u8) -> Option<&mut Irq> {
        let i = self.cfg.pages.iter().position(|&x| x == page)?;
        Some(&mut self.irq[i])
    }
    fn sample(&mut self) {
        for (&page, irq) in self.cfg.pages.iter().zip(&mut self.irq) {
            irq.sample(
                self.bus
                    .pending(Peripheral::new(self.cfg.sid, page).unwrap()),
            );
        }
    }
    fn advance(&mut self) -> (Peripheral, u8) {
        let [page, byte] = self.index.to_be_bytes();
        self.index = self.index.wrapping_add(1);
        (Peripheral::new(self.cfg.sid, page).unwrap(), byte)
    }
    fn get(&mut self, page: Peripheral, reg: u8) -> u8 {
        if page.page() == I2C_INTR_STATUS_PAGE
            && (I2C_INTR_STATUS_BASE..I2C_INTR_STATUS_BASE + 32).contains(&reg)
        {
            let start = 8 * usize::from(reg - I2C_INTR_STATUS_BASE);
            return self
                .irq
                .iter()
                .skip(start)
                .take(8)
                .enumerate()
                .fold(0, |m, (i, irq)| m | (u8::from(irq.pending() != 0) << i));
        }
        if let Some(v) = self.irq_mut(page.page()).and_then(|i| i.read(reg)) {
            return v;
        }
        let mut out = [0xff];
        if self.bus.execute(page, reg, Data::Read(&mut out)).is_err() {
            return 0xff;
        }
        out[0]
    }
}
impl Target for Pmic {
    fn start(&mut self, read: bool) -> bool {
        if !self.presence.is_present() || core::mem::take(&mut self.nak) {
            return false;
        }
        self.address_bytes = if read { 0 } else { 2 };
        self.sample();
        true
    }
    fn write(&mut self, x: u8) -> bool {
        if self.address_bytes != 0 {
            self.index = (self.index << 8) | u16::from(x);
            self.address_bytes -= 1;
            return true;
        }
        let addr = self.index;
        let (page, reg) = self.advance();
        let drop_write = self.ignore == Some(addr);
        if drop_write {
            self.ignore = None;
        }
        if drop_write
            || self.irq_mut(page.page()).is_some_and(|i| i.write(reg, x))
            || self.bus.execute(page, reg, Data::Write(&[x])).is_ok()
        {
            self.log.push((addr, true, x));
            self.sample();
            true
        } else {
            false
        }
    }
    fn read(&mut self) -> u8 {
        let addr = self.index;
        let (page, reg) = self.advance();
        let value = self.get(page, reg);
        self.log.push((addr, false, value));
        value
    }
    fn stop(&mut self) {
        self.address_bytes = 0;
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.irq.iter().any(|i| i.pending() != 0)
    }
    fn tick(&mut self, _now: hw::Instant) -> Option<hw::Instant> {
        self.sample();
        None
    }
}
/// Example bus route.
pub const CONFIG: Config<1> = Config {
    addresses: [i2c::Addr::new(0x21)],
};
/// Example two-page interrupt domain.
pub const DOMAIN: IrqConfig<2> = IrqConfig {
    sid: 0,
    pages: [0x10, 0x27],
    toggle_stat: false,
    retries: Retries::LINUX,
    timeouts: Timeouts::LINUX,
};
/// Example source.
pub const LINE: Source = Source { page: 0x27, bit: 2 };
/// Fixture with one writable page and a two-page summary.
pub fn bus() -> i2c_model::TargetBus {
    let pages = TargetBus::default().with(
        Peripheral::new(0, 0x27).unwrap(),
        spmi_model::Ram::default(),
    );
    let dev = Pmic::new(
        ModelConfig {
            sid: 0,
            pages: &DOMAIN.pages,
        },
        pages,
    );
    i2c_model::TargetBus::new().with(CONFIG.addresses[0], dev)
}
