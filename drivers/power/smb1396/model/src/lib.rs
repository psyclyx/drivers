//! Two charge pumps sharing a TEMP node and secondary switch permission.
#![forbid(unsafe_code)]
use core::cell::RefCell;
use hw::Kind;
use i2c::Addr;
use qcom_i2c_pmic::{Config as Routing, IrqConfig, Retries, Timeouts as IrqTimeouts};
use qcom_i2c_pmic_model::{ModelConfig as PmicConfig, Pmic};
use sim::Presence;
use smb1396::{
    Config, Irq, Limits, Pump, Sensor, Timeouts,
    regs::{
        CFLY_SS_DONE, DCDC_EN, DIV2_CURRENT, DIV2_EN, DIV2_EN_SLAVE, EN_SLAVE, EN_SWITCHER,
        IIN_SS_DAC_TARGET, INPUT_STATUS, INPUT_USB_IN, MISC_CFG0, MISC_CFG2, MISC_SL_SWITCH_EN,
        MISC_USB_WLS_SUSPEND, MODE_STATUS, NOLOCK_SPARE, PERPH0, PERPH0_CFG_SDCDC,
        PERPH0_DIV2_REF_CFG, PERPH0_DIV2_SLAVE, PERPH0_SSUPPLY_CFG0, PERPH1, PRE_EN_DCDC, REVID,
        REVID_REVISION4, SEL_OUT_IIN_FB, SEL_OUT_VTEMP, SMB_EN, SSUPLY_TEMP_CTRL, USB_SUSPEND,
    },
    wire,
};
use spmi::{Data, Peripheral};
use spmi_model::{Ram, Target, TargetBus};
use std::rc::Rc;
/// Example logical routing for tests.
pub const ROUTING: Routing<2> = Routing {
    addresses: [Addr::new(0x31), Addr::new(0x33)],
};
/// Example interrupt domain.
pub const DOMAIN: IrqConfig<3> = IrqConfig {
    sid: 0,
    pages: wire::IRQ_PAGES,
    toggle_stat: false,
    timeouts: IrqTimeouts::LINUX,
    retries: Retries::LINUX,
};
/// Example pair, using device limits.
pub const CONFIG: Config = Config {
    primary: 0,
    secondary: Some(1),
    limits: Limits::DEVICE,
    timeouts: Timeouts::LINUX,
};

/// Startup state.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Individual revisions.
    pub revisions: [u8; 2],
    /// External SMB_EN permission.
    pub enable: bool,
    /// Input status mask.
    pub inputs: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            revisions: [3, 2],
            enable: true,
            inputs: INPUT_USB_IN,
        }
    }
}
/// Events controlled by the test.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Switcher never comes up.
    Stuck(bool),
    /// Change the external SMB_EN pin.
    Permission(bool),
    /// Set unmasked status bits.
    Lines(Irq),
    /// Accept but discard the next write to the DAC.
    LoseLimit,
    /// Accept but discard the next write to the selected register.
    Lost(u8),
    /// Replace a retained configuration or fault register.
    Register(u8, u8),
    /// Disconnect input supplies.
    Unplug,
}
#[derive(Clone, Copy, Default)]
struct Settings {
    enable: u8,
    suspend: u8,
    mux: u8,
    phase: u8,
    dac: u8,
    blocked: bool,
}
impl Settings {
    fn on(self) -> bool {
        self.enable & EN_SWITCHER != 0 && self.suspend & USB_SUSPEND == 0 && !self.blocked
    }
}
#[derive(Default)]
struct Shared {
    pumps: [Settings; 2],
    limits: Vec<u32>,
    contention: bool,
    permission: Option<Box<dyn Fn() -> bool>>,
}
/// External observer for aggregate DAC current and analog pin use.
#[derive(Clone, Default)]
pub struct Probe(Rc<RefCell<Shared>>);
impl Probe {
    /// Couple SMB_EN to a simulated external controller. Individual
    /// pump fault injection can still break this line.
    pub fn connect(&self, line: impl Fn() -> bool + 'static) {
        self.0.borrow_mut().permission = Some(Box::new(line));
    }
    fn permission(&self) -> bool {
        self.0
            .borrow()
            .permission
            .as_ref()
            .is_none_or(|level| level())
    }
    /// Current owner of the shared ADC node.
    pub fn sensor(&self) -> Option<Sensor> {
        let [a, b] = self.0.borrow().pumps;
        match (a.mux, b.mux, a.phase) {
            (SEL_OUT_VTEMP, 0, _) => Some(Sensor::Temperature),
            (SEL_OUT_IIN_FB, 0, 0) => Some(Sensor::Current(Pump::Primary)),
            (0, SEL_OUT_IIN_FB, 0) => Some(Sensor::Current(Pump::Secondary)),
            _ => None,
        }
    }
    /// Have both outputs ever driven the same pin?
    pub fn contended(&self) -> bool {
        self.0.borrow().contention
    }
    /// Active combined limits after each register write.
    pub fn limits(&self) -> Vec<u32> {
        self.0.borrow().limits.clone()
    }
    /// Begin a new group of limit samples.
    pub fn clear(&self) {
        self.0.borrow_mut().limits.clear();
    }
    fn update(&self, pump: Pump, settings: Settings) {
        let mut state = self.0.borrow_mut();
        state.pumps[pump as usize] = settings;
        let [a, b] = state.pumps;
        state.contention |= a.mux != 0 && b.mux != 0;
        let mut sum = if a.on() { u32::from(a.dac) * 50_000 } else { 0 };
        if a.enable & EN_SLAVE != 0 && b.on() {
            sum += u32::from(b.dac) * 50_000;
        }
        state.limits.push(sum);
    }
}

/// One converter's control page. Its second page carries OVP settings
/// and the other interrupt lines.
pub struct Page {
    cfg: ModelConfig,
    pump: Pump,
    regs: [u8; 256],
    aux: bool,
    present: Presence,
    probe: Probe,
    permit: bool,
    stuck: bool,
    drop: Option<u8>,
    lines: u8,
}
impl Page {
    fn new(cfg: ModelConfig, pump: Pump, aux: bool, probe: Probe) -> Self {
        let mut regs = [0; 256];
        if !aux {
            for (reg, val) in [
                (INPUT_STATUS, cfg.inputs),
                (MISC_USB_WLS_SUSPEND, 0x40),
                (MISC_CFG0, 0x82),
                (MISC_CFG2, 0x82),
                (DIV2_CURRENT, 7),
                (PERPH0_DIV2_REF_CFG, 0x24),
                (PERPH0_SSUPPLY_CFG0, 0x23),
                (PERPH0_DIV2_SLAVE, 0x81),
                (PERPH0_CFG_SDCDC, 0xc0),
                (NOLOCK_SPARE, 0x10),
                (IIN_SS_DAC_TARGET, 0x80),
            ] {
                regs[usize::from(reg)] = val;
            }
        }
        Self {
            cfg,
            pump,
            regs,
            aux,
            present: Presence::new(256),
            probe,
            permit: cfg.enable,
            stuck: false,
            drop: None,
            lines: 0,
        }
    }
    /// Construction parameters.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove this peripheral page.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Observe one stored field.
    pub fn get(&self, reg: u8) -> u8 {
        self.regs[usize::from(reg)]
    }
    fn settings(&self) -> Settings {
        Settings {
            enable: self.get(MISC_SL_SWITCH_EN),
            suspend: self.get(MISC_USB_WLS_SUSPEND),
            mux: self.get(SSUPLY_TEMP_CTRL) & 0xe0,
            phase: self.get(PERPH0_DIV2_SLAVE) & 1,
            dac: self.get(IIN_SS_DAC_TARGET) & 0x7f,
            blocked: !self.permit
                || !self.probe.permission()
                || self.stuck
                || self.get(INPUT_STATUS) == 0
                || self.lines & 0x0b != 0,
        }
    }
    fn mode(&self) -> u8 {
        let cfg = self.settings();
        let mut m = if self.permit && self.probe.permission() {
            SMB_EN
        } else {
            0
        };
        let primary = self.probe.0.borrow().pumps[0];
        if cfg.on() && (self.pump == Pump::Primary || primary.enable & EN_SLAVE != 0) {
            m |= PRE_EN_DCDC | DIV2_EN | DCDC_EN | CFLY_SS_DONE;
            if self.pump == Pump::Primary && cfg.enable & EN_SLAVE != 0 {
                m |= DIV2_EN_SLAVE;
            }
        }
        m
    }
    fn sync(&self) {
        if !self.aux {
            self.probe.update(self.pump, self.settings());
        }
    }
    /// Fault injection on the selected page.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Stuck(v) => self.stuck = v,
            Fault::Permission(v) => self.permit = v,
            Fault::LoseLimit => self.drop = Some(IIN_SS_DAC_TARGET),
            Fault::Lost(r) => self.drop = Some(r),
            Fault::Register(r, v) => self.regs[usize::from(r)] = v,
            Fault::Unplug => self.regs[usize::from(INPUT_STATUS)] = 0,
            Fault::Lines(irq) => self.lines = if self.aux { irq.second } else { irq.first },
        }
        self.sync();
    }
}
impl Target for Page {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        if !spmi::fits(offset, data.len()) {
            return Err(Kind::Invalid);
        }
        match data {
            Data::Write(bytes) => {
                for (i, &v) in bytes.iter().enumerate() {
                    let reg = offset + i as u8;
                    if self.drop == Some(reg) {
                        self.drop = None;
                        continue;
                    }
                    self.regs[usize::from(reg)] = v;
                    self.sync();
                }
            }
            Data::Read(bytes) => {
                for (i, v) in bytes.iter_mut().enumerate() {
                    let reg = offset + i as u8;
                    *v = if reg == MODE_STATUS && !self.aux {
                        self.mode()
                    } else {
                        self.get(reg)
                    };
                }
            }
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        if self.present.is_present() {
            self.lines
        } else {
            0
        }
    }
}
/// Connect both converters. The shared observer can also be used by
/// an ADC conversion future without borrowing the I²C adapter.
pub fn bus(cfg: ModelConfig) -> (i2c_model::TargetBus, Probe) {
    let mut devices = i2c_model::TargetBus::new();
    let probe = Probe::default();
    for pump in [Pump::Primary, Pump::Secondary] {
        let sid = pump as u8;
        let mut id = Ram::default();
        id.0[usize::from(REVID_REVISION4)] = cfg.revisions[pump as usize];
        let mut pages = TargetBus::default().with(Peripheral::new(sid, REVID).unwrap(), id);
        for (reg, aux) in [(PERPH0, false), (PERPH1, true)] {
            pages.attach(
                Peripheral::new(sid, reg).unwrap(),
                Page::new(cfg, pump, aux, probe.clone()),
            );
        }
        devices = devices.with(
            ROUTING.addresses[pump as usize],
            Pmic::new(
                PmicConfig {
                    sid,
                    pages: &wire::IRQ_PAGES,
                },
                pages,
            ),
        );
    }
    (devices, probe)
}
/// Direct test access to one page.
pub fn page(bus: &mut i2c_model::TargetBus, pump: Pump, aux: bool) -> &mut Page {
    let p = Peripheral::new(pump as u8, if aux { PERPH1 } else { PERPH0 }).unwrap();
    bus.target_mut::<Pmic>(ROUTING.addresses[pump as usize])
        .unwrap()
        .bus
        .target(p)
        .unwrap()
}
/// Apply an event to both status banks.
pub fn inject(bus: &mut i2c_model::TargetBus, pump: Pump, f: Fault) {
    page(bus, pump, false).inject(f);
    if matches!(f, Fault::Lines(_)) {
        page(bus, pump, true).inject(f);
    }
}
