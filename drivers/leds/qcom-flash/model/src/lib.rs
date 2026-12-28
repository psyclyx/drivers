//! PM6150L three-channel MVFLASH target. Includes timer expiry,
//! strobe gating, thermal comparators and ramp interrupts.
#![forbid(unsafe_code)]
pub mod quad;
use hw::Kind;
use qcom_flash::{
    Channel, Config, Mode, Request,
    profile::TRIPS,
    regs::{
        ALL_RAMP_DOWN_DONE, ALL_RAMP_UP_DONE, CURRENT_MASK, EN_LED_CTRL, FLASH_TYPE_VAL,
        HW_SW_STROBE_SEL_BIT, LED_FAULT, MOD_ENABLE, REG_INT_RT_STS, REG_IRES, REG_LED_STATUS1,
        REG_LED_STATUS2, REG_LED_STATUS3, REG_MOD_CTRL, REG_MULTI_STROBE_CTRL, REG_SAFETY_TMR,
        REG_STROBE_CTRL, REG_TGR_CURRENT, REG_THERMAL_THRSH1, SAFETY_TMR_ENABLE, SOURCES,
        THERMAL_OTST_MASK,
    },
};
use spmi::{Data, Peripheral};
use spmi_model::{Injection as Access, Page, Target, TargetBus};
/// Synthetic bus address.
pub const PAGE: Peripheral = Peripheral::new(3, 0xca).unwrap();
/// Arbiter assignment.
pub const PAGES: [Peripheral; 1] = [PAGE];
/// Test rig with three independently switched sinks.
pub const CONFIG: Config = Config::pm6150l(
    PAGE,
    [
        Some(Channel::software(1_400_000, 350_000, 500)),
        Some(Channel::software(1_300_000, 400_000, 700)),
        Some(Channel::software(650_000, 200_000, 300)),
    ],
);
/// Short pulse on the first sink.
pub const PULSE: [Option<Request>; 3] = [
    Some(Request {
        ua: 750_000,
        mode: Mode::Flash(80),
    }),
    None,
    None,
];
/// Initial analog conditions and register contents.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Peripheral layout.
    pub subtype: u8,
    /// Die temperature in °C.
    pub temperature_c: u8,
    /// Boot trip settings.
    pub thresholds: [u8; 3],
    /// Report ramp events.
    pub ramp: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            subtype: 4,
            temperature_c: 25,
            thresholds: [5, 6, 7],
            ramp: true,
        }
    }
}
/// Device and transport faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Fault in a page access.
    Bus(Access),
    /// Raw LED fault bits.
    Source(u8),
    /// Regulator status bits.
    Power(u8),
    /// Change die temperature.
    Temperature(u8),
}
/// One independent peripheral.
pub struct Model {
    cfg: ModelConfig,
    page: Page,
    temperature: u8,
    active: u8,
    remaining: [u16; 3],
    /// Count current/timer reprogramming on an active source.
    pub unsafe_changes: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Construct a disarmed converter.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut page = Page::default();
        page[4] = FLASH_TYPE_VAL;
        page[5] = cfg.subtype;
        page[REG_MULTI_STROBE_CTRL] = 0x83;
        for (i, t) in cfg.thresholds.into_iter().enumerate() {
            page[REG_THERMAL_THRSH1 + i as u8] = t;
        }
        let mut m = Self {
            cfg,
            page,
            temperature: cfg.temperature_c,
            active: 0,
            remaining: [0; 3],
            unsafe_changes: 0,
        };
        m.refresh();
        m
    }
    /// Initial configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inspect a register.
    pub fn reg(&self, r: u8) -> u8 {
        self.page[r]
    }
    /// Active light output, after strobe gating and timeout.
    pub const fn active(&self) -> u8 {
        self.active
    }
    /// Simulated light currents in µA, without analog tolerance.
    pub fn currents(&self) -> [u32; 3] {
        core::array::from_fn(|i| {
            if self.active & (1 << i) == 0 {
                return 0;
            }
            let code = (self.page[REG_IRES] >> (2 * i)) & 3;
            let step = [12_500, 10_000, 7500, 5000][usize::from(code)];
            let target = u32::from(self.page[REG_TGR_CURRENT + i as u8] & CURRENT_MASK);
            step * (target + 1)
        })
    }
    /// Change the board stimulus or queue a bus fault.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Bus(injection) => self.page.inject(injection),
            Injection::Source(v) => self.page[REG_LED_STATUS1] = v,
            Injection::Power(v) => self.page[REG_LED_STATUS2] = v,
            Injection::Temperature(t) => self.temperature = t,
        }
        self.refresh();
    }
    /// Disconnect from SPMI.
    pub fn vanish(&mut self) {
        self.page.vanish();
    }
    fn refresh(&mut self) {
        let mut flags = self.page[REG_LED_STATUS2] & !THERMAL_OTST_MASK;
        for (i, trips) in TRIPS.iter().enumerate() {
            let setting = self.page[REG_THERMAL_THRSH1 + i as u8] & 7;
            if self.temperature >= trips[usize::from(setting)] {
                flags |= 1 << i;
            }
        }
        self.page[REG_LED_STATUS2] = flags;
        let fault = self.page[REG_LED_STATUS1] != 0 || flags & !THERMAL_OTST_MASK != 0;
        let enable = self.page[EN_LED_CTRL] & SOURCES;
        let ramp = if !self.cfg.ramp {
            0
        } else if self.active == 0 {
            ALL_RAMP_DOWN_DONE
        } else if self.active == enable {
            ALL_RAMP_UP_DONE
        } else {
            0
        };
        self.page[REG_INT_RT_STS] = ramp | if fault { LED_FAULT } else { 0 };
    }
    fn fire(&mut self, i: u8) {
        self.active |= 1 << i;
        self.page[REG_LED_STATUS3] &= !(1 << i);
        let timer = self.page[REG_SAFETY_TMR + i];
        self.remaining[usize::from(i)] = if timer & SAFETY_TMR_ENABLE != 0 {
            (u16::from(timer & 0x7f) + 1) * 10
        } else {
            0
        };
    }
    /// Deliver an active external edge or level to the selected channels.
    pub fn trigger(&mut self, mask: u8) {
        for i in 0..3 {
            if self.page[REG_MOD_CTRL] & MOD_ENABLE != 0
                && self.page[EN_LED_CTRL] & mask & (1 << i) != 0
                && self.page[REG_STROBE_CTRL + i] & HW_SW_STROBE_SEL_BIT != 0
            {
                self.fire(i);
            }
        }
        self.refresh();
    }
    /// Advance only the device safety timers, in milliseconds.
    pub fn elapse(&mut self, ms: u16) {
        for (i, left) in self.remaining.iter_mut().enumerate() {
            if *left == 0 {
                continue;
            }
            *left = left.saturating_sub(ms);
            if *left == 0 {
                self.active &= !(1 << i);
                self.page[REG_LED_STATUS3] |= 1 << i;
            }
        }
        self.refresh();
    }
}
impl Target for Model {
    fn pending(&self) -> u8 {
        if self.page.present() {
            self.page[REG_INT_RT_STS]
        } else {
            0
        }
    }
    fn transfer(&mut self, off: u8, data: Data<'_>) -> Result<(), Kind> {
        let old = self.page[EN_LED_CTRL] & SOURCES;
        if !self.page.access(off, data)? {
            return Ok(());
        }
        let enable = self.page[EN_LED_CTRL] & SOURCES;
        for i in 0..3 {
            let bit = 1 << i;
            if old & bit != 0
                && [REG_TGR_CURRENT + i, REG_STROBE_CTRL + i, REG_SAFETY_TMR + i].contains(&off)
            {
                self.unsafe_changes += 1;
            }
            if enable & bit == 0 || self.page[REG_MOD_CTRL] & MOD_ENABLE == 0 {
                self.active &= !bit;
                self.remaining[usize::from(i)] = 0;
                self.page[REG_LED_STATUS3] &= !bit;
            } else if old & bit == 0 && self.page[REG_STROBE_CTRL + i] & HW_SW_STROBE_SEL_BIT == 0 {
                self.fire(i);
            }
        }
        self.refresh();
        Ok(())
    }
}
/// Ideal SPMI adapter with a populated converter.
pub fn bus() -> TargetBus {
    TargetBus::default().with(PAGE, Model::default())
}
