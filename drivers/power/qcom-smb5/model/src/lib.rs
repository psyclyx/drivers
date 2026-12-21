//! Seven independent SMB5 SPMI targets with modeled charge, detect
//! and debounce state. Stimuli supply the external power path.
#![forbid(unsafe_code)]
use core::cell::RefCell;
use hw::error::Kind;
use qcom_smb5::regs::{CMD_HVDCP, PULSE_MAX, QC_CHANGE, SMB_CFG, SMB_EN_CMD, USB_OPTIONS_1};
use qcom_smb5::{
    Cap, Charge, Chip, Config, Pages, Recharge, Safety, Termination, Timeouts,
    regs::{
        AICL_STATUS, APSD_STATUS, CHG_ENABLE, CHG_PAUSE, CHG_STATUS, CMD_APSD, FCC, FLOAT_VOLTAGE,
        ICL_MAX_STATUS, JEITA_EN, PET, POWER_PATH, RT_STS, TEMP_RANGE, TYPE_C_MISC, USB_LIMIT,
    },
};
use spmi::{Data, Peripheral};
use spmi_model::{Target, TargetBus};
use std::rc::Rc;

/// Fictional placement of the SMB5 pages.
pub const BANK: Pages = Pages::consecutive(Peripheral::new(8, 0x20).unwrap()).unwrap();
/// Arbiter assignments.
pub const PAGES: [Peripheral; 7] = BANK.all();
/// Example electrical budget.
pub const CONFIG: Config = Config {
    pages: BANK,
    chip: Chip::Pm7250b,
    cap: Cap {
        float_mv: 4200,
        charge_ma: 2000,
        usb_ma: 2500,
        dc_ma: 1000,
        otg_ma: 1500,
    },
    timeouts: Timeouts::LINUX,
};
/// Example battery profile.
pub const PROFILE: Charge = Charge {
    float_mv: 4100,
    current_ma: 1500,
    safety: Safety::Min384,
    termination: Some(Termination {
        high_ma: 150,
        low_ma: -100,
    }),
    recharge: Recharge::Voltage(3900),
    inhibit_mv: Some(100),
};
/// Independent view of the primary and SMB_EN output.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Signals {
    /// Main charge command is active and unpaused.
    pub charging: bool,
    /// Charge pump selected rather than the STAT branch.
    pub pump: bool,
    /// Hardware permission after applying the software override.
    pub enabled: bool,
}
#[derive(Default)]
struct Shared {
    charging: bool,
    config: u8,
    command: u8,
    events: Vec<Signals>,
    uv: u32,
    commands: Vec<u8>,
}
impl Shared {
    fn view(&self) -> Signals {
        let pump = self.config & 16 != 0;
        let cmd = if pump { 1 } else { 4 };
        let enabled = if self.command & 8 != 0 {
            self.command & 16 != 0
        } else {
            self.charging && self.command & cmd != 0
        };
        Signals {
            charging: self.charging,
            pump,
            enabled,
        }
    }
}
/// Bridge to the external pump's mode-status line.
#[derive(Clone, Default)]
pub struct Output(Rc<RefCell<Shared>>);
impl Output {
    /// Current electrical state.
    pub fn signals(&self) -> Signals {
        self.0.borrow().view()
    }
    /// Levels observed on affected register writes.
    pub fn trace(&self) -> Vec<Signals> {
        self.0.borrow().events.clone()
    }
    /// Simulated terminal voltage of the dedicated adapter.
    pub fn vbus(&self) -> u32 {
        self.0.borrow().uv
    }
    /// Manual commands observed by the adapter.
    pub fn commands(&self) -> Vec<u8> {
        self.0.borrow().commands.clone()
    }
    /// External logical CP permission.
    pub fn pump(&self) -> bool {
        let s = self.signals();
        s.enabled && s.pump
    }
    /// External logical STAT permission.
    pub fn parallel(&self) -> bool {
        let s = self.signals();
        s.enabled && !s.pump
    }
}
/// Dedicated adapters for manual high-voltage operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Three fixed levels.
    Fixed,
    /// 200 mV pulses.
    Pulsed,
    /// Dedicated charger without HV signaling.
    Dcp,
}
/// State and injections for one peripheral page.
pub struct Page {
    location: Peripheral,
    output: Output,
    source: Option<Source>,
    /// Discard a single voltage command at the adapter.
    pub miss: bool,
    /// Direct status and register access.
    pub regs: [u8; 256],
    /// Discard writes to this register but return success.
    pub stuck: Option<u8>,
    /// Busy reads before detection completes. None for no response.
    pub busy: Option<u8>,
    /// New CC snapshot after first status read.
    pub unplug: Option<u8>,
    /// Force a single failed transfer on this offset.
    pub fail: Option<u8>,
    /// Watchdog pets.
    pub pets: u32,
}
impl Page {
    /// Default fixture with a plugged-in, standard USB supply and battery.
    pub fn new(page: Peripheral) -> Self {
        let mut regs = [0; 256];
        if page == BANK.charger {
            regs[CHG_STATUS as usize] = 7;
            regs[FCC as usize] = 10;
            regs[FLOAT_VOLTAGE as usize] = 40;
            regs[JEITA_EN as usize] = 0x10;
        } else if page == BANK.dcdc {
            regs[POWER_PATH as usize] = 0x11;
            regs[ICL_MAX_STATUS as usize] = 20;
            regs[ICL_MAX_STATUS as usize + 1] = 10;
            regs[ICL_MAX_STATUS as usize + 2] = 10;
        } else if page == BANK.usb {
            regs[RT_STS as usize] = 0x10;
            regs[APSD_STATUS as usize + 1] = 1;
            regs[USB_LIMIT as usize] = 10;
        } else if page == BANK.misc {
            regs[TEMP_RANGE as usize] = 4;
        }
        Self {
            location: page,
            output: Output::default(),
            source: None,
            miss: false,
            regs,
            stuck: None,
            busy: Some(1),
            unplug: None,
            fail: None,
            pets: 0,
        }
    }
    /// Connect a charger that initially identifies as a BC1.2 DCP.
    pub fn adapter(&mut self, source: Source) {
        self.source = Some(source);
        self.regs[APSD_STATUS as usize] = 1;
        self.regs[APSD_STATUS as usize + 1] = 8;
        self.regs[QC_CHANGE as usize] = 1;
        self.regs[RT_STS as usize] = 0x10;
        self.regs[USB_OPTIONS_1 as usize] |= 8;
        self.output.0.borrow_mut().uv = 5_000_000;
    }
    fn respond(&mut self, source: Source) {
        let manual = self.regs[USB_OPTIONS_1 as usize] & 0x2c == 0x0c;
        let (flags, result) = match source {
            Source::Fixed if manual => (2, 0x28),
            Source::Pulsed if manual => (14, 0x48),
            _ => (0, 8),
        };
        self.regs[APSD_STATUS as usize] = flags;
        self.regs[APSD_STATUS as usize + 1] = result;
        self.regs[RT_STS as usize] &= !5;
        self.regs[QC_CHANGE as usize] = 1;
        self.output.0.borrow_mut().uv = 5_000_000;
        self.busy = Some(1);
    }
    fn voltage(&mut self) {
        let cmd = core::mem::take(&mut self.regs[CMD_HVDCP as usize]);
        let mut out = self.output.0.borrow_mut();
        out.commands.push(cmd);
        if core::mem::take(&mut self.miss) || self.regs[USB_OPTIONS_1 as usize] & 0x2c != 0x0c {
            return;
        }
        let max = self.regs[PULSE_MAX as usize] >> 6;
        out.uv = match (self.source, cmd) {
            (Some(Source::Pulsed), 1) => (out.uv + 200_000).min(12_000_000),
            (Some(Source::Pulsed), 2) => out.uv.saturating_sub(200_000).max(5_000_000),
            (Some(Source::Fixed), 16) if max >= 1 => 9_000_000,
            (Some(Source::Fixed), 32) if max == 2 => 12_000_000,
            (Some(Source::Fixed | Source::Pulsed), 8) => 5_000_000,
            _ => out.uv,
        };
        self.regs[QC_CHANGE as usize] = match out.uv {
            5_000_000 => 1,
            9_000_000 => 2,
            12_000_000 => 4,
            _ => 0,
        };
    }
    fn poll(&mut self, offset: u8) {
        if let Some(busy) = self.busy {
            if busy == 0 {
                self.regs[offset as usize] |= 1;
            } else {
                self.busy = Some(busy - 1);
            }
        }
    }
    fn written(&mut self, offset: u8) {
        if self.location == BANK.charger && matches!(offset, CHG_ENABLE | CHG_PAUSE) {
            self.regs[CHG_STATUS as usize] = if self.regs[CHG_ENABLE as usize] & 1 == 0 {
                7
            } else if self.regs[CHG_PAUSE as usize] & 1 != 0 {
                6
            } else {
                3
            };
            self.regs[RT_STS as usize] |= 2;
            let mut shared = self.output.0.borrow_mut();
            shared.charging = self.regs[CHG_STATUS as usize] == 3;
            let view = shared.view();
            shared.events.push(view);
        } else if self.location == BANK.misc && matches!(offset, SMB_EN_CMD | SMB_CFG) {
            let mut shared = self.output.0.borrow_mut();
            shared.config = self.regs[SMB_CFG as usize];
            shared.command = self.regs[SMB_EN_CMD as usize];
            let view = shared.view();
            shared.events.push(view);
        } else if self.location == BANK.usb && offset == CMD_APSD {
            self.regs[APSD_STATUS as usize] &= !1;
            self.regs[CMD_APSD as usize] = 0;
            if let Some(source) = self.source {
                self.respond(source);
            }
        } else if self.location == BANK.usb && offset == CMD_HVDCP {
            self.voltage();
        } else if self.location == BANK.misc && offset == PET {
            self.pets += 1;
            self.regs[PET as usize] = 0;
        }
    }
}
impl Target for Page {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.fail == Some(offset) {
            self.fail = None;
            return Err(Kind::Device);
        }
        let base = usize::from(offset);
        let end = base + data.len();
        if end > 256 {
            return Err(Kind::Invalid);
        }
        match data {
            Data::Read(out) => {
                if (self.location == BANK.usb && offset == APSD_STATUS)
                    || (self.location == BANK.dcdc && offset == AICL_STATUS)
                {
                    self.poll(offset);
                }
                out.copy_from_slice(&self.regs[base..end]);
                if self.location == BANK.typec
                    && offset == TYPE_C_MISC
                    && let Some(next) = self.unplug.take()
                {
                    self.regs[base] = next;
                }
            }
            Data::Write(src) if self.stuck != Some(offset) => {
                self.regs[base..end].copy_from_slice(src);
                self.written(offset);
            }
            Data::Write(_) => {}
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        self.regs[RT_STS as usize]
    }
}
/// Register the entire PMIC.
pub fn bus() -> TargetBus {
    wired().0
}
/// Register the PMIC and export the live external gate for a downstream model.
pub fn wired() -> (TargetBus, Output) {
    let mut bus = TargetBus::default();
    let output = Output::default();
    for page in PAGES {
        let mut target = Page::new(page);
        target.output = output.clone();
        bus.attach(page, target);
    }
    (bus, output)
}
