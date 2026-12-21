//! WLED5 SPMI peripherals with one-at-a-time string tests and sync latches.
#![forbid(unsafe_code)]
use hw::error::Kind;
use qcom_wled::{Battery, Config, Flash, Modulator, Profile, Source, Width};
use spmi::{Data, Peripheral};
use spmi_model::{Ram, Target, TargetBus};

/// Simulated PMIC control page.
pub const CONTROL: Peripheral = Peripheral::new(2, 0x34).unwrap();
/// Simulated current sink page.
pub const SINK: Peripheral = Peripheral::new(2, 0x35).unwrap();
/// Peripherals used by the arbiter model.
pub const PAGES: [Peripheral; 2] = [CONTROL, SINK];
/// Example device with two active strings.
pub const CONFIG: Config = Config {
    control: CONTROL,
    sink: SINK,
    strings: 5,
    width: Width::Bits12,
    path: Modulator::A,
    source: Source::Cabc2,
    ovp_mv: 32500,
    boost_ma: 1400,
    current_ua: 20000,
    switch_khz: Some(1200),
    auto_calibrate: true,
    ovp_events: 3,
    timeouts: qcom_wled::Timeouts::LINUX,
    flash: Some(Flash {
        torch: Profile {
            ma: 25,
            step_us: 150,
            timer_ms: 800,
        },
        flash: Profile {
            ma: 50,
            step_us: 200,
            timer_ms: 100,
        },
        leds: 6,
    }),
};
/// Nominal simulated battery.
pub const BATTERY: Battery = Battery {
    ocv_mv: 4050,
    load_ma: 200,
    resistance_mohm: 80,
};
/// Converter and selected feedback string.
pub struct Boost {
    /// Exposed for register inspection.
    pub page: Ram,
    /// Mask of open strings.
    pub open: u8,
    /// Accept writes at this offset without changing the register.
    pub ignore: Option<u8>,
    /// Replace fault bits after the next status sample.
    pub next_fault: Option<u8>,
    /// Forced converter fault bits.
    pub fault: u8,
    /// Fail one operation at an offset.
    pub fail: Option<u8>,
}
impl Default for Boost {
    fn default() -> Self {
        let mut page = Ram::default();
        page.0[1] = 6;
        page.0[0x5f] = 4;
        Self {
            page,
            open: 0,
            fault: 0,
            next_fault: None,
            ignore: None,
            fail: None,
        }
    }
}
impl Boost {
    /// Converter on.
    pub fn enabled(&self) -> bool {
        self.page.0[0x46] & 128 != 0
    }
    fn status(&self) -> u8 {
        let pad = self.page.0[0x48];
        if self.enabled() && (1..=4).contains(&pad) {
            if self.open & (1 << (pad - 1)) == 0 {
                0
            } else {
                2
            }
        } else {
            self.fault
        }
    }
}
impl Target for Boost {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.fail == Some(offset) {
            self.fail = None;
            return Err(Kind::Device);
        }
        if self.ignore == Some(offset) && matches!(data, Data::Write(_)) {
            return Ok(());
        }
        let status = self.status();
        self.page.0[8] = status;
        self.page.0[0x10] = (self.page.0[0x10] & !2) | (status & 2);
        if offset == 7
            && matches!(data, Data::Read(_))
            && let Some(fault) = self.next_fault.take()
        {
            self.fault = fault;
        }
        self.page.transfer(offset, data)
    }
    fn pending(&self) -> u8 {
        self.status() & 2 | self.page.0[0x10] & 0x30
    }
}
/// Modulator latches and flash current control.
#[derive(Default)]
pub struct Sinks {
    /// Register storage.
    pub page: Ram,
    /// Active brightness after the sync edge, A and B.
    pub levels: [u16; 2],
    /// Accept writes at this offset without changing the register.
    pub ignore: Option<u8>,
    /// Active flash current per string in mA.
    pub flash_ma: u8,
    /// Fail one operation at this offset.
    pub fail: Option<u8>,
}
impl Sinks {
    /// Enabled strings.
    pub fn strings(&self) -> u8 {
        self.page.0[0x46] >> 4
    }
}
impl Target for Sinks {
    fn transfer(&mut self, o: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.fail == Some(o) {
            self.fail = None;
            return Err(Kind::Device);
        }
        if self.ignore == Some(o) && matches!(data, Data::Write(_)) {
            return Ok(());
        }
        let old = self.page.0[0x65];
        let sync = self.page.0[0xb3];
        self.page.transfer(o, data)?;
        let r = &self.page.0;
        for (i, level) in self.levels.iter_mut().enumerate() {
            if !old & r[0x65] & (1 << i) != 0 {
                let k = 0x53 + 16 * i;
                *level = u16::from_le_bytes([r[k], r[k + 1]])
                    & if r[k - 1] & 1 != 0 { 32767 } else { 4095 };
            }
        }
        if !sync & r[0xb3] & 1 != 0 {
            self.flash_ma = (r[0xb2] & 15) * 5;
        }
        Ok(())
    }
}
/// Fixture with a converter and two active, previously configured strings.
pub fn bus() -> TargetBus {
    let mut s = Sinks::default();
    // Firmware image of CONFIG, independent of the driver's encoder.
    s.page.0[0x46] = 0x50;
    s.page.0[0x50] = 0x80;
    s.page.0[0x51] = 2;
    s.page.0[0x72] = 8;
    s.page.0[0x92] = 8;
    s.page.0[0xb1] = 0x50;
    s.page.0[0xb5] = 0x51;
    let mut c = Boost::default();
    c.page.0[0x4c..=0x4e].copy_from_slice(&[7, 4, 5]);
    TargetBus::default().with(CONTROL, c).with(SINK, s)
}
