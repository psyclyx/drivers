//! Regulator fields from s2mpg14-regulator.c and s2mpg15-regulator.c.
//! Shared control registers and holes in the voltage register arrays
//! make a per-output descriptor necessary.
use crate::{Chip, Controller, Error, Invalid, Result, Unsupported, bank::PM};
use crate::{Fault, ctrl::field, error::bus};
use core::time::Duration;
use hw::{Diag, Sleep};
use i2c::I2c;
use regulator::{LinearRange, Selection, ramp_time};
mod levels;
pub use levels::Levels;

/// Regulator output within the selected chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rail {
    /// LDO, numbered from one.
    Ldo(u8),
    /// Buck, numbered from one.
    Buck(u8),
    /// Secondary buck D.
    BuckD,
    /// Secondary buck A.
    BuckA,
    /// Secondary buck C.
    BuckC,
    /// Secondary buck-boost.
    Boost,
}

/// Enable field state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Disabled.
    Off,
    /// Suspend control.
    Standby,
    /// Memory interface control.
    Mif,
    /// Enabled.
    Normal,
}

/// Voltage selector and enable field for one rail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor {
    /// Hardware output.
    pub rail: Rail,
    /// Voltage range in µV.
    pub range: LinearRange,
    /// Voltage register.
    pub selector: u8,
    /// Enable register.
    pub control: u8,
    /// Enable field.
    pub mask: u8,
}

impl Descriptor {
    /// Minimum enable delay.
    pub const fn settle(self) -> Duration {
        Duration::from_micros(if matches!(self.rail, Rail::Ldo(_)) {
            128
        } else {
            130
        })
    }
    /// Shift an enable state into place. Single-bit outputs only
    /// support unconditional enable and disable.
    pub const fn encode(self, mode: Mode) -> Option<u8> {
        match mode {
            Mode::Off => Some(0),
            Mode::Normal => Some(self.mask),
            _ if self.mask.count_ones() != 2 => None,
            _ => Some((mode as u8) << self.mask.trailing_zeros()),
        }
    }
    /// Decode the enable field without disturbing adjacent rails.
    pub const fn decode(self, byte: u8) -> Mode {
        let bits = byte & self.mask;
        if bits == 0 {
            Mode::Off
        } else if bits == self.mask {
            Mode::Normal
        } else if bits >> self.mask.trailing_zeros() == 1 {
            Mode::Standby
        } else {
            Mode::Mif
        }
    }
}
const fn row(
    rail: Rail,
    min: u32,
    step: u32,
    max: u16,
    selector: u8,
    control: u8,
    mask: u8,
) -> Descriptor {
    Descriptor {
        rail,
        range: LinearRange::new(min, 0, max, step),
        selector,
        control,
        mask,
    }
}
const RAILS14: [Descriptor; 34] = [
    row(Rail::Ldo(1), 300_000, 12_500, 127, 0x2a, 0x2a, 0x80),
    row(Rail::Ldo(2), 700_000, 25_000, 63, 0x2b, 0x2b, 0x80),
    row(Rail::Ldo(3), 300_000, 12_500, 127, 0x2c, 0x2c, 0x80),
    row(Rail::Ldo(4), 1_800_000, 25_000, 63, 0x2e, 0x2e, 0x80),
    row(Rail::Ldo(5), 700_000, 25_000, 63, 0x2f, 0x2f, 0xc0),
    row(Rail::Ldo(6), 725_000, 12_500, 63, 0x30, 0x30, 0xc0),
    row(Rail::Ldo(7), 1_800_000, 25_000, 63, 0x31, 0x31, 0x80),
    row(Rail::Ldo(8), 300_000, 12_500, 127, 0x32, 0x44, 0x03),
    row(Rail::Ldo(9), 725_000, 12_500, 63, 0x33, 0x33, 0xc0),
    row(Rail::Ldo(10), 725_000, 12_500, 63, 0x34, 0x34, 0x80),
    row(Rail::Ldo(11), 300_000, 12_500, 127, 0x35, 0x44, 0x0c),
    row(Rail::Ldo(12), 300_000, 12_500, 127, 0x36, 0x44, 0x30),
    row(Rail::Ldo(13), 300_000, 12_500, 127, 0x37, 0x44, 0xc0),
    row(Rail::Ldo(14), 1_800_000, 25_000, 63, 0x38, 0x38, 0x80),
    row(Rail::Ldo(15), 300_000, 12_500, 127, 0x39, 0x45, 0x03),
    row(Rail::Ldo(16), 725_000, 12_500, 63, 0x3a, 0x3a, 0xc0),
    row(Rail::Ldo(17), 300_000, 12_500, 127, 0x3b, 0x45, 0x0c),
    row(Rail::Ldo(18), 725_000, 12_500, 63, 0x3c, 0x3c, 0xc0),
    row(Rail::Ldo(19), 1_800_000, 25_000, 63, 0x3d, 0x3d, 0xc0),
    row(Rail::Ldo(20), 700_000, 25_000, 63, 0x3e, 0x3e, 0xc0),
    row(Rail::Ldo(21), 1_800_000, 25_000, 63, 0x3f, 0x3f, 0x80),
    row(Rail::Ldo(22), 725_000, 12_500, 63, 0x40, 0x40, 0x80),
    row(Rail::Ldo(23), 700_000, 25_000, 63, 0x41, 0x41, 0xc0),
    row(Rail::Ldo(24), 700_000, 25_000, 63, 0x42, 0x42, 0x80),
    row(Rail::Ldo(25), 700_000, 25_000, 63, 0x43, 0x43, 0x80),
    row(Rail::Buck(1), 200_000, 6250, 255, 0x18, 0x17, 0xc0),
    row(Rail::Buck(2), 200_000, 6250, 255, 0x1a, 0x19, 0xc0),
    row(Rail::Buck(3), 200_000, 6250, 255, 0x1c, 0x1b, 0xc0),
    row(Rail::Buck(4), 200_000, 6250, 255, 0x1e, 0x1d, 0xc0),
    row(Rail::Buck(5), 200_000, 6250, 255, 0x20, 0x1f, 0xc0),
    row(Rail::Buck(6), 200_000, 6250, 255, 0x22, 0x21, 0x80),
    row(Rail::Buck(7), 200_000, 6250, 255, 0x24, 0x23, 0xc0),
    row(Rail::Buck(8), 200_000, 6250, 255, 0x27, 0x26, 0x80),
    row(Rail::Buck(9), 200_000, 6250, 255, 0x29, 0x28, 0xc0),
];
const RAILS15: [Descriptor; 45] = [
    row(Rail::Ldo(1), 300_000, 12_500, 127, 0x2f, 0x4c, 0x03),
    row(Rail::Ldo(2), 300_000, 12_500, 63, 0x30, 0x4c, 0x0c),
    row(Rail::Ldo(3), 725_000, 12_500, 63, 0x31, 0x31, 0xc0),
    row(Rail::Ldo(4), 700_000, 25_000, 63, 0x32, 0x32, 0x80),
    row(Rail::Ldo(5), 1_800_000, 25_000, 63, 0x33, 0x33, 0x80),
    row(Rail::Ldo(6), 1_800_000, 25_000, 63, 0x34, 0x34, 0x80),
    row(Rail::Ldo(7), 700_000, 25_000, 63, 0x35, 0x35, 0x80),
    row(Rail::Ldo(8), 1_800_000, 25_000, 63, 0x36, 0x36, 0x80),
    row(Rail::Ldo(9), 725_000, 12_500, 63, 0x37, 0x37, 0x80),
    row(Rail::Ldo(10), 700_000, 25_000, 63, 0x38, 0x38, 0x80),
    row(Rail::Ldo(11), 700_000, 25_000, 63, 0x39, 0x39, 0x80),
    row(Rail::Ldo(12), 700_000, 25_000, 63, 0x3a, 0x3a, 0x80),
    row(Rail::Ldo(13), 700_000, 25_000, 63, 0x3b, 0x3b, 0xc0),
    row(Rail::Ldo(14), 700_000, 25_000, 63, 0x3c, 0x3c, 0x80),
    row(Rail::Ldo(15), 1_800_000, 25_000, 63, 0x3d, 0x3d, 0x80),
    row(Rail::Ldo(16), 1_800_000, 25_000, 63, 0x3e, 0x3e, 0x80),
    row(Rail::Ldo(17), 700_000, 25_000, 63, 0x3f, 0x3f, 0x80),
    row(Rail::Ldo(18), 1_800_000, 25_000, 63, 0x40, 0x40, 0xc0),
    row(Rail::Ldo(19), 700_000, 25_000, 63, 0x41, 0x41, 0xc0),
    row(Rail::Ldo(20), 700_000, 25_000, 63, 0x42, 0x42, 0xc0),
    row(Rail::Ldo(21), 725_000, 12_500, 63, 0x43, 0x43, 0x80),
    row(Rail::Ldo(22), 700_000, 25_000, 63, 0x44, 0x44, 0x80),
    row(Rail::Ldo(23), 300_000, 12_500, 127, 0x45, 0x4c, 0x30),
    row(Rail::Ldo(24), 725_000, 12_500, 63, 0x46, 0x46, 0xc0),
    row(Rail::Ldo(25), 1_800_000, 25_000, 63, 0x47, 0x47, 0x80),
    row(Rail::Ldo(26), 1_800_000, 25_000, 63, 0x48, 0x48, 0x80),
    row(Rail::Ldo(27), 700_000, 25_000, 63, 0x49, 0x49, 0xc0),
    row(Rail::Ldo(28), 1_800_000, 25_000, 63, 0x4a, 0x4a, 0x80),
    row(Rail::Ldo(29), 700_000, 25_000, 63, 0x4b, 0x4b, 0x80),
    row(Rail::Buck(1), 200_000, 6250, 255, 0x0f, 0x0e, 0xc0),
    row(Rail::Buck(2), 200_000, 6250, 255, 0x11, 0x10, 0xc0),
    row(Rail::Buck(3), 200_000, 6250, 255, 0x13, 0x12, 0x80),
    row(Rail::Buck(4), 200_000, 6250, 255, 0x15, 0x14, 0x80),
    row(Rail::Buck(5), 200_000, 6250, 255, 0x17, 0x16, 0xc0),
    row(Rail::Buck(6), 200_000, 6250, 255, 0x19, 0x18, 0xc0),
    row(Rail::Buck(7), 600_000, 12_500, 255, 0x1b, 0x1a, 0x80),
    row(Rail::Buck(8), 200_000, 6250, 255, 0x1d, 0x1c, 0xc0),
    row(Rail::Buck(9), 200_000, 6250, 255, 0x1f, 0x1e, 0x80),
    row(Rail::Buck(10), 200_000, 6250, 255, 0x22, 0x21, 0xc0),
    row(Rail::Buck(11), 200_000, 6250, 255, 0x24, 0x23, 0xc0),
    row(Rail::Buck(12), 200_000, 6250, 255, 0x26, 0x25, 0xc0),
    row(Rail::BuckD, 600_000, 12_500, 255, 0x28, 0x27, 0xc0),
    row(Rail::BuckA, 600_000, 12_500, 255, 0x2a, 0x29, 0xc0),
    row(Rail::BuckC, 200_000, 6250, 255, 0x2c, 0x2b, 0xc0),
    row(Rail::Boost, 2_600_000, 12_500, 127, 0x2e, 0x2d, 0xc0),
];
impl Chip {
    /// Rails in regulator ID order.
    pub const fn rails(self) -> &'static [Descriptor] {
        if self.main() { &RAILS14 } else { &RAILS15 }
    }
    /// Locate an output and its representable voltages.
    pub fn descriptor(self, rail: Rail) -> Result<&'static Descriptor> {
        self.rails()
            .iter()
            .find(|d| d.rail == rail)
            .ok_or(Error::Invalid(Invalid::Rail))
    }
}
/// One serialized transport shared by the rail providers of one PMIC.
/// Hold both borrows until a complete transition and settling delay.
pub struct Power<'a, B: ?Sized> {
    /// Running owner of the selected PMIC.
    pub pmic: &'a mut Controller,
    /// Bus addressing this PMIC's banks.
    pub bus: &'a mut B,
}

/// A binary level provider on a host-configured output. Keep a single
/// provider per physical rail. Use [`regulator::Manager`] to share it
/// across consumers. The voltage selector is left unchanged.
pub struct Switch {
    chip: Chip,
    rail: Rail,
    enabled: Mode,
}
impl Switch {
    /// Validate the rail and its active mode without I/O. Prefer
    /// [`Mode::Normal`] for an unconditional vote. The other active
    /// modes require the platform to hold their external controls.
    pub fn new(chip: Chip, rail: Rail, enabled: Mode) -> Result<Self> {
        let d = chip.descriptor(rail)?;
        if enabled == Mode::Off || d.encode(enabled).is_none() {
            return Err(Invalid::Mode.into());
        }
        Ok(Self {
            chip,
            rail,
            enabled,
        })
    }
    /// Bound output.
    pub const fn rail(&self) -> Rail {
        self.rail
    }
    fn request(&self, chip: Chip, level: u16) -> Result<Mode> {
        if chip != self.chip {
            return Err(Invalid::Rail.into());
        }
        match level {
            0 => Ok(Mode::Off),
            1 => Ok(self.enabled),
            _ => Err(Invalid::Level(level).into()),
        }
    }
}
impl<B: I2c + ?Sized> regulator::Level<Power<'_, B>> for Switch {
    type Error = Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, B>,
        h: &H,
        level: u16,
    ) -> Result<()> {
        let mode = self.request(power.pmic.chip(), level)?;
        power.pmic.set_mode(power.bus, h, self.rail, mode).await
    }
}
#[cfg(kani)]
#[kani::proof]
fn withdraw_switch() {
    let rail = Switch {
        chip: Chip::S2mpg15,
        rail: Rail::BuckA,
        enabled: Mode::Normal,
    };
    let level = kani::any();
    let wrong = kani::any();
    let chip = if wrong { Chip::S2mpg14 } else { Chip::S2mpg15 };
    let mode = rail.request(chip, level);
    assert_eq!(mode.is_ok(), !wrong && level <= 1);
    if let Ok(m) = mode {
        assert_eq!(m == Mode::Normal, level == 1);
        assert_eq!(m == Mode::Off, level == 0);
    }
}
/// Voltage constraint and optional ramp limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Voltage {
    /// Lowest acceptable voltage.
    pub min_uv: u32,
    /// Highest acceptable voltage.
    pub max_uv: u32,
    /// Slew rate in µV per µs if the driver should wait for settling.
    pub rate: Option<u32>,
}

/// Buck current warning comparator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Warning {
    /// Select soft threshold.
    pub soft: bool,
    /// Enable warning.
    pub enabled: bool,
    /// Use the extended count.
    pub count: bool,
    /// Suppress warnings during voltage changes.
    pub mask_dvs: bool,
    /// Five-bit threshold.
    pub level: u8,
    /// Two-bit debounce clock.
    pub debounce: u8,
}

impl Controller {
    /// A rail or meter write may still be settling. During thermistor
    /// setup or meter reset, finish with [`Self::recover_ntc`].
    pub const fn pending_settle(&self) -> bool {
        self.settle.pending()
    }

    /// Wait for the last rail or meter write. After a lost reply, first
    /// quiesce the bus and check the actual setting before relying on it.
    /// Further rail writes, start and stop also drain this wait.
    pub async fn settle<H: Sleep + ?Sized>(&mut self, h: &H) {
        self.settle.finish(h).await;
    }

    /// Current programmed enable state.
    pub async fn mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        rail: Rail,
    ) -> Result<Mode> {
        self.running()?;
        let d = self.chip().descriptor(rail)?;
        Ok(d.decode(PM.read_reg8(b, h, d.control).await.map_err(bus)?))
    }
    /// Change just the target field and allow the output to settle.
    pub async fn set_mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        mode: Mode,
    ) -> Result<()> {
        self.running()?;
        let d = self.chip().descriptor(rail)?;
        let bits = d.encode(mode).ok_or(Error::Invalid(Invalid::Mode))?;
        self.settle(h).await;
        if mode != Mode::Off {
            self.settle.arm(d.settle());
        }
        b.write_masked8(h, PM.addr, d.control, d.mask, bits)
            .await
            .map_err(bus)?;
        self.settle(h).await;
        if self.mode(b, h, rail).await? != mode {
            return Err(Fault::Readback(d.control).into());
        }
        Ok(())
    }
    /// Programmed selector and voltage independent of enable state.
    pub async fn voltage<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        rail: Rail,
    ) -> Result<Selection> {
        self.running()?;
        let d = self.chip().descriptor(rail)?;
        let selector =
            u16::from(PM.read_reg8(b, h, d.selector).await.map_err(bus)?) & d.range.max_sel;
        let uv = d
            .range
            .list(selector)
            .ok_or(Error::Invalid(Invalid::Voltage))?;
        Ok(Selection { selector, uv })
    }
    /// Choose the lowest in-range voltage, preserving the mode and all
    /// reserved bits. If requested, wait for the full ramp in either direction.
    pub async fn set_voltage<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        request: Voltage,
    ) -> Result<Selection> {
        self.running()?;
        let d = self.chip().descriptor(rail)?;
        let invalid = Error::Invalid(Invalid::Voltage);
        let target = d.range.map(request.min_uv, request.max_uv).ok_or(invalid)?;
        if request.rate == Some(0) {
            return Err(invalid);
        }
        self.settle(h).await;
        let ramp = match request.rate {
            Some(rate) => {
                let old = self.voltage(b, h, rail).await?;
                if old == target {
                    return Ok(target);
                }
                ramp_time(old.uv, target.uv, rate).ok_or(invalid)?
            }
            None => Duration::ZERO,
        };
        self.settle.arm(ramp);
        b.write_masked8(
            h,
            PM.addr,
            d.selector,
            d.range.max_sel as u8,
            target.selector as u8,
        )
        .await
        .map_err(bus)?;
        self.settle(h).await;
        if self.voltage(b, h, rail).await? != target {
            return Err(Fault::Readback(d.selector).into());
        }
        Ok(target)
    }
    /// Write and verify the VGPIO power-control selectors in PCTRLSEL
    /// order. Requires eleven bytes on S2MPG14 and ten on S2MPG15.
    /// Keep dependent rails quiescent until the whole table succeeds.
    /// After interruption reapply the complete table.
    pub async fn power_controls<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        table: &[u8],
    ) -> Result<()> {
        self.running()?;
        let (reg, len) = if self.chip().main() {
            (0x97, 11)
        } else {
            (0xa6, 10)
        };
        write_table(b, h, reg, len, table).await
    }
    /// Configure BUCK_OCP_CTRL1 onwards. Requires five bytes on S2MPG14
    /// and eight on S2MPG15. Reapply the complete table after interruption.
    pub async fn protection<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        table: &[u8],
    ) -> Result<()> {
        self.running()?;
        let (reg, len) = if self.chip().main() {
            (0xad, 5)
        } else {
            (0xb9, 8)
        };
        write_table(b, h, reg, len, table).await
    }
    /// Program SMPL_WARN detection time, hysteresis and level codes.
    pub async fn low_battery<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        detection: u8,
        hysteresis: u8,
        level: u8,
    ) -> Result<()> {
        self.running()?;
        if !self.chip().main() {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        if detection > 7 || hysteresis > 3 || level > 7 {
            return Err(Error::Invalid(Invalid::Setting));
        }
        field(
            b,
            h,
            PM,
            0x16,
            u8::MAX,
            detection | (hysteresis << 3) | (level << 5),
        )
        .await
    }
    /// Program one warning comparator and its debounce field. Other
    /// comparators sharing that clock register retain their settings.
    pub async fn warning<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        w: Warning,
    ) -> Result<()> {
        self.running()?;
        let bits = w.encode().ok_or(Invalid::Setting)?;
        let (reg, debounce, shift) = warning_registers(self.chip(), rail, w.soft)?;
        field(b, h, PM, debounce, 3 << shift, w.debounce << shift).await?;
        field(b, h, PM, reg, u8::MAX, bits).await
    }
    /// Read the comparator and its own debounce field without changing
    /// any threshold. Serialize with other owners of these registers.
    pub async fn warning_config<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        rail: Rail,
        soft: bool,
    ) -> Result<Warning> {
        self.running()?;
        let (reg, debounce, shift) = warning_registers(self.chip(), rail, soft)?;
        let bits = PM.read_reg8(b, h, reg).await.map_err(bus)?;
        let clock = PM.read_reg8(b, h, debounce).await.map_err(bus)?;
        Ok(Warning::decode(bits, clock >> shift, soft))
    }
}

impl Warning {
    fn encode(self) -> Option<u8> {
        if self.level > 31 || self.debounce > 3 {
            return None;
        }
        Some(
            (u8::from(self.enabled) << 7)
                | (u8::from(self.count) << 6)
                | (u8::from(self.mask_dvs) << 5)
                | self.level,
        )
    }
    fn decode(bits: u8, debounce: u8, soft: bool) -> Self {
        Self {
            soft,
            enabled: bits & 128 != 0,
            count: bits & 64 != 0,
            mask_dvs: bits & 32 != 0,
            level: bits & 31,
            debounce: debounce & 3,
        }
    }
}

fn warning_registers(chip: Chip, rail: Rail, soft: bool) -> Result<(u8, u8, u8)> {
    let soft = u8::from(soft);
    match (chip, rail) {
        (Chip::S2mpg14, Rail::Buck(n @ (2 | 3 | 7))) => {
            let index = match n {
                2 => 0,
                3 => 1,
                _ => 2,
            };
            Ok((0xbb + 3 * soft + index, 0xc1 + soft, 4 - 2 * index))
        }
        (Chip::S2mpg15, Rail::Buck(2)) => Ok((0xc7 + soft, 0xc9, 2 - 2 * soft)),
        _ => Err(Invalid::Rail.into()),
    }
}

// A single transaction on I²C can span multiple ACPM commands. Verify
// every byte, including both sides of the eight-byte command boundary.
async fn write_table<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    reg: u8,
    len: usize,
    table: &[u8],
) -> Result<()> {
    let mut data = [0; 12];
    if table.len() != len || len == 0 || len >= data.len() {
        return Err(Invalid::Setting.into());
    }
    data[0] = reg;
    data[1..=len].copy_from_slice(table);
    PM.send(b, h, &data[..=len]).await.map_err(bus)?;
    let readback = &mut data[..len];
    PM.write_read(b, h, &[reg], readback).await.map_err(bus)?;
    if let Some(i) = readback.iter().zip(table).position(|(a, b)| a != b) {
        return Err(Fault::Readback(reg + i as u8).into());
    }
    Ok(())
}

#[cfg(kani)]
#[kani::proof]
fn warning_fields() {
    let bits: u8 = kani::any();
    let clock: u8 = kani::any();
    let soft: bool = kani::any();
    let w = Warning::decode(bits, clock, soft);
    assert_eq!(w.encode(), Some(bits));
    assert_eq!(w.debounce, clock & 3);
    assert_eq!(w.soft, soft);
    let req = Warning {
        level: kani::any(),
        debounce: kani::any(),
        ..w
    };
    if let Some(encoded) = req.encode() {
        assert_eq!(Warning::decode(encoded, req.debounce, soft), req);
    } else {
        assert!(req.level > 31 || req.debounce > 3);
    }
}
