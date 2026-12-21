//! Per-revision receiver programming. GS and Exynos use different
//! analog settings for 5.4. Select one explicitly. Linux
//! `__set_phy_cfg_0501_*`, `__set_phy_cfg_0502_*`,
//! `__set_phy_cfg_0504_*` and `__set_phy_cfg_0800_*`.
use crate::{Error, Fault, Invalid, Plan, Profile, Result, regs as r, wire::Bias};
use hw::{Mmio, Reg, Window};

/// Slice whose analog parameters are being adjusted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bank {
    /// Dedicated differential clock.
    Clock,
    /// Physical data lane or trio.
    Data(u8),
}
/// Calibration register selector. Enable, reset and shared bias cannot
/// be modified by per-port trims.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parameter {
    /// GNR_CON1.
    General,
    /// ANA_CON0 through ANA_CON7.
    Analog(u8),
    /// DESKEW_CON4.
    Deskew,
    /// Trio framing and recovery control, indices zero through two.
    Framing(u8),
    /// CDR control.
    Recovery,
}
impl Parameter {
    fn reg(self) -> Option<Reg<u32>> {
        Some(match self {
            Self::General => r::GNR1,
            Self::Analog(i) if i < 8 => r::ANA.at(usize::from(i), 4),
            Self::Deskew => r::DESKEW4,
            Self::Framing(0) => r::CRC0,
            Self::Framing(1) => r::CRC1,
            Self::Framing(2) => r::CRC2,
            Self::Recovery => r::CDR,
            _ => return None,
        })
    }
}

/// Replace selected low-halfword bits after the revision settings.
/// Parameters are supplied by the integration layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Trim {
    /// Target slice.
    pub bank: Bank,
    /// Register within the slice.
    pub parameter: Parameter,
    /// Bits selected.
    pub mask: u16,
    /// New field bits, already shifted into place.
    pub value: u16,
}
impl Trim {
    /// Validate the complete selector and reject bits outside the mask.
    pub fn validate(self, p: Plan) -> Result<()> {
        let bank = match self.bank {
            Bank::Clock => p.clock(),
            Bank::Data(i) => i < p.link.lanes().count(),
        };
        let valid = match self.parameter {
            Parameter::Analog(i) => match p.profile {
                Profile::External | Profile::D51 => false,
                Profile::D52 { stepping, combo } => {
                    i < 4
                        || (i == 7
                            && combo
                            && stepping & 1 == 0
                            && matches!(self.bank, Bank::Data(0..=2)))
                }
                Profile::Gs54 | Profile::Gs54Split => {
                    matches!(i, 2 | 3) || (i == 7 && matches!(self.bank, Bank::Data(_)))
                }
                Profile::Dc54 | Profile::Dc54R2 => {
                    !p.clock() || i < 5 || (i == 7 && matches!(self.bank, Bank::Data(0..=2)))
                }
                Profile::Dc80 => !p.clock() || i < 5,
            },
            Parameter::Deskew => matches!(self.bank, Bank::Data(_)) && p.clock(),
            Parameter::Framing(0) | Parameter::Recovery => !p.clock() && p.profile == Profile::Dc80,
            Parameter::Framing(_) => !p.clock(),
            Parameter::General => true,
        };
        if matches!(p.profile, Profile::D51 | Profile::External)
            || !bank
            || !valid
            || self.mask == 0
            || self.value & !self.mask != 0
            || self.parameter.reg().is_none()
        {
            return Err(Invalid::Trim.into());
        }
        Ok(())
    }
}

#[inline]
pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
pub(crate) fn update(m: &impl Mmio, reg: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    m.write(reg, (read(m, reg)? & !mask) | (value & mask));
    Ok(())
}
pub(crate) fn verify(m: &impl Mmio, reg: Reg<u32>, mask: u32, want: u32) -> Result<()> {
    let v = read(m, reg)?;
    if v & mask != want {
        return Err(Fault::Slice(v).into());
    }
    Ok(())
}
fn enable(m: &impl Mmio, on: bool) -> Result<()> {
    m.write(r::GNR0, u32::from(on));
    verify(m, r::GNR0, 1, u32::from(on))
}

pub(crate) fn set_bias(m: &impl Mmio, reg: Reg<u32>, value: u32) -> Result<()> {
    m.write(reg, value);
    let actual = read(m, reg)?;
    if actual & 0xffff != value {
        return Err(Error::from(Fault::Bias(actual)));
    }
    Ok(())
}

pub(crate) fn bias(m: &impl Mmio, mode: Bias, common: bool) -> Result<()> {
    let write = |reg, value| set_bias(m, reg, value);
    if common {
        for (i, v) in [0x10, 0x110, 0x3223].into_iter().enumerate() {
            write(r::BIAS_CTRL.at(i, 4), v)?;
        }
    }
    match mode {
        Bias::V54 => {}
        Bias::V54Trio => write(r::BIAS_MODE, 0x40)?,
        Bias::V80 | Bias::V80Trio => {
            let trio = mode == Bias::V80Trio;
            write(r::BIAS_MODE, if trio { 0x240 } else { 0x200 })?;
            for (i, v) in [0x500, if trio { 0x10 } else { 0 }, 0x3d40, 0x1e00, 0x1300]
                .into_iter()
                .enumerate()
            {
                write(r::BIAS_EXT.at(i, 4), v)?;
            }
        }
    }
    Ok(())
}

/// Disable a whole receiver without touching unrelated data lanes.
pub(crate) fn disable(clock: &impl Mmio, data: &impl Mmio, p: Plan) -> Result<()> {
    if p.profile == Profile::D51 {
        return Ok(());
    }
    if p.clock() {
        enable(clock, false)?;
    }
    for i in 0..p.link.lanes().count() {
        enable(
            &Window::new(data, usize::from(i) * p.profile.stride()),
            false,
        )?;
    }
    Ok(())
}

fn apply(m: &impl Mmio, bank: Bank, trims: &[Trim]) -> Result<()> {
    for t in trims.iter().filter(|t| t.bank == bank) {
        let reg = t.parameter.reg().ok_or(Invalid::Trim)?;
        let mask = u32::from(t.mask);
        let value = u32::from(t.value);
        update(m, reg, mask, value)?;
        verify(m, reg, mask, value)?;
    }
    Ok(())
}

fn sparse(clock: &impl Mmio, data: &impl Mmio, p: Plan) -> Result<()> {
    let t = p.timing;
    clock.write(r::LEGACY_CLK, 2);
    update(clock, r::LEGACY_TIME, 0xff, 1)?;
    for i in 0..p.link.lanes().count() {
        let m = Window::new(data, usize::from(i) * 0x400);
        update(&m, r::LEGACY_DESKEW, 1, u32::from(t.deskew))?;
        update(&m, r::LEGACY_DELAY, 3 << 5, u32::from(t.delay) << 5)?;
        update(&m, r::LEGACY_MODE, 4, u32::from(t.slow) << 2)?;
        update(&m, r::LEGACY_SETTLE, 0xff, u32::from(t.cycles))?;
        verify(&m, r::LEGACY_SETTLE, 0xff, u32::from(t.cycles))?;
    }
    Ok(())
}

fn analog<const N: usize>(m: &impl Mmio, values: [u32; N]) {
    for (i, v) in values.into_iter().enumerate() {
        m.write(r::ANA.at(i, 4), v);
    }
}

fn clock_slice(m: &impl Mmio, p: Plan, trims: &[Trim]) -> Result<()> {
    let t = p.timing;
    let v8 = p.profile == Profile::Dc80;
    if matches!(p.profile, Profile::D52 { .. }) {
        enable(m, true)?;
    }
    m.write(r::GNR1, if v8 { 0x3d40 } else { 0x1450 });
    match p.profile {
        Profile::D52 { stepping, .. } => {
            let fast = stepping >= 2 && t.rate > 4500;
            analog(
                m,
                [
                    if fast { 0 } else { 4 },
                    if fast { 0x8000 } else { 0x9000 },
                    5 | (u32::from(t.divider) << 8),
                    0x600,
                ],
            );
        }
        Profile::Gs54 | Profile::Gs54Split => {
            m.write(r::ANA.at(2, 4), 2);
            m.write(r::ANA.at(3, 4), 0x600);
        }
        Profile::Dc54 => analog(m, [1, 0xea40, 2, 0x8600, 0x4000]),
        Profile::Dc54R2 => analog(m, [1, 0xe800, 4, 0x8600, 0x4000]),
        Profile::Dc80 => analog(m, [4, 0xa0f0, 2, 0x8600, 0x4000]),
        _ => return Err(Invalid::State.into()),
    }
    m.write(r::TIME0, if v8 { 0x309 } else { 0x301 });
    if v8 {
        m.write(r::DESKEW0, 1);
    }
    apply(m, Bank::Clock, trims)?;
    if p.profile.delayed() {
        enable(m, true)?;
    }
    Ok(())
}

fn data_analog(m: &impl Mmio, p: Plan, i: u8) {
    let t = p.timing;
    let delay = u32::from(t.delay) << 8;
    match p.profile {
        Profile::D52 { stepping, combo } => {
            let fast = stepping >= 2 && t.rate > 4500;
            let rx = if stepping & 1 != 0 { 0x8085 } else { 5 };
            let tuning = if fast {
                0x8260
            } else if stepping >= 2 && t.rate == 4500 {
                0x9260
            } else {
                0x9000
            };
            analog(m, [if fast { 0 } else { 4 }, tuning, rx | delay, 0x600]);
            if stepping & 1 == 0 && combo && i < 3 {
                m.write(r::ANA.at(7, 4), 0x40);
            }
        }
        Profile::Gs54 | Profile::Gs54Split => {
            let rx = if p.profile == Profile::Gs54Split {
                0x8082
            } else {
                2
            };
            m.write(r::ANA.at(2, 4), rx | delay);
            m.write(r::ANA.at(3, 4), 0x600);
            m.write(r::ANA.at(7, 4), 0x40);
        }
        Profile::Dc54 | Profile::Dc54R2 => {
            if p.clock() {
                analog(m, [1, 0xea40, 4 | delay, 0x8600, 0x4000]);
                if i < 3 {
                    m.write(r::ANA.at(7, 4), 0x40);
                }
            } else {
                let (voltage, equalizer) = if p.profile == Profile::Dc54 {
                    (0xb7f9, 0x608)
                } else {
                    (0xb640, 0x638)
                };
                analog(
                    m,
                    [0xfb, voltage, 5, 0x8600, 0x4000, 0x200, equalizer, 0x40],
                );
            }
        }
        Profile::Dc80 if p.clock() => analog(
            m,
            [
                4,
                0xa0f0,
                2 | delay,
                0x8600,
                if i < 3 { 0x4000 } else { 0x2000 },
            ],
        ),
        Profile::Dc80 => analog(m, [0x31, 0xb349, 5, 0x8600, 0x4040, 0x2200, 0xe08, 0x40]),
        _ => {}
    }
}

fn data_slice(m: &impl Mmio, p: Plan, i: u8, trims: &[Trim]) -> Result<()> {
    let t = p.timing;
    let v8 = p.profile == Profile::Dc80;
    if matches!(p.profile, Profile::D52 { .. }) {
        enable(m, true)?;
    }
    m.write(r::GNR1, if v8 { 0x3d40 } else { 0x1450 });
    data_analog(m, p, i);
    update(m, r::TIME0, 0x1ff, t.word())?;
    m.write(r::TIME1, if p.clock() { 3 } else { 0x34 });
    if p.clock() || !v8 {
        update(m, r::DESKEW0, 1, u32::from(t.deskew))?;
    }
    if p.clock() {
        m.write(r::DESKEW4, 0x81a);
    } else {
        if v8 {
            m.write(r::CRC0, 0x1000);
        }
        m.write(r::CRC1, 0x1501);
        m.write(
            r::CRC2,
            match p.profile {
                Profile::Dc54 => 0x32,
                Profile::Dc54R2 => 0x33,
                _ => 0x23,
            },
        );
        if v8 {
            m.write(r::CDR, 0x80);
        }
    }
    apply(m, Bank::Data(i), trims)?;
    if p.profile.delayed() {
        enable(m, true)?;
    }
    verify(m, r::TIME0, 0x1ff, t.word())
}

pub(crate) fn configure(
    clock: &impl Mmio,
    data: &impl Mmio,
    p: Plan,
    trims: &[Trim],
) -> Result<()> {
    if p.profile == Profile::D51 {
        return sparse(clock, data, p);
    }
    if p.clock() {
        clock_slice(clock, p, trims)?;
    }
    for i in 0..p.link.lanes().count() {
        let m = Window::new(data, usize::from(i) * p.profile.stride());
        data_slice(&m, p, i, trims)?;
    }
    Ok(())
}
