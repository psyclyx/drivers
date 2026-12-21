//! Prevalidated frame programs.
//!
//! linux: imx471_set_ctrl, imx858_set_ctrl, s5kgnk_set_ctrl, ov13b10_update_digital_gain,
//! ov13b10_set_ctrl, s5kjn5_set_ctrl and the vendor set_shutter,
//! set_shutter_frame_length and set_gain handlers.
use super::{Applied, Chip, Codes, Gain, Mode, byte, word};
use crate::{Command, Frame, Gate, Invalid, Register, Result, Width, Write};
use core::time::Duration;
/// Complete parameters of one image in standard single-exposure mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controls {
    /// Frame length, including blanking, in lines.
    pub frame: u16,
    /// Coarse integration in line periods.
    pub exposure: u16,
    /// Analogue and digital gain request.
    pub gain: Gain,
}

impl Controls {
    /// Convert requested exposure and minimum period to line counts.
    /// Extend the frame when required for the integration margin.
    pub fn timed(
        chip: Chip,
        mode: Mode,
        period: Duration,
        exposure: Duration,
        gain: Gain,
    ) -> Result<Self> {
        mode.validate(chip)?;
        let l = chip.limits();
        let exposure = mode
            .lines(exposure)
            .ok_or(Invalid::Exposure)?
            .max(l.minimum);
        let frame = mode
            .lines(period)
            .ok_or(Invalid::Exposure)?
            .max(mode.minimum_frame)
            .max(exposure.checked_add(l.margin).ok_or(Invalid::Exposure)?);
        let settings = Self {
            frame,
            exposure,
            gain,
        };
        settings.check(chip, mode)?;
        Ok(settings)
    }
    pub(super) fn check(self, chip: Chip, mode: Mode) -> Result<Codes> {
        let l = chip.limits();
        if self.frame < mode.minimum_frame
            || self.frame > l.frame
            || self.exposure < l.minimum
            || self.exposure > self.frame.saturating_sub(l.margin)
        {
            return Err(Invalid::Exposure.into());
        }
        self.gain.encode(chip)
    }
    /// Build a frame list without bus access. Supply the last confirmed
    /// frame length to shorten exposure before shortening an active
    /// frame. Use `None` only when preparing a stopped sensor.
    pub fn program(self, chip: Chip, mode: Mode, previous: Option<u16>) -> Result<Program> {
        mode.validate(chip)?;
        let codes = self.check(chip, mode)?;
        if previous.is_some_and(|n| n < mode.minimum_frame || n > chip.limits().frame) {
            return Err(Invalid::Exposure.into());
        }
        let mut p = Program::new(chip.hold(), codes, Applied::single(self));
        match chip {
            Chip::Imx471 | Chip::Imx858 => {
                // Hold FLL at the requested value instead of allowing
                // automatic frame extension to change the capture rate.
                p.write(byte(0x0350).set(0))?;
                if chip == Chip::Imx471 {
                    p.write(byte(0x3ff9).set(1))?;
                } else {
                    p.shift(0)?;
                }
            }
            Chip::Ov02b10 => p.write(byte(0xfd).set(1))?,
            Chip::Gc02m1b => p.write(byte(0xfe).set(0))?,
            _ => (),
        }
        if let (Chip::Gc02m1b, Some(prior)) = (chip, previous) {
            gc_timing(prior, self.frame, self.exposure, |offset, value| {
                p.write(byte(offset).set(value.into()))
            })?;
        } else if previous.is_some_and(|prior| prior > self.frame) {
            p.shutter(chip, self.exposure)?;
            p.frame_length(chip, self.frame)?;
        } else {
            p.frame_length(chip, self.frame)?;
            p.shutter(chip, self.exposure)?;
        }
        p.gain(chip)?;
        Ok(p)
    }
}

pub(super) const COMMANDS: usize = 12;

/// Prevalidated control program. Hold the program until any queued
/// [Frame] has been consumed. All writes use scalar bus transactions.
#[derive(Clone, Copy, Debug)]
pub struct Program {
    list: [Command<'static>; COMMANDS],
    used: u8,
    hold: Option<Gate>,
    codes: Codes,
    applied: Applied,
}
impl Program {
    const fn new(hold: Option<Gate>, codes: Codes, applied: Applied) -> Self {
        Self {
            list: [Command::Delay(Duration::ZERO); COMMANDS],
            used: 0,
            hold,
            codes,
            applied,
        }
    }
    // linux: IMX858 static_ctx and imx858_custom1_setting. The
    // secondary bank is the second populated entry for this chip.
    pub(super) fn imx858(applied: Applied) -> Result<Self> {
        let chip = Chip::Imx858;
        let c = applied.primary();
        let mut p = Self::new(chip.hold(), c.gain.encode(chip)?, applied);
        p.write(byte(0x0350).set(u32::from(applied.automatic())))?;
        p.frame_length(chip, c.frame)?;
        p.shift(applied.shift())?;
        p.shutter(chip, c.exposure)?;
        if let Some(short) = applied.secondary() {
            let gain = short.gain.encode(chip)?;
            p.write(word(0x0224).set(u32::from(short.lines)))?;
            p.write(word(0x0204).set(u32::from(p.codes.analog)))?;
            p.write(word(0x0216).set(u32::from(gain.analog)))?;
            p.write(word(0x020e).set(u32::from(p.codes.digital)))?;
            p.write(word(0x0218).set(u32::from(gain.digital)))?;
        } else {
            p.gain(chip)?;
        }
        Ok(p)
    }
    fn shift(&mut self, value: u8) -> Result<()> {
        self.push(Command::Modify {
            reg: byte(0x3160),
            mask: 7,
            value: u32::from(value),
        })
    }
    /// Quantized frame settings. Publish after successful application.
    pub const fn applied(&self) -> Applied {
        self.applied
    }
    /// Commands in sensor order, excluding optional group hold.
    pub fn commands(&self) -> &[Command<'static>] {
        &self.list[..usize::from(self.used)]
    }
    /// Primary native gain fields encoded in this list.
    pub const fn codes(&self) -> Codes {
        self.codes
    }
    /// Borrow the list with a nonzero request ID for [crate::FrameQueue].
    pub fn frame(&self, id: u64) -> Frame<'_> {
        Frame {
            id,
            hold: self.hold,
            commands: self.commands(),
        }
    }
    fn push(&mut self, step: Command<'static>) -> Result<()> {
        let i = usize::from(self.used);
        *self.list.get_mut(i).ok_or(Invalid::Length(i + 1))? = step;
        self.used += 1;
        Ok(())
    }
    fn write(&mut self, op: Write) -> Result<()> {
        self.push(Command::Write(op))
    }
    fn pair(&mut self, at: u32, value: u16) -> Result<()> {
        self.write(byte(at).set(u32::from(value >> 8)))?;
        self.write(byte(at + 1).set(u32::from(value & 255)))
    }
    fn frame_length(&mut self, chip: Chip, lines: u16) -> Result<()> {
        match chip {
            Chip::Imx471 | Chip::Imx858 | Chip::Imx858Linear | Chip::Isocell(_) | Chip::S5kgnk => {
                self.write(word(0x0340).set(u32::from(lines)))
            }
            Chip::Ov13b10 => self.write(word(0x380e).set(u32::from(lines))),
            Chip::Gc02m1b => self.pair(0x41, lines),
            Chip::Ov02b10 => {
                self.pair(0x14, lines.checked_sub(1220).ok_or(Invalid::Exposure)?)?;
                self.write(byte(0xfe).set(2))
            }
        }
    }
    fn shutter(&mut self, chip: Chip, lines: u16) -> Result<()> {
        let v = u32::from(lines);
        match chip {
            Chip::Imx471 | Chip::Imx858 | Chip::Imx858Linear | Chip::Isocell(_) | Chip::S5kgnk => {
                self.write(word(0x0202).set(v))
            }
            Chip::Ov13b10 => self.write(Register::new(0x3500, Width::U24).set(v)),
            Chip::Gc02m1b => self.pair(3, lines),
            Chip::Ov02b10 => {
                self.write(byte(0x0f).set(v & 255))?;
                self.write(byte(0x0e).set(v >> 8))?;
                self.write(byte(0xfe).set(2))
            }
        }
    }
    fn gain(&mut self, chip: Chip) -> Result<()> {
        let analog = u32::from(self.codes.analog);
        let digital = u32::from(self.codes.digital);
        match chip {
            Chip::Imx858Linear | Chip::S5kgnk => self.write(word(0x0204).set(analog)),
            Chip::Imx471 | Chip::Imx858 | Chip::Isocell(_) => {
                self.write(word(0x0204).set(analog))?;
                self.write(word(0x020e).set(digital))
            }
            Chip::Ov13b10 => {
                self.write(word(0x3508).set(analog))?;
                self.write(byte(0x350c).set((digital & 3) << 6))?;
                self.write(byte(0x350b).set((digital >> 2) & 255))?;
                self.write(byte(0x350a).set(digital >> 10))
            }
            Chip::Ov02b10 => {
                self.write(byte(0x22).set(analog))?;
                self.write(byte(0xfe).set(2))
            }
            Chip::Gc02m1b => {
                self.write(byte(0xb6).set(analog))?;
                self.pair(0xb1, self.codes.digital)
            }
        }
    }
}

// GC02M1B has no group hold in the public programming sequence. Treat
// each byte as potentially visible, including after a failed transfer.
// Keep the vendor high then low writes, prefixing an extra low byte only
// if the preceding value could form an illegal intermediate field.
pub(super) fn gc_timing(
    previous: u16,
    target: u16,
    shutter: u16,
    mut put: impl FnMut(u32, u8) -> Result<()>,
) -> Result<()> {
    let max_frame = previous.max(target);
    let l = Chip::Gc02m1b.limits();
    let ceiling = max_frame - l.margin;
    // An unknown low byte after replacing the high byte could go
    // below minimum integration or exceed the allowed shutter.
    let guard = shutter < 256 || (shutter | 255) > ceiling;
    // Make room for the guard byte even when the old exposure is
    // exactly on a 256-line boundary. The final 14-bit frame has
    // ceiling 0x3fef, so this never crosses the field limit.
    let period = if guard {
        max_frame + l.minimum.saturating_sub(ceiling & 255)
    } else {
        max_frame
    };
    if period > previous {
        put(0x41, (period >> 8) as u8)?;
        put(0x42, period as u8)?;
    }
    if guard {
        put(4, l.minimum as u8)?;
    }
    put(3, (shutter >> 8) as u8)?;
    put(4, shutter as u8)?;
    if target < period {
        // On a high-byte decrement, preserve at least the new period.
        if (target as u8) > (period as u8) {
            put(0x42, target as u8)?;
        }
        put(0x41, (target >> 8) as u8)?;
        put(0x42, target as u8)?;
    }
    Ok(())
}
