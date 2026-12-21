//! Idle orientation, test patterns and register diagnostics.
//!
//! linux: imx471_set_ctrl, ov13b10_set_ctrl_{hflip,vflip},
//! imx858_set_test_pattern, get_sensor_temperature,
//! set_mirror_flip and set_test_pattern_mode.
use super::{Chip, Sensor, byte, word};
use crate::{Buffers, Bus, Command, Invalid, Result, Unsupported};
use hw::{Diag, Sleep};
use i2c::Addr;

/// Mirroring and row order. Lock the image layout before streaming.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Orientation {
    /// Mirror each output row.
    pub horizontal: bool,
    /// Reverse the row order.
    pub vertical: bool,
}
impl Orientation {
    /// Standard image orientation low two bits.
    pub const fn code(self) -> u32 {
        self.horizontal as u32 | ((self.vertical as u32) << 1)
    }
}

/// Initial window offsets allow idempotent OV13B10 phase compensation.
#[derive(Debug, Clone, Copy)]
pub(super) struct Origin {
    pub format: u8,
    pub horizontal_offset: u8,
    pub vertical_offset: u8,
}
impl Origin {
    pub(super) fn apply(self, orientation: Orientation) -> Result<[u8; 3]> {
        let horizontal_offset = self
            .horizontal_offset
            .checked_add(u8::from(orientation.horizontal))
            .ok_or(Invalid::Mode)?;
        let vertical_offset = self
            .vertical_offset
            .checked_sub(u8::from(orientation.vertical))
            .ok_or(Invalid::Mode)?;
        let mut format = self.format;
        if orientation.horizontal {
            format &= !8;
        }
        if orientation.vertical {
            format |= 0x30;
        }
        Ok([format, horizontal_offset, vertical_offset])
    }
}
impl Sensor {
    pub(super) async fn capture_origin<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Origin>> {
        if self.chip != Chip::Ov13b10 {
            return Ok(None);
        }
        Ok(Some(Origin {
            format: self.fetch(b, h, byte(0x3820)).await? as u8,
            horizontal_offset: self.fetch(b, h, byte(0x3811)).await? as u8,
            vertical_offset: self.fetch(b, h, byte(0x3813)).await? as u8,
        }))
    }
    /// Program output orientation in standby. OV13B10 compensates the
    /// first-pixel phase with the mode's initial crop offsets. Update
    /// receiver Bayer order separately for the other layouts. S5KGNK
    /// owns the whole mode-select word and has no orientation control.
    pub async fn orient<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        orientation: Orientation,
    ) -> Result<()> {
        self.idle()?;
        self.mode().ok_or(Invalid::State)?;
        let write = |reg, value| Command::Write(byte(reg).set(value));
        let steps: &[_] = match self.chip {
            Chip::Ov13b10 => {
                let [format, horizontal_offset, vertical_offset] =
                    self.origin.ok_or(Invalid::State)?.apply(orientation)?;
                &[
                    Command::Modify {
                        reg: byte(0x3820),
                        mask: 0x38,
                        value: u32::from(format),
                    },
                    write(0x3811, u32::from(horizontal_offset)),
                    write(0x3813, u32::from(vertical_offset)),
                ]
            }
            Chip::Imx858Linear | Chip::S5kgnk => return Err(Unsupported::Control.into()),
            Chip::Gc02m1b => &[write(0xfe, 0), write(0x17, 0x80 | orientation.code())],
            Chip::Ov02b10 => &[write(0xfd, 1), write(0x12, orientation.code()), write(1, 1)],
            _ => &[Command::Modify {
                reg: byte(0x0101),
                mask: 3,
                value: orientation.code(),
            }],
        };
        self.device.execute(b, h, steps, Buffers::empty()).await?;
        Ok(())
    }
    /// Select a sensor test generator. Zero disables it. IMX471 and
    /// the ISOCELL format accept 1 through 4 for solid, bars, fade and
    /// PN9. IMX858 exposes solid and bars. OV13B10 has four bar types.
    /// GC02M1B has a single pattern. OV02B10 and S5KGNK have no verified generator.
    pub async fn pattern<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: u8,
    ) -> Result<()> {
        self.device.usable()?;
        self.mode().ok_or(Invalid::State)?;
        let pattern = u32::from(mode);
        let write = |reg, value| Command::Write(byte(reg).set(value));
        let steps: &[_] = match self.chip {
            Chip::Imx471 if mode <= 4 => &[write(0x0600, pattern)],
            Chip::Imx858 if mode <= 2 => &[write(0x0601, pattern)],
            Chip::Isocell(_) if mode <= 4 => &[Command::Write(word(0x0600).set(pattern))],
            Chip::Gc02m1b if mode <= 1 => {
                &[write(0xfe, 1), write(0x8c, 0x10 | pattern), write(0xfe, 0)]
            }
            Chip::Ov13b10 if mode <= 4 => &[Command::Modify {
                reg: byte(0x5080),
                mask: if mode == 0 { 0x80 } else { 0x8c },
                value: if mode == 0 {
                    0
                } else {
                    0x80 | ((pattern - 1) << 2)
                },
            }],
            Chip::Ov02b10 | Chip::Imx858Linear | Chip::S5kgnk => {
                return Err(Unsupported::Control.into());
            }
            _ => return Err(Invalid::Value(pattern).into()),
        };
        self.device.execute(b, h, steps, Buffers::empty()).await?;
        Ok(())
    }
    /// Read the frame counter. A value of 0xFF indicates standby.
    pub async fn frame_count<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        if !self.chip.counter() {
            return Err(Unsupported::Control.into());
        }
        Ok(self.device.read(b, h, byte(5)).await? as u8)
    }
    /// Wait for a live frame counter. With a previous count, wait for
    /// advancement. Counter wrap through zero is allowed. A bound with a
    /// zero limit samples once. Timeout leaves streaming enabled.
    pub async fn wait_frame<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        previous: Option<u8>,
        bound: hw::Bound,
    ) -> Result<u8> {
        if self.device.usable()? != crate::State::Streaming {
            return Err(Invalid::State.into());
        }
        if !self.chip.counter() {
            return Err(Unsupported::Control.into());
        }
        if !bound.is_paced() {
            return Err(Invalid::Interval.into());
        }
        let mut wait = hw::wait::Paced::start(h, crate::Wait::Value(5), bound);
        loop {
            let count = self.frame_count(b, h).await?;
            if count != 255 && previous != Some(count) {
                return wait.ready(Ok(count));
            }
            wait.not_yet(u32::from(count)).await?;
        }
    }
    /// Enable IMX858's temperature monitor. The embedding allows the
    /// sensor conversion time before reading the result.
    pub async fn monitor<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enable: bool,
    ) -> Result<()> {
        if self.chip != Chip::Imx858 {
            return Err(Unsupported::Control.into());
        }
        self.device
            .write(b, h, byte(0x0138).set(u32::from(enable)))
            .await
    }
    /// Read the clipped IMX858 temperature result in degrees Celsius.
    pub async fn temperature<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<i8> {
        if self.chip != Chip::Imx858 {
            return Err(Unsupported::Control.into());
        }
        let raw = self.device.read(b, h, byte(0x013a)).await? as u8;
        Ok(degrees(raw))
    }
}
pub(super) const fn degrees(raw: u8) -> i8 {
    match raw {
        0x61..=0x7f => 97,
        0x80..=0xe2 => -30,
        _ => i8::from_ne_bytes([raw]),
    }
}
