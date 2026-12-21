//! Direct readback for confirming mode timing and grouped updates.
//!
//! linux: imx858_custom1_setting and static_ctx in
//! common/imx858_mipi_raw. All comparisons use the active output bank.
use super::{Chip, Program, Sensor, byte, word};
use crate::{Bus, Command, Fault, Invalid, Result, Unsupported, Write};
use hw::{Diag, Sleep};
use i2c::Addr;

impl Sensor {
    pub(super) async fn check_register<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        operation: Write,
        mask: u32,
    ) -> Result<()> {
        let observed = self.fetch(b, h, operation.reg).await? & mask;
        let expected = operation.value & mask;
        if observed != expected {
            return Err(Fault::Readback {
                offset: operation.reg.offset,
                expected,
                observed,
            }
            .into());
        }
        Ok(())
    }

    /// Check output depth, dimensions, clocks per line, DOL, group hold,
    /// frame length, integration and gain registers against the last
    /// confirmed IMX858 setup or frame program. Call after the mode's
    /// latching delay. Recover and reconfigure on mismatch.
    pub async fn verify_imx858<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.device.usable()?;
        if self.chip != Chip::Imx858 {
            return Err(Unsupported::Control.into());
        }
        let mode = self.mode().ok_or(Invalid::State)?;
        let applied = self.applied().ok_or(Invalid::State)?;
        self.verify_fields(b, h, mode, applied).await
    }
    pub(super) async fn verify_fields<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mode: super::Mode,
        applied: super::Applied,
    ) -> Result<()> {
        let program = Program::imx858(applied)?;
        let depth = u32::from(mode.depth.bits());
        for (expected, mask) in [
            (word(0x0112).set(depth * 0x0101), 0xffff),
            (word(0x0342).set(mode.line_clocks), u32::MAX),
            (word(0x034c).set(u32::from(mode.width)), 0xffff),
            (word(0x034e).set(u32::from(mode.height)), 0xffff),
            (byte(0x3190).set(u32::from(applied.staggered())), 1),
            (byte(0x0104).set(0), 1),
        ] {
            self.check_register(b, h, expected, mask).await?;
        }
        for &op in program.commands() {
            let (expected, mask) = match op {
                Command::Write(op) => (op, op.reg.width.mask()),
                Command::Modify { reg, mask, value } => (reg.set(value), mask),
                _ => return Err(Invalid::Mode.into()),
            };
            self.check_register(b, h, expected, mask).await?;
        }
        Ok(())
    }
}
