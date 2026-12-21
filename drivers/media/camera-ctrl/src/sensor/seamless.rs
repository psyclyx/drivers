//! IMX858 in-stream changes. Linux `imx858_seamless_switch`,
//! `vsync_notify` and the common `extend_frame_length` helper.
//!
//! Provide the *delta* table for a target in the same seamless group.
//! Program the receiver for the new virtual channels and data types
//! before the sensor latches the change. Drive the three operations
//! from consecutive start-of-frame callbacks with monotonic, nonzero
//! IDs from the same sequence as [`Sensor::update`]. Retain the bus
//! only during the actual transactions.
//!
//! Dropping a session after the extension leaves a valid longer frame.
//! Once switching starts, interruption requires [`Sensor::stop`] or
//! [`Sensor::start`] before reuse. Neither path repeats a delta table.

mod timing;
use super::{Applied, Chip, Exposure, Mode, Program, Sensor, byte, word};
use crate::{Buffers, Bus, Command, Frame, Invalid, Result, State, Unsupported, Width, Write};
use core::time::Duration;
use csi2::Raw;
use hw::{Diag, Sleep};
use i2c::Addr;

/// Existing synchronization role. The caller owns sync routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Free running.
    Independent,
    /// MCSS XVS source.
    Master,
    /// MCSS XVS receiver.
    Slave,
}

/// Target and timing constraints for one approved change.
#[derive(Clone, Copy, Debug)]
pub struct Request<'a> {
    /// Compatible target operating point on the current physical link.
    pub mode: Mode,
    /// Target's group-specific seamless register list. Do not supply a
    /// full initialization table.
    pub delta: &'a [Write],
    /// Target exposure and gain, including both integrations in FDOL.
    pub exposure: Exposure,
    /// Minimum additional time for this change on the preceding frame.
    pub extra: Duration,
    /// Synchronization role already selected for this sensor.
    pub role: Role,
}

/// Which operation is due.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// The delta, timing and exposure have passed preflight.
    Ready,
    /// Frame length extended. The next SOF permits a switch.
    Extended,
    /// Fast mode is active. Clear it after the next SOF.
    Latching,
    /// Readback confirmed the target.
    Complete,
    /// An operation failed or was cancelled after reaching the bus.
    Interrupted,
}

/// Exclusive borrow of a streaming sensor and the trusted mode delta.
pub struct Session<'s, 'a> {
    sensor: &'s mut Sensor,
    phase: Phase,
    delta: &'a [Write],
    mode: Mode,
    applied: Applied,
    extended: Applied,
    pre_shutter: u32,
}

impl Sensor {
    /// Validate the entire transition before extending the current frame.
    /// Only RAW10 modes with unchanged output dimensions, pixel clock and
    /// PHY are supported. The caller confirms group compatibility.
    pub fn seamless<'s, 'a>(&'s mut self, request: Request<'a>) -> Result<Session<'s, 'a>> {
        if self.device.usable()? != State::Streaming {
            return Err(Invalid::State.into());
        }
        if self.chip != Chip::Imx858 {
            return Err(Unsupported::Control.into());
        }
        let current = self.mode.ok_or(Invalid::State)?;
        let old = self.applied.ok_or(Invalid::State)?;
        let Request {
            mode,
            delta,
            exposure,
            extra,
            role,
        } = request;
        if current.depth != Raw::Bits10
            || mode.depth != current.depth
            || mode.width != current.width
            || mode.height != current.height
            || mode.clock_hz != current.clock_hz
            || mode.link != current.link
            || mode.line_clocks > u32::from(u16::MAX)
        {
            return Err(Invalid::Mode.into());
        }
        let target = exposure.program(self.chip, mode, None)?.applied();
        if target.shift() != 0 {
            return Err(Invalid::Exposure.into());
        }
        let extended = old.extend(current.lines(extra).ok_or(Invalid::Interval)?)?;
        let pre_shutter = timing::pre_shutter(mode, target, role)?;
        let program = Program::imx858(target)?;
        self.device.cfg.requirements(program.commands())?;
        self.delta(delta, mode, target.staggered())?;
        Ok(Session {
            sensor: self,
            phase: Phase::Ready,
            delta,
            mode,
            applied: target,
            extended,
            pre_shutter,
        })
    }

    fn delta(&self, table: &[Write], mode: Mode, staggered: bool) -> Result<()> {
        // linux: imx858_seamless_preview, _custom1 and _custom2.
        // Permit only their published live-update fields, excluding
        // stream, hold, PLL, shutter shift and transition controls.
        let mut timing = [None; 5];
        for (i, &op) in table.iter().enumerate() {
            self.device.cfg.writable(op)?;
            if !op.delay.is_zero() || !matches!(op.reg.width, Width::U8 | Width::U16) {
                return Err(Invalid::Script(i).into());
            }
            let data = op.reg.width.pack(op.value)?;
            for (offset, &v) in data.bytes().iter().enumerate() {
                let reg = op.reg.offset + offset as u32;
                let slot = match reg {
                    0x0340..=0x0343 => (reg - 0x0340) as usize,
                    0x3190 => 4,
                    0x319a | 0x319b if v == 10 => continue,
                    0x0204
                    | 0x0205
                    | 0x0216
                    | 0x0217
                    | 0x0224
                    | 0x0225
                    | 0x0344
                    | 0x0346..=0x0348
                    | 0x034a
                    | 0x034b
                    | 0x0900
                    | 0x0901
                    | 0x3005
                    | 0x3006
                    | 0x3104
                    | 0x3148
                    | 0x31c0
                    | 0x31c1
                    | 0x324c
                    | 0x3803..=0x3806
                    | 0x3850
                    | 0x3851
                    | 0x38a0..=0x38a5
                    | 0x38a8..=0x38ad
                    | 0x38d0..=0x38d3 => continue,
                    _ => return Err(Invalid::Script(i).into()),
                };
                if timing[slot].replace(v).is_some() {
                    return Err(Invalid::Script(i).into());
                }
            }
        }
        let [Some(fh), Some(fl), Some(lh), Some(ll), Some(dol)] = timing else {
            return Err(Invalid::Mode.into());
        };
        let frame = u16::from_be_bytes([fh, fl]).checked_mul(if staggered { 2 } else { 1 });
        if frame != Some(mode.minimum_frame)
            || u32::from(u16::from_be_bytes([lh, ll])) != mode.line_clocks
            || dol != u8::from(staggered)
        {
            return Err(Invalid::Mode.into());
        }
        Ok(())
    }

    pub(super) async fn disable_fast<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.put(b, h, byte(0x3056).set(0)).await?;
        self.put(b, h, byte(0x3010).set(0)).await?;
        self.check_register(b, h, byte(0x3056).set(0), 1).await?;
        self.check_register(b, h, byte(0x3010).set(0), 3).await?;
        self.fast = false;
        Ok(())
    }
}

impl Session<'_, '_> {
    /// Current protocol phase.
    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Effective length of the pre-switch frame, in full line periods.
    #[must_use]
    pub const fn extended_lines(&self) -> u16 {
        self.extended.frame_lines()
    }
    /// Target pre-shutter count. Zero disables the mechanism.
    #[must_use]
    pub const fn pre_shutter(&self) -> u32 {
        self.pre_shutter
    }
    /// Validated destination controls.
    #[must_use]
    pub const fn target(&self) -> Applied {
        self.applied
    }

    fn check(&self, phase: Phase, id: u64, remaining: u64) -> Result<()> {
        if self.phase != phase {
            return Err(Invalid::State.into());
        }
        if id <= self.sensor.last_frame().unwrap_or(0) || id.checked_add(remaining).is_none() {
            return Err(Invalid::Frame(id).into());
        }
        Ok(())
    }

    /// Extend the current frame while preserving exposure and gain.
    pub async fn extend<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u64,
    ) -> Result<()> {
        self.check(Phase::Ready, id, 2)?;
        let frame = self.extended.primary().frame;
        let commands = [Command::Write(word(0x0340).set(u32::from(frame)))];
        let work = Frame {
            id,
            hold: Chip::Imx858.hold(),
            commands: &commands,
        };
        self.phase = Phase::Interrupted;
        self.sensor
            .device
            .apply_frame(b, h, work, Buffers::empty())
            .await?;
        self.sensor.applied = Some(self.extended);
        self.phase = Phase::Extended;
        Ok(())
    }

    /// At a later SOF, hold FAST_MODETRANSIT_CTL, the delta, all target
    /// exposure registers and pre-shutter together. Release once.
    pub async fn switch<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u64,
    ) -> Result<()> {
        self.check(Phase::Extended, id, 1)?;
        let program = Program::imx858(self.applied)?;
        let hold = Chip::Imx858.hold().ok_or(Unsupported::Control)?;
        self.phase = Phase::Interrupted;
        let s = &mut *self.sensor;
        s.device.applying(h);
        let result = async {
            s.device.open(b, h, s.device.cfg.target, hold).await?;
            s.fast = true;
            s.put(b, h, byte(0x3010).set(2)).await?;
            for &entry in self.delta {
                s.put(b, h, entry).await?;
                s.device.progress.completed += 1;
            }
            s.device
                .run(b, h, program.commands(), Buffers::empty())
                .await?;
            s.put(b, h, byte(0x3056).set(u32::from(self.pre_shutter != 0)))
                .await?;
            if self.pre_shutter != 0 {
                for (i, v) in self.pre_shutter.to_be_bytes().into_iter().enumerate() {
                    s.put(b, h, byte(0x3058 + i as u32).set(u32::from(v)))
                        .await?;
                }
            }
            Ok(())
        }
        .await;
        // Remain unavailable for ordinary updates until a later frame.
        s.device.finish(b, h, State::Applying, result).await?;
        s.device.last_frame = Some(id);
        self.phase = Phase::Latching;
        Ok(())
    }

    /// On the next start of frame clear both one-shot controls. Verify
    /// geometry, timing and all exposure fields before permitting updates.
    pub async fn complete<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u64,
    ) -> Result<()> {
        self.check(Phase::Latching, id, 0)?;
        self.phase = Phase::Interrupted;
        let s = &mut *self.sensor;
        let result = async {
            s.disable_fast(b, h).await?;
            s.verify_fields(b, h, self.mode, self.applied).await
        }
        .await;
        s.device.finish(b, h, State::Streaming, result).await?;
        s.device.last_frame = Some(id);
        s.mode = Some(self.mode);
        s.applied = Some(self.applied);
        self.phase = Phase::Complete;
        Ok(())
    }
}
