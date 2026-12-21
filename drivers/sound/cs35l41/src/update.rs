//! HALO acknowledged controls, lifecycle notification and CSPL fast switch.
//!
//! linux: wm_coeff_write_acked_control, wm_adsp_signal_event_controls and
//! cs35l41_do_fast_switch. Firmware and all parameter files are trusted
//! inputs selected by the host. This module validates their boundaries and
//! destinations before publishing a command.

use crate::{
    Controller, Error, Fault, FirmwareState, Invalid, Result, State, Wait,
    ctrl::{check_protection, live},
    dsp::Control,
    error::image,
};
use cirrus_dsp::{Directory, Firmware, Register, Space, Transport, wire::Region};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};

/// Linux CSPL algorithm for online updates.
pub const CSPL: u32 = 0xcd;
const COMMAND: u32 = 8;
const SHUTDOWN: u32 = 1;
const BAD: Error = Error::Invalid(Invalid::Control);
const PARAMETERS: Error = Error::Invalid(Invalid::Parameters);
const BUSY: Error = Error::Invalid(Invalid::Updating);

/// Pacing for HALO control handshakes and CSPL state polling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Acknowledgement deadline and initial poll spacing.
    pub control: Bound,
    /// Use the initial spacing this many times.
    pub quick: u16,
    /// Remaining delay between attempts after the quick phase.
    pub slow: Duration,
    /// CSPL switch deadline and poll spacing. The first poll is immediate.
    pub switch: Bound,
}
impl Timing {
    /// Ten initial 1 ms polls followed by 10 ms polls. For CSPL try up
    /// to five immediate or 100 µs-spaced observations.
    pub const LINUX: Self = Self {
        control: Bound::new(ms(100), ms(1)),
        quick: 10,
        slow: ms(10),
        switch: Bound::new(us(400), us(100)),
    };
}

/// Status of a published or interrupted update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// No unpublished result.
    Idle,
    /// Waiting for an acknowledged value to be cleared.
    Control,
    /// Waiting for CSPL_STATE to become RUNNING.
    Switch,
    /// Interrupted converter limit update. Retry [Controller::peak_limit].
    Limit,
    /// Publication is uncertain or firmware rejected an update. Mute and
    /// reinitialize before issuing further control operations.
    Uncertain,
}

#[derive(Clone, Copy)]
pub(crate) enum Pending {
    Idle,
    Limit,
    Control(Register),
    Switch(Register),
    Uncertain,
}

/// A count word followed by signed, big-endian CSPL parameters. The count
/// includes the first word. Keep the file independent of register addresses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parameters<'a>(&'a [u8]);

fn size(words: usize) -> Result<usize> {
    if !(2..=0x00ff_ffff).contains(&words) {
        return Err(PARAMETERS);
    }
    words.checked_mul(4).ok_or(PARAMETERS)
}
impl<'a> Parameters<'a> {
    /// Check an existing binary parameter set.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let first = bytes.first_chunk::<4>().ok_or(PARAMETERS)?;
        let count = u32::from_be_bytes(*first) as usize;
        if size(count)? != bytes.len() {
            return Err(PARAMETERS);
        }
        Ok(Self(bytes))
    }
    /// Encode caller-supplied values, adding the length prefix.
    pub fn encode(values: &[i32], storage: &'a mut [u8]) -> Result<Self> {
        let words = values.len().checked_add(1).ok_or(PARAMETERS)?;
        let bytes = storage.get_mut(..size(words)?).ok_or(PARAMETERS)?;
        let (count, payload) = bytes.split_at_mut(4);
        count.copy_from_slice(&(words as u32).to_be_bytes());
        for (dst, value) in payload.as_chunks_mut::<4>().0.iter_mut().zip(values) {
            *dst = value.to_be_bytes();
        }
        Ok(Self(bytes))
    }
    /// Parse the signed decimal, comma-separated Linux fast switch format.
    /// Surrounding ASCII whitespace is allowed. Verify all values and the
    /// exact count before writing any scratch bytes.
    pub fn text(text: &str, storage: &'a mut [u8]) -> Result<Self> {
        let parts = || {
            text.split(',')
                .map(|s| s.trim_ascii().parse::<i32>().map_err(|_| PARAMETERS))
        };
        let mut fields = parts();
        let count = usize::try_from(fields.next().ok_or(PARAMETERS)??).map_err(|_| PARAMETERS)?;
        let bytes = storage.get_mut(..size(count)?).ok_or(PARAMETERS)?;
        for _ in 1..count {
            fields.next().ok_or(PARAMETERS)??;
        }
        if fields.next().is_some() {
            return Err(PARAMETERS);
        }
        for (dst, value) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(parts()) {
            *dst = value?.to_be_bytes();
        }
        Ok(Self(bytes))
    }
    /// Complete wire payload in register order.
    pub const fn bytes(self) -> &'a [u8] {
        self.0
    }
}

// Older WMFW byte controls with no flags implicitly grant both ordinary
// accesses. linux: wmfw_convert_flags. Explicit denials remain in force.
pub(crate) const fn permissions(mut c: cirrus_dsp::Control<'_>) -> cirrus_dsp::Control<'_> {
    if c.flags == 0 && c.kind == 4 {
        c.flags = 3;
    }
    c
}

struct Registers {
    data: Register,
    command: Register,
    status: Register,
    verify: bool,
}

impl Registers {
    fn resolve(dir: Directory<'_>, program: Firmware<'_>, len: usize) -> Result<Self> {
        let data = dir
            .symbol(program, CSPL, Space::Y, b"CSPL_UPDATE_PARAMS_CONFIG")
            .map_err(image)?;
        let command = dir
            .symbol(program, CSPL, Space::X, b"CSPL_COMMAND")
            .map_err(image)?;
        let status = dir
            .symbol(program, CSPL, Space::X, b"CSPL_STATE")
            .map_err(image)?;
        let buffer = permissions(data.control);
        if !buffer.writable(buffer.len as usize)
            || len > buffer.len as usize
            || !permissions(command.control).writable(4)
            || !permissions(status.control).readable(4)
            || status.control.kind >= cirrus_dsp::Control::ACKNOWLEDGED
            || command.register == status.register
        {
            return Err(BAD);
        }
        Ok(Self {
            data: data.register,
            command: command.register,
            status: status.register,
            verify: buffer.readable(buffer.len as usize),
        })
    }
}

impl Controller {
    /// Current command handshake. Only [`Progress::Control`] and
    /// [`Progress::Switch`] may be resumed with [`Self::finish_update`].
    pub const fn update_progress(&self) -> Progress {
        match self.pending {
            Pending::Idle => Progress::Idle,
            Pending::Limit => Progress::Limit,
            Pending::Control(_) => Progress::Control,
            Pending::Switch(_) => Progress::Switch,
            Pending::Uncertain => Progress::Uncertain,
        }
    }
    pub(crate) fn settled(&self) -> Result<()> {
        if matches!(self.pending, Pending::Idle) {
            Ok(())
        } else {
            Err(BUSY)
        }
    }

    /// Send a nonzero 24-bit event to a user-acknowledged control. Ordinary
    /// data words, host events and packed spaces are rejected. A submitted
    /// command is never retried after an ambiguous link failure.
    pub async fn acknowledge<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        dir: Directory<'_>,
        control: Control<'_>,
        value: u32,
    ) -> Result<()> {
        self.checked(dir)?;
        self.settled()?;
        if !(1..=0x00ff_ffff).contains(&value) {
            return Err(BAD);
        }
        let s = dir
            .symbol(
                control.firmware,
                control.algorithm,
                control.space,
                control.name,
            )
            .map_err(image)?;
        if !s.control.acknowledged() {
            return Err(BAD);
        }
        self.send_event(io, h, s.register, value).await
    }
    async fn send_event<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        reg: Register,
        value: u32,
    ) -> Result<()> {
        if live(io.read(h, reg).await?)? != 0 {
            return Err(BUSY);
        }
        self.pending = Pending::Uncertain;
        io.write(h, reg, value).await?;
        self.pending = Pending::Control(reg);
        self.completion(io, h).await
    }

    /// Update tuning on an active CSPL path. The command and state
    /// controls are resolved from the same directory as the data buffer.
    /// No command is sent if a parameter write fails.
    pub async fn fast_switch<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        dir: Directory<'_>,
        program: Firmware<'_>,
        params: Parameters<'_>,
    ) -> Result<()> {
        self.checked(dir)?;
        self.settled()?;
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let r = Registers::resolve(dir, program, params.0.len())?;
        if self.firmware_state(io, h).await? != FirmwareState::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        check_protection(io, h).await?;
        io.write_block(h, r.data, params.0).await?;
        if r.verify
            && let Some(reg) = io.mismatch(h, r.data, Space::Y, params.0).await?
        {
            return Err(Error::Device(Fault::Readback(reg.offset)));
        }
        check_protection(io, h).await?;
        self.pending = Pending::Uncertain;
        io.write(h, r.command, COMMAND).await?;
        self.pending = Pending::Switch(r.status);
        self.completion(io, h).await
    }

    /// Resume an interrupted wait. This method performs no writes.
    pub async fn finish_update<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Running | State::Ready | State::Configured
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.completion(io, h).await
    }
    async fn completion<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        let timing = self.cfg.timeouts.update;
        let (reg, label, bound) = match self.pending {
            Pending::Control(reg) => (reg, Wait::Control, timing.control),
            Pending::Switch(reg) => (reg, Wait::Switch, timing.switch),
            Pending::Idle | Pending::Limit | Pending::Uncertain => {
                return Err(Error::Invalid(Invalid::State));
            }
        };
        let mut pace = Paced::start(h, label, bound);
        let mut quick = timing.quick;
        if label == Wait::Control {
            let first = if quick == 0 {
                timing.slow
            } else {
                quick -= 1;
                bound.poll
            };
            pace.not_yet_unread_in(first).await?;
        }
        loop {
            let v = live(io.read(h, reg).await?)?;
            if v == 0 {
                self.pending = Pending::Idle;
                return pace.ready(Ok(()));
            }
            if label == Wait::Switch {
                if v == 1 {
                    self.pending = Pending::Uncertain;
                    if self.state == State::Running {
                        self.mute(io, h, true).await?;
                    }
                    return Err(Error::Device(Fault::Tuning));
                }
                pace.not_yet(v).await?;
            } else if quick == 0 {
                pace.not_yet_in(timing.slow, v).await?;
            } else {
                quick -= 1;
                pace.not_yet(v).await?;
            }
        }
    }

    /// Verify and signal all WMFW HOSTEVENT controls before unloading the
    /// DSP. Use this while idle, before shutdown or another firmware load.
    /// Pass the exact image and directory from this boot. After interruption
    /// during shutdown, keep the output muted and cold reset the chip.
    pub async fn unload_dsp<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        dir: Directory<'_>,
        program: Firmware<'_>,
    ) -> Result<()> {
        self.check_idle()?;
        self.checked(dir)?;
        self.settled()?;
        self.host_events(io, h, dir, program, false).await?;
        let next = self.state;
        enter(h, &mut self.state, State::Starting);
        let result = async {
            self.host_events(io, h, dir, program, true).await?;
            self.halt(io, h).await?;
            self.dsp = None;
            Ok(())
        }
        .await;
        self.finish(h, next, result)
    }
    async fn host_events<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        dir: Directory<'_>,
        program: Firmware<'_>,
        apply: bool,
    ) -> Result<()> {
        for region in program.regions() {
            let Region::Algorithm(a) = region.map_err(image)? else {
                continue;
            };
            for item in a.controls() {
                let c = item.map_err(image)?;
                if c.kind != cirrus_dsp::Control::HOST_EVENT {
                    continue;
                }
                if !c.host_event() {
                    return Err(BAD);
                }
                let base = dir.algorithm(c.id).map_err(image)?;
                let reg = base.control(dir.layout(), c).map_err(image)?;
                if apply {
                    self.send_event(io, h, reg, SHUTDOWN).await?;
                }
            }
        }
        Ok(())
    }
}
