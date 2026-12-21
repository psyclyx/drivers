//! HALO core and CSPL speaker protection. linux: wm_adsp.c and cs35l41.c.
use crate::{
    Controller, Error, Fault, Invalid, Result, State, Wait,
    ctrl::live,
    error::image,
    regs::{
        DSP_MBOX_2, DSP_VIRT1_MBOX_1, DSP1_CCM_CORE_CTRL, DSP1_CORE_SOFT_RESET,
        DSP1_MPU_LOCK_CONFIG, DSP1_MPU_XM_ACCESS0, DSP1_WDT_CONTROL,
    },
};
use cirrus_dsp::{
    Algorithm, Coefficients, Directory, Firmware, Layout, Space, Transport, discover, download,
};
use hw::{Diag, Sleep, lifecycle::enter, wait::Paced};
/// CSPL mailbox commands while awake.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Command {
    /// Pause playback.
    Pause = 1,
    /// Start playback.
    Resume = 2,
    /// Reinitialize after loading coefficients.
    Reinit = 3,
    /// Prepare for coefficient replacement.
    Stop = 4,
}

/// DSP_MBOX_2 status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum FirmwareState {
    /// Playback active.
    Running = 0,
    /// Paused or just awakened.
    Paused = 1,
    /// Ready for reinitialization.
    Ready = 2,
    /// Standby.
    Hibernate = 3,
}

impl FirmwareState {
    /// Decode the firmware response.
    pub const fn parse(code: u32) -> Option<Self> {
        match code {
            0 => Some(Self::Running),
            1 => Some(Self::Paused),
            2 => Some(Self::Ready),
            3 => Some(Self::Hibernate),
            _ => None,
        }
    }
}
impl Command {
    /// linux: cs35l41_check_cspl_mbox_sts.
    pub const fn expected(self) -> FirmwareState {
        match self {
            Self::Pause => FirmwareState::Paused,
            Self::Resume | Self::Reinit => FirmwareState::Running,
            Self::Stop => FirmwareState::Ready,
        }
    }
}
/// Firmware, named symbol and space. Keep this reference local to the
/// directory discovered for the latest boot.
#[derive(Debug, Clone, Copy)]
pub struct Control<'a> {
    /// Original WMFW metadata.
    pub firmware: Firmware<'a>,
    /// Parent algorithm ID.
    pub algorithm: u32,
    /// HALO memory space.
    pub space: Space,
    /// Exact byte name.
    pub name: &'a [u8],
}

// linux: wm_halo_configure_mpu. CS35L41 has four MPU banks. Offset
// 0x10 in each bank is reserved.
async fn permissions<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
) -> Result<()> {
    io.write(h, DSP1_MPU_LOCK_CONFIG, 0x5555).await?;
    io.write(h, DSP1_MPU_LOCK_CONFIG, 0xaaaa).await?;
    let r = async {
        for i in 0..4 {
            let bank = DSP1_MPU_XM_ACCESS0.at(i, 0x18);
            for word in [0, 1, 2, 3, 5] {
                io.write(h, bank.at(word, 4), u32::MAX).await?;
            }
        }
        Ok(())
    }
    .await;
    io.write(h, DSP1_MPU_LOCK_CONFIG, 0).await?;
    r
}

impl Controller {
    /// Program the DSP while muted. Download WMFW, discover the live
    /// algorithm bases, preflight and apply all WMDR files, program
    /// the MPU and start the DSP in a confirmed paused state.
    /// linux: wm_adsp_boot_work, wm_adsp_event and wm_halo_start_core.
    pub async fn boot_dsp<'a, T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        program: Firmware<'_>,
        tuning: &[Coefficients<'_>],
        storage: &'a mut [Algorithm],
    ) -> Result<Directory<'a>> {
        self.check_idle()?;
        let layout = Layout::Cs35l41;
        cirrus_dsp::loader::validate(layout, program).map_err(image)?;
        let next = self.state;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            if self.dsp.is_some() {
                self.halt(io, h).await?;
                self.dsp = None;
                self.pending = crate::update::Pending::Idle;
            }
            download(io, h, layout, program).await?;
            let directory = discover(io, h, layout, storage).await?;
            for &file in tuning {
                directory.validate(file).map_err(image)?;
            }
            for &file in tuning {
                directory.apply(io, h, file).await?;
            }
            permissions(io, h).await?;
            io.update(h, DSP1_CCM_CORE_CTRL, 0x201, 0x201).await?;
            self.command(io, h, Command::Pause).await?;
            self.dsp = Some(directory.firmware());
            Ok(directory)
        }
        .await;
        self.finish(h, next, r)
    }
    /// Read the CSPL state. Unknown codes are reported without issuing
    /// a further command.
    pub async fn firmware_state<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<FirmwareState> {
        if self.dsp.is_none() || self.state == State::Sleeping {
            return Err(Error::Invalid(Invalid::State));
        }
        let status = live(io.read(h, DSP_MBOX_2).await?)?;
        FirmwareState::parse(status).ok_or(Error::Device(Fault::Mailbox(status)))
    }
    async fn command<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        cmd: Command,
    ) -> Result<()> {
        // linux: cs35l41_set_cspl_mbox_cmd. The response is a state,
        // so always allow the DSP one interval before the first read.
        io.write(h, DSP_VIRT1_MBOX_1, cmd as u32).await?;
        let mut pace = Paced::start(h, Wait::Mailbox, self.cfg.timeouts.mailbox);
        pace.not_yet_unread().await?;
        loop {
            let v = live(io.read(h, DSP_MBOX_2).await?)?;
            if v == cmd.expected() as u32 {
                return pace.ready(Ok(()));
            }
            pace.not_yet(v).await?;
        }
    }
    pub(crate) async fn resume_dsp<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        let cmd = match self.firmware_state(io, h).await? {
            FirmwareState::Ready => Command::Reinit,
            FirmwareState::Running | FirmwareState::Paused => Command::Resume,
            FirmwareState::Hibernate => return Err(Error::Invalid(Invalid::State)),
        };
        self.command(io, h, cmd).await
    }
    pub(crate) async fn pause_dsp<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.firmware_state(io, h).await? != FirmwareState::Paused {
            self.command(io, h, Command::Pause).await?;
        }
        Ok(())
    }
    pub(crate) async fn halt<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        // linux: wm_halo_stop_watchdog, wm_halo_stop_core.
        io.update(h, DSP1_WDT_CONTROL, 1, 0).await?;
        io.update(h, DSP1_CCM_CORE_CTRL, 1, 0).await?;
        io.update(h, DSP1_CORE_SOFT_RESET, 1, 1).await
    }
    pub(crate) fn checked(&self, dir: Directory<'_>) -> Result<()> {
        if dir.layout() != Layout::Cs35l41
            || self.dsp != Some(dir.firmware())
            || !matches!(
                self.state,
                State::Configured | State::Ready | State::Running
            )
        {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    /// Replace tuning between streams. Checks all destinations before
    /// issuing STOP_PRE_REINIT. Returns with CSPL paused.
    pub async fn retune<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        dir: Directory<'_>,
        tuning: Coefficients<'_>,
    ) -> Result<()> {
        self.check_idle()?;
        self.checked(dir)?;
        self.settled()?;
        dir.validate(tuning).map_err(image)?;
        let next = self.state;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            self.command(io, h, Command::Stop).await?;
            dir.apply(io, h, tuning).await?;
            self.command(io, h, Command::Reinit).await?;
            self.command(io, h, Command::Pause).await
        }
        .await;
        self.finish(h, next, r)
    }
    /// Read a named firmware control. The caller passes the exact
    /// register-sized (word-aligned) output span in bus byte order.
    pub async fn read_control<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        dir: Directory<'_>,
        control: Control<'_>,
        bytes: &mut [u8],
    ) -> Result<()> {
        self.checked(dir)?;
        let s = dir
            .symbol(
                control.firmware,
                control.algorithm,
                control.space,
                control.name,
            )
            .map_err(image)?;
        if !crate::update::permissions(s.control).readable(bytes.len()) {
            return Err(Error::Invalid(Invalid::Control));
        }
        io.read_block(h, s.register, bytes).await
    }
    /// Write a writable byte control such as a calibration payload.
    /// Acknowledged DSP event controls require a separate handshake.
    /// Stable readable controls are checked before publication completes.
    /// Mute and reinitialize after an interrupted or failed transfer.
    pub async fn write_control<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        dir: Directory<'_>,
        control: Control<'_>,
        bytes: &[u8],
    ) -> Result<()> {
        self.checked(dir)?;
        let s = dir
            .symbol(
                control.firmware,
                control.algorithm,
                control.space,
                control.name,
            )
            .map_err(image)?;
        self.settled()?;
        let field = crate::update::permissions(s.control);
        if !field.writable(bytes.len())
            || bytes.len() & 3 != 0
            || bytes.is_empty()
            || (field.id == crate::update::CSPL && field.name == b"CSPL_COMMAND")
        {
            return Err(Error::Invalid(Invalid::Control));
        }
        self.pending = crate::update::Pending::Uncertain;
        io.write_block(h, s.register, bytes).await?;
        if field.stable()
            && let Some(reg) = io.mismatch(h, s.register, field.space, bytes).await?
        {
            return Err(Error::Device(Fault::Readback(reg.offset)));
        }
        self.pending = crate::update::Pending::Idle;
        Ok(())
    }
}
