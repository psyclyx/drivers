//! Serialized firmware, wake and recovery operations.
use crate::{
    Config, Error, Fault, Firmware, Invalid, Report, Result, Wait, error::bus, link::Link, wire,
};
use hw::{Clock, Diag, Instant, Sleep, lifecycle::enter};
use spi::{Client, Spi};
use touch::control::Edge;
/// Bootloader diagnostic after a failed application launch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crc {
    /// Completion and bank errors.
    pub flags: u8,
    /// Actual ILM CRC.
    pub instruction: u32,
    /// Actual DLM CRC.
    pub data: u32,
}

impl Crc {
    /// linux: nvt_check_crc_done_ilm_err.
    pub const fn display_recovery(self) -> bool {
        self.flags & 5 == 5 || self.flags == 0xfe
    }
    const fn mismatch(self) -> bool {
        self.flags == 0xfe || self.flags & 4 != 0 && self.flags & 3 != 0
    }
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Unprobed.
    Attached,
    /// Download in progress.
    Loading,
    /// Checking firmware or changing mode.
    Handoff,
    /// Touch reports.
    Running,
    /// Low-power gesture wake.
    Gesture,
    /// Waiting for reset.
    Sleep,
    /// Requires recovery.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Loading => Reset,
        Handoff => Handoff,
        Running => Running,
        Gesture => Stopped,
        Sleep => Stopped,
        Failed => Failed,
    }
}

/// Running firmware identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Major version and its sub-version.
    pub version: (u8, u8),
    /// Project ID at EVENT_MAP_PROJECTID.
    pub project: u16,
}

/// Event mailbox commands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Quiesce for display power down.
    Sleep,
    /// Switch reports to wake gestures.
    Gesture,
    /// Select the charger noise filter.
    Charging(bool),
    /// Select the game profile.
    Game(bool),
    /// Connected headset.
    Headset(bool),
    /// Edge rejection and palm orientation.
    Edge(Edge),
    /// Enable periodic frequency hopping.
    Hopping(bool),
    /// Select a fixed hopping frequency.
    FixedFrequency(bool),
}
impl Command {
    pub(crate) const fn byte(self) -> u8 {
        match self {
            Self::Sleep => 0x11,
            Self::Gesture => 0x13,
            Self::Charging(true) => 0x53,
            Self::Charging(false) => 0x51,
            Self::Game(true) => 0x7d,
            Self::Game(false) => 0x7e,
            Self::Headset(true) => 0x77,
            Self::Headset(false) => 0x78,
            Self::Hopping(true) => 0x73,
            Self::Hopping(false) => 0x74,
            Self::FixedFrequency(true) => 0x75,
            Self::FixedFrequency(false) => 0x76,
            Self::Edge(Edge::Portrait) => 0x7a,
            Self::Edge(Edge::Landscape270) => 0x7b,
            Self::Edge(Edge::Landscape90) => 0x7c,
        }
    }
}

/// One touchscreen, with no borrowed bus or image.
pub struct Controller {
    client: Client,
    state: State,
    watchdog: u8,
    cfg: Config,
    crc: Option<Crc>,
    activity: Option<Instant>,
}
impl Controller {
    /// Attach on the chosen CS.
    pub const fn new(client: Client) -> Self {
        Self::with_config(client, Config::LINUX)
    }
    /// Attach with explicit timing and retry bounds.
    pub const fn with_config(client: Client, cfg: Config) -> Self {
        Self {
            client,
            cfg,
            crc: None,
            activity: None,
            state: State::Attached,
            watchdog: 0,
        }
    }
    /// Controller state.
    pub const fn state(&self) -> State {
        self.state
    }
    fn finish<T>(&mut self, h: &(impl Diag + ?Sized), r: Result<T>, next: State) -> Result<T> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { next } else { State::Failed },
        );
        r
    }
    /// Stop the controller while its reset line is still asserted. Release
    /// the line afterwards and call [`Self::start`]. Nothing answers here,
    /// so a missing controller goes unnoticed until then.
    /// linux: nvt_power_control.
    pub async fn hold<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
    ) -> Result<()> {
        let r = Link {
            client: self.client,
            cfg: &self.cfg,
            spi,
            h,
        }
        .engineering()
        .await;
        self.finish(h, r, State::Attached)
    }
    /// Reset, identify, download, program both CRC banks and check firmware.
    pub async fn start<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
        fw: &Firmware<'_>,
    ) -> Result<Info> {
        enter(h, &mut self.state, State::Loading);
        self.watchdog = 0;
        self.activity = None;
        self.crc = None;
        let mut link = Link {
            client: self.client,
            cfg: &self.cfg,
            spi,
            h,
        };
        let r = async {
            link.identify().await?;
            let mut retries = self.cfg.retries.download;
            loop {
                match link.load(fw).await {
                    Err(
                        e @ Error::Timeout {
                            waiting_for: Wait::Boot,
                            ..
                        },
                    ) => {
                        let crc = link.crc().await?;
                        if retries == 0 {
                            self.crc = Some(crc);
                            return Err(if crc.mismatch() {
                                Fault::Crc(crc.flags).into()
                            } else {
                                e
                            });
                        }
                        retries -= 1;
                    }
                    result => return result,
                }
            }
        }
        .await;
        self.finish(h, r, State::Running)
    }
    /// Adopt a known matching, already loaded controller without reset.
    pub async fn adopt<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
    ) -> Result<Info> {
        self.watchdog = 0;
        self.activity = None;
        self.crc = None;
        enter(h, &mut self.state, State::Handoff);
        let r = Link {
            client: self.client,
            cfg: &self.cfg,
            spi,
            h,
        }
        .ready()
        .await;
        self.finish(h, r, State::Running)
    }
    /// Wait for the firmware to clear the host command.
    pub async fn command<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
        cmd: Command,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let next = match cmd {
            Command::Sleep => State::Sleep,
            Command::Gesture => State::Gesture,
            _ => State::Running,
        };
        enter(h, &mut self.state, State::Handoff);
        let r = Link {
            client: self.client,
            cfg: &self.cfg,
            spi,
            h,
        }
        .send(cmd)
        .await;
        self.activity = if next == State::Running {
            self.activity.map(|_| h.now())
        } else {
            None
        };
        self.finish(h, r, next)
    }
    /// Read the event page selected by start, adopt or command.
    pub async fn report<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
    ) -> Result<Report> {
        if !matches!(self.state, State::Running | State::Gesture) {
            return Err(Error::Invalid(Invalid::State));
        }
        let mut data = [0; wire::LENGTH];
        if let Err(e) = self.client.write_read(spi, h, &[0, 0], &mut data, 0).await {
            enter(h, &mut self.state, State::Failed);
            return Err(bus(e));
        }
        if data == [255; wire::LENGTH] {
            enter(h, &mut self.state, State::Failed);
            return Err(Error::Gone);
        }
        if wire::watchdog(&data) {
            self.watchdog += 1;
            if self.watchdog == 4 {
                enter(h, &mut self.state, State::Failed);
                return Err(Error::Device(Fault::Watchdog));
            }
        } else {
            self.watchdog = 0;
        }
        let report = wire::decode(&data, self.state == State::Gesture)?;
        if self.state == State::Running {
            match report {
                Report::Esd => self.activity = Some(h.now()),
                Report::Touch(f) if f.active() != 0 && self.activity.is_some() => {
                    self.activity = Some(h.now());
                }
                _ => {}
            }
        }
        Ok(report)
    }

    /// Last failed boot CRC registers. Cleared on a new boot or adoption.
    pub const fn boot_crc(&self) -> Option<Crc> {
        self.crc
    }
    /// Firmware has requested an ESD timer and no active contact or
    /// mode command refreshed it in time. Use the power worker's reload
    /// operation with the caller's selected image and input releases.
    pub fn esd_expired(&self, h: &(impl Clock + ?Sized)) -> bool {
        self.state == State::Running
            && self
                .activity
                .is_some_and(|t| h.now() - t > self.cfg.timeouts.esd)
    }

    /// Request display ESD recovery after the bootloader reports ILM
    /// failure. The display owner must coordinate the ensuing panel reset
    /// and firmware reload. No display command is sent during normal boot.
    pub async fn request_display_off<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Failed || !self.crc.is_some_and(Crc::display_recovery) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Handoff);
        let r = Link {
            client: self.client,
            cfg: &self.cfg,
            spi,
            h,
        }
        .display_off()
        .await;
        if r.is_ok() {
            self.crc = None;
        }
        enter(h, &mut self.state, State::Failed);
        r
    }
}
