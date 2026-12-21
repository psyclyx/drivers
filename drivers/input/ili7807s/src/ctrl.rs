//! P5.x command and report transport.
use crate::{
    Config, Coordinates, Error, Fault, Firmware, Invalid, Report, Result, Wait, error::bus,
    ice::Link, wire,
};
use hw::{
    Diag, Sleep,
    lifecycle::enter,
    wait::{Paced, delay},
};
use spi::{Client, Spi, Transfer};
use touch::control::Edge;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before the initial reset.
    Attached,
    /// ICE programming.
    Loading,
    /// Waiting for firmware or switching mode.
    Handoff,
    /// Demo reports.
    Running,
    /// Wake gestures.
    Gesture,
    /// Deep sleep.
    Sleep,
    /// Requires external reset.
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

/// Firmware functions for P5.x firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Deep sleep, resume through reset.
    Sleep,
    /// Low-power gestures, three-byte gesture symbol mask.
    Gesture([u8; 3]),
    /// Glove sensitivity.
    Glove(bool),
    /// Charger compensation.
    Charging(bool),
    /// Headset noise rejection.
    Headset(bool),
    /// Active edge rejection profile.
    Edge(Edge),
    /// Game mode disables the point lock.
    Game(bool),
    /// Enable or disable sense scanning.
    Sense(bool),
}
impl<B: Spi + ?Sized, H: Sleep + Diag + ?Sized> Link<'_, B, H> {
    async fn send(&mut self, data: &[u8]) -> Result<()> {
        let header = [0x82, 0, data.len() as u8];
        self.spi
            .transfer(
                self.h,
                self.client,
                &mut [Transfer::Write(&header), Transfer::Write(data)],
            )
            .await
            .map_err(bus)?;
        delay(self.h, self.timeouts.command).await;
        Ok(())
    }
    // In gesture mode Linux precedes each new command with nine dummy
    // bytes to wake the slave PLL (ili_spi_pll_clk_wakeup).
    async fn gesture_command(&mut self, data: &[u8]) -> Result<()> {
        self.send(&[0xa3; 9]).await?;
        self.send(data).await
    }
    async fn receive(&mut self, op: u8, out: &mut [u8]) -> Result<()> {
        let mut prefix = [0; 2];
        self.spi
            .transfer(
                self.h,
                self.client,
                &mut [
                    Transfer::Write(&[op]),
                    Transfer::Read(&mut prefix, 0),
                    Transfer::Read(out, 0),
                ],
            )
            .await
            .map_err(bus)?;
        match prefix[0] {
            0xa3 => Ok(()),
            255 => Err(Error::Gone),
            other => Err(Error::Device(Fault::Ack(other))),
        }
    }

    pub(crate) async fn ready(&mut self) -> Result<()> {
        let mut poll = Paced::start(self.h, Wait::Boot, self.timeouts.ready);
        loop {
            self.send(&[0xf6, 0xf3]).await?;
            self.send(&[0xf3]).await?;
            let mut response = [0];
            self.receive(0x83, &mut response).await?;
            if response[0] == 0x41 {
                return poll.ready(Ok(()));
            }
            poll.not_yet(response[0]).await?;
        }
    }

    async fn control(&mut self, cmd: Command, stop_sense: bool) -> Result<State> {
        if stop_sense && matches!(cmd, Command::Sleep | Command::Gesture(_)) {
            self.send(&[1, 1, 0]).await?;
            self.ready().await?;
        }
        let (function, value, next) = match cmd {
            Command::Sleep => (2, 3, State::Sleep),
            Command::Sense(on) => (1, u8::from(on), State::Running),
            Command::Glove(on) => (6, u8::from(on), State::Running),
            Command::Charging(on) => (0x11, u8::from(!on), State::Running),
            Command::Edge(edge) => (
                0x12,
                match edge {
                    Edge::Portrait => 1,
                    Edge::Landscape270 => 0,
                    Edge::Landscape90 => 2,
                },
                State::Running,
            ),
            Command::Game(on) => (0x13, u8::from(!on), State::Running),
            Command::Headset(on) => (0x17, u8::from(on), State::Running),
            Command::Gesture([a, b, c]) => {
                self.gesture_command(&[0xf6, 1]).await?;
                self.gesture_command(&[1, 0xa, 8, a, b, c]).await?;
                self.gesture_command(&[1, 0xa, 2]).await?;
                return Ok(State::Gesture);
            }
        };
        self.send(&[1, function, value]).await?;
        Ok(next)
    }
}

/// One exclusive P5.x session.
pub struct Controller {
    client: Client,
    state: State,
    mode: Coordinates,
    size: (u16, u16),
    config: Config,
    stop_sense: bool,
}
impl Controller {
    /// Attach with the board's active (width, height) in pixels.
    /// Firmware reporting raw coordinates uses these as the scale.
    pub const fn new(client: Client, size: (u16, u16)) -> Result<Self> {
        Self::with_config(client, size, Config::LINUX)
    }
    /// Attach with an explicit layout, settling times and retry policy.
    pub const fn with_config(client: Client, size: (u16, u16), config: Config) -> Result<Self> {
        if size.0 == 0 || size.1 == 0 {
            return Err(Error::Invalid(Invalid::Size));
        }
        Ok(Self {
            client,
            size,
            config,
            stop_sense: config.stop_sense,
            state: State::Attached,
            mode: Coordinates::Raw,
        })
    }
    /// Active protocol settings.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Controller state.
    pub const fn state(&self) -> State {
        self.state
    }

    /// Download application, data and tuning after GPIO reset. Returns PID.
    pub async fn start<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
        fw: &Firmware<'_>,
    ) -> Result<u32> {
        enter(h, &mut self.state, State::Loading);
        let r = Link {
            client: self.client,
            timeouts: self.config.timeouts,
            spi,
            h,
        }
        .boot(fw)
        .await;
        self.mode = fw.info().coordinates;
        self.stop_sense = self.config.stop_sense || fw.info().core < 0x0104_0300;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    /// Verify a firmware handoff without entering ICE or losing IRAM.
    pub async fn adopt<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
        mode: Coordinates,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Handoff);
        let r = Link {
            client: self.client,
            timeouts: self.config.timeouts,
            spi,
            h,
        }
        .ready()
        .await;
        self.mode = mode;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    /// Change mode or tuning.
    pub async fn command<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
        cmd: Command,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Handoff);
        let r = Link {
            client: self.client,
            timeouts: self.config.timeouts,
            spi,
            h,
        }
        .control(cmd, self.stop_sense)
        .await;
        enter(h, &mut self.state, r.unwrap_or(State::Failed));
        r.map(|_| ())
    }
    /// Check the slave ACK without consuming a pending report. Call from
    /// the periodic ESD worker while active. On failure retain power and
    /// use a reset and reload before accepting any more touches.
    pub async fn check<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let result = Link {
            client: self.client,
            timeouts: self.config.timeouts,
            spi,
            h,
        }
        .receive(0x82, &mut [0])
        .await;
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Read the packet selected by the current mode. Bad checksums drop
    /// just the frame. A failed SPI handshake requires reset.
    pub async fn report<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut B,
        h: &H,
    ) -> Result<Report> {
        let gesture = match self.state {
            State::Running => false,
            State::Gesture => true,
            _ => return Err(Error::Invalid(Invalid::State)),
        };
        let len = self.config.resolution.length(gesture);
        let mut data = [0; wire::Resolution::High.length(true)];
        let out = &mut data[..len];
        let result = Link {
            client: self.client,
            timeouts: self.config.timeouts,
            spi,
            h,
        }
        .receive(0x83, out)
        .await;
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result?;
        wire::decode(out, self.mode, self.size)
    }
}
