//! Application setup, command serialization and report service.
use crate::endpoint::{Config, Endpoint, Format, I2cEndpoint};
use crate::{
    Error, Event, Fault, Identity, Invalid, Protocol, Result, Timeouts, Unsupported, Wait,
    heatmap::Heatmap,
    identity::Identify,
    report::{self, Layout},
    transport::{Link, Session},
};
use core::time::Duration;
use hw::{Diag, Sleep, lifecycle::enter, wait::Paced};
use spi::Client;

/// Recommended workspace per operation for the S3908TG, including heatmap.
pub const SCRATCH: usize = 2048;
const FORMAT: usize = 512;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before discovery.
    Attached,
    /// Negotiating protocol or running a command.
    Handoff,
    /// Firmware identified. No report layout is active.
    Identified,
    /// Report format valid.
    Running,
    /// Controller asleep.
    Sleep,
    /// Requires reset or fresh handoff.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Handoff => Handoff,
        Identified=>Configured,
        Running => Running,
        Sleep => Stopped,
        Failed => Failed,
    }
}

/// Controller identity and application capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Running wire protocol.
    pub protocol: Protocol,
    /// Controller part (padded).
    pub part: [u8; 16],
    /// Firmware build ID.
    pub build: u32,
    /// Customer configuration ID.
    pub config: [u8; 16],
    /// Application configuration start block, when reported.
    pub config_block: u16,
    /// Application configuration area size in bytes.
    pub config_size: u16,
    /// Largest X,Y values.
    pub max: (u16, u16),
    /// Number of slots.
    pub objects: u8,
    /// Sensor rows.
    pub rows: u16,
    /// Sensor columns.
    pub cols: u16,
}
/// Dynamic configuration commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Setting {
    /// Charger noise compensation.
    Charging(bool),
    /// Enable low power gesture reports.
    Gestures(bool),
    /// Enable glove detection.
    Glove(bool),
    /// Firmware report rate code.
    Rate(u16),
    /// Enable on-device palm rejection.
    Palm(bool),
    /// Write a supported dynamic parameter in its device units.
    Value(crate::dynamic::Field, u16),
}
impl Setting {
    /// Command bytes, with the value in little-endian order.
    pub const fn payload(self) -> [u8; 3] {
        let (tag, v) = match self {
            Self::Charging(on) => (7, on as u16),
            Self::Gestures(on) => (9, on as u16),
            Self::Glove(on) => (13, on as u16),
            Self::Rate(rate) => (0xe6, rate),
            Self::Palm(on) => (0xf3, on as u16),
            Self::Value(field, value) => (field as u8, value),
        };
        let [lo, hi] = v.to_le_bytes();
        [tag, lo, hi]
    }
}
fn le(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

impl<E: Endpoint<B>, B: ?Sized, H: Sleep + Diag + ?Sized> Link<'_, E, B, H> {
    async fn app(
        &mut self,
        id: Identity,
        buf: &mut [u8],
        format: &mut [u8],
    ) -> Result<(Info, usize)> {
        if !id.application() {
            return Err(Unsupported::Mode(id.mode).into());
        }
        let mut poll = Paced::start(
            self.h,
            Wait::Application,
            self.session.config.timeouts.application,
        );
        loop {
            let size = self.command(0x20, &[], buf).await?;
            if size < 4 {
                return Err(Error::Device(Fault::Packet));
            }
            match le(buf, 2) {
                0 if size >= 44 => {
                    poll.ready(());
                    break;
                }
                status @ (1 | 2) => poll.not_yet(status).await?,
                other => return Err(Error::Device(Fault::Status(other as u8))),
            }
        }
        let objects = le(buf, 36);
        if !(1..=10).contains(&objects) || le(buf, 32) == 0 || le(buf, 34) == 0 {
            return Err(Error::Unsupported(Unsupported::Geometry));
        }
        let mut config = [0; 16];
        config.copy_from_slice(&buf[16..32]);
        let info = Info {
            protocol: self.session.protocol,
            part: id.part,
            build: id.build,
            config,
            config_block: le(buf, 8),
            config_size: le(buf, 10),
            max: (le(buf, 32), le(buf, 34)),
            objects: objects as u8,
            rows: le(buf, 40),
            cols: le(buf, 42),
        };
        if let Format::Extended { gesture } = self.session.config.format {
            // linux: synaptics_tcm_touch.c, touch_set_report_config.
            let n = usize::from(le(buf, 12));
            if self.session.protocol != Protocol::V1 || !(128..=format.len()).contains(&n) {
                return Err(Unsupported::Format.into());
            }
            let extended = if gesture {
                &[0x10, 8, 1, 6, 4, 7, 4, 8, 12, 9, 12, 3, 0][..]
            } else {
                &[1, 6, 4, 7, 4, 8, 12, 9, 12, 3, 0]
            };
            format[..n].fill(0);
            format[..extended.len()].copy_from_slice(extended);
            self.command(0x26, &format[..n], buf).await?;
        }
        let size = self.command(0x25, &[], buf).await?;
        Layout::parse(&buf[..size])?;
        format
            .get_mut(..size)
            .ok_or(Error::Unsupported(Unsupported::Format))?
            .copy_from_slice(&buf[..size]);
        Ok((info, size))
    }
}

/// One sensor. Stores the firmware program, not the frame data.
pub struct Controller<E = Client> {
    endpoint: E,
    session: Session,
    pub(crate) state: State,
    scale: u8,
    pub(crate) info: Option<Info>,
    pub(crate) id: Option<Identity>,
    format: [u8; FORMAT],
    len: usize,
}
impl Controller {
    /// Attach an SPI endpoint and set its coordinate scale.
    pub const fn new(client: Client, pixels_per_mm: u8) -> Self {
        Self::with_config(client, pixels_per_mm, Config::SPI)
    }
    /// Attach a legacy I²C endpoint using a caller-owned packet buffer.
    pub fn i2c(
        client: i2c::Client,
        packet: &mut [u8],
        pixels_per_mm: u8,
    ) -> Result<Controller<I2cEndpoint<'_>>> {
        Ok(Controller::with_config(
            I2cEndpoint::new(client, packet)?,
            pixels_per_mm,
            Config::I2C,
        ))
    }
}
impl<E> Controller<E> {
    /// Explicit bus, timing, retry and object layout policy.
    pub const fn with_config(endpoint: E, pixels_per_mm: u8, config: Config) -> Self {
        Self {
            endpoint,
            session: Session::new(config),
            state: State::Attached,
            scale: pixels_per_mm,
            info: None,
            id: None,
            format: [0; FORMAT],
            len: 0,
        }
    }
    /// Controller lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recent successful discovery.
    pub const fn info(&self) -> Option<Info> {
        self.info
    }
    /// Last confirmed identity. It may predate a failed transition.
    pub const fn identity(&self) -> Option<Identity> {
        self.id
    }

    pub(crate) fn link<'a, H: ?Sized, B: ?Sized>(
        &'a mut self,
        adapter: &'a mut B,
        h: &'a H,
    ) -> Link<'a, E, B, H> {
        Link {
            session: &mut self.session,
            endpoint: &mut self.endpoint,
            adapter,
            h,
        }
    }
    pub(crate) async fn identify_from<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
        how: Identify,
    ) -> Result<Identity>
    where
        E: Endpoint<B>,
    {
        if buf.len() < SCRATCH {
            return Err(Invalid::Buffer.into());
        }
        if matches!(how, Identify::Detect) {
            self.session = Session::new(self.session.config);
            self.id = None;
        } else if self.id.is_none() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Handoff);
        self.info = None;
        let result = self.link(adapter, h).identity(how, buf).await;
        if let Ok(id) = result {
            self.id = Some(id);
            enter(h, &mut self.state, State::Identified);
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Probe wire protocol and firmware mode without launching or
    /// modifying an image. On I²C start with a pending identify report.
    pub async fn identify<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<Identity>
    where
        E: Endpoint<B>,
    {
        self.identify_from(adapter, h, buf, Identify::Detect).await
    }
    /// Accept the pending identify report after pulsing an external
    /// reset on a previously discovered device. Call [`Self::run`]
    /// before resuming normal service.
    pub async fn after_reset<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<Identity>
    where
        E: Endpoint<B>,
    {
        self.identify_from(adapter, h, buf, Identify::Pending).await
    }
    /// Reset via CMD_RESET. Pass [`Timeouts::RESET`] or the platform
    /// poll delay. The report program must be re-read with [`Self::run`].
    pub async fn software_reset<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
        initial: Duration,
    ) -> Result<Identity>
    where
        E: Endpoint<B>,
    {
        if !matches!(
            self.state,
            State::Running | State::Identified | State::Sleep
        ) {
            return Err(Invalid::State.into());
        }
        self.identify_from(adapter, h, buf, Identify::Command(4, initial))
            .await
    }

    /// Detect TouchComm, check the application and save its report layout.
    pub async fn start<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<Info>
    where
        E: Endpoint<B>,
    {
        self.identify(adapter, h, buf).await?;
        self.run(adapter, h, buf).await
    }
    /// Enter application mode from a confirmed identity. Then read the
    /// application descriptor and install or recover the report layout.
    pub async fn run<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<Info>
    where
        E: Endpoint<B>,
    {
        let mut id = self
            .id
            .filter(|_| self.state == State::Identified)
            .ok_or(Invalid::State)?;
        if buf.len() < SCRATCH {
            return Err(Invalid::Buffer.into());
        }
        if id.bootloader() {
            id = self
                .identify_from(adapter, h, buf, Identify::Command(0x14, Timeouts::SWITCH))
                .await?;
        }
        enter(h, &mut self.state, State::Handoff);
        let r = Link {
            session: &mut self.session,
            endpoint: &mut self.endpoint,
            adapter,
            h,
        }
        .app(id, buf, &mut self.format)
        .await;
        if let Ok((info, len)) = r {
            self.info = Some(info);
            self.len = len;
        }
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r.map(|v| v.0)
    }

    /// Re-read identity, application geometry and report layout. Use
    /// this after a hub has had independent access to the controller.
    pub async fn refresh<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<Info>
    where
        E: Endpoint<B>,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.identify_from(adapter, h, buf, Identify::Command(2, Duration::ZERO))
            .await?;
        self.run(adapter, h, buf).await
    }

    pub(crate) async fn change<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
        cmd: u8,
        data: &[u8],
    ) -> Result<usize>
    where
        E: Endpoint<B>,
    {
        let expected = if cmd == 0x2d {
            State::Sleep
        } else {
            State::Running
        };
        if self.state != expected {
            return Err(Error::Invalid(Invalid::State));
        }
        if buf.len() < SCRATCH {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        enter(h, &mut self.state, State::Handoff);
        let r = Link {
            session: &mut self.session,
            endpoint: &mut self.endpoint,
            adapter,
            h,
        }
        .command(cmd, data, buf)
        .await;
        let state = if r.is_err() {
            State::Failed
        } else if cmd == 0x2c {
            State::Sleep
        } else {
            State::Running
        };
        enter(h, &mut self.state, state);
        r
    }
    /// Set one dynamic configuration value.
    pub async fn configure<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
        setting: Setting,
    ) -> Result<()>
    where
        E: Endpoint<B>,
    {
        self.change(adapter, h, buf, 0x24, &setting.payload())
            .await
            .map(|_| ())
    }
    /// Enter deep sleep.
    pub async fn sleep<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<()>
    where
        E: Endpoint<B>,
    {
        self.change(adapter, h, buf, 0x2c, &[]).await.map(|_| ())
    }
    /// Exit deep sleep and recalibrate.
    pub async fn wake<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<()>
    where
        E: Endpoint<B>,
    {
        self.change(adapter, h, buf, 0x2d, &[]).await?;
        self.change(adapter, h, buf, 0x27, &[]).await.map(|_| ())
    }

    /// Service a single attention. The optional heatmap borrows the workspace.
    pub async fn report<'b, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        adapter: &mut B,
        h: &H,
        buf: &'b mut [u8],
    ) -> Result<Event<'b>>
    where
        E: Endpoint<B>,
    {
        let info = self
            .info
            .filter(|_| self.state == State::Running)
            .ok_or(Error::Invalid(Invalid::State))?;
        if buf.len() < SCRATCH {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        enter(h, &mut self.state, State::Handoff);
        let result = Link {
            session: &mut self.session,
            endpoint: &mut self.endpoint,
            adapter,
            h,
        }
        .report(buf)
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_err() {
                State::Failed
            } else {
                State::Running
            },
        );
        let msg = result?;
        let data = &buf[..msg.len];
        let heat = |raw| Heatmap::new(raw, info.rows, info.cols);
        let decode =
            |raw| Layout::parse(&self.format[..self.len])?.decode(raw, info.objects, self.scale);
        match msg.code {
            0 | 4 => Ok(Event::Idle),
            0x11 => Ok(Event::Touch(decode(data)?, None)),
            0xc3 => Ok(Event::Heatmap(heat(data)?)),
            0xc5 => {
                let (contacts, matrix) = report::combined(data)?;
                Ok(Event::Touch(decode(contacts)?, Some(heat(matrix)?)))
            }
            other => Ok(Event::Other(other, data)),
        }
    }
}
