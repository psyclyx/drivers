//! AFE port and ADM device ownership. linux: __afe_port_start,
//! afe_close, adm_open_v2, adm_matrix_map and adm_close.
mod digital;
use crate::{
    Client, Controller, Error, Invalid, Result,
    error::{BUSY, ENDPOINT, PEER, STATE, status},
};
pub use digital::{Events, Spdif};
use hw::{Diag, Sleep, lifecycle};
use ipc::Packet;
use q6::{Id, Set, Target, Values, adm, afe};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum DeviceState {
    /// No configuration in use.
    Idle,
    /// Port parameters accepted.
    Configured,
    /// Device or timer started.
    Running,
    /// Port or device closed.
    Stopped,
}
hw::staged! {
    DeviceState {
        Idle => Attached,
        Configured => Configured,
        Running => Running,
        Stopped => Stopped,
    }
}
/// Per-path calibration for a capture to playback sidetone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sidetone<'a> {
    /// Apply the gain and enable or disable this path.
    pub enabled: bool,
    /// Q13 sidetone gain.
    pub gain: u16,
    /// Optional TX filter calibration installed before enabling.
    pub filter: Option<afe::Iir<'a>>,
}
/// One AFE endpoint. Only a started interface holds a resource lease.
/// Stop it before releasing its backing clocks and physical interface.
#[must_use]
pub struct FrontEnd {
    port: afe::Port,
    state: DeviceState,
    generation: u64,
    timer: bool,
}
impl FrontEnd {
    /// Attach to one validated AFE endpoint.
    pub const fn new(port: afe::Port) -> Self {
        Self {
            port,
            state: DeviceState::Idle,
            generation: 0,
            timer: false,
        }
    }
    /// AFE hardware endpoint.
    pub const fn port(&self) -> afe::Port {
        self.port
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> DeviceState {
        self.state
    }
    fn check<P: Packet + ?Sized>(&self, client: &Client<'_, '_, P>) -> Result<()> {
        if self.generation != 0 {
            client.belongs(self.generation)
        } else {
            client.running()
        }
    }
    /// Set interface timing. The USB path first sends device token,
    /// sample byte order and service interval. On error the port remains
    /// stopped and a complete configuration can be sent again.
    pub async fn configure<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        cfg: afe::Config<'_>,
    ) -> Result<()> {
        self.apply(h, client, cfg, None).await
    }
    /// Configure an integrated codec DMA port using the downstream
    /// DAI limits. Supply the current codec mask, rate, active channel
    /// count and width. A nonzero alignment is sent before the timing
    /// parameters. Zero leaves the firmware default unchanged.
    pub async fn codec_dma<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        media: afe::Media,
        mask: u8,
        alignment: u32,
    ) -> Result<()> {
        let group = self.port.codec_dma().ok_or(ENDPOINT)?;
        let cfg = group
            .linux(client.config().layout, media, mask)
            .map_err(crate::error::request)?;
        let align = (alignment != 0).then_some(afe::Extra::Alignment(alignment));
        self.apply(h, client, cfg, align).await
    }
    /// Configure an MI2S or TDM port using the shared physical
    /// geometry. TDM applies the complete channel map after configuring
    /// the port, then publishes the configured state. Validation errors
    /// leave the previous configuration intact. On a service error,
    /// reconcile the channel and resend the complete plan before start.
    pub async fn serial<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        plan: &crate::serial::Plan,
    ) -> Result<()> {
        let cfg = plan.config(self.port, client.config().layout)?;
        let map = plan.mapping(client.channel().firmware().afe)?;
        self.apply(h, client, cfg, map.map(afe::Extra::Slots)).await
    }
    fn preflight<P: Packet + ?Sized>(
        &self,
        client: &mut Client<'_, '_, P>,
        cfg: &afe::Config<'_>,
    ) -> Result<()> {
        self.check(client)?;
        if self.state == DeviceState::Running {
            return Err(BUSY);
        }
        if cfg.port != self.port {
            return Err(ENDPOINT);
        }
        if cfg.layout != client.config().layout {
            return Err(Error::Invalid(Invalid::Layout));
        }
        client.validate(cfg)?;
        Ok(())
    }
    fn configured<H: Diag + ?Sized>(&mut self, h: &H, generation: u64) {
        self.generation = generation;
        lifecycle::enter(h, &mut self.state, DeviceState::Configured);
    }
    async fn apply<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        cfg: afe::Config<'_>,
        extra: Option<afe::Extra<'_>>,
    ) -> Result<()> {
        self.preflight(client, &cfg)?;
        let before = matches!(extra, Some(afe::Extra::Alignment(_)));
        let adjunct = extra.map(|value| afe::Options {
            port: self.port,
            layout: cfg.layout,
            value,
        });
        if let Some(option) = &adjunct {
            client.validate(option)?;
        }
        lifecycle::enter(h, &mut self.state, DeviceState::Idle);
        if let afe::Interface::Usb(usb) = cfg.interface {
            for option in usb.setup(self.port, cfg.layout) {
                client.command(h, &option).await?;
            }
        }
        if let Some(option) = adjunct.as_ref().filter(|_| before) {
            client.command(h, option).await?;
        }
        client.command(h, &cfg).await?;
        if let Some(option) = adjunct.as_ref().filter(|_| !before) {
            client.command(h, option).await?;
        }
        self.configured(h, client.generation());
        Ok(())
    }
    /// Apply one port control, including TDM slots after configuration
    /// or topology selection before sending calibration.
    pub async fn option<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        value: afe::Extra<'_>,
    ) -> Result<()> {
        self.check(client)?;
        if self.state == DeviceState::Running && matches!(value, afe::Extra::TdmLanes(_)) {
            return Err(BUSY);
        }
        let option = afe::Options {
            port: self.port,
            layout: client.config().layout,
            value,
        };
        client.command(h, &option).await?;
        self.generation = client.generation();
        Ok(())
    }
    fn pair<P: Packet + ?Sized>(&self, client: &Client<'_, '_, P>, rx: &Self) -> Result<()> {
        if self.state != DeviceState::Running || rx.state != DeviceState::Running {
            return Err(STATE);
        }
        self.check(client)?;
        rx.check(client)
    }
    /// Connect a running source to a running playback endpoint. Mode 1
    /// is ordinary loopback. Modes 3 and 4 select echo references with
    /// all audio or voice alone. AFE_LOOPBACK_TX is a host alias. Use
    /// the physical reference port selected by the caller.
    pub async fn loopback<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        rx: &Self,
        mode: u16,
        on: bool,
    ) -> Result<()> {
        self.pair(client, rx)?;
        let value = afe::Extra::Loopback(rx.port, mode, on);
        client
            .command(
                h,
                &afe::Options {
                    port: self.port,
                    layout: client.config().layout,
                    value,
                },
            )
            .await?;
        Ok(())
    }
    /// Apply an optional sidetone filter and enable or disable the
    /// calibrated path. Both ports must be running. The TX module keeps
    /// its filter if the gain and enable batch is rejected. Repeating
    /// either setting with the same values is safe.
    pub async fn sidetone<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        rx: &Self,
        settings: Sidetone<'_>,
    ) -> Result<()> {
        self.pair(client, rx)?;
        let layout = client.config().layout;
        let path = afe::Options {
            port: self.port,
            layout,
            value: afe::Extra::Sidetone(rx.port, settings.gain, settings.enabled),
        };
        client.validate(&path)?;
        if settings.enabled
            && let Some(filter) = settings.filter
        {
            client
                .command(
                    h,
                    &afe::Options {
                        port: self.port,
                        layout,
                        value: afe::Extra::Iir(filter),
                    },
                )
                .await?;
        }
        client.command(h, &path).await?;
        Ok(())
    }
    /// Play or replace a DTMF tone on a running RX interface. Use
    /// `None` to stop a continuous or finite pulse. A successful return
    /// means the AFE accepted the command, independent of its duration.
    pub async fn tone<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        pulse: Option<afe::Pulse>,
    ) -> Result<()> {
        if self.state != DeviceState::Running {
            return Err(STATE);
        }
        self.check(client)?;
        client
            .command(
                h,
                &afe::Dtmf {
                    port: self.port,
                    pulse,
                },
            )
            .await?;
        Ok(())
    }
    /// Start a configured device.
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.state != DeviceState::Configured {
            return Err(STATE);
        }
        self.enable(h, client, afe::Action::Start).await
    }
    /// Start an independent pseudo-port without a physical interface.
    pub async fn timer<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        timed: bool,
    ) -> Result<()> {
        if self.state == DeviceState::Running {
            return Err(BUSY);
        }
        self.enable(h, client, afe::Action::Timer(timed)).await
    }
    async fn enable<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        action: afe::Action,
    ) -> Result<()> {
        self.check(client)?;
        client.available()?;
        client
            .command(
                h,
                &afe::Control {
                    port: self.port,
                    action,
                },
            )
            .await?;
        self.generation = client.claim();
        self.timer = matches!(action, afe::Action::Timer(_));
        lifecycle::enter(h, &mut self.state, DeviceState::Running);
        Ok(())
    }
    /// Stop one active endpoint. A rejected stop leaves the lease intact.
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.state != DeviceState::Running {
            return Err(STATE);
        }
        self.check(client)?;
        let action = if self.timer {
            afe::Action::StopTimer
        } else {
            afe::Action::Stop
        };
        client
            .command(
                h,
                &afe::Control {
                    port: self.port,
                    action,
                },
            )
            .await?;
        client.release()?;
        self.generation = 0;
        lifecycle::enter(h, &mut self.state, DeviceState::Stopped);
        Ok(())
    }
    /// Drop stale state after `Controller::after_reset`.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation() {
            return Err(PEER);
        }
        self.discard(h);
        Ok(())
    }
    pub(crate) fn discard<H: Diag + ?Sized>(&mut self, h: &H) {
        self.generation = 0;
        self.timer = false;
        lifecycle::enter(h, &mut self.state, DeviceState::Idle);
    }
}
/// ADM common object postprocessor. Owns one allocated COPP until close.
#[must_use]
pub struct Processor {
    port: afe::Port,
    state: DeviceState,
    active: Option<(adm::Copp, adm::Path)>,
    generation: u64,
}
impl Processor {
    /// Bind the source endpoint used to address the device session.
    pub const fn new(port: afe::Port) -> Self {
        Self {
            port,
            state: DeviceState::Idle,
            active: None,
            generation: 0,
        }
    }
    /// Current stage.
    pub const fn state(&self) -> DeviceState {
        self.state
    }
    /// Remote processor and its data path.
    pub const fn active(&self) -> Option<(adm::Copp, adm::Path)> {
        self.active
    }
    /// Open the device session and validate its status and allocated handle.
    pub async fn open<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        cfg: adm::Open,
    ) -> Result<adm::Copp> {
        if self.active.is_some() {
            return Err(BUSY);
        }
        if cfg.primary.port != self.port {
            return Err(ENDPOINT);
        }
        client.available()?;
        let parsed = adm::Copp::parse(client.command(h, &cfg).await?);
        let copp = client.resource(h, parsed)?.map_err(status)?;
        self.active = Some((copp, cfg.path));
        self.generation = client.claim();
        lifecycle::enter(h, &mut self.state, DeviceState::Running);
        Ok(copp)
    }
    fn selected<P: Packet + ?Sized>(
        &self,
        client: &Client<'_, '_, P>,
    ) -> Result<(adm::Copp, adm::Path)> {
        let active = self.active.ok_or(STATE)?;
        client.belongs(self.generation)?;
        Ok(active)
    }
    /// Set device processing parameters using the negotiated layout.
    pub async fn set<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        values: Values<'_>,
    ) -> Result<()> {
        let (copp, _) = self.selected(client)?;
        client.set(h, copp.target(self.port), values).await
    }
    /// Read one processing parameter into the APR workspace.
    pub async fn get<'a, P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        client: &'a mut Client<'_, '_, P>,
        id: Id,
        max_bytes: u32,
    ) -> Result<&'a [u8]> {
        let (copp, _) = self.selected(client)?;
        client
            .get(
                h,
                q6::Get {
                    target: copp.target(self.port),
                    layout: client.config().layout,
                    id,
                    max_bytes,
                },
            )
            .await
    }
    /// Close the processor after disconnecting its sessions.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        let (copp, _) = self.selected(client)?;
        client
            .command(
                h,
                &adm::Close {
                    port: self.port,
                    copp,
                },
            )
            .await?;
        client.release()?;
        self.active = None;
        self.generation = 0;
        lifecycle::enter(h, &mut self.state, DeviceState::Stopped);
        Ok(())
    }
    /// Forget a processor after a confirmed subsystem reset.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation() {
            return Err(PEER);
        }
        self.generation = 0;
        self.active = None;
        lifecycle::enter(h, &mut self.state, DeviceState::Idle);
        Ok(())
    }
}
impl<P: Packet + ?Sized> Client<'_, '_, P> {
    /// Set a batch of modules or mapped calibration data.
    pub async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: Target,
        values: Values<'_>,
    ) -> Result<()> {
        self.command(
            h,
            &Set {
                target,
                layout: self.config().layout,
                values,
            },
        )
        .await?;
        Ok(())
    }
    /// Route one session to a set of live processors. An empty set
    /// removes the current routing. The DSP defines valid combinations.
    pub async fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        matrix: adm::Matrix,
        session: u16,
        processors: &[&Processor],
    ) -> Result<()> {
        let mut ids = [adm::Copp::new(0).map_err(crate::error::request)?; 5];
        if processors.len() > ids.len() {
            return Err(ENDPOINT);
        }
        for (dst, proc) in ids.iter_mut().zip(processors) {
            let (copp, path) = proc.selected(self)?;
            if path.matrix() != matrix
                && !(matrix == adm::Matrix::Listen && path.matrix() == adm::Matrix::Tx)
            {
                return Err(ENDPOINT);
            }
            *dst = copp;
        }
        let routes = [adm::Route {
            session,
            devices: &ids[..processors.len()],
        }];
        self.command(
            h,
            &adm::Map {
                matrix,
                routes: &routes,
            },
        )
        .await?;
        Ok(())
    }
}
