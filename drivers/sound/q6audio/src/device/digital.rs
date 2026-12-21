//! AFE display and optical/coaxial endpoints.
//! linux: msm-dai-q6-hdmi-v2.c msm_dai_q6_hdmi_prepare,
//! msm-dai-q6-v2.c msm_dai_q6_spdif_prepare and q6afe.c
//! afe_spdif_port_start, afe_spdif_reg_event_cfg, afe_spkr_prot_reg_event_cfg.
use super::{DeviceState, FrontEnd};
use crate::{
    Client, Controller, Error, Fault, Notice, Payload, Result, State, Ticket, Unsupported,
    error::{BUSY, ENDPOINT, PEER, STATE, payload, request},
};
use hw::{Diag, Sleep, lifecycle};
use ipc::Packet;
use q6::{
    Direction,
    afe::{self, spdif},
};
impl FrontEnd {
    /// Configure DP or HDMI. The display host must retain its connector
    /// and transmitter until after stop. When `allow_legacy` is set,
    /// continue on ADSP_EUNSUPPORTED for the stream/controller pair.
    /// Returns true if the firmware accepted explicit indices.
    pub async fn display<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        plan: afe::Display,
        allow_legacy: bool,
    ) -> Result<bool> {
        let layout = c.config().layout;
        let cfg = plan.config(self.port, layout).map_err(request)?;
        self.preflight(c, &cfg)?;
        let indices = afe::Options {
            port: self.port,
            layout,
            value: plan.indices(),
        };
        c.validate(&indices)?;
        lifecycle::enter(h, &mut self.state, DeviceState::Idle);
        let indexed = match c.command(h, &indices).await {
            Ok(_) => true,
            Err(Error::Device(Fault::Status(3))) if allow_legacy => false,
            Err(e) => return Err(e),
        };
        c.command(h, &cfg).await?;
        self.configured(h, c.generation());
        Ok(indexed)
    }
    fn active<P: Packet + ?Sized>(&self, c: &Client<'_, '_, P>) -> Result<()> {
        if self.state != DeviceState::Running {
            return Err(STATE);
        }
        self.check(c)
    }
    /// Read accumulated device drift and the reference timestamp.
    pub async fn timing<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<afe::Timing> {
        self.active(c)?;
        let get = afe::Timing::request(self.port, c.config().layout);
        let timing = afe::Timing::parse(c.get(h, get).await?).map_err(payload)?;
        if timing.direction != self.port.direction() {
            return Err(Error::Device(Fault::Mismatch));
        }
        Ok(timing)
    }
    /// Correct a shared audio PLL on supported firmware. The caller
    /// must hold the source and coordinate its hardware limits and all
    /// consumers. Pass None to restore the original clock before stop.
    pub async fn adjust<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        source: &str,
        correction: Option<i32>,
    ) -> Result<()> {
        self.active(c)?;
        let fw = c.channel().firmware();
        if !afe::Adjust::supported(fw.build, fw.afe) {
            return Err(Error::Unsupported(Unsupported::Clock));
        }
        let layout = c.config().layout;
        c.command(
            h,
            &afe::Adjust {
                layout,
                source,
                correction,
            },
        )
        .await?;
        Ok(())
    }
}

/// One AFE module registration. Subscribe only once per port, module
/// and event. Drain queued and transport events before reusing a port
/// because some firmware sends an unsolicited token of zero.
#[must_use]
pub struct Events {
    port: afe::Port,
    kind: afe::EventKind,
    registered: Option<Ticket>,
}

impl Events {
    /// Bind the event to a supported physical capture port.
    pub fn new(port: afe::Port, kind: afe::EventKind) -> Result<Self> {
        kind.check(port).map_err(request)?;
        Ok(Self {
            port,
            kind,
            registered: None,
        })
    }
    /// Actual port in the registered command.
    pub const fn port(&self) -> afe::Port {
        self.port
    }
    /// Event module and wire format.
    pub const fn kind(&self) -> afe::EventKind {
        self.kind
    }
    /// An acknowledged registration still needs release.
    pub const fn registered(&self) -> bool {
        self.registered.is_some()
    }
    fn cmd(&self, enable: bool) -> afe::Subscription {
        afe::Subscription {
            port: self.port,
            kind: self.kind,
            enable,
        }
    }
    /// Subscribe to future changes. A confirmed rejection acquires no lease.
    pub async fn register<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.registered() {
            return Err(BUSY);
        }
        c.available()?;
        let sub = self.cmd(true);
        let ticket = c.validate(&sub)?;
        c.command(h, &sub).await?;
        c.claim();
        self.registered = Some(ticket);
        Ok(())
    }
    /// Remove this registration. Rejection leaves the lease intact.
    pub async fn unregister<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        let reg = self.registered.ok_or(STATE)?;
        c.belongs(reg.generation)?;
        c.command(h, &self.cmd(false)).await?;
        c.release()?;
        self.registered = None;
        Ok(())
    }
    fn matches(&self, t: Ticket, n: Notice) -> Option<afe::Report> {
        let Payload::Module(event) = n.payload else {
            return None;
        };
        let h = n.header;
        if !matches!(h.kind, apr::Kind::Event | apr::Kind::Response)
            || h.source != t.header.destination
            || h.destination != t.header.source
            || h.opcode != afe::AFE_PORT_MOD_EVENT
            || (h.token != 0 && h.token != t.header.token)
            || event.port != self.port
            || event.kind != self.kind
        {
            return None;
        }
        Some(event.report)
    }
    /// Return a report from the matching live registration. Unrelated
    /// events remain available to the caller in the copied notice.
    pub fn report(&self, c: &Controller<'_>, notice: Notice) -> Result<Option<afe::Report>> {
        let t = self.registered.ok_or(STATE)?;
        if c.generation() != t.generation || notice.generation != t.generation {
            return Err(PEER);
        }
        if c.state() != State::Running {
            return Err(STATE);
        }
        Ok(self.matches(t, notice))
    }
    /// Forget this lease after resetting the controller and DSP.
    pub fn after_reset(&mut self, c: &Controller<'_>) -> Result<()> {
        if self
            .registered
            .is_some_and(|t| t.generation == c.generation())
        {
            return Err(PEER);
        }
        self.registered = None;
        Ok(())
    }
}

/// S/PDIF port and its optional capture format registration. Keep the
/// physical signal path and external clocks enabled through stop.
#[must_use]
pub struct Spdif {
    device: FrontEnd,
    events: Option<Events>,
}
impl Spdif {
    /// Attach to either direction of one S/PDIF controller.
    pub fn new(port: afe::Port) -> Result<Self> {
        if port.kind() != afe::Kind::Spdif {
            return Err(ENDPOINT);
        }
        let events = if port.direction() == Direction::Capture {
            Some(Events::new(port, afe::EventKind::Spdif)?)
        } else {
            None
        };
        Ok(Self {
            device: FrontEnd::new(port),
            events,
        })
    }
    /// Port observation and live controls.
    pub const fn device(&self) -> &FrontEnd {
        &self.device
    }
    /// True if capture event delivery needs unregistering.
    pub fn registered(&self) -> bool {
        self.events.as_ref().is_some_and(Events::registered)
    }
    /// Subscribe before capture. Playback sends the combined timing
    /// and channel status followed by the separate status command.
    /// On a confirmed rejection retry start or call stop to unwind.
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        media: afe::Media,
        mode: spdif::Mode<'_>,
    ) -> Result<()> {
        if self.device.state == DeviceState::Running {
            return Err(BUSY);
        }
        self.device.check(c)?;
        let port = self.device.port;
        let layout = c.config().layout;
        let setup = spdif::Setup {
            port,
            media,
            mode,
            layout,
        };
        c.validate(&setup)?;
        let update = match mode {
            spdif::Mode::Output(status) => {
                let cmd = spdif::Update {
                    port,
                    layout,
                    status,
                };
                c.validate(&cmd)?;
                Some(cmd)
            }
            spdif::Mode::Input(_) => None,
        };
        if let Some(events) = &mut self.events {
            if let Some(t) = events.registered {
                c.belongs(t.generation)?;
            } else {
                events.register(h, c).await?;
            }
        }
        lifecycle::enter(h, &mut self.device.state, DeviceState::Idle);
        c.command(h, &setup).await?;
        if let Some(cmd) = update {
            c.command(h, &cmd).await?;
        }
        self.device.configured(h, c.generation());
        self.device.start(h, c).await
    }
    /// Change playback channel status without interrupting the clock.
    pub async fn update<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        status: &spdif::Status,
    ) -> Result<()> {
        self.device.active(c)?;
        let cmd = spdif::Update {
            port: self.device.port,
            layout: c.config().layout,
            status,
        };
        c.command(h, &cmd).await?;
        Ok(())
    }
    /// Dispatch a matching receiver change.
    pub fn signal(&self, c: &Controller<'_>, notice: Notice) -> Result<Option<spdif::Signal>> {
        let Some(events) = &self.events else {
            return Ok(None);
        };
        match events.report(c, notice)? {
            Some(afe::Report::Spdif(data)) => Ok(Some(data)),
            Some(afe::Report::Dc { .. }) => Err(Error::Device(Fault::Mismatch)),
            None => Ok(None),
        }
    }
    /// Unsubscribe and release a running or partially opened interface.
    /// A rejected stop can be retried without repeating a completed step.
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.device.check(c)?;
        if let Some(events) = &mut self.events
            && events.registered()
        {
            events.unregister(h, c).await?;
        }
        if self.device.state == DeviceState::Running {
            self.device.stop(h, c).await
        } else {
            self.device.discard(h);
            Ok(())
        }
    }
    /// Forget the port and registration only after controller recovery.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        if self.device.generation == c.generation() {
            return Err(PEER);
        }
        if let Some(events) = &mut self.events {
            events.after_reset(c)?;
        }
        self.device.discard(h);
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn report_routes_and_tokens() {
    let port = afe::Port::new(0xb005).unwrap();
    let e = Events::new(port, afe::EventKind::SpeakerV2).unwrap();
    let t = Ticket {
        generation: 1,
        header: apr::Header::adsp(apr::service::AFE, 0, 0, 73, afe::AFE_PORT_CMD_MOD_EVENT_CFG),
        reply: q6::Reply::Basic,
    };
    let token: u32 = kani::any();
    let endpoint: u16 = kani::any();
    let module = if kani::any() {
        afe::EventKind::SpeakerV2
    } else {
        afe::EventKind::SpeakerV4
    };
    let report = afe::Report::Dc {
        channels: 2,
        mask: 2,
    };
    let header = apr::Header::adsp(apr::service::AFE, endpoint, 0, token, 0)
        .response(afe::AFE_PORT_MOD_EVENT);
    let notice = Notice {
        generation: 1,
        header,
        payload: Payload::Module(afe::ModuleEvent {
            port,
            kind: module,
            report,
        }),
    };
    assert_eq!(
        e.matches(t, notice).is_some(),
        matches!(token, 0 | 73) && endpoint == 0 && module == e.kind
    );
}
