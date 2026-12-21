//! Ordered firmware negotiation. Event state survives cancellation so
//! restarting the future cannot duplicate INIT.
//!
//! linux: ath10k_core_start in ath10k/core.c.
use super::{Advertisement, Message, Ready, Services, Workspace, ids::id, init::INIT_BYTES};
use crate::{
    Controller, Result, Rx, Service, State, Wait,
    error::{MEMORY, PROTOCOL, STATE},
    htt,
};
use hw::{DmaBuffer, Fence, Hal, Mmio, lifecycle::enter};

/// Result of the complete control and data negotiation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Startup {
    /// Physical interface address and ABI version.
    pub ready: Ready,
    /// Negotiated HTT version.
    pub version: htt::Version,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Services,
    Init,
    Ready,
    Live,
}

/// Persistent WMI control resources. Keep the arena pinned for as long
/// as the target may be running, including during suspend and recovery.
pub struct Firmware<D> {
    pub(super) session: Option<crate::ctrl::Session>,
    arena: D,
    format: htt::Format,
    phase: Phase,
    services: Services,
    advertisement: Option<Advertisement>,
    ready: Option<Ready>,
    config: Option<htt::Config>,
}
impl<D: DmaBuffer> Firmware<D> {
    /// Take a mapped arena for WMI host memory requests. Provide a mapping
    /// below 4 GiB unless the target advertises extended addressing.
    pub fn new(arena: D, format: htt::Format) -> Self {
        Self {
            arena,
            format,
            phase: Phase::Services,
            session: None,
            services: Services::default(),
            advertisement: None,
            ready: None,
            config: None,
        }
    }
    fn binding(&self) -> Result<(hw::Segment, htt::Format)> {
        let len = u32::try_from(self.arena.len()).map_err(|_| MEMORY)?;
        let addr = self.arena.bus_addr();
        if len != 0 && !crate::ce::valid_range(addr, len as usize) {
            return Err(MEMORY);
        }
        Ok((hw::Segment::new(addr, len), self.format))
    }
    /// The successfully validated SERVICE_READY event, if received.
    pub const fn advertisement(&self) -> Option<&Advertisement> {
        self.advertisement.as_ref()
    }
    /// The receive format supplied with INIT.
    pub const fn format(&self) -> htt::Format {
        self.format
    }
    /// The target's successful INIT response.
    pub const fn ready(&self) -> Option<Ready> {
        self.ready
    }
    /// Forget the negotiation once the remote is stopped and isolated.
    pub fn after_reset(&mut self) {
        self.phase = Phase::Services;
        self.session = None;
        self.services = Services::default();
        self.advertisement = None;
        self.ready = None;
        self.config = None;
    }
    /// Return the host memory arena after isolation.
    pub fn into_buffer(self) -> D {
        self.arena
    }

    fn observe(&mut self, event: Rx<'_>) -> Result<bool> {
        if let Rx::Wmi(bytes) = event {
            let msg = Message::parse(bytes)?;
            match (self.phase, msg.id) {
                (Phase::Services, id::SERVICE_AVAILABLE) => self.services.available(msg)?,
                (Phase::Services, id::SERVICE_READY) => {
                    let a = Advertisement::parse(msg, self.services)?;
                    self.advertisement = Some(a);
                    self.phase = Phase::Init;
                }
                (Phase::Ready, id::READY) => {
                    self.ready = Some(Ready::parse(msg)?);
                    self.phase = Phase::Live;
                }
                (_, id::READY | id::SERVICE_READY) => return Err(PROTOCOL),
                _ => return Ok(false),
            }
            return Ok(true);
        }
        Ok(false)
    }
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Bring up the SNOC link after WLFW WLAN configuration and mode
    /// selection. When resuming a cancelled future, use the same
    /// controller, data path and firmware arena. The host demultiplexes
    /// any unrelated received messages via `deliver`.
    pub async fn start<const N: usize>(
        &mut self,
        h: &(impl Hal + ?Sized),
        fw: &mut Firmware<D>,
        data: &mut htt::Data<D, N>,
        io: &mut Workspace<'_>,
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<Startup> {
        io.check(INIT_BYTES)?;
        if !matches!(
            self.state,
            State::Attached
                | State::Stopped
                | State::Negotiating
                | State::Configured
                | State::Starting
        ) {
            return Err(STATE);
        }
        if fw.session.is_some_and(|old| old != self.session()) || data.stale(self) {
            return Err(STATE);
        }
        if matches!(self.state, State::Attached | State::Stopped)
            && (fw.phase != Phase::Services || data.version().is_some())
        {
            return Err(STATE);
        }
        self.reserve(data.config(), Some(fw.binding()?), Some(data.mappings()))?;
        if matches!(self.state, State::Attached | State::Stopped) {
            self.configure(h)?;
        }
        if self.state == State::Negotiating {
            self.start_htc(h, io.rx).await?;
        }
        let ready = self
            .start_wmi(h, fw, data.config(), io, &mut deliver)
            .await?;
        let version = self.start_htt(h, data, io.rx, &mut deliver).await?;
        Ok(Startup { ready, version })
    }

    /// Negotiate host memory and firmware resources on an established
    /// HTC transport. Pass the configuration of the data plane to be
    /// established by [`Self::start_htt`].
    pub async fn start_wmi(
        &mut self,
        h: &(impl Hal + ?Sized),
        fw: &mut Firmware<D>,
        config: htt::Config,
        io: &mut Workspace<'_>,
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<Ready> {
        if !matches!(self.state, State::Configured | State::Starting)
            || fw.config.is_some_and(|v| v != config)
            || fw.session.is_some_and(|old| old != self.session())
        {
            return Err(STATE);
        }
        io.check(INIT_BYTES)?;
        self.reserve(config, Some(fw.binding()?), None)?;
        if self.state == State::Configured {
            enter(h, &mut self.state, State::Starting);
        }
        fw.config = Some(config);
        fw.session = Some(self.session());
        let r = self.negotiate_wmi(h, fw, config, io, &mut deliver).await;
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }

    async fn negotiate_wmi(
        &mut self,
        h: &(impl Hal + ?Sized),
        fw: &mut Firmware<D>,
        config: htt::Config,
        io: &mut Workspace<'_>,
        deliver: &mut impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<Ready> {
        loop {
            match fw.phase {
                Phase::Services | Phase::Ready => {
                    let phase = fw.phase;
                    let id = if phase == Phase::Services {
                        id::SERVICE_READY
                    } else {
                        id::READY
                    };
                    self.wait_for(
                        h,
                        io.rx,
                        Wait::Wmi(id),
                        self.cfg.timeouts.firmware,
                        |event| {
                            if !fw.observe(event)? {
                                deliver(event)?;
                            }
                            Ok((fw.phase != phase).then_some(()))
                        },
                    )
                    .await?;
                }
                Phase::Init => {
                    let a = fw.advertisement.as_ref().ok_or(STATE)?;
                    let bytes = a.bytes();
                    if bytes > fw.arena.len() {
                        return Err(MEMORY);
                    }
                    let n = a.init(io.tx, fw.arena.bus_addr(), config, fw.format)?;
                    if bytes != 0 {
                        fw.arena.zero(0, bytes);
                        fw.arena.sync_for_device(0, bytes);
                        h.fence(Fence::DmaWrite);
                    }
                    self.send_wait(h, Service::Wmi, &io.tx[..n], io.rx, &mut *deliver)
                        .await?;
                    fw.phase = Phase::Ready;
                }
                Phase::Live => {
                    let a = fw.advertisement.as_ref().ok_or(STATE)?;
                    self.htc
                        .set_uniform_htt_length(a.services.has(super::Feature::UniformHttLength));
                    return fw.ready.ok_or(STATE);
                }
            }
        }
    }
}
