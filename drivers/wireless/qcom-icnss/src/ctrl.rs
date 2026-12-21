//! Firmware handoff, shared memory ownership and readiness.
//!
//! linux: icnss2/main.c icnss_driver_event_server_arrive,
//! icnss_driver_event_fw_ready_ind and ath10k/qmi.c
//! ath10k_qmi_event_server_arrive, ath10k_qmi_event_msa_ready.
use crate::{
    Address, Band, CalibrationRequest, Error, Fault, Identity, Invalid, Msa, Notice, Notifications,
    Permissions, Plan, Resource, Result, Server, Thresholds, Unsupported, WLFW, Wait,
    error::{RESPONSE, STATE},
    power::Managed,
    protocol::Client,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use ipc::Datagram;
use qmi::{
    Header, code,
    wlfw::{self, Clients, Features, HostCapabilities, Mode, Registration, Reply, Request},
};

/// Firmware control wait bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Backpressure on the QRTR endpoint.
    pub send: Bound,
    /// Standard command deadline.
    pub reply: Bound,
    /// Mode changes may need an additional platform enable delay.
    pub mode: Bound,
    /// MSA and firmware readiness.
    pub firmware: Bound,
    /// Wait for the device management service to appear.
    pub dms: Bound,
    /// Fixed interval after MSA_INFO before assignment.
    pub assignment: Duration,
}
impl Timeouts {
    /// ICNSS2 v01 transaction, probe and DMS discovery timing.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(3_000), us(100)),
        reply: Bound::new(ms(3_000), us(100)),
        mode: Bound::new(ms(3_000), us(100)),
        firmware: Bound::new(ms(15_000), ms(1)),
        dms: Bound::new(ms(10_000), ms(50)),
        assignment: Duration::ZERO,
    };
    /// Mainline ath10k's 30-second transaction timeout and MSA delay.
    pub const ATH10K: Self = Self {
        reply: Bound::new(ms(30_000), us(100)),
        mode: Bound::new(ms(30_000), us(100)),
        firmware: Bound::new(ms(30_000), ms(1)),
        assignment: ms(20),
        ..Self::LINUX
    };
}

/// Retry counts, excluding the first attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Lookup attempts after the first miss.
    pub dms: u16,
}
impl Retries {
    /// linux: ICNSS_DMS_QMI_CONNECTION_WAIT_RETRY.
    pub const LINUX: Self = Self { dms: 200 };
}

/// Integrated firmware branch options. Selection belongs to the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Profile {
    /// Subscriptions used on the first transaction.
    pub registration: Registration,
    /// Optional host capability message with the negotiated field width.
    pub clients: Option<Clients>,
    /// Initial dynamic feature mask, if supported.
    pub features: Option<u64>,
    /// Vote power on after capability discovery and drop it at FW_READY.
    pub boot_power: bool,
    /// Accept the documented ath10k malformed-message status on the
    /// last board-data fragment only.
    pub last_bdf_quirk: bool,
}
impl Profile {
    /// Vendor integrated WLAN firmware with remote board-data management.
    pub const ICNSS: Self = Self {
        registration: Registration {
            ready: Some(true),
            download: None,
            update: None,
            msa: Some(true),
            pins: Some(true),
            client: Some(wlfw::CLIENT),
            request_memory: None,
            memory_ready: None,
            init_done: None,
            restart: Some(1),
            xo: None,
            calibrated: None,
        },
        clients: None,
        features: Some(1),
        boot_power: true,
        last_bdf_quirk: false,
    };
    /// Mainline host-supplied board data profile.
    pub const ATH10K: Self = Self {
        registration: Registration {
            pins: None,
            restart: None,
            ..Self::ICNSS.registration
        },
        clients: Some(Clients::Count(0)),
        features: None,
        boot_power: false,
        last_bdf_quirk: true,
    };
}

/// Caller-resolved firmware, power and memory configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Reserved physical memory.
    pub msa: Msa,
    /// Power provider requirements.
    pub power: Plan,
    /// Branch-specific capabilities.
    pub profile: Profile,
    /// ADC threshold and hysteresis policy.
    pub thresholds: Thresholds,
    /// Deadlines.
    pub timeouts: Timeouts,
    /// Retry counts.
    pub retries: Retries,
}
impl Config {
    /// ICNSS profile and Linux timing.
    pub const fn icnss(msa: Msa, power: Plan) -> Self {
        Self {
            msa,
            power,
            profile: Profile::ICNSS,
            thresholds: Thresholds::LINUX,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    /// Host-managed board files and mainline ath10k timing.
    pub const fn ath10k(msa: Msa, power: Plan) -> Self {
        Self {
            profile: Profile::ATH10K,
            timeouts: Timeouts::ATH10K,
            ..Self::icnss(msa, power)
        }
    }
}

/// Lifecycle within one modem firmware epoch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No communication or resource changes.
    Attached,
    /// Registering QMI indications and assigning MSA.
    Starting,
    /// Awaiting firmware or transferring files.
    Booting,
    /// Firmware operational with WLAN mode off.
    Ready,
    /// Acquiring hardware and enabling firmware transport.
    Enabling,
    /// Host transport may use the copy engines.
    Running,
    /// Firmware in power save.
    Suspended,
    /// Quiescing before dropping host hardware power.
    Stopping,
    /// Awaiting host quiescence before a requested restart.
    Restart,
    /// Service removed. MSA access may still exist.
    Removed,
    /// Recovery requires remote reset or isolation.
    Failed,
    /// All power and mapping grants returned.
    Stopped,
}
hw::staged! {
    State{
        Attached=>Attached,
        Starting=>Handoff,
        Booting=>Reset,
        Ready=>Configured,
        Enabling=>Handoff,
        Running=>Running,
        Suspended=>Configured,
        Stopping=>Handoff,
        Restart=>Failed,
        Removed=>Failed,
        Failed=>Failed,
        Stopped=>Stopped,
    }
}

/// Readiness result. Process a calibration request and re-enter the wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boot {
    /// Firmware ready for MAC provisioning or WLAN enable.
    Ready,
    /// The host must transfer a calibration file first.
    Calibration(CalibrationRequest),
}

/// One WLFW peer and one serialized QMI endpoint. N limits outstanding
/// calibration indications. Other firmware events use independent latches.
pub struct Controller<'a, const N: usize> {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) epoch: u64,
    pub(crate) link: Client<'a, N>,
    pub(crate) managed: Managed,
    identity: Option<Identity>,
    retained: bool,
    pub(crate) features: Features,
    pub(crate) mode: Option<Mode>,
    pub(crate) wake: u32,
    pub(crate) sleep: bool,
    pub(crate) mac: Option<[u8; 6]>,
    pub(crate) battery: Option<Band>,
    pub(crate) psf: Option<u32>,
}

impl<'a, const N: usize> Controller<'a, N> {
    /// Validate a carveout and borrow independent transmit and receive
    /// workspaces. Use [`wlfw::MAX_MESSAGE`] for full file service.
    pub fn new(tx: &'a mut [u8], rx: &'a mut [u8], cfg: Config) -> Result<Self> {
        if !cfg.msa.valid() {
            return Err(Invalid::Memory.into());
        }
        let t = cfg.timeouts;
        if !cfg.power.valid()
            || !cfg.thresholds.valid()
            || ![t.send, t.reply, t.mode, t.firmware, t.dms]
                .into_iter()
                .all(Bound::is_paced)
        {
            return Err(Invalid::Plan.into());
        }
        let events = cfg.profile.registration;
        if N == 0 && (events.download == Some(true) || events.update == Some(true)) {
            return Err(Invalid::Space.into());
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            epoch: 0,
            link: Client::new(tx, rx, cfg.msa)?,
            managed: Managed::default(),
            identity: None,
            retained: false,
            features: Features::default(),
            mode: None,
            wake: 0,
            sleep: false,
            mac: None,
            battery: None,
            psf: None,
        })
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Command handed to the transport whose result is still unknown.
    pub const fn pending(&self) -> Option<(Address, Header)> {
        self.link.pending
    }
    /// Last firmware identity. A retained session may have no CAP exchange.
    pub const fn identity(&self) -> Option<&Identity> {
        self.identity.as_ref()
    }
    /// The firmware reported an existing session at registration.
    pub const fn retained(&self) -> bool {
        self.retained
    }
    /// Current power vote group is fully acquired.
    pub const fn powered(&self) -> bool {
        self.managed.powered
    }
    /// Validated MSA subranges from the peer.
    pub fn regions(&self) -> &[wlfw::Region] {
        self.managed.regions.as_slice()
    }
    /// Assignments requiring release, including an interrupted change.
    pub const fn assignments(&self) -> usize {
        self.managed.assignments
    }
    /// Latest indication fields, including events concurrent with a command.
    pub const fn notifications(&self) -> &Notifications {
        &self.link.events.latest
    }
    /// Next calibration request in wire order.
    pub fn next_calibration(&self) -> Option<CalibrationRequest> {
        self.link.events.peek()
    }
    /// Last acknowledged feature selection.
    pub const fn features(&self) -> Features {
        self.features
    }
    /// MAC installed through the WLFW service.
    pub const fn mac(&self) -> Option<[u8; 6]> {
        self.mac
    }
    /// Number of currently requested wake references.
    pub const fn wake_count(&self) -> u32 {
        self.wake
    }
    /// Active or possibly active WLAN mode. A timed-out mode request
    /// conservatively retains the selected mode until stop or reset.
    pub const fn mode(&self) -> Option<Mode> {
        self.mode
    }

    pub(crate) fn reset_epoch(&mut self) {
        self.epoch = self.epoch.wrapping_add(1);
        self.link.reset();
        self.identity = None;
        self.managed.single_chain = false;
        self.retained = false;
        self.features = Features::default();
        self.mode = None;
        self.wake = 0;
        self.sleep = false;
        self.mac = None;
        self.battery = None;
        self.psf = None;
    }
    pub(crate) fn require(&self, states: &[State]) -> Result<()> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if self.link.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        if !states.contains(&self.state) {
            return Err(STATE);
        }
        Ok(())
    }

    /// Register indications, negotiate MSA ownership and read capabilities.
    /// The peer is a trusted QRTR name-service record. Between failed
    /// start attempts reset or isolate firmware and call [`Self::after_reset`].
    pub async fn start(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        server: Server,
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        if server.service != WLFW || !server.address.is_data() {
            return Err(Invalid::Peer.into());
        }
        self.link.peer = Some(server.address);
        self.check_transport(port, h)?;
        enter(h, &mut self.state, State::Starting);
        if let Err(e) = self.bootstrap(port, h, action).await {
            if self.state == State::Starting {
                enter(h, &mut self.state, State::Failed);
            }
            return Err(e);
        }
        enter(h, &mut self.state, State::Booting);
        Ok(())
    }

    async fn bootstrap(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        let profile = self.cfg.profile;
        let Reply::Registered(bits) = self
            .request(port, h, &Request::Register(profile.registration))
            .await?
        else {
            return Err(RESPONSE);
        };
        let bits = bits.unwrap_or(0);
        self.link.events.registered(bits);
        if bits & (wlfw::status::ALREADY_REGISTERED | wlfw::status::FW_READY) != 0 {
            // A prior client may own the grants. Never adopt unknown
            // dynamic assignments or issue overlapping SCM calls.
            if self.cfg.msa.permissions != Permissions::Fixed {
                return Err(Unsupported::Retained.into());
            }
            self.retained = true;
            return Ok(());
        }
        if let Some(clients) = profile.clients {
            let host = HostCapabilities {
                clients: Some(clients),
                ..HostCapabilities::default()
            };
            match self.request(port, h, &Request::Host(host)).await {
                // linux: ath10k_qmi_host_cap_send_sync accepts unsupported.
                Ok(_) | Err(Error::Device(Fault::Rejected(_, code::NOT_SUPPORTED))) => {}
                Err(e) => return Err(e),
            }
        }
        let msa = self.cfg.msa;
        let request = Request::MsaInfo {
            address: msa.base,
            size: msa.size,
        };
        let Reply::Regions(regions) = self.request(port, h, &request).await? else {
            return Err(RESPONSE);
        };
        wait::delay(h, self.cfg.timeouts.assignment).await;
        self.managed.assign(h, action, msa, regions).await?;
        self.request(port, h, &Request::MsaReady).await?;
        let Reply::Capabilities(capabilities) =
            self.request(port, h, &Request::Capabilities).await?
        else {
            return Err(RESPONSE);
        };
        self.identity = Some(Identity::from(capabilities));
        self.managed.single_chain = self.identity.as_ref().is_some_and(|c| c.chains == Some(1));
        if profile.boot_power {
            self.managed.power_on(h, action, &self.cfg.power).await?;
        }
        if let Some(mask) = profile.features {
            let Reply::Features(features) = self
                .request(port, h, &Request::Features(Some(mask)))
                .await?
            else {
                return Err(RESPONSE);
            };
            self.features = features;
        }
        Ok(())
    }

    /// Wait for firmware to finish initializing shared memory before
    /// supplying host-managed board data.
    pub async fn wait_msa(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.require_on(port, h, &[State::Booting])?;
        wait::until(h, Wait::Memory, self.cfg.timeouts.firmware, || {
            if self.notifications().msa_ready {
                return Some(Ok(()));
            }
            match self.pump(port, h) {
                Ok(Some(Notice::Restart)) => Some(Err(Error::Device(Fault::Restart))),
                Err(e) => Some(Err(e)),
                Ok(_) => self.notifications().msa_ready.then_some(Ok(())),
            }
        })
        .await?
    }

    fn progress(&self) -> Option<Boot> {
        if let Some(req) = self.next_calibration() {
            return Some(Boot::Calibration(req));
        }
        self.notifications().ready.then_some(Boot::Ready)
    }
    /// Wait for FW_READY or queued calibration work. On readiness,
    /// release transient boot-time power votes before host probing.
    pub async fn wait_ready(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<Boot> {
        self.require_on(port, h, &[State::Booting])?;
        let next = wait::until(h, Wait::Firmware, self.cfg.timeouts.firmware, || {
            if let Some(progress) = self.progress() {
                return Some(Ok(progress));
            }
            match self.pump(port, h) {
                Ok(Some(Notice::Restart)) => Some(Err(Error::Device(Fault::Restart))),
                Err(e) => Some(Err(e)),
                Ok(_) => self.progress().map(Ok),
            }
        })
        .await??;
        if next == Boot::Ready {
            self.managed
                .power_off(action, &self.cfg.power, false)
                .await?;
            enter(h, &mut self.state, State::Ready);
        }
        Ok(next)
    }
}
