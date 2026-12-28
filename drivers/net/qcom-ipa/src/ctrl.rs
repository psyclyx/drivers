//! IPA local memory, clocks, endpoint activation and quiescence.
//! linux: ipa_config, ipa_setup, ipa_teardown, ipa_endpoint_default_route_set
//! and ipa_endpoint_force_close.
use crate::{
    Area, Config, Delay, Detected, Fault, Invalid, Owner, Result, Unsupported, Wait, endpoint,
    irq::Notifications,
    regs::{Defaults, ENDP_FILTER_ROUTER_HSH_CFG, STRIDE, read, v5},
    row::{Row, Version},
    uc::Control,
};
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait::Paced};
use qcom_gsi as gsi;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Register mappings and policy supplied.
    New,
    /// Local setup in progress.
    Configuring,
    /// Clocks, memory and interrupt masks configured.
    Configured,
    /// GSI firmware ready, endpoint registers programmed.
    Prepared,
    /// Data tables being initialized.
    Initializing,
    /// Initial pointer tables and zero buffers installed.
    Ready,
    /// LAN route enabled.
    Running,
    /// Retained channel stops in progress.
    Suspending,
    /// Local channels paused with receive storage retained.
    Suspended,
    /// Retained channel restarts in progress.
    Resuming,
    /// Route withdrawn, aggregates closing.
    Quiescing,
    /// No new default traffic.
    Quiesced,
    /// Interrupts disabled.
    Stopped,
    /// Hardware reset confirmed.
    Lost,
}
hw::staged! {
    State {
        New => Attached,
        Configuring => Handoff,
        Configured => Configured,
        Prepared => Configured,
        Initializing => Configured,
        Ready => Configured,
        Running => Running, Suspending=>Running, Suspended=>Configured, Resuming=>Handoff,
        Quiescing => Running,
        Quiesced => Configured,
        Stopped => Stopped,
        Lost => Failed,
    }
}
hw::flags! {
    /// Packet fields included in a table hash.
    pub struct Tuple(u8) {
        /// Source endpoint.
        SOURCE = 0, "HASH_MSK_SRC_ID";
        /// Source address.
        SRC_IP = 1, "HASH_MSK_SRC_IP";
        /// Destination address.
        DST_IP = 2, "HASH_MSK_DST_IP";
        /// Source port.
        SRC_PORT = 3, "HASH_MSK_SRC_PORT";
        /// Destination port.
        DST_PORT = 4, "HASH_MSK_DST_PORT";
        /// Transport protocol.
        PROTOCOL = 5, "HASH_MSK_PROTOCOL";
        /// Packet metadata.
        METADATA = 6, "HASH_MSK_METADATA";
    }
}

/// One AP context, with a distinct mapping for local SRAM.
#[derive(Debug)]
pub struct Controller<'a, M, S> {
    pub(crate) m: M,
    pub(crate) sram: S,
    pub(crate) config: Config<'a>,
    pub(crate) state: State,
    detected: Option<Detected>,
    pub(crate) drain: Option<u64>,
    pub(crate) control: Control,
    pub(crate) notifications: Notifications,
    pub(crate) power: crate::power::Progress,
    pub(crate) version: Version,
}
impl<'a, M: Mmio, S: Mmio> Controller<'a, M, S> {
    /// Check caller input. No register access.
    pub fn new(mmio: M, sram: S, config: Config<'a>) -> Result<Self> {
        Self::versioned(mmio, sram, config, Version::V4_11)
    }
    /// [`Self::new`] for another register generation. Use the GSI controller
    /// and queues of [`Version::gsi`] with it. No register access.
    pub fn versioned(mmio: M, sram: S, config: Config<'a>, version: Version) -> Result<Self> {
        config.validate_for(version)?;
        Ok(Self {
            m: mmio,
            sram,
            config,
            state: State::New,
            detected: None,
            drain: None,
            control: Control::default(),
            notifications: Notifications::default(),
            power: crate::power::Progress::default(),
            version,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Register generation.
    pub const fn version(&self) -> Version {
        self.version
    }
    pub(crate) const fn row(&self) -> &'static Row {
        self.version.row()
    }
    /// Original platform and timing inputs.
    pub const fn config(&self) -> &Config<'a> {
        &self.config
    }
    /// Live SRAM and direction limits, after configuration.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Recover the mappings.
    pub fn into_mmio(self) -> (M, S) {
        (self.m, self.sram)
    }
    pub(crate) fn hardware(&self) -> Result<Detected> {
        self.detected.ok_or(Invalid::State.into())
    }
    pub(crate) fn alive(&self) -> Result<()> {
        let d = self.hardware()?;
        let current = read(&self.m, self.row().IPA_VERSION)?;
        if current != d.revision {
            return Err(Fault::Revision(current).into());
        }
        Ok(())
    }
    pub(crate) fn control_base(&self) -> Result<usize> {
        let d = self.hardware()?;
        Ok(usize::from(d.base) + usize::from(self.config.layout.get(Area::Control)?.offset))
    }
    /// Resolve a firmware-local address with the hardware reservation added.
    pub fn local(&self, area: Area, offset: u16, size: u16) -> Result<u16> {
        self.config
            .layout
            .get(area)?
            .address(self.hardware()?.base, offset, size)
            .ok_or(Invalid::Geometry.into())
    }
    /// Verify all enabled guard words.
    pub fn check_guards(&self) -> Result<()> {
        self.config
            .layout
            .guards(&self.sram, self.hardware()?, false)?;
        self.alive()
    }
    /// Discover limits, set QSB and resource groups, initialize SRAM guards,
    /// enable firmware interrupts and clear both hash tuple selectors.
    pub fn configure(&mut self, h: &impl Diag) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Lost) {
            return Err(Invalid::State.into());
        }
        let row = self.row();
        let revision = read(&self.m, row.IPA_VERSION)?;
        let decode = match self.version {
            Version::V4_11 => Detected::decode,
            Version::V5_5 => Detected::decode_v5,
        };
        let d = decode(
            revision,
            read(&self.m, row.FLAVOR_0)?,
            read(&self.m, row.SHARED_MEM_SIZE)?,
            self.config.layout.mapped,
        )
        .ok_or(Unsupported::Flavor)?;
        self.config.check(d)?;
        self.detected = Some(d);
        enter(h, &mut self.state, State::Configuring);
        self.config.fabric.program(&self.m, self.version)?;
        self.config.layout.guards(&self.sram, d, true)?;
        if self.version == Version::V5_5
            && let Some(p) = self.config.layout.find(Area::Events)
        {
            // Tells the microcontroller that its event ring is initialized.
            let at = usize::from(d.base) + usize::from(p.offset);
            self.sram.write(hw::Reg::new(at), crate::v5::EVENTS);
        }
        self.interrupts(0, 0)?;
        let count = self.config.layout.routes()?;
        let mask = self.config.filtered();
        for i in 0..32u8 {
            let filter = mask & (1 << i) != 0;
            let route = i < count;
            if filter || route {
                self.tuple(
                    i,
                    filter.then_some(Tuple::NONE),
                    route.then_some(Tuple::NONE),
                )?;
            }
        }
        self.alive()?;
        enter(h, &mut self.state, State::Configured);
        Ok(d)
    }
    /// Modify exactly the selected halves of one shared filter and routing
    /// tuple register. Invalidate the corresponding table caches after a change.
    pub fn tuple(&self, id: u8, filter: Option<Tuple>, route: Option<Tuple>) -> Result<()> {
        self.hardware()?;
        if id >= 32
            || filter.is_some() && self.config.filtered() & (1 << id) == 0
            || route.is_some() && id >= self.config.layout.routes()?
        {
            return Err(Invalid::Table.into());
        }
        if self.version == Version::V5_5 {
            // Each selector has its own register, so nothing is preserved.
            for (bits, reg) in [
                (filter, v5::ENDP_FILTER_CACHE_CFG),
                (route, v5::ENDP_ROUTER_CACHE_CFG),
            ] {
                if let Some(bits) = bits {
                    if bits.0 >= 128 {
                        return Err(Invalid::Table.into());
                    }
                    self.m
                        .write(self.row().endpoint(reg, id), u32::from(bits.0));
                }
            }
            return Ok(());
        }
        let reg = ENDP_FILTER_ROUTER_HSH_CFG.at(id as usize, STRIDE);
        let mut word = read(&self.m, reg)?;
        for (bits, shift) in [(filter, 0), (route, 16)] {
            if let Some(bits) = bits {
                if bits.0 >= 128 {
                    return Err(Invalid::Table.into());
                }
                word = (word & !(0x7f << shift)) | (u32::from(bits.0) << shift);
            }
        }
        self.m.write(reg, word);
        Ok(())
    }
    /// Program AP endpoints after the GSI owner has acquired firmware.
    /// This operation leaves all remote endpoints untouched.
    pub fn handoff<G: Mmio>(&mut self, h: &impl Diag, g: &gsi::Controller<G>) -> Result<()> {
        if g.version() != self.version.gsi() {
            return Err(Unsupported::Gsi.into());
        }
        if self.state != State::Configured || g.state() != gsi::State::Running {
            return Err(Invalid::State.into());
        }
        let caps = g.detected().ok_or(Invalid::State)?;
        if self
            .config
            .pipes
            .iter()
            .any(|p| p.channel >= caps.channels && p.ee() == 0)
        {
            return Err(Invalid::Channel.into());
        }
        self.alive()?;
        for p in self.config.pipes {
            if let Owner::Ap(c) = p.owner {
                c.program(&self.m, p.id, self.version)?;
            }
        }
        self.alive()?;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    /// Enable or withdraw the default exception and fragment route.
    fn route(&self, destination: u8) {
        let id = u32::from(destination);
        let word = match self.version {
            Version::V4_11 => {
                Defaults(0)
                    .with(Defaults::EXCEPTION, id)
                    .with(Defaults::TABLE, 1)
                    .with(Defaults::FRAGMENT, id)
                    .with(Defaults::RETAIN, 1)
                    .0
            }
            Version::V5_5 => {
                v5::Defaults(0)
                    .with(v5::Defaults::EXCEPTION, id)
                    .with(v5::Defaults::TABLE, 1)
                    .with(v5::Defaults::FRAGMENT, id)
                    .with(v5::Defaults::RETAIN, 1)
                    .0
            }
        };
        self.m.write(self.row().ROUTE, word);
    }
    /// Publish the default route after posting at least one LAN receive buffer.
    pub fn start<D: hw::DmaBuffer, G: Mmio, const N: usize>(
        &mut self,
        h: &impl Diag,
        lan: &gsi::Queues<'_, G, D, N>,
    ) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Quiesced) {
            return Err(Invalid::State.into());
        }
        let id = self.config.lan;
        let channel = self.config.pipe(id)?.channel;
        if lan.state() != gsi::QueueState::Running
            || !(0..N).any(|i| {
                lan.published(i)
                    && lan
                        .channel(i)
                        .is_some_and(|c| c.id == channel && c.kind == gsi::ChannelKind::Receive)
            })
        {
            return Err(Invalid::Channel.into());
        }
        self.check_guards()?;
        self.route(id);
        self.alive()?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Current receive aggregation bitmap of endpoints 0 to 31.
    pub fn active(&self) -> Result<u32> {
        Ok(self.active_wide()? as u32)
    }
    /// Current receive aggregation bitmap of every endpoint.
    pub fn active_wide(&self) -> Result<u64> {
        self.hardware()?;
        let row = self.row();
        row.bitmap(&self.m, row.STATE_AGGR_ACTIVE)
    }
    /// End selected aggregates and wait for the hardware to release them.
    pub async fn close<H: Sleep + Diag>(&self, h: &H, consumers: u32) -> Result<()> {
        self.close_wide(h, u64::from(consumers)).await
    }
    /// [`Self::close`] for every endpoint, including those from 32 up.
    pub async fn close_wide<H: Sleep + Diag>(&self, h: &H, consumers: u64) -> Result<()> {
        if consumers & !self.config.consumers_wide(false) != 0 {
            return Err(Invalid::Direction.into());
        }
        let active = consumers & self.active_wide()?;
        if active == 0 {
            return Ok(());
        }
        let row = self.row();
        row.set(&self.m, row.AGGR_FORCE_CLOSE, active);
        let mut wait = Paced::start(h, Wait::Aggregate, self.config.timeouts.aggregate);
        loop {
            let mask = self.active_wide()? & consumers;
            if mask == 0 {
                return wait.ready(Ok(()));
            }
            wait.not_yet(mask as u32 | (mask >> 32) as u32).await?;
        }
    }
    /// Change head-of-line blocking on one consumer. Zero means immediate drop.
    pub fn drop_after(&self, id: u8, timeout: Option<u32>) -> Result<()> {
        if self.config.pipe(id)?.transmit() {
            return Err(Invalid::Direction.into());
        }
        self.alive()?;
        endpoint::holb(&self.m, self.row(), id, timeout)?;
        self.alive()
    }
    /// Hold or release an IPA producer using endpoint delay. The secondary
    /// delay is released during the flow-control workaround.
    pub fn delay(&self, id: u8, hold: bool) -> Result<()> {
        let p = self.config.pipe(id)?;
        if !p.transmit()
            || self.config.delay == Delay::UsbFlow
            || p.bridged() && self.config.delay != Delay::Endpoint
        {
            return Err(Invalid::Direction.into());
        }
        self.alive()?;
        let m = &self.m;
        let row = self.row();
        if !hold && self.config.delay == Delay::Flow {
            m.write(row.endpoint(row.ENDP_INIT_CTRL_SCND, id), 0);
        }
        let reg = row.endpoint(row.ENDP_INIT_CTRL, id);
        let value = u32::from(hold) << 1;
        if p.bridged() {
            endpoint::program(m, reg, 2, value)?;
        } else {
            m.write(reg, value);
        }
        self.alive()
    }
    /// Producer metadata register byte offset for a channel binding.
    pub fn metadata_offset(&self, id: u8) -> Result<u16> {
        let p = self.config.pipe(id)?;
        if !p.transmit() || p.bridged() {
            return Err(Invalid::Direction.into());
        }
        let row = self.row();
        Ok(row.endpoint(row.ENDP_INIT_HDR_METADATA, id).offset as u16)
    }
    /// Update metadata after pausing the corresponding source.
    pub fn metadata(&self, id: u8, value: u32) -> Result<()> {
        let reg = hw::Reg::new(usize::from(self.metadata_offset(id)?));
        self.alive()?;
        self.m.write(reg, value);
        self.alive()
    }
    /// Withdraw the route and drain aggregation after the caller stops
    /// packet producers. Safe to repeat after a cancelled wait.
    pub async fn quiesce<H: Sleep + Diag>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Running | State::Quiescing) {
            return Err(Invalid::State.into());
        }
        if self.drain.is_some() {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Quiescing);
        self.route(0);
        self.close_wide(h, self.config.consumers_wide(true)).await?;
        self.alive()?;
        enter(h, &mut self.state, State::Quiesced);
        Ok(())
    }
    /// Disable IPA interrupts and permit clock removal after releasing all
    /// GSI queues. Keep referenced tables pinned until the hardware is idle.
    pub fn shutdown(&mut self, h: &impl Diag) -> Result<()> {
        if !matches!(
            self.state,
            State::Quiesced
                | State::Ready
                | State::Configured
                | State::Prepared
                | State::Configuring
        ) {
            return Err(Invalid::State.into());
        }
        if self.control.pending() || self.drain.is_some() {
            return Err(Invalid::Busy.into());
        }
        let row = self.row();
        self.m.write(row.IPA_IRQ_EN, 0);
        row.set(&self.m, row.IRQ_SUSPEND_EN, 0);
        row.set(&self.m, row.HOLB_DROP_IRQ_EN, 0);
        self.m.write(row.IDLE_INDICATION_CFG, 1 << 16);
        self.check_guards()?;
        self.detected = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Forget the hardware contract following a confirmed external reset.
    /// Also reset GSI and reclaim every affected queue before reusing DMA.
    pub fn lost(&mut self, h: &impl Diag) {
        self.detected = None;
        self.drain = None;
        self.control = Control::default();
        self.notifications = Notifications::default();
        self.power = crate::power::Progress::default();
        enter(h, &mut self.state, State::Lost);
    }
}
