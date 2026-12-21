//! IPA local memory, clocks, endpoint activation and quiescence.
//! linux: ipa_config, ipa_setup, ipa_teardown, ipa_endpoint_default_route_set
//! and ipa_endpoint_force_close.
use crate::{
    Area, Config, Delay, Detected, Fault, Invalid, Owner, Result, Unsupported, Wait, endpoint,
    irq::Notifications,
    regs::{
        AGGR_FORCE_CLOSE, ENDP_FILTER_ROUTER_HSH_CFG, ENDP_INIT_CTRL, ENDP_INIT_CTRL_SCND,
        ENDP_INIT_HDR_METADATA, FLAVOR_0, HOLB_DROP_IRQ_EN, IDLE_INDICATION_CFG, IPA_IRQ_EN,
        IPA_VERSION, IRQ_SUSPEND_EN, ROUTE, SHARED_MEM_SIZE, STATE_AGGR_ACTIVE, STRIDE,
    },
    regs::{Defaults, read},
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
}
impl<'a, M: Mmio, S: Mmio> Controller<'a, M, S> {
    /// Check caller input. No register access.
    pub fn new(mmio: M, sram: S, config: Config<'a>) -> Result<Self> {
        config.validate()?;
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
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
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
        let current = read(&self.m, IPA_VERSION)?;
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
        let revision = read(&self.m, IPA_VERSION)?;
        let d = Detected::decode(
            revision,
            read(&self.m, FLAVOR_0)?,
            read(&self.m, SHARED_MEM_SIZE)?,
            self.config.layout.mapped,
        )
        .ok_or(Unsupported::Flavor)?;
        self.config.check(d)?;
        self.detected = Some(d);
        enter(h, &mut self.state, State::Configuring);
        self.config.fabric.program(&self.m)?;
        self.config.layout.guards(&self.sram, d, true)?;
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
                c.program(&self.m, p.id)?;
            }
        }
        self.alive()?;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    /// Enable or withdraw the default exception and fragment route.
    fn route(&self, destination: u8) {
        self.m.write(
            ROUTE,
            Defaults(0)
                .with(Defaults::EXCEPTION, u32::from(destination))
                .with(Defaults::TABLE, 1)
                .with(Defaults::FRAGMENT, u32::from(destination))
                .with(Defaults::RETAIN, 1)
                .0,
        );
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
    /// Current receive aggregation bitmap.
    pub fn active(&self) -> Result<u32> {
        self.hardware()?;
        read(&self.m, STATE_AGGR_ACTIVE)
    }
    /// End selected aggregates and wait for the hardware to release them.
    pub async fn close<H: Sleep + Diag>(&self, h: &H, consumers: u32) -> Result<()> {
        if consumers & !self.config.consumers(false) != 0 {
            return Err(Invalid::Direction.into());
        }
        let active = consumers & self.active()?;
        if active == 0 {
            return Ok(());
        }
        self.m.write(AGGR_FORCE_CLOSE, active);
        let mut wait = Paced::start(h, Wait::Aggregate, self.config.timeouts.aggregate);
        loop {
            let mask = self.active()? & consumers;
            if mask == 0 {
                return wait.ready(Ok(()));
            }
            wait.not_yet(mask).await?;
        }
    }
    /// Change head-of-line blocking on one consumer. Zero means immediate drop.
    pub fn drop_after(&self, id: u8, timeout: Option<u32>) -> Result<()> {
        if self.config.pipe(id)?.transmit() {
            return Err(Invalid::Direction.into());
        }
        self.alive()?;
        endpoint::holb(&self.m, id, timeout)?;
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
        if !hold && self.config.delay == Delay::Flow {
            m.write(ENDP_INIT_CTRL_SCND.at(id as usize, STRIDE), 0);
        }
        let reg = ENDP_INIT_CTRL.at(id as usize, STRIDE);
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
        Ok(ENDP_INIT_HDR_METADATA.at(id as usize, STRIDE).offset as u16)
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
        self.close(h, self.config.consumers(true)).await?;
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
        self.m.write(IPA_IRQ_EN, 0);
        self.m.write(IRQ_SUSPEND_EN, 0);
        self.m.write(HOLB_DROP_IRQ_EN, 0);
        self.m.write(IDLE_INDICATION_CFG, 1 << 16);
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
