//! Physical link lifetime, per-mux interfaces and QoS mappings.
//! linux: rmnet_register_real_device, rmnet_newlink, qmi_rmnet_add_flow,
//! rmnet_powersave_work and qmi_rmnet_get_bearer_map.
use crate::{
    Binding, Config, Control, Credit, Error, Format, Invalid, Key, Result, State, Watch,
    control::Echo,
    error::{BEARER, IFACE, OP, PENDING, STATE, STORAGE},
    flow::{Active, Task, Update},
};
use hw::{Clock, Diag, Instant, lifecycle::enter};
use qmi::dfc;
#[derive(Clone, Copy, Debug)]
pub(crate) struct Link {
    pub(crate) mux: u8,
    pub(crate) mtu: u16,
    pub(crate) subscription: Option<u8>,
    pub(crate) enabled: bool,
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Mapping {
    pub(crate) binding: Binding,
    pub(crate) bearer: usize,
}
/// Virtual IP interface slot. The controller clears it when taking ownership.
#[derive(Clone, Copy, Debug, Default)]
pub struct Interface(pub(crate) Option<Link>);
impl Interface {
    /// Unoccupied slot.
    pub const fn new() -> Self {
        Self(None)
    }
}
/// Bearer grant slot. The controller clears it when taking ownership.
#[derive(Clone, Copy, Debug, Default)]
pub struct Bearer(pub(crate) Option<Active>);
impl Bearer {
    /// Unoccupied slot.
    pub const fn new() -> Self {
        Self(None)
    }
}
/// QoS mark mapping slot. The controller clears it when taking ownership.
#[derive(Clone, Copy, Debug, Default)]
pub struct Flow(pub(crate) Option<Mapping>);
impl Flow {
    /// Unoccupied slot.
    pub const fn new() -> Self {
        Self(None)
    }
}

/// Host-sized storage for one physical modem link.
#[derive(Debug)]
pub struct Tables<'a> {
    /// Interface slots indexed by logical ID lookup.
    pub interfaces: &'a mut [Interface],
    /// Grant records, including grants arriving before traffic.
    pub bearers: &'a mut [Bearer],
    /// Host QoS bindings.
    pub flows: &'a mut [Flow],
}

impl Tables<'_> {
    fn clear(&mut self) {
        self.interfaces.fill(Interface::new());
        self.bearers.fill(Bearer::new());
        self.flows.fill(Flow::new());
    }
    pub(crate) fn link(&self, mux: u8) -> Option<Link> {
        self.interfaces
            .iter()
            .filter_map(|s| s.0)
            .find(|l| l.mux == mux)
    }
    pub(crate) fn active(&self) -> impl Iterator<Item = &Active> {
        self.bearers.iter().filter_map(|s| s.0.as_ref())
    }
    pub(crate) fn active_mut(&mut self) -> impl Iterator<Item = &mut Active> {
        self.bearers.iter_mut().filter_map(|s| s.0.as_mut())
    }
    pub(crate) fn index(&self, key: Key) -> Option<usize> {
        self.bearers
            .iter()
            .position(|b| b.0.is_some_and(|v| v.key == key))
    }
    pub(crate) fn find(&mut self, key: Key) -> Option<&mut Active> {
        self.active_mut().find(|b| b.key == key)
    }
    pub(crate) fn mapping(&self, binding: Binding) -> Option<usize> {
        self.flows
            .iter()
            .filter_map(|f| f.0)
            .find(|m| m.binding == binding)
            .map(|m| m.bearer)
    }
    fn insert(&mut self, key: Key, cfg: Config) -> Result<()> {
        let slot = self
            .bearers
            .iter_mut()
            .find(|s| s.0.is_none())
            .ok_or(STORAGE)?;
        slot.0 = Some(Active::new(key, cfg));
        Ok(())
    }
    fn matches(&self, b: dfc::Bearer) -> bool {
        self.link(b.mux)
            .is_some_and(|link| link.subscription.is_none_or(|n| n == b.subscription))
    }
}
/// One MAP link and all of its logical interfaces.
pub struct Controller<'a> {
    pub(crate) tables: Tables<'a>,
    pub(crate) config: Config,
    pub(crate) state: State,
    format: Option<Format>,
    pub(crate) paths: [ipc::Binding; 2],
    pub(crate) epoch: u64,
    pub(crate) generation: u64,
    pub(crate) setup: Task,
    pub(crate) configured: bool,
    pub(crate) echo: Option<Echo>,
    pub(crate) transaction: u32,
    pub(crate) activity: Instant,
    pub(crate) last_tx: Option<Instant>,
    pub(crate) notice: bool,
    pub(crate) wake: bool,
}
impl<'a> Controller<'a> {
    /// Validate the host tables and policy. No endpoint access.
    pub fn new(mut tables: Tables<'a>, config: Config) -> Result<Self> {
        config.validate()?;
        if tables.interfaces.is_empty() {
            return Err(STORAGE);
        }
        tables.clear();
        Ok(Self {
            tables,
            config,
            state: State::Attached,
            format: None,
            paths: [const { ipc::Binding::new() }; 2],
            epoch: 0,
            generation: 0,
            setup: Task::Idle,
            configured: false,
            echo: None,
            transaction: 0,
            activity: Instant::ZERO,
            last_tx: None,
            notice: false,
            wake: false,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Link policy.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Negotiated data format while running.
    pub const fn format(&self) -> Option<Format> {
        self.format
    }
    /// A matching in-band configuration reply has been accepted.
    pub const fn configured(&self) -> bool {
        self.configured
    }
    pub(crate) fn online(&self) -> Result<Format> {
        self.format.ok_or(STATE)
    }
    pub(crate) fn ready(&self) -> Result<Format> {
        let format = self.online()?;
        if self.has_feedback() {
            return Err(PENDING);
        }
        Ok(format)
    }
    /// Activate a previously negotiated format. In-band DFC queues a
    /// configuration message for the control port.
    pub fn start<H: Clock + Diag + ?Sized>(&mut self, h: &H, format: Format) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        format.validate()?;
        self.format = Some(format);
        self.epoch = self.epoch.wrapping_add(1);
        self.activity = h.now();
        self.last_tx = None;
        self.notice = false;
        self.wake = false;
        if matches!(self.config.control, Control::Map(_)) {
            self.setup = Task::Ready;
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn reset(&mut self) {
        if self.format.is_some() {
            self.epoch = self.epoch.wrapping_add(1);
        }
        for path in &mut self.paths {
            path.reset();
        }
        self.tables.clear();
        self.format = None;
        self.echo = None;
        self.setup = Task::Idle;
        self.configured = false;
    }
    /// Release host-side state after both physical paths are quiescent.
    /// Drain all feedback and outstanding confirmations first.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Sleeping {
            return Err(STATE);
        }
        if self.outstanding() {
            return Err(PENDING);
        }
        self.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Handle endpoint loss. Call after isolating the link from old DMA
    /// and control traffic. Outstanding modem transactions are invalid.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state != State::Failed {
            self.reset();
            self.generation = self.generation.wrapping_add(1);
            enter(h, &mut self.state, State::Failed);
        }
    }
    /// Bind a unique mux ID. A subscription filter separates DFC indications
    /// for different SIMs. The host chooses the MTU after WDS configuration.
    pub fn bind(&mut self, mux: u8, mtu: u16, subscription: Option<u8>) -> Result<()> {
        let f = self.online()?;
        if mux == u8::MAX || self.tables.link(mux).is_some() {
            return Err(IFACE);
        }
        let pad = qmap::padding(usize::from(mtu), f.alignment).map_err(|_| STATE)?;
        let length = mtu
            .checked_add(u16::from(pad))
            .ok_or(Error::Invalid(Invalid::Length))?;
        if mtu < 20
            || u32::from(length) + f.up.overhead() > f.up.bytes
            || u32::from(mtu) + f.down.overhead() > f.down.bytes
        {
            return Err(Error::Invalid(Invalid::Length));
        }
        let slot = self
            .tables
            .interfaces
            .iter_mut()
            .find(|s| s.0.is_none())
            .ok_or(STORAGE)?;
        slot.0 = Some(Link {
            mux,
            mtu,
            subscription,
            enabled: true,
        });
        Ok(())
    }
    /// Return the negotiated interface MTU.
    pub fn mtu(&self, mux: u8) -> Option<u16> {
        self.tables.link(mux).map(|l| l.mtu)
    }
    /// Check the legacy whole-interface flow gate.
    pub fn enabled(&self, mux: u8) -> bool {
        self.tables.link(mux).is_some_and(|l| l.enabled)
    }
    /// Release a logical interface and all of its flow mappings.
    pub fn unbind(&mut self, mux: u8) -> Result<()> {
        self.ready()?;
        if self
            .tables
            .active()
            .any(|b| b.key.mux == mux && b.outstanding())
        {
            return Err(PENDING);
        }
        let slot = self
            .tables
            .interfaces
            .iter_mut()
            .find(|l| l.0.is_some_and(|v| v.mux == mux))
            .ok_or(IFACE)?;
        slot.0 = None;
        for s in &mut *self.tables.flows {
            if s.0.is_some_and(|m| m.binding.mux == mux) {
                s.0 = None;
            }
        }
        for s in &mut *self.tables.bearers {
            if s.0.is_some_and(|b| b.key.mux == mux) {
                s.0 = None;
            }
        }
        Ok(())
    }
    /// Reserve an initial grant slot. A positive unsolicited grant can
    /// create the same slot before the host establishes a mapping.
    pub fn activate(&mut self, key: Key) -> Result<()> {
        self.online()?;
        if self.config.control == Control::Legacy {
            return Err(OP);
        }
        if self.tables.link(key.mux).is_none() {
            return Err(IFACE);
        }
        if key.bearer == dfc::ALL {
            return Err(BEARER);
        }
        if self.tables.index(key).is_none() {
            self.tables.insert(key, self.config)?;
        }
        Ok(())
    }
    /// Associate or atomically reassign a QoS mark. Unmapped flows use
    /// the physical default queue without bearer accounting.
    pub fn map(&mut self, binding: Binding, bearer: u8) -> Result<()> {
        self.online()?;
        let index = self
            .tables
            .index(Key {
                mux: binding.mux,
                bearer,
            })
            .ok_or(BEARER)?;
        let slot = self
            .tables
            .flows
            .iter()
            .position(|f| f.0.is_some_and(|v| v.binding == binding))
            .or_else(|| self.tables.flows.iter().position(|f| f.0.is_none()))
            .ok_or(STORAGE)?;
        self.tables.flows[slot].0 = Some(Mapping {
            binding,
            bearer: index,
        });
        Ok(())
    }
    /// Remove an exact host flow mapping.
    pub fn unmap(&mut self, binding: Binding) -> Result<()> {
        self.online()?;
        let slot = self
            .tables
            .flows
            .iter_mut()
            .find(|s| s.0.is_some_and(|m| m.binding == binding))
            .ok_or(Error::Invalid(Invalid::Mapping))?;
        slot.0 = None;
        Ok(())
    }
    /// Resolve a QoS mark.
    pub fn resolve(&self, binding: Binding) -> Option<Key> {
        self.tables.bearers[self.tables.mapping(binding)?]
            .0
            .map(|b| b.key)
    }
    /// Release an unreferenced bearer after all confirmations.
    pub fn release(&mut self, key: Key) -> Result<()> {
        self.ready()?;
        let index = self.tables.index(key).ok_or(BEARER)?;
        if self
            .tables
            .flows
            .iter()
            .any(|f| f.0.is_some_and(|v| v.bearer == index))
        {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        if self.tables.bearers[index]
            .0
            .is_some_and(|b| b.outstanding())
        {
            return Err(PENDING);
        }
        self.tables.bearers[index].0 = None;
        Ok(())
    }
    /// Inspect current credit without consuming it.
    pub fn credit(&self, key: Key) -> Option<Credit> {
        self.tables
            .active()
            .find(|b| b.key == key)
            .map(|b| b.credit)
    }
    /// At least one command needs publication.
    pub fn has_feedback(&self) -> bool {
        self.echo.is_some()
            || self.setup == Task::Ready
            || self.tables.active().any(Active::pending)
    }
    /// Includes queries sent to the modem and deferred end markers.
    pub fn outstanding(&self) -> bool {
        self.echo.is_some()
            || self.setup != Task::Idle
            || self.tables.active().any(Active::outstanding)
    }
    /// Expire a single query or apply one delayed low-credit workaround.
    /// Poll until `None` at each host timer firing.
    pub fn tick(&mut self, now: Instant) -> Option<Watch> {
        if self.setup.expire(now, self.config) {
            return Some(Watch::Configuration);
        }
        for b in self.tables.active_mut() {
            if b.query.expire(now, self.config) {
                return Some(Watch::Query(b.key));
            }
            if b.recover(self.config, now) {
                return Some(Watch::Recovered(b.key));
            }
        }
        None
    }
    pub(crate) fn traffic(&mut self, now: Instant) {
        self.activity = now;
        self.notice = false;
        if self.state == State::Sleeping {
            self.wake = true;
        }
    }
    /// WDA mode transition suggested by traffic and grant activity.
    /// A successful WDA reply commits the transition through [`Self::power`].
    pub fn desired_power(&self, now: Instant) -> Option<bool> {
        if self.state == State::Sleeping {
            return self.wake.then_some(false);
        }
        if self.state == State::Running
            && !self.outstanding()
            && now.since(self.activity) >= self.config.timeouts.idle
            && (self.notice || self.tables.active().all(|b| b.credit.allows(false)))
        {
            Some(true)
        } else {
            None
        }
    }
    /// Commit a successful WDA power-mode reply. On wake send a DFC
    /// query for all bearers on QMI, or drain the automatically generated
    /// MAP queries. Traffic arriving during sleep requests wakeup.
    pub fn power<H: Clock + Diag + ?Sized>(&mut self, h: &H, sleep: bool) -> Result<()> {
        self.online()?;
        if sleep == (self.state == State::Sleeping) {
            return Ok(());
        }
        if self.outstanding() {
            return Err(PENDING);
        }
        let cfg = self.config;
        self.wake = false;
        self.activity = h.now();
        self.notice = false;
        for b in self.tables.active_mut() {
            if sleep {
                b.sleep(cfg);
            } else if matches!(cfg.control, Control::Map(_)) {
                b.query = Task::Ready;
            }
        }
        enter(
            h,
            &mut self.state,
            if sleep {
                State::Sleeping
            } else {
                State::Running
            },
        );
        Ok(())
    }
    /// Apply an authenticated DFC service indication.
    pub fn indication(&mut self, now: Instant, ind: dfc::Indication<'_>) -> Result<()> {
        self.ready()?;
        if self.config.control != Control::Qmi {
            return Err(OP);
        }
        match ind {
            dfc::Indication::Flow(v) => self.grants(now, v, false)?,
            dfc::Indication::Link(v) => {
                if let Some(list) = v.bearers {
                    for item in list.iter() {
                        let b = item.bearer;
                        if self.tables.matches(b)
                            && let Some(active) = self.tables.find(Key {
                                mux: b.mux,
                                bearer: b.id,
                            })
                        {
                            active.link(v.up, self.config);
                        }
                    }
                }
            }
        }
        self.notice = true;
        Ok(())
    }
    /// Apply a successful QMI grant query. Query results do not allocate
    /// slots for bearers unknown to the host.
    pub fn queried(&mut self, now: Instant, grants: Option<dfc::Grants<'_>>) -> Result<()> {
        self.ready()?;
        if self.config.control != Control::Qmi {
            return Err(OP);
        }
        self.grants(
            now,
            dfc::Flow {
                grants,
                ..dfc::Flow::default()
            },
            true,
        )
    }
    fn grants(&mut self, now: Instant, report: dfc::Flow<'_>, query: bool) -> Result<()> {
        let Some(list) = report.grants else {
            return Ok(());
        };
        if self.state == State::Sleeping {
            return Ok(());
        }
        if list.len() > usize::from(dfc::MAX) {
            return Err(STORAGE);
        }
        let mut fresh = [None; dfc::MAX as usize];
        let mut used = 0;
        for row in list.iter() {
            let b = row.bearer;
            if !self.tables.matches(b) || query || b.id == dfc::ALL || row.bytes == 0 {
                continue;
            }
            let key = Key {
                mux: b.mux,
                bearer: b.id,
            };
            if self.tables.index(key).is_none() && !fresh[..used].contains(&Some(key)) {
                fresh[used] = Some(key);
                used += 1;
            }
        }
        if self.tables.bearers.iter().filter(|s| s.0.is_none()).count() < used {
            return Err(STORAGE);
        }
        for key in fresh.into_iter().flatten() {
            self.tables.insert(key, self.config)?;
        }
        for row in list.iter() {
            let b = row.bearer;
            if !self.tables.matches(b) {
                continue;
            }
            let flags = report.flags(b);
            for slot in self
                .tables
                .active_mut()
                .filter(|s| s.key.mux == b.mux && (b.id == dfc::ALL || s.key.bearer == b.id))
            {
                slot.grant(
                    self.config,
                    Update {
                        grant: qmap::dfc::Grant {
                            bytes: row.bytes,
                            received: None,
                            bidirectional: flags & dfc::BIDIRECTIONAL != 0,
                        },
                        sequence: row.sequence,
                        switching: flags & dfc::SWITCH != 0,
                        ack: report.ack == Some(true),
                        query,
                    },
                    now,
                );
            }
        }
        Ok(())
    }
}
