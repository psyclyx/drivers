//! SMP2P v1 feature negotiation and signaling. linux: qcom_smp2p_intr,
//! qcom_smp2p_do_ssr_ack, smp2p_update_bits and qcom_smp2p_restore.
use crate::{
    Edges, Entry, Error, Event, Fault, Invalid, Name, Result, Snapshot, Wait,
    edges::Watch,
    error::smem,
    wire::{self, MAX, RESTART_ACK, RESTART_DONE, SSR_ACK},
};
use hw::{Barrier, Bound, Diag, DmaBuffer, Hal, Mmio, lifecycle::enter, time::ms, wait::Paced};
use qcom_ipcc::Doorbell;
use qcom_smem::{Controller as Smem, Item, Target};
const BAD: Error = Error::Invalid(Invalid::State);
const INDEX: Error = Error::Invalid(Invalid::Index);

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Doorbell bound.
    Attached,
    /// Table published, waiting for the other processor.
    Waiting,
    /// Peer negotiated.
    Ready,
    /// Output entries withdrawn.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Waiting => Configured,
        Ready => Running,
        Stopped => Stopped,
    }
}
/// Optional connection wait.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for peer allocation and the first published version.
    pub peer: Bound,
}

impl Timeouts {
    /// Polling budget when a caller needs synchronous startup. Linux can
    /// instead wait for remote IRQs indefinitely, as with [Controller::poll].
    pub const LINUX: Self = Self {
        peer: Bound::new(ms(5000), ms(1)),
    };
}
/// One processor pair and its two SMEM IDs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Local processor ID.
    pub local: u16,
    /// Remote processor ID.
    pub remote: u16,
    /// Remote-owned SMEM item.
    pub inbound: u16,
    /// Local SMEM item.
    pub outbound: u16,
    /// Newest protocol version to accept. The table is published with the
    /// version of a peer that is already up, and with version 1 otherwise.
    pub newest: u8,
    /// Offer the restart acknowledgment feature.
    pub restart_ack: bool,
    /// Peer readiness deadline.
    pub timeouts: Timeouts,
}

impl Config {
    /// V1 with SSR_ACK support.
    pub const fn new(local: u16, remote: u16, inbound: u16, outbound: u16) -> Self {
        Self {
            local,
            remote,
            inbound,
            outbound,
            newest: wire::VERSION,
            restart_ack: true,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Also version 2, whose peers can be up before the application
    /// processor, like the SoCCP of SM8850. Signals such a peer has already
    /// set at the start are levels to read, not edges.
    /// linux: qcom_smp2p_alloc_outbound_item, qcom_smp2p_start_in.
    pub const fn v2(local: u16, remote: u16, inbound: u16, outbound: u16) -> Self {
        let mut cfg = Self::new(local, remote, inbound, outbound);
        cfg.newest = wire::VERSION_2;
        cfg
    }
    const fn features(self) -> u32 {
        if self.restart_ack { SSR_ACK } else { 0 }
    }
}
/// Results of one coherent service pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Update {
    /// Subscriptions currently found by name.
    pub present: u16,
    /// Subscriptions with undelivered edge events.
    pub pending: u16,
    /// New remote restart phase, if acknowledged this pass.
    pub restart: Option<bool>,
    /// Current peer acknowledgment of our restart phase.
    pub acknowledged: bool,
}

/// Driver state for one edge. The two SMEM descriptors are looked up
/// during connection. The data path only needs the original mapping.
pub struct Controller<M> {
    bell: Doorbell<M>,
    cfg: Config,
    state: State,
    output: Option<Item>,
    input: Option<Item>,
    version: u8,
    features: u32,
    outputs: u8,
    subscriptions: [Watch; MAX],
    count: u8,
}
impl<M: Mmio> Controller<M> {
    /// Bind a caller-selected IPCC sender. Performs no I/O.
    pub fn new(bell: Doorbell<M>, cfg: Config) -> Result<Self> {
        if cfg.local == cfg.remote
            || cfg.remote as usize >= qcom_smem::layout::HOSTS
            || cfg.local as usize >= qcom_smem::layout::HOSTS
            || cfg.inbound == cfg.outbound
            || cfg.outbound < 8
            || !matches!(cfg.newest, wire::VERSION..=wire::VERSION_2)
            || cfg.timeouts.peer.poll.is_zero()
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            bell,
            cfg,
            state: State::Attached,
            output: None,
            input: None,
            version: wire::VERSION,
            features: 0,
            outputs: 0,
            subscriptions: [Watch::default(); MAX],
            count: 0,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Version of the published table.
    pub const fn version(&self) -> u8 {
        self.version
    }
    /// Active negotiated feature mask, zero before connection.
    pub const fn features(&self) -> u32 {
        self.features
    }
    /// Subscribe by name, independently of the peer's publication order.
    /// The returned index identifies this subscription in [Update].
    pub fn watch(&mut self, name: Name, edges: Edges) -> Result<u8> {
        let index = usize::from(self.count);
        if name.empty() || self.subscriptions[..index].iter().any(|w| w.name == name) {
            return Err(Error::Invalid(Invalid::Name));
        }
        if index == MAX {
            return Err(Error::Invalid(Invalid::Count));
        }
        self.subscriptions[index] = Watch {
            name,
            edges,
            ..Watch::default()
        };
        self.count += 1;
        Ok(index as u8)
    }
    fn subscription(&mut self, index: u8) -> Result<&mut Watch> {
        self.subscriptions[..usize::from(self.count)]
            .get_mut(usize::from(index))
            .ok_or(INDEX)
    }
    /// Change edge and delivery masks without discarding previously latched pins.
    pub fn configure(&mut self, index: u8, edges: Edges) -> Result<()> {
        self.subscription(index)?.edges = edges;
        Ok(())
    }
    /// Arrange for pins to be checked against their current levels again.
    pub fn retrigger(&mut self, index: u8, pins: u32) -> Result<()> {
        self.subscription(index)?.force |= pins;
        Ok(())
    }
    /// Last observed remote value, even if no interrupt was enabled.
    #[inline]
    pub fn value(&self, index: u8) -> Result<Option<u32>> {
        self.subscriptions[..usize::from(self.count)]
            .get(usize::from(index))
            .map(|w| w.value)
            .ok_or(INDEX)
    }
    /// Consume all enabled pending pins for a subscription.
    #[inline]
    pub fn take(&mut self, index: u8) -> Result<Option<Event>> {
        self.take_masked(index, u32::MAX)
    }
    /// Consume only selected enabled pins of a shared subscription. Pending
    /// pins outside the mask remain available to their owners.
    pub fn take_masked(&mut self, index: u8, mask: u32) -> Result<Option<Event>> {
        Ok(self.subscription(index)?.take(mask))
    }
    /// Current edge and delivery masks for a named subscription.
    pub fn edges(&self, index: u8) -> Result<Edges> {
        self.subscriptions[..usize::from(self.count)]
            .get(usize::from(index))
            .map(|w| w.edges)
            .ok_or(INDEX)
    }
    /// Current local and remote item descriptors for integrations which
    /// need to access a diagnostic snapshot.
    pub const fn items(&self) -> (Option<Item>, Option<Item>) {
        (self.output, self.input)
    }
    pub(crate) fn queue_output(&self, index: u8) -> Result<Item> {
        if self.state != State::Ready {
            return Err(BAD);
        }
        if index >= self.outputs {
            return Err(INDEX);
        }
        self.output.ok_or(BAD)
    }
    fn clear(&mut self) {
        self.features = 0;
        for w in &mut self.subscriptions[..usize::from(self.count)] {
            w.value = None;
            w.pending = 0;
            w.force = 0;
        }
    }
    /// Allocate the AP item, publish all output names and notify the peer.
    /// Output indices in [Self::update] match the order of `entries`.
    pub async fn start<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
        entries: &[Entry],
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(BAD);
        }
        wire::validate(entries)?;
        let item = memory
            .ensure(
                h,
                Target::Remote(self.cfg.remote),
                self.cfg.outbound,
                wire::SIZE,
            )
            .await
            .map_err(smem)?;
        if !item.offset().is_multiple_of(4) {
            return Err(Error::Device(Fault::Header));
        }
        let peer = if self.cfg.newest > wire::VERSION {
            self.early(h, memory).await?
        } else {
            None
        };
        self.version = peer.map_or(wire::VERSION, |p| p.version);
        let mut out = memory.view(item).map_err(smem)?;
        wire::publish(
            &mut out,
            h,
            self.cfg.local,
            self.cfg.remote,
            self.version,
            self.cfg.features(),
            entries,
        );
        self.output = Some(item);
        self.outputs = entries.len() as u8;
        self.clear();
        if let Some(peer) = peer {
            for w in &mut self.subscriptions[..usize::from(self.count)] {
                w.value = peer.value(w.name);
            }
        }
        self.bell.notify(h);
        enter(h, &mut self.state, State::Waiting);
        Ok(())
    }
    /// What a peer published before this side was up.
    async fn early<L: Mmio, B: DmaBuffer>(
        &self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
    ) -> Result<Option<Snapshot>> {
        let (target, cfg) = (Target::Remote(self.cfg.remote), self.cfg);
        let Some(item) = memory.get(h, target, cfg.inbound).await.map_err(smem)? else {
            return Ok(None);
        };
        let view = memory.view(item).map_err(smem)?;
        Snapshot::read_up_to(&view, h, cfg.local, cfg.remote, cfg.newest)
    }
    /// Probe once for a late inbound publication. Returns None until the
    /// peer has both allocated the item and set its protocol version.
    pub async fn poll<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
    ) -> Result<Option<Update>> {
        let output = self.output.ok_or(BAD)?;
        if self.input.is_none() {
            let Some(peer) = memory
                .get(h, Target::Remote(self.cfg.remote), self.cfg.inbound)
                .await
                .map_err(smem)?
            else {
                return Ok(None);
            };
            if output.overlaps(peer) {
                return Err(Error::Device(Fault::Alias));
            }
            if !peer.offset().is_multiple_of(4) {
                return Err(Error::Device(Fault::Header));
            }
            self.input = Some(peer);
        }
        self.on_irq(h, memory.memory().map_err(smem)?)
    }
    /// Bounded wrapper around [Self::poll]. On timeout the output remains
    /// visible and the caller can service a later interrupt or stop.
    pub async fn connect<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
    ) -> Result<Update> {
        let mut wait = Paced::start(h, Wait::Peer, self.cfg.timeouts.peer);
        loop {
            if let Some(update) = self.poll(h, memory).await? {
                return Ok(wait.ready(update));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Sample after the caller has acknowledged the IPCC route. If no
    /// incoming item has been located yet, call [Self::poll] in task context.
    pub fn on_irq(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        memory: &mut impl DmaBuffer,
    ) -> Result<Option<Update>> {
        let output = self.output.ok_or(BAD)?;
        let Some(input) = self.input else {
            return Ok(None);
        };
        let peer = Snapshot::read_up_to(
            &input.view(memory).map_err(smem)?,
            h,
            self.cfg.local,
            self.cfg.remote,
            self.cfg.newest,
        )?;
        let mut out = output.view(memory).map_err(smem)?;
        let Some(peer) = peer else {
            if self.state == State::Ready {
                self.clear();
                wire::set_features(&mut out, self.version, self.cfg.features());
                self.bell.notify(h);
                enter(h, &mut self.state, State::Waiting);
            }
            return Ok(None);
        };
        // linux: qcom_smp2p_negotiate. A newer peer has to come down.
        if peer.version != self.version {
            return Ok(None);
        }
        let next = peer.features & self.cfg.features();
        let mut changed = false;
        if self.state != State::Ready || self.features != next {
            self.features = next;
            wire::set_features(&mut out, self.version, next);
            changed = true;
            if self.state != State::Ready {
                enter(h, &mut self.state, State::Ready);
            }
        }
        // linux: qcom_smp2p_check_ssr. A restarted v2 peer sets its signals
        // anew, so those already up count as edges.
        let phase = u32::from(peer.flags & RESTART_DONE != 0) * RESTART_ACK;
        out.sync_for_cpu(16, 4);
        let fresh = self.version > wire::VERSION
            && self.features & SSR_ACK != 0
            && out.read_u32_le(16) & RESTART_ACK != phase;
        let mut update = Update::default();
        for (index, w) in self.subscriptions[..usize::from(self.count)]
            .iter_mut()
            .enumerate()
        {
            if let Some(value) = peer.value(w.name) {
                update.present |= 1 << index;
                if fresh {
                    w.value = Some(0);
                }
                w.observe(value);
                if w.pending & w.edges.enabled != 0 {
                    update.pending |= 1 << index;
                }
            } else {
                w.value = None;
                w.pending = 0;
            }
        }
        // Complete restart handshakes only after sampling all signals.
        if self.features & SSR_ACK != 0 {
            let done = peer.flags & RESTART_DONE != 0;
            let (flags, ack) = wire::update(
                &mut out,
                16,
                RESTART_ACK,
                if done { RESTART_ACK } else { 0 },
            );
            if ack {
                update.restart = Some(done);
                changed = true;
            }
            update.acknowledged = (peer.flags & RESTART_ACK != 0) == (flags & RESTART_DONE != 0);
        }
        if changed {
            self.bell.notify(h);
        }
        Ok(Some(update))
    }
    /// Set individual bits, preserving signals owned by other clients. The
    /// bell is rung only when the new value differs.
    #[inline]
    pub fn update(
        &self,
        h: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        index: u8,
        mask: u32,
        value: u32,
    ) -> Result<u32> {
        let output = self.output.ok_or(BAD)?;
        if index >= self.outputs {
            return Err(INDEX);
        }
        let mut out = output.view(memory).map_err(smem)?;
        let (next, changed) = wire::update(&mut out, wire::value_offset(index), mask, value);
        if changed {
            self.bell.notify(h);
        }
        Ok(next)
    }
    /// Publish completion of a local subsystem restart. Alternate the phase
    /// each time and wait for [Update::acknowledged] before toggling again.
    pub fn restart_done(
        &self,
        h: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        phase: bool,
    ) -> Result<()> {
        if self.state != State::Ready || self.features & SSR_ACK == 0 {
            return Err(BAD);
        }
        let mut out = self.output.ok_or(BAD)?.view(memory).map_err(smem)?;
        let (_, changed) = wire::update(&mut out, 16, RESTART_DONE, u32::from(phase));
        if changed {
            self.bell.notify(h);
        }
        Ok(())
    }
    /// Withdraw local entries. The SMEM allocation remains available for
    /// reuse after a restart.
    pub fn stop(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        memory: &mut impl DmaBuffer,
    ) -> Result<()> {
        let mut out = self.output.ok_or(BAD)?.view(memory).map_err(smem)?;
        out.write_u16_le(14, 0);
        out.sync_for_device(14, 2);
        self.bell.notify(h);
        self.output = None;
        self.input = None;
        self.outputs = 0;
        self.clear();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

/// A scoped loan of one named input subscription and optional output word.
pub struct Port<'a, M, L, D> {
    controller: &'a mut Controller<M>,
    memory: &'a mut Smem<L, D>,
    input: u8,
    output: Option<u8>,
    read_mask: u32,
    write_mask: u32,
}
impl<M: Mmio> Controller<M> {
    /// Lend a read-only subset of one inbound watch. No local state
    /// entry is required, including when the AP table has no entries.
    /// `Signals::update` fails for every mask, including zero. Other
    /// consumers retain their own pending pins.
    pub fn input<'a, L: Mmio, D: DmaBuffer>(
        &'a mut self,
        memory: &'a mut Smem<L, D>,
        input: u8,
        read_mask: u32,
    ) -> Result<Port<'a, M, L, D>> {
        if self.output.is_none() {
            return Err(BAD);
        }
        if input >= self.count {
            return Err(INDEX);
        }
        Ok(Port {
            controller: self,
            memory,
            input,
            output: None,
            read_mask,
            write_mask: 0,
        })
    }
    /// Bind an existing inbound watch and outbound entry to a client.
    /// The peer may publish its corresponding input later.
    pub fn port<'a, L: Mmio, D: DmaBuffer>(
        &'a mut self,
        memory: &'a mut Smem<L, D>,
        input: u8,
        output: u8,
    ) -> Result<Port<'a, M, L, D>> {
        self.port_masked(memory, input, output, u32::MAX, u32::MAX)
    }
    /// Lend only selected pins of a shared input watch and output entry.
    /// Other clients retain their pending interrupts. An update specifying
    /// a bit outside `write_mask` fails without changing the output.
    pub fn port_masked<'a, L: Mmio, D: DmaBuffer>(
        &'a mut self,
        memory: &'a mut Smem<L, D>,
        input: u8,
        output: u8,
        read_mask: u32,
        write_mask: u32,
    ) -> Result<Port<'a, M, L, D>> {
        if self.output.is_none() {
            return Err(BAD);
        }
        if input >= self.count || output >= self.outputs {
            return Err(INDEX);
        }
        Ok(Port {
            controller: self,
            memory,
            input,
            output: Some(output),
            read_mask,
            write_mask,
        })
    }
}
impl<M: Mmio, L: Mmio, D: DmaBuffer> ipc::Signals for Port<'_, M, L, D> {
    type Error = Error;
    async fn take<H: Hal + ?Sized>(&mut self, h: &H) -> Result<u32> {
        self.controller.poll(h, self.memory).await?;
        Ok(self
            .controller
            .take_masked(self.input, self.read_mask)?
            .map_or(0, |e| e.pins))
    }
    #[inline]
    fn update<B: Barrier + ?Sized>(&mut self, b: &B, mask: u32, value: u32) -> Result<u32> {
        let output = self.output.ok_or(Error::Invalid(Invalid::Config))?;
        if mask & !self.write_mask != 0 {
            return Err(Error::Invalid(Invalid::Config));
        }
        self.controller
            .update(b, self.memory.memory().map_err(smem)?, output, mask, value)
    }
}
