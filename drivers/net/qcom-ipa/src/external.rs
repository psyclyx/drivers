//! IPA endpoints backed by external WDI2 or xDCI rings. The peripheral
//! owns all descriptor and index mappings until both sides have stopped
//! and [`External::release`] has completed. Disable peer publication
//! before stopping. A modem-assisted stop retains the request token,
//! channel state and clear ownership across dropped futures.
//!
//! linux: ipa_uc_wdi.c, ipa3_connect_gsi_wdi_pipe,
//! ipa3_suspend_gsi_wdi_pipe and ipa_client.c.
mod bridge;
use crate::{
    Controller, Delay, Fault, Invalid, Pipe, Result, State,
    endpoint::{Aggregation, Framing},
    error::engine,
    modem::{self, Event, Reply, Request},
    regs::{ENDP_INIT_CTRL_SCND, STRIDE},
};
use hw::{BusAddr, Diag, Hal, Mmio, lifecycle::enter};
use ipc::Packet;
use qcom_gsi::{
    self as gsi, Offload, QueueState, Remote, RemoteOp, RemoteReply,
    offload::{Doorbells, Link, Peer, Pointers},
};
use qmi::{
    Header,
    ipa::{CLEAR, RELEASE, control::Clear},
};
/// Downstream WDI2 consumer aggregation limits.
pub const WDI_AGGREGATION: Aggregation = Aggregation {
    format: Framing::Generic,
    kilobytes: 2,
    timeout: 0,
    packets: 1,
    eof: false,
    hard: true,
    spill: 0,
};
/// IPA 4.11 USB and WDI2 consumer head-of-line timeout, in microseconds.
/// linux: IPA_HOLB_TMR_VAL_4_5.
pub const HOLB_TIMEOUT: u32 = 31_000;
/// Borrowed modem connected port and notice handler. Keep using the
/// same session for the entire clear–stop–release transaction.
pub struct Client<'a, L, P: ?Sized, F> {
    /// IPA modem handshake and request owner.
    pub link: &'a mut L,
    /// Modem service on a connected QRTR endpoint.
    pub port: &'a mut P,
    /// Unsolicited indications and stale replies.
    pub event: F,
}
/// Additional stop state independent of GSI queue ownership.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clearance {
    /// No outstanding forced clear.
    Idle,
    /// Request sent or queued.
    Enabling,
    /// Modem has accepted and GSI stop may proceed.
    Held,
    /// Channel is stopped, release pending.
    Releasing,
    /// Modem restart, clearing secondary flow control locally.
    Recovering,
}
hw::staged! {Clearance{
    Idle=>Configured,Enabling=>Handoff,Held=>Running,Releasing=>Handoff,Recovering=>Reset,
}}
/// One AP producer or consumer paired with a peripheral-owned ring.
#[must_use]
#[derive(Debug)]
pub struct External {
    pipe: Pipe,
    channel: Offload,
    clearance: Clearance,
    pending: Option<Header>,
    generation: u64,
    flow_pending: bool,
}
impl External {
    /// Bind a local data endpoint and its GSI assignment. The metadata
    /// register in Wi-Fi RX scratch is derived from the bound IPA producer,
    /// in dwords, ignoring any placeholder from the peripheral.
    pub fn new<M: Mmio, S: Mmio>(
        c: &Controller<'_, M, S>,
        id: u8,
        link: Link,
        mut peer: Peer,
    ) -> Result<Self> {
        // The modem's forced clear names pipes differently from IPA 5.0 on,
        // and no 5.x peer scratch layout is implemented.
        if c.version != crate::Version::V4_11 {
            return Err(crate::Unsupported::Version.into());
        }
        let pipe = c.config.pipe(id)?;
        if pipe.ee() != 0 || pipe.bridged() && !matches!(peer, Peer::Usb(_)) {
            return Err(Invalid::Endpoint.into());
        }
        if id == c.config.command || id == c.config.lan || link.channel != pipe.channel {
            return Err(Invalid::Channel.into());
        }
        let producer = match &mut peer {
            Peer::Wifi(w) => {
                if let Some(rx) = &mut w.rx {
                    rx.metadata = c.metadata_offset(id)? / 4;
                }
                w.rx.is_some()
            }
            Peer::Usb(x) => x.producer,
        };
        if producer != pipe.transmit() {
            return Err(Invalid::Direction.into());
        }
        Ok(Self {
            pipe,
            channel: Offload::new(link, peer).map_err(engine)?,
            clearance: Clearance::Idle,
            pending: None,
            generation: 0,
            flow_pending: false,
        })
    }
    /// Endpoint and channel.
    pub const fn pipe(&self) -> Pipe {
        self.pipe
    }
    /// Peripheral mapping with current scratch parameters.
    pub const fn peer(&self) -> Peer {
        self.channel.peer()
    }
    /// Lifecycle, including the interval between a GSI channel start and
    /// confirmation of the tethering producer's hardware hold.
    pub const fn state(&self) -> QueueState {
        if self.flow_pending {
            QueueState::Starting
        } else {
            self.channel.state()
        }
    }
    /// Current modem-assisted stop phase.
    pub const fn clearance(&self) -> Clearance {
        self.clearance
    }
    /// Pending clear transaction, if any.
    pub const fn pending(&self) -> Option<Header> {
        self.pending
    }
    /// Translate the externally mapped GSI aperture to peer doorbells.
    pub fn doorbells(&self, base: BusAddr) -> Result<Doorbells> {
        self.channel.doorbells(base).map_err(engine)
    }
    /// Hardware cursors. Stop peripheral submission for a stable snapshot.
    pub fn pointers<G: Mmio>(&self, g: &gsi::Controller<G>) -> Result<Pointers> {
        self.channel.pointers(g).map_err(engine)
    }
    fn idle(&self) -> Result<()> {
        if self.clearance != Clearance::Idle {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }
    fn check<M: Mmio, S: Mmio>(&self, c: &Controller<'_, M, S>) -> Result<()> {
        if !matches!(
            c.state,
            State::Prepared | State::Ready | State::Running | State::Quiescing | State::Quiesced
        ) {
            return Err(Invalid::State.into());
        }
        if c.config.pipe(self.pipe.id)? != self.pipe {
            return Err(Invalid::Channel.into());
        }
        c.alive()
    }
    /// Prepare the producer or enable consumer drop while assigning external
    /// rings. Keep peer publication disabled through a successful [`Self::start`].
    /// This takes no ownership of memory behind the supplied addresses.
    pub async fn connect<M: Mmio, S: Mmio, G: Mmio>(
        &mut self,
        h: &impl Hal,
        c: &Controller<'_, M, S>,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        self.idle()?;
        self.check(c)?;
        if !matches!(
            self.state(),
            QueueState::New | QueueState::Released | QueueState::Allocating
        ) {
            return Err(Invalid::State.into());
        }
        self.assign(c)?;
        self.channel.setup(g, h).await.map_err(engine)
    }
    /// Change the producer's QMAP selector without clobbering moderation.
    pub fn mux<G: Mmio>(&mut self, g: &mut gsi::Controller<G>, value: u8) -> Result<()> {
        self.idle()?;
        let Peer::Wifi(w) = self.peer() else {
            return Err(Invalid::Channel.into());
        };
        let rx = w.rx.ok_or(Invalid::Direction)?;
        self.channel.set_mux(g, rx.metadata, value).map_err(engine)
    }
    /// Supply the external DWC3 Start Transfer resource index.
    pub fn resource<G: Mmio>(&mut self, g: &mut gsi::Controller<G>, index: u8) -> Result<()> {
        self.idle()?;
        self.channel.set_resource(g, index).map_err(engine)
    }
    /// Make the endpoint available before publishing descriptors. On a
    /// modem-configured USB producer with [`Delay::UsbFlow`] or
    /// [`Delay::Flow`], wait for GSI to confirm primary flow control.
    /// The modem releases that hold.
    /// Resume a cancelled call here or drain it with [`Self::stop`].
    pub async fn start<M: Mmio, S: Mmio, G: Mmio>(
        &mut self,
        h: &impl Hal,
        c: &Controller<'_, M, S>,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        self.idle()?;
        self.check(c)?;
        if c.state != State::Running
            || !matches!(
                self.state(),
                QueueState::Ready | QueueState::Paused | QueueState::Starting
            )
        {
            return Err(Invalid::State.into());
        }
        if !self.flow_pending {
            self.prepare(c)?;
            self.channel.start(g, h).await.map_err(engine)?;
            self.flow_pending = self.pipe.bridged()
                && self.pipe.transmit()
                && matches!(c.config.delay, Delay::Flow | Delay::UsbFlow);
        }
        if self.flow_pending {
            self.hold(h, g).await?;
            c.alive()?;
            self.flow_pending = false;
        }
        Ok(())
    }
    async fn pause<M: Mmio, S: Mmio, G: Mmio>(
        &mut self,
        h: &impl Hal,
        c: &Controller<'_, M, S>,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        self.check(c)?;
        if !matches!(
            self.state(),
            QueueState::Running | QueueState::Pausing | QueueState::Starting | QueueState::Paused
        ) {
            return Err(Invalid::State.into());
        }
        self.drain_hold(h, g).await?;
        if !self.pipe.transmit() {
            c.drop_after(self.pipe.id, Some(0))?;
            c.close(h, self.pipe.bit()).await?;
        }
        if self.state() != QueueState::Paused {
            self.channel.stop(g, h, false).await.map_err(engine)?;
        }
        if self.delay(c) {
            c.delay(self.pipe.id, true)?;
        }
        Ok(())
    }
    /// Stop a consumer or a producer whose peer is quiescent without
    /// modem assistance. Use [`Self::suspend`] for modem-controlled sources.
    pub async fn stop<M: Mmio, S: Mmio, G: Mmio>(
        &mut self,
        h: &impl Hal,
        c: &Controller<'_, M, S>,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        self.idle()?;
        self.pause(h, c, g).await
    }
    /// Stop a producer under the modem's forced datapath clear, then release
    /// that clear. Keep the client reserved across timeout or cancellation.
    /// Resume with this method. Consumers use [`Self::stop`] directly.
    pub async fn suspend<
        M: Mmio,
        S: Mmio,
        G: Mmio,
        T: AsMut<[u8]>,
        R: AsMut<[u8]>,
        I: AsMut<[u8]>,
        O: AsMut<[u8]>,
        P: Packet + ?Sized,
        F: FnMut(Event<'_>),
    >(
        &mut self,
        h: &impl Hal,
        c: &Controller<'_, M, S>,
        g: &mut gsi::Controller<G>,
        client: &mut Client<'_, modem::Link<T, R, I, O>, P, F>,
    ) -> Result<()> {
        self.check(c)?;
        if !self.pipe.transmit() {
            return Err(Invalid::Direction.into());
        }
        if self.clearance != Clearance::Idle
            && (client.link.state() == modem::State::Failed
                || self.generation != client.link.generation())
        {
            return Err(crate::Error::Gone);
        }
        let id = u32::from(self.pipe.id);
        if self.clearance == Clearance::Idle {
            if self.state() != QueueState::Running {
                return Err(Invalid::State.into());
            }
            let clear = Clear::Enable {
                id,
                sources: self.pipe.bit(),
                throttle: None,
            };
            self.pending = Some(client.link.begin(h, Request::Clear(clear))?);
            self.generation = client.link.generation();
            enter(h, &mut self.clearance, Clearance::Enabling);
        }
        if self.clearance == Clearance::Enabling {
            match self
                .complete(h, c.config.timeouts.modem, client, CLEAR)
                .await
            {
                Ok(()) => enter(h, &mut self.clearance, Clearance::Held),
                Err(e) => {
                    if matches!(e, crate::Error::Device(Fault::Modem(_))) {
                        self.pending = None;
                        enter(h, &mut self.clearance, Clearance::Idle);
                    }
                    return Err(e);
                }
            }
        }
        if self.clearance == Clearance::Held {
            self.pause(h, c, g).await?;
            self.pending = Some(client.link.begin(h, Request::Clear(Clear::Release(id)))?);
            enter(h, &mut self.clearance, Clearance::Releasing);
        }
        if self.clearance != Clearance::Releasing {
            return Err(Invalid::State.into());
        }
        if let Err(e) = self
            .complete(h, c.config.timeouts.modem, client, RELEASE)
            .await
        {
            if matches!(e, crate::Error::Device(Fault::Modem(_))) {
                self.pending = None;
                enter(h, &mut self.clearance, Clearance::Held);
            }
            return Err(e);
        }
        enter(h, &mut self.clearance, Clearance::Idle);
        Ok(())
    }
    async fn complete<
        T: AsMut<[u8]>,
        R: AsMut<[u8]>,
        I: AsMut<[u8]>,
        O: AsMut<[u8]>,
        P: Packet + ?Sized,
        F: FnMut(Event<'_>),
    >(
        &mut self,
        h: &impl Hal,
        bound: hw::Bound,
        client: &mut Client<'_, modem::Link<T, R, I, O>, P, F>,
        id: u16,
    ) -> Result<()> {
        if self.pending.is_none() || self.pending != client.link.pending() {
            return Err(Invalid::Busy.into());
        }
        let reply = client
            .link
            .finish(client.port, h, bound, &mut client.event)
            .await?;
        if !matches!(reply,Reply::Ack(k) if k==id) {
            return Err(Fault::Message.into());
        }
        self.pending = None;
        Ok(())
    }
    /// Fallback after confirmed modem loss and reset of the connected
    /// session. Remove secondary flow control locally before stopping.
    pub async fn offline<M: Mmio, S: Mmio, G: Mmio>(
        &mut self,
        h: &impl Hal,
        c: &Controller<'_, M, S>,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        self.check(c)?;
        if !self.pipe.transmit()
            || !matches!(
                self.state(),
                QueueState::Starting
                    | QueueState::Running
                    | QueueState::Pausing
                    | QueueState::Paused
            )
        {
            return Err(Invalid::State.into());
        }
        self.pending = None;
        enter(h, &mut self.clearance, Clearance::Recovering);
        self.drain_hold(h, g).await?;
        if self.state() == QueueState::Running
            || self.pipe.bridged() && self.state() == QueueState::Starting
        {
            if c.config.delay == Delay::Flow && !self.pipe.bridged() {
                let request = Remote {
                    secondary: true,
                    ..Remote::new(0, self.pipe.channel, RemoteOp::DisableFlow)
                };
                match g.remote(h, request).await.map_err(engine)? {
                    RemoteReply::Done | RemoteReply::NotRunning => {}
                    RemoteReply::Retry => return Err(Fault::Gsi(gsi::Fault::Remote(6)).into()),
                    RemoteReply::Flow(_) => return Err(Fault::Mismatch.into()),
                }
            } else {
                crate::endpoint::program(
                    &c.m,
                    ENDP_INIT_CTRL_SCND.at(self.pipe.id as usize, STRIDE),
                    2,
                    0,
                )?;
                c.alive()?;
            }
        }
        self.pause(h, c, g).await?;
        enter(h, &mut self.clearance, Clearance::Idle);
        Ok(())
    }
    /// Reset stopped contexts while keeping their reservation and peer scratch.
    pub async fn reset<G: Mmio>(&mut self, h: &impl Hal, g: &mut gsi::Controller<G>) -> Result<()> {
        self.idle()?;
        if !matches!(
            self.state(),
            QueueState::Paused | QueueState::Ready | QueueState::Resetting
        ) {
            return Err(Invalid::State.into());
        }
        self.channel.reset(g, h).await.map_err(engine)
    }
    /// Release stopped or partially connected contexts after the peripheral
    /// has stopped issuing doorbells and all DMA users are quiescent.
    pub async fn release<G: Mmio>(
        &mut self,
        h: &impl Hal,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        self.idle()?;
        if matches!(
            self.state(),
            QueueState::Running | QueueState::Starting | QueueState::Pausing
        ) {
            return Err(Invalid::Busy.into());
        }
        self.channel.release(g, h).await.map_err(engine)
    }
    /// Discard local state after both engines and the modem session have reset.
    pub fn lost(&mut self, h: &impl Diag) {
        self.pending = None;
        self.flow_pending = false;
        enter(h, &mut self.clearance, Clearance::Idle);
        self.channel.lost(h);
    }
}
