//! Serialized AoC USB service and notification state.
use crate::{Device, Direction, Error, Fault, Invalid, Result, Ring, Scratch, Wait, wire::Command};
use aoc_command::{Header, Packet};
use hw::{
    Bound, BusAddr, Diag, Fence, Hal, Kind,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use ipc::BusError;
mod leases;
use leases::Leases;
pub use leases::{HostSleep, Loan};

/// Queue deadlines, independent of interrupt frequency.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Drain unsolicited or late responses before sending.
    pub drain: Bound,
    /// Space to send a command.
    pub send: Bound,
    /// Matching response after submission.
    pub reply: Bound,
}
impl Timeouts {
    /// Linux uses a 100 ms timeout for each send and receive and
    /// flushes the receive queue before submission. Bound the flush too.
    /// linux: `aoc_usb_probe` and `aoc_usb_send_command`.
    pub const LINUX: Self = Self {
        drain: Bound::new(ms(100), us(50)),
        send: Bound::new(ms(100), us(50)),
        reply: Bound::new(ms(100), us(50)),
    };
}

/// Service configuration.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Counter for the first request on this channel.
    pub counter: u8,
    /// Queue deadlines.
    pub timeouts: Timeouts,
}
impl Config {
    /// A fresh service channel.
    pub const LINUX: Self = Self {
        counter: 0,
        timeouts: Timeouts::LINUX,
    };
}

/// Last acknowledged state, or an ambiguous outstanding request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No host notifications sent.
    New,
    /// Host present. Context setup may begin.
    Host,
    /// Setup completed. Audio notifications may begin.
    Ready,
    /// Firmware acknowledged the offload enable.
    Active,
    /// Command possibly accepted by the transport without a matching successful
    /// reply. Retain all shared mappings until stop or a peer reset.
    Pending,
    /// Host disconnect acknowledged.
    Stopped,
}

hw::staged! {
    State {
        New=>Attached,
        Host=>Handoff,
        Ready=>Configured,
        Active=>Running,
        Pending=>Handoff,
        Stopped=>Stopped,
    }
}

/// A dedicated USB service channel. The caller serializes host lifecycle,
/// USB device enumeration and audio callbacks through this one value.
pub struct Controller<'a, P> {
    port: P,
    scratch: &'a mut Scratch,
    session: Storage<'a>,
}

/// One USB service instance across short-lived [`ipc::Packet`] leases.
/// Keep this value while sharing the underlying AoC with audio services.
/// A cancelled command retains ownership and counter state here.
#[must_use]
pub struct Session {
    cfg: Config,
    binding: ipc::Binding,
    state: State,
    slots: [u64; 4],
    may_offload: bool,
    leases: Leases,
}
impl Session {
    /// New state on a fresh service.
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            binding: ipc::Binding::new(),
            state: State::New,
            slots: [0; 4],
            may_offload: false,
            leases: Leases::default(),
        }
    }
    /// Lend the original USB channel for one or several commands.
    /// Always bind the same peer until [`Self::after_reset`].
    pub fn bind<'a, P: ipc::Packet>(
        &'a mut self,
        port: P,
        scratch: &'a mut Scratch,
    ) -> Controller<'a, P> {
        Controller {
            port,
            scratch,
            session: Storage::Borrowed(self),
        }
    }
    /// Last observed lifecycle state including cancelled requests.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Bound firmware generation, if reported. A successful host stop
    /// retains the binding. Only an explicit reset releases it.
    #[must_use]
    pub const fn generation(&self) -> Option<u64> {
        self.binding.generation()
    }
    /// Next queue sequence number.
    #[must_use]
    pub const fn counter(&self) -> u8 {
        self.cfg.counter
    }
    /// A slot whose device notification was acknowledged.
    #[must_use]
    pub fn connected(&self, slot: u8) -> bool {
        self.slots[usize::from(slot >> 6)] & (1u64 << (slot & 63)) != 0
    }
    /// Confirm service reset after quiescing both DMA masters.
    /// The HCD reservations still need [`Self::reclaim`].
    pub fn after_reset(&mut self, h: &(impl Diag + hw::Barrier + ?Sized)) {
        h.fence(Fence::DmaRead);
        self.may_offload = false;
        self.binding.reset();
        self.slots = [0; 4];
        self.leases.reset();
        enter(h, &mut self.state, State::New);
    }
}

enum Storage<'a> {
    Owned(Session),
    Borrowed(&'a mut Session),
}
impl Storage<'_> {
    const fn read(&self) -> &Session {
        match self {
            Self::Owned(s) => s,
            Self::Borrowed(s) => s,
        }
    }
    fn write(&mut self) -> &mut Session {
        match self {
            Self::Owned(s) => s,
            Self::Borrowed(s) => s,
        }
    }
}
fn port_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Port(k).into(),
    }
}

/// A late reply can arrive between the preflight drain and the response
/// to this request. Ignore it within the same deadline.
pub(crate) fn reply(bytes: &[u8], request: Header) -> Option<Result<()>> {
    let Ok(reply) = Packet::parse(bytes) else {
        return Some(Err(Fault::Framing.into()));
    };
    let header = reply.header;
    if !header.matches(request) {
        return None;
    }
    Some(if header.len != request.len {
        Err(Fault::Framing.into())
    } else if header.reply != 0 {
        Err(Fault::Reply(header.reply).into())
    } else {
        Ok(())
    })
}

impl<'a, P: ipc::Packet> Controller<'a, P> {
    /// Attach without I/O. Supply an exclusive service endpoint.
    pub fn new(port: P, scratch: &'a mut Scratch, cfg: Config) -> Self {
        Self {
            port,
            scratch,
            session: Storage::Owned(Session::new(cfg)),
        }
    }
    /// Last observed lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.session.read().state
    }
    /// Number of connected, audio-capable devices.
    #[must_use]
    pub fn count(&self) -> u32 {
        self.session
            .read()
            .slots
            .iter()
            .map(|bits| bits.count_ones())
            .sum()
    }
    /// Return the service endpoint and next counter to the owner.
    /// With [`Controller::new`] this consumes the lifecycle and loan
    /// records. Stop the session and reclaim every loan first. To reopen
    /// the USB port repeatedly, keep a separate [`Session`].
    #[must_use]
    pub fn into_inner(self) -> (P, u8) {
        (self.port, self.session.read().cfg.counter)
    }
    /// A slot with a successfully reported audio device.
    #[must_use]
    pub fn connected(&self, slot: u8) -> bool {
        self.session.read().connected(slot)
    }

    /// Whether the current transport still matches the retained boot.
    /// For transports without generation reporting, the caller signals
    /// restarts explicitly. A matching boot does not prove service health.
    #[must_use]
    pub fn current(&self) -> bool {
        self.session.read().binding.accepts(self.port.generation())
    }
    fn check(&self) -> Result<()> {
        if self.current() {
            Ok(())
        } else {
            Err(Error::Gone)
        }
    }

    // linux: aoc_usb_dev.c aoc_usb_send_command(). One outstanding
    // request, bounded flush before send, same-size response.
    async fn exchange(&mut self, h: &(impl Hal + ?Sized), cmd: Command, next: State) -> Result<()> {
        cmd.validate()?;
        // Packet guarantees a stable generation for the lifetime of the lease.
        if !self.session.write().binding.bind(self.port.generation()) {
            return Err(Error::Gone);
        }
        let limits = self.session.read().cfg.timeouts;
        wait::until(h, Wait::Empty, limits.drain, || {
            match self.port.try_recv(self.scratch) {
                Err(e) => Some(Err(port_error(e))),
                Ok(None) => Some(Ok(())),
                Ok(Some(_)) => None,
            }
        })
        .await??;
        let hdr = cmd.encode(self.session.read().cfg.counter, self.scratch)?;
        let bytes = &self.scratch[..usize::from(hdr.len)];
        if matches!(cmd, Command::Dcbaa(_) | Command::Isoch(..) | Command::Setup) {
            h.fence(Fence::DmaWrite);
        }
        let sent = wait::until(h, Wait::Space, limits.send, || {
            match self.port.try_send(bytes) {
                Err(e) => Some(Err(port_error(e))),
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
            }
        })
        .await?;
        // A transport can fail while ringing the doorbell *after* the
        // consumer-visible index has advanced. Treat an error here like
        // a lost reply. Only Ok(false) guarantees nothing was queued.
        self.session.write().cfg.counter = self.session.read().cfg.counter.wrapping_add(1);
        self.session.write().leases.publish(cmd);
        if cmd == Command::Offload(true) {
            self.session.write().may_offload = true;
        }
        enter(h, &mut self.session.write().state, State::Pending);
        sent?;
        wait::until(h, Wait::Reply, limits.reply, || {
            match self.port.try_recv(self.scratch) {
                Err(e) => Some(Err(port_error(e))),
                Ok(Some(n)) => match self.scratch.get(..n) {
                    Some(bytes) => reply(bytes, hdr),
                    None => Some(Err(Fault::Framing.into())),
                },
                Ok(None) => None,
            }
        })
        .await??;
        if matches!(
            cmd,
            Command::Offload(false) | Command::Connection(None, false)
        ) {
            self.session.write().may_offload = false;
            h.fence(Fence::DmaRead);
        }
        self.session.write().leases.ack(cmd);
        enter(h, &mut self.session.write().state, next);
        Ok(())
    }

    /// Notify the service of the active host, including late service
    /// arrival when xHCI is already running.
    /// linux: `usb_host_mode_state_notify`, `aoc_usb_is_hcd_working`.
    pub async fn connect(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if !matches!(self.session.read().state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        if self.session.read().leases.any() {
            return Err(Invalid::Loan.into());
        }
        self.exchange(h, Command::Connection(None, true), State::Host)
            .await
    }
    /// Optionally announce the DCBAA address, then signal end of setup.
    /// Use `None` when the service already has direct host access.
    /// linux: `aoc_usb_set_dcbaa_ptr` and `aoc_usb_setup_done`.
    pub async fn setup(&mut self, h: &(impl Hal + ?Sized), dcbaa: Option<BusAddr>) -> Result<()> {
        if self.session.read().state != State::Host {
            return Err(Invalid::State.into());
        }
        if let Some(addr) = dcbaa {
            self.exchange(h, Command::Dcbaa(addr), State::Host).await?;
        }
        self.exchange(h, Command::Setup, State::Ready).await
    }
    /// Validate the DCBAA before reporting the host and completing setup.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized), dcbaa: Option<BusAddr>) -> Result<()> {
        if let Some(addr) = dcbaa {
            Command::Dcbaa(addr).validate()?;
        }
        self.connect(h).await?;
        self.setup(h, dcbaa).await
    }
    fn configured(&self) -> Result<()> {
        self.check()?;
        if matches!(self.session.read().state, State::Ready | State::Active) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }

    /// Report one audio-capable device add or remove. Preserve the device
    /// identity through disconnect and notify before reusing its slot.
    /// linux: `xhci_udev_notify`.
    pub async fn notify(
        &mut self,
        h: &(impl Hal + ?Sized),
        d: Device,
        connected: bool,
    ) -> Result<()> {
        self.configured()?;
        if self.connected(d.slot) == connected {
            return Err(Invalid::Device.into());
        }
        if !connected && self.session.read().leases.has_slot(d.slot) {
            return Err(Invalid::Loan.into());
        }
        self.exchange(
            h,
            Command::Connection(Some(d), connected),
            self.session.read().state,
        )
        .await?;
        self.session.write().slots[usize::from(d.slot >> 6)] ^= 1u64 << (d.slot & 63);
        Ok(())
    }

    /// Publish one idle ring for the selected direction. The audio service
    /// owns stream selection. Keep earlier buffers pinned until the stream
    /// is quiescent, including after a timeout.
    /// linux: `setup_transfer_ring`, `aoc_usb_set_isoc_tr_info`.
    pub async fn ring(
        &mut self,
        h: &(impl Hal + ?Sized),
        direction: Direction,
        ring: Ring,
    ) -> Result<()> {
        self.configured()?;
        if self.session.read().slots == [0; 4] {
            return Err(Invalid::Device.into());
        }
        if self.loan(direction).is_some() {
            return Err(Invalid::Loan.into());
        }
        self.exchange(
            h,
            Command::Isoch(direction, ring),
            self.session.read().state,
        )
        .await
    }

    /// Mirror audio offload enable or disable on the USB service.
    /// linux: `offload_connect_work`.
    pub async fn offload(&mut self, h: &(impl Hal + ?Sized), enabled: bool) -> Result<()> {
        self.configured()?;
        if enabled && !self.session.read().leases.ready() {
            return Err(Invalid::Loan.into());
        }
        self.exchange(
            h,
            Command::Offload(enabled),
            if enabled { State::Active } else { State::Ready },
        )
        .await
    }

    /// After streams stop, disable offload and report host removal.
    /// Retry after transport failures. On failure keep shared memory pinned.
    /// linux: `usb_audio_offload_cleanup`.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.check()?;
        if matches!(self.session.read().state, State::Stopped | State::New) {
            return Ok(());
        }
        if self.session.read().may_offload || self.session.read().leases.in_use() {
            self.exchange(h, Command::Offload(false), State::Ready)
                .await?;
        }
        self.exchange(h, Command::Connection(None, false), State::Stopped)
            .await?;
        self.session.write().slots = [0; 4];
        Ok(())
    }

    /// Forget a lost session after the owner has reset the service and
    /// quiesced shared DMA. A port change requires a new controller.
    pub fn after_reset(&mut self, h: &(impl Diag + hw::Barrier + ?Sized)) {
        self.session.write().after_reset(h);
    }
}
