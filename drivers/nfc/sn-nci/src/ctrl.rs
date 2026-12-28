//! Power, modes and packet exchange.
//!
//! linux: common.c nfc_ioctl_power_states, nfc_dynamic_protection_ioctl
//! and common_nxp.c nfcc_hw_check.
use crate::{
    Chip, Error, Fault, Firmware, Identity, Invalid, Io, Result, Unsupported, Version, Wait,
    chip::{self, MAX_FRAME},
    port::{Frame, bus, wire},
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Sleep,
    error::BusError,
    lifecycle::enter,
    time::ms,
    wait::{Paced, delay},
};
use i2c::{Client, I2c};
use nci::{Info, Packet, Tag, init::Init, op};

/// Lines of the package. Logical true is the active state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pins<P> {
    /// VEN output.
    pub enable: Line<P>,
    /// Data-ready input.
    pub irq: Line<P>,
    /// Download request output of SN1xx. Newer chips have none.
    pub download: Option<Line<P>>,
}
/// Fixed delays and bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Any answer while NFC is on.
    pub response: Bound,
    /// Answer to a secure element command with NFC off.
    pub element: Bound,
    /// After every VEN change.
    pub enable: Duration,
    /// Between CORE_RESET and its answer, for stale debug packets.
    pub flush: Duration,
    /// Between write attempts.
    pub retry: Duration,
}
impl Timeouts {
    /// linux: NCI_CMD_RSP_TIMEOUT_MS, MAX_IRQ_WAIT_TIME,
    /// NFC_GPIO_SET_WAIT_TIME_US, NCI_RESET_RESP_READ_DELAY and
    /// WRITE_RETRY_WAIT_TIME_US. The poll interval is ours, since Linux
    /// sleeps on the interrupt.
    pub const LINUX: Self = Self {
        response: Bound::new(ms(2000), ms(1)),
        element: Bound::new(ms(90), ms(1)),
        enable: ms(10),
        flush: ms(10),
        retry: ms(3),
    };
}
/// Attempts after the first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Writes of ordinary packets. The NCI stack repeats these itself.
    pub packet: u8,
    /// Writes of element commands and download queries.
    pub command: u8,
    /// Looks at a busy data-ready line before writing anyway.
    pub quiet: u8,
}
impl Retries {
    /// linux: NO_RETRY, MAX_RETRY_COUNT and MAX_WRITE_IRQ_COUNT.
    pub const LINUX: Self = Self {
        packet: 0,
        command: 2,
        quiet: 5,
    };
}
/// Board wiring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<P> {
    /// Bus address, normally [`crate::ADDRESS`].
    pub client: Client,
    /// Lines.
    pub pins: Pins<P>,
    /// Delays and bounds.
    pub timeouts: Timeouts,
    /// Attempts.
    pub retries: Retries,
}
impl<P> Config<P> {
    /// Vendor timing at the common address.
    pub const fn new(pins: Pins<P>) -> Self {
        Self {
            client: Client::new(crate::ADDRESS),
            pins,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}

/// Stage of the NFC function.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// NFC does not hold VEN.
    Off,
    /// VEN or mode changing. Repeat the operation or power off.
    Switching,
    /// Powered, NCI not negotiated.
    Idle,
    /// Update mode, raw frames only.
    Download,
    /// CORE_RESET and CORE_INIT.
    Starting,
    /// Packets flow.
    Running,
    /// Handed to the trusted world.
    Secure,
    /// Start failed. Reset or power off.
    Failed,
}
hw::staged! {
    State {
        Off => Stopped,
        Switching => Handoff,
        Idle => Reset,
        Download => Configured,
        Starting => Handoff,
        Running => Running,
        Secure => Stopped,
        Failed => Failed,
    }
}

/// Owner of the package. No I/O on drop.
#[must_use]
pub struct Controller<P> {
    pub(crate) config: Config<P>,
    pub(crate) state: State,
    /// NFC wants VEN.
    nfc: bool,
    /// The element wants VEN.
    pub(crate) element: bool,
    /// VEN moved without its delay.
    pub(crate) settling: bool,
    /// A transfer may have stopped midway.
    pub(crate) partial: bool,
    /// A command is waiting for its answer.
    pub(crate) open: bool,
    /// Origin holding the element's reset protection.
    pub(crate) guard: Option<crate::Origin>,
}

impl<P: Copy> Controller<P> {
    /// Everything off. No I/O. If firmware left VEN high, call
    /// [`Self::power_off`] or go on with [`Self::power_on`] and
    /// [`Self::reset`].
    pub const fn new(config: Config<P>) -> Self {
        Self {
            config,
            state: State::Off,
            nfc: false,
            element: false,
            settling: false,
            partial: false,
            open: false,
            guard: None,
        }
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The secure element holds VEN.
    #[must_use]
    pub const fn element_active(&self) -> bool {
        self.element
    }
    /// A transfer or exchange did not finish. Only a VEN cycle through
    /// [`Self::reset`] or [`Self::power_off`] makes the bus side usable.
    #[must_use]
    pub const fn must_reset(&self) -> bool {
        self.partial || self.open
    }
    pub(crate) fn open_world(&self) -> Result<()> {
        if self.state == State::Secure {
            return Err(Invalid::Secure.into());
        }
        Ok(())
    }
    fn running(&self) -> Result<()> {
        self.open_world()?;
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.whole()
    }
    pub(crate) fn whole(&self) -> Result<()> {
        if self.must_reset() {
            return Err(Invalid::Interrupted.into());
        }
        Ok(())
    }

    /// Raise VEN for NFC. An active element keeps running. The controller
    /// then has whatever state it had, which [`Self::start`] resets.
    /// linux: NFC_POWER_ON.
    pub async fn power_on<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        if !matches!(self.state, State::Off | State::Switching | State::Idle) {
            return Err(Invalid::State.into());
        }
        enter(io.hal, &mut self.state, State::Switching);
        self.nfc = true;
        self.request(io, false)?;
        self.ven(io, true).await?;
        enter(io.hal, &mut self.state, State::Idle);
        Ok(())
    }
    /// Give up NFC's claim on VEN. The line falls unless the element is in
    /// use. Allowed at any stage outside the secure zone.
    /// linux: NFC_POWER_OFF, which ignores the element.
    pub async fn power_off<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        enter(io.hal, &mut self.state, State::Switching);
        self.nfc = false;
        self.request(io, false)?;
        if !self.element {
            self.ven(io, false).await?;
        }
        enter(io.hal, &mut self.state, State::Off);
        Ok(())
    }
    fn request<B, G, H>(&self, io: &mut Io<'_, B, G, H>, on: bool) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        match self.config.pins.download {
            Some(line) => io.drive(line, on),
            None => Ok(()),
        }
    }
    async fn cycle<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>, download: bool) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        if !self.nfc {
            return Err(Invalid::State.into());
        }
        if self.element {
            return Err(Invalid::Element.into());
        }
        enter(io.hal, &mut self.state, State::Switching);
        self.request(io, download)?;
        self.ven(io, false).await?;
        self.ven(io, true).await?;
        let next = if download {
            State::Download
        } else {
            State::Idle
        };
        enter(io.hal, &mut self.state, next);
        Ok(())
    }
    /// Cycle VEN into NCI mode. Also ends [`Self::download`]. Refused
    /// while the element is in use, since it would lose power.
    /// linux: NFC_VEN_FORCED_HARD_RESET.
    pub async fn reset<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.cycle(io, false).await
    }
    /// Cycle VEN into download mode. On chips without the line the update
    /// tool first requests the mode through an NCI command.
    /// linux: NFC_FW_DWL_VEN_TOGGLE.
    pub async fn download<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.cycle(io, true).await
    }
    fn updating(&self) -> Result<()> {
        self.open_world()?;
        if self.state != State::Download {
            return Err(Invalid::State.into());
        }
        self.whole()
    }
    /// Send one framed update command, CRC included, of at most
    /// [`MAX_FRAME`] bytes. The update tool owns the protocol.
    pub async fn write_raw<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>, frame: &[u8]) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.updating()?;
        if frame.is_empty() || frame.len() > MAX_FRAME {
            return Err(Invalid::Packet.into());
        }
        let retries = self.config.retries.command;
        self.put(io, Frame::Raw(frame), retries).await
    }
    /// Wait for data in download mode and read exactly `out`.
    pub async fn read_raw<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        out: &mut [u8],
    ) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.updating()?;
        let bound = self.config.timeouts.response;
        io.ready(&self.config.pins, Wait::Download, bound).await?;
        self.partial = true;
        let r = self.config.client.recv(io.bus, io.hal, out).await;
        r.map_err(bus)?;
        self.partial = false;
        Ok(())
    }

    /// Find the chip and the state of its firmware. Ends with a VEN cycle
    /// into NCI mode. If NCI does not answer, the chip is asked in
    /// download mode. linux: nfcc_hw_check.
    pub async fn identify<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<Identity>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        if self.state != State::Idle {
            return Err(Invalid::State.into());
        }
        let found = self.probe(io).await;
        if found == Err(Error::Gone) || self.element {
            return found;
        }
        let restored = self.cycle(io, false).await;
        if found.is_ok() {
            restored?;
        } else {
            // The identification error says more than this one.
            hw::ignore(io.hal, Wait::Unwind, restored);
        }
        found
    }
    async fn probe<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<Identity>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.cycle(io, false).await?;
        let version = match self.nci_version(io).await {
            Err(Error::Gone) => return Err(Error::Gone),
            other => other.ok(),
        };
        let known = |v: Version| Chip::from_version(v.rom, v.major).map(|chip| (chip, v));
        if let Some((chip, version)) = version.and_then(|(v, ..)| known(v)) {
            self.check_wiring(chip)?;
            return Ok(Identity {
                chip,
                version,
                firmware: Firmware::Nci,
            });
        }
        self.cycle(io, true).await?;
        let mut reply = [0; chip::VERSION_REPLY];
        self.write_raw(io, &chip::GET_VERSION).await?;
        self.read_raw(io, &mut reply).await?;
        let v = Version::from_download(&reply).ok_or(Fault::Response)?;
        let (chip, version) = known(v).ok_or(Unsupported::Chip(v.rom, v.major))?;
        self.check_wiring(chip)?;
        let mut reply = [0; chip::SESSION_REPLY];
        self.write_raw(io, &chip::GET_SESSION).await?;
        self.read_raw(io, &mut reply).await?;
        Ok(Identity {
            chip,
            version,
            firmware: chip::session(&reply).ok_or(Fault::Response)?,
        })
    }
    fn check_wiring(&self, chip: Chip) -> Result<()> {
        if chip.download_line() && self.config.pins.download.is_none() {
            return Err(Unsupported::Download.into());
        }
        Ok(())
    }
    // CORE_RESET keeping the configuration. Returns the version report,
    // the NCI version and the manufacturer.
    async fn nci_version<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<(Version, u8, u8)>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let t = self.config.timeouts;
        self.open = true;
        let retries = self.config.retries.packet;
        self.put_packet(io, command(op::RESET, &[0]), retries)
            .await?;
        delay(io.hal, t.flush).await;
        let want = Tag::Response(op::RESET);
        let n = self
            .expect(io, want, Wait::Response, t.response, &mut |_| {})
            .await?;
        // NCI 1 would put its version here.
        if n != 4 {
            return Err(Unsupported::Version(io.scratch.get(4).copied().unwrap_or(0)).into());
        }
        let want = Tag::Notification(op::RESET);
        let n = self
            .expect(io, want, Wait::Reset, t.response, &mut |_| {})
            .await?;
        let report = &io.scratch[3..n];
        let version = Version::from_reset(report).ok_or(Fault::Response)?;
        self.open = false;
        Ok((version, report[2], report[3]))
    }

    /// Reset NCI, keeping its stored configuration, and initialize it.
    /// Earlier packets are discarded. linux: the NCI stack above nq-nci.
    pub async fn start<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<Info>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        if !matches!(self.state, State::Idle | State::Running) {
            return Err(Invalid::State.into());
        }
        self.whole()?;
        enter(io.hal, &mut self.state, State::Starting);
        let result = self.negotiate(io).await;
        let next = if result.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(io.hal, &mut self.state, next);
        result
    }
    async fn negotiate<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<Info>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let (_, version, maker) = self.nci_version(io).await?;
        if version >> 4 != 2 {
            return Err(Unsupported::Version(version).into());
        }
        let n = self
            .exchange(
                io,
                command(op::INIT, &[0, 0]),
                Exchange {
                    retries: self.config.retries.packet,
                    what: Wait::Response,
                    bound: self.config.timeouts.response,
                },
                &mut |_| {},
            )
            .await?;
        let init = Init::parse(version, maker, &io.scratch[3..n]).map_err(wire)?;
        Ok(init.info)
    }

    /// Is a packet waiting?
    pub fn pending<B, G, H>(&self, io: &Io<'_, B, G, H>) -> Result<bool>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.running()?;
        io.level(self.config.pins.irq)
    }
    /// Send one command or data packet. The caller keeps credits and
    /// matches responses. A missing acknowledgement with
    /// [`Self::must_reset`] clear means a sleeping chip. Repeat it then.
    pub async fn send<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        packet: Packet<'_>,
    ) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.running()?;
        if !matches!(packet.tag, Tag::Data(_) | Tag::Command(_)) {
            return Err(Invalid::Packet.into());
        }
        let retries = self.config.retries.packet;
        self.put_packet(io, packet, retries).await
    }
    /// Read one packet if data-ready is set.
    pub async fn receive<'s, B, G, H>(
        &mut self,
        io: &'s mut Io<'_, B, G, H>,
    ) -> Result<Option<Packet<'s>>>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        if !self.pending(io)? {
            return Ok(None);
        }
        let n = self.get(io).await?;
        Packet::parse(&io.scratch[..n]).map(Some).map_err(wire)
    }
    /// Send one unsegmented command and return its successful response,
    /// status first. Everything else that arrives goes to `notify`.
    pub async fn command<'s, B, G, H>(
        &mut self,
        io: &'s mut Io<'_, B, G, H>,
        opcode: u16,
        payload: &[u8],
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<&'s [u8]>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.running()?;
        if matches!(opcode, op::RESET | op::INIT) {
            return Err(Invalid::State.into());
        }
        let exchange = Exchange {
            retries: self.config.retries.command,
            what: Wait::Response,
            bound: self.config.timeouts.response,
        };
        let packet = command(opcode, payload);
        let n = self.exchange(io, packet, exchange, &mut notify).await?;
        Ok(&io.scratch[3..n])
    }
    // Command and response. The scratch buffer holds the response.
    pub(crate) async fn exchange<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        packet: Packet<'_>,
        how: Exchange,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<usize>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let Tag::Command(opcode) = packet.tag else {
            return Err(Invalid::Packet.into());
        };
        // Reject bad arguments before anything is on the wire.
        packet
            .tag
            .header(false, packet.payload.len())
            .map_err(|_| Invalid::Packet)?;
        let mut wait = Paced::start(io.hal, how.what, how.bound);
        while io.level(self.config.pins.irq)? {
            let n = self.get(io).await?;
            self.unrelated(&io.scratch[..n], notify)?;
            wait.not_yet(n as u32).await?;
        }
        wait.ready(());
        self.open = true;
        if let Err(e) = self.put_packet(io, packet, how.retries).await {
            self.open = self.partial;
            return Err(e);
        }
        let want = Tag::Response(opcode);
        let r = self.expect(io, want, how.what, how.bound, notify).await;
        // A refusal is a complete answer.
        self.open = !matches!(r, Ok(_) | Err(Error::Device(Fault::Status(_))));
        r
    }
    fn unrelated(&self, frame: &[u8], notify: &mut impl FnMut(Packet<'_>)) -> Result<()> {
        let packet = Packet::parse(frame).map_err(wire)?;
        match packet.tag {
            Tag::Notification(op::RESET) if self.state == State::Running => {
                notify(packet);
                Err(Fault::Reset.into())
            }
            Tag::Response(_) => Err(Fault::Response.into()),
            _ => {
                notify(packet);
                Ok(())
            }
        }
    }
    async fn expect<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        want: Tag,
        what: Wait,
        bound: Bound,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<usize>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let mut wait = Paced::start(io.hal, what, bound);
        loop {
            if io.level(self.config.pins.irq)? {
                let n = self.get(io).await?;
                let packet = Packet::parse(&io.scratch[..n]).map_err(wire)?;
                if packet.tag == want {
                    if packet.more {
                        return Err(Fault::Response.into());
                    }
                    if matches!(want, Tag::Response(_)) {
                        match packet.payload.first() {
                            Some(0) => {}
                            Some(&status) => return Err(Fault::Status(status).into()),
                            None => return Err(Fault::Response.into()),
                        }
                    }
                    return Ok(wait.ready(n));
                }
                self.unrelated(&io.scratch[..n], notify)?;
            }
            wait.not_yet(0_u32).await?;
        }
    }

    /// Withdraw from the package before the trusted world takes it. NFC
    /// must be off and the element released, so that nothing is cut off.
    /// Afterwards every other operation is refused.
    /// linux: nfc_dynamic_protection_ioctl with 1.
    pub async fn enter_secure<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        if self.state == State::Secure {
            return Ok(());
        }
        if self.element {
            return Err(Invalid::Element.into());
        }
        if self.nfc {
            return Err(Invalid::State.into());
        }
        self.request(io, false)?;
        self.ven(io, false).await?;
        enter(io.hal, &mut self.state, State::Secure);
        Ok(())
    }
    /// The trusted world has returned the package, powered or not. No I/O.
    pub fn leave_secure(&mut self, h: &(impl Diag + ?Sized)) {
        if self.state == State::Secure {
            enter(h, &mut self.state, State::Off);
        }
    }
}

/// How to run one command.
#[derive(Clone, Copy)]
pub(crate) struct Exchange {
    pub(crate) retries: u8,
    pub(crate) what: Wait,
    pub(crate) bound: Bound,
}

pub(crate) const fn command(opcode: u16, payload: &[u8]) -> Packet<'_> {
    Packet {
        tag: Tag::Command(opcode),
        more: false,
        payload,
    }
}
