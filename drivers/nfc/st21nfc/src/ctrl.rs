//! ST21 NCI framing, reset and handoff.
use crate::{
    Buffer, Error, Fault, Invalid, Port, Result, Unsupported, Wait,
    error::bus,
    wire::{self, Power},
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};
use i2c::{Client, I2c};
use nci::{Info, Packet, Tag, connection::Connection, init::Init, op};

/// Bus command wait and GPIO timing.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Maximum command or reset notification latency.
    pub response: Bound,
    /// ST loader APDU timeout.
    pub loader: Bound,
    /// PROP_NFC_MODE_SET response on shutdown.
    pub close: Bound,
    /// Minimum mode transition time on shutdown.
    pub settle: Duration,
    /// Low pulse, applied twice.
    pub active: Duration,
    /// Time between pulses.
    pub gap: Duration,
}
impl Timeouts {
    /// Validate all command waits before negotiating a managed session,
    /// invoking the loader or sending a retained-mode request. A zero
    /// deadline permits one immediate sample.
    pub fn validate(self) -> Result<()> {
        if self.response.is_paced() && self.loader.is_paced() && self.close.is_paced() {
            Ok(())
        } else {
            Err(Invalid::Timing.into())
        }
    }
    /// NCI command timeout and ST21NFC_PULSE_RESET delays.
    pub const LINUX: Self = Self {
        response: Bound::new(ms(5000), ms(2)),
        // AOSP hal_fd.h, FW_TIMER_DURATION.
        loader: Bound::new(ms(3000), ms(2)),
        // AOSP: hal_wrapper_close.
        close: Bound::new(ms(100), ms(2)),
        settle: ms(50),
        active: ms(20),
        gap: ms(10),
    };
}
/// Bus endpoint and timings.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// I²C address.
    pub client: Client,
    /// Response bounds and reset pulse widths.
    pub timeouts: Timeouts,
}
impl Config {
    /// Bind the address supplied by the platform.
    pub const fn new(addr: i2c::Addr) -> Self {
        Self {
            client: Client::new(addr),
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Host-selected mode following worker shutdown. The card-emulation
/// modes require appropriate routes and continued shared power.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Shutdown {
    /// No retained card-emulation service.
    Off = 0,
    /// Retain switch-off card emulation.
    CardEmulation = 1,
    /// Retain card emulation in USB charging mode.
    Charging = 2,
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Reset pulse in progress.
    Resetting,
    /// Hardware reset complete.
    Reset,
    /// Verified ST loader boot.
    Loader,
    /// Device-specific update underway.
    Programming,
    /// Bidirectional IRQ recovery in progress.
    Recovering,
    /// Packet service is quiesced, GPIO wake remains armed.
    Suspended,
    /// CORE_RESET and CORE_INIT.
    Starting,
    /// Raw packet transport.
    Running,
    /// Retained-mode selection underway.
    Closing,
    /// Worker detached.
    Stopped,
    /// Reset or initialization failed.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Resetting => Configured,
        Reset => Reset,
        Loader => Configured,
        Programming => Configured,
        Recovering => Configured,
        Suspended => Configured,
        Starting => Handoff,
        Running => Running,
        Closing => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// One transport endpoint.
pub struct Controller {
    pub(crate) config: Config,
    pub(crate) state: State,
    pub(crate) power: Power,
    pub(crate) partial: bool,
    pub(crate) pending: bool,
    pub(crate) irq_driven: bool,
    pub(crate) transaction: bool,
    pub(crate) negotiated: Option<(Info, Option<Connection>)>,
}
impl Controller {
    /// No I/O.
    pub const fn new(config: Config) -> Self {
        Self {
            config,
            state: State::Attached,
            power: Power::Idle,
            partial: false,
            pending: false,
            irq_driven: false,
            transaction: false,
            negotiated: None,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last PIDLE or ST notification state.
    pub const fn power(&self) -> Power {
        self.power
    }
    /// Apply the logical PIDLE signal.
    pub fn pidle(&mut self, active: bool) {
        if !active {
            self.power = Power::Idle;
        } else if self.power == Power::Idle {
            self.power = Power::Active;
        }
    }
    /// Hardware reset. The pin controller reports its native error.
    /// linux: st21nfc_dev_ioctl ST21NFC_PULSE_RESET.
    pub async fn pulse<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        pin: Line<G::Pin>,
        g: &mut G,
        h: &H,
    ) -> core::result::Result<(), G::Error> {
        enter(h, &mut self.state, State::Resetting);
        self.power = Power::Idle;
        self.negotiated = None;
        self.transaction = false;
        self.pending = false;
        self.partial = true;
        let t = self.config.timeouts;
        let result = async {
            pin.pulse(g, h, t.active, t.gap).await?;
            pin.write(g, true)?;
            hw::wait::delay(h, t.active).await;
            pin.write(g, false)
        }
        .await;
        self.partial = result.is_err();
        enter(
            h,
            &mut self.state,
            if self.partial {
                State::Failed
            } else {
                State::Reset
            },
        );
        result
    }
    /// Adopt an externally verified, idle endpoint at an NCI packet boundary.
    /// The caller must have completed any interrupted reset or transfer.
    /// A recovery output still driven by this worker cannot be adopted.
    /// Return it to input and repeat recovery before retrying.
    pub fn handoff(&mut self, h: &(impl Diag + ?Sized)) {
        if self.irq_driven {
            self.partial = true;
            enter(h, &mut self.state, State::Failed);
            return;
        }
        self.partial = false;
        self.pending = false;
        self.transaction = false;
        self.negotiated = None;
        enter(h, &mut self.state, State::Running);
    }
    /// Mask the IRQ externally before detaching the worker.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Stopped);
    }
    /// Set the shutdown mode and stop the worker after confirmation
    /// and the settling interval. AOSP: hal_wrapper_close. A timeout
    /// detaches the endpoint with an uncertain mode, so retain any
    /// shared supplies and reset before reusing it. After interruption
    /// also quiesce the adapter before touching the power controls.
    pub async fn close<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        mode: Shutdown,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<()> {
        self.check()?;
        self.config.timeouts.validate()?;
        self.negotiated = None;
        self.transaction = true;
        enter(io.h, &mut self.state, State::Closing);
        let result = async {
            let opcode = crate::firmware::PROPERTY;
            io.write(self, command(opcode, &[2, mode as u8])).await?;
            self.expect(io, Tag::Response(opcode), &mut notify).await?;
            hw::wait::delay(io.h, self.config.timeouts.settle).await;
            Ok(())
        }
        .await;
        self.transaction = result.is_err();
        enter(io.h, &mut self.state, State::Stopped);
        result
    }
    pub(crate) fn check(&self) -> Result<()> {
        if self.must_reset() {
            return Err(Invalid::Interrupted.into());
        }
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    /// Send one whole NCI packet in a single transfer. Raw mode allows
    /// the caller to manage multiple fragments and connection credits.
    pub async fn send<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: Packet<'_>,
        buf: &mut Buffer,
    ) -> Result<()> {
        self.check()?;
        if !matches!(p.tag, Tag::Data(_) | Tag::Command(_)) {
            return Err(Error::Invalid(Invalid::Packet));
        }
        self.write(b, h, p, buf).await
    }
    pub(crate) async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: Packet<'_>,
        buf: &mut Buffer,
    ) -> Result<()> {
        let frame = p.encode(buf).map_err(|_| Error::Invalid(Invalid::Packet))?;
        self.partial = true;
        self.config.client.send(b, h, frame).await.map_err(bus)?;
        self.partial = false;
        Ok(())
    }
    /// Service an asserted interrupt. A complete idle header returns None.
    pub async fn receive<'a, B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &'a mut Buffer,
    ) -> Result<Option<Packet<'a>>> {
        self.check()?;
        let len = self.read(b, h, buf).await?;
        if len == 0 {
            return Ok(None);
        }
        Ok(Some(Packet::parse(&buf[..len]).map_err(wire_error)?))
    }
    pub(crate) async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &mut Buffer,
    ) -> Result<usize> {
        let c = self.config.client;
        self.partial = true;
        let mut header = [0; 3];
        c.recv(b, h, &mut header).await.map_err(bus)?;
        let idle = wire::idle(header);
        if idle == 3 {
            self.partial = false;
            return Ok(0);
        }
        if idle != 0 {
            header.copy_within(idle.., 0);
            c.recv(b, h, &mut header[3 - idle..]).await.map_err(bus)?;
        }
        let tag = Tag::decode(header).map_err(wire_error)?;
        if matches!(tag, Tag::Command(_)) {
            return Err(Error::Device(Fault::Response));
        }
        let len = 3 + usize::from(header[2]);
        buf[..3].copy_from_slice(&header);
        if len != 3 {
            c.recv(b, h, &mut buf[3..len]).await.map_err(bus)?;
        }
        self.partial = false;
        self.power = self.power.event(tag);
        Ok(len)
    }
    /// NCI reset preserving configuration, version negotiation, then init.
    /// Unrelated notifications are delivered to the caller while waiting.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &mut Buffer,
        notify: impl FnMut(Packet<'_>),
    ) -> Result<Info> {
        self.start_on(&mut Port::new(b, h, buf), notify).await
    }
    /// NCI initialization using a reusable, optionally IRQ-gated port.
    pub async fn start_on<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<Info> {
        if self.must_reset() {
            return Err(Invalid::Interrupted.into());
        }
        if matches!(
            self.state,
            State::Starting | State::Suspended | State::Loader | State::Programming
        ) {
            return Err(Invalid::State.into());
        }
        self.config.timeouts.validate()?;
        let h = io.h;
        self.pending = false;
        self.negotiated = None;
        self.transaction = true;
        enter(h, &mut self.state, State::Starting);
        let result = self.initialize(io, &mut notify).await;
        // After a timeout a late CORE_RESET_RSP cannot be distinguished
        // from the next boot. Explicit negative status is final.
        self.transaction = !matches!(result, Ok(_) | Err(Error::Device(Fault::Status(_))));
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    async fn initialize<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>>(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<Info> {
        io.write(self, command(op::RESET, &[0])).await?;
        let len = self.expect(io, Tag::Response(op::RESET), notify).await?;
        let (ver, id) = match &io.scratch[3..len] {
            [0, ver, _] => (*ver, 0),
            [0] => {
                let end = self
                    .expect(io, Tag::Notification(op::RESET), notify)
                    .await?;
                wire::reset(&io.scratch[3..end]).ok_or(Error::Device(Fault::Response))?
            }
            _ => return Err(Error::Device(Fault::Response)),
        };
        let features: &[u8] = match ver >> 4 {
            1 => &[],
            2 => &[0, 0],
            _ => return Err(Error::Unsupported(Unsupported::Version(ver))),
        };
        io.write(self, command(op::INIT, features)).await?;
        let len = self.expect(io, Tag::Response(op::INIT), notify).await?;
        let init = Init::parse(ver, id, &io.scratch[3..len]).map_err(wire_error)?;
        self.negotiated = Some((init.info, init.hci));
        Ok(init.info)
    }
    pub(crate) async fn expect<
        B: I2c + ?Sized,
        H: Sleep + Diag + ?Sized,
        R: FnMut() -> Result<bool>,
    >(
        &mut self,
        io: &mut Port<'_, B, H, R>,
        want: Tag,
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<usize> {
        let t = self.config.timeouts;
        let (label, bound) = match want {
            Tag::Response(_) if self.state == State::Closing => (Wait::Close, t.close),
            Tag::Response(crate::firmware::APDU) => (Wait::Loader, t.loader),
            Tag::Notification(_) => (Wait::Reset, t.response),
            _ => (Wait::Response, t.response),
        };
        let mut poll = Paced::start(io.h, label, bound);
        loop {
            let n = io.read(self).await?;
            if n != 0 {
                let frame = Packet::parse(&io.scratch[..n]).map_err(wire_error)?;
                if frame.tag == want {
                    if frame.more {
                        return Err(Error::Device(Fault::Response));
                    }
                    if want == Tag::Response(crate::firmware::APDU) {
                        let rsp =
                            iso7816::Response::parse(frame.payload).map_err(|_| Fault::Response)?;
                        if !rsp.status.success() {
                            return Err(Fault::Loader(u16::from_be_bytes([
                                rsp.status.sw1,
                                rsp.status.sw2,
                            ]))
                            .into());
                        }
                    } else if matches!(want, Tag::Response(_)) {
                        let status = *frame
                            .payload
                            .first()
                            .ok_or(Error::Device(Fault::Response))?;
                        if status != 0 {
                            return Err(Error::Device(Fault::Status(status)));
                        }
                    }
                    return Ok(poll.ready(n));
                }
                if frame.tag == Tag::Notification(op::RESET) && want != Tag::Response(op::RESET) {
                    return Err(Fault::Reset.into());
                }
                if matches!(frame.tag, Tag::Response(_)) {
                    return Err(Error::Device(Fault::Response));
                }
                notify(frame);
            }
            poll.not_yet(n as u32).await?;
        }
    }
}
pub(crate) fn wire_error(e: nci::Error) -> Error {
    Error::Device(Fault::Wire(e))
}
pub(crate) fn command(op: u16, payload: &[u8]) -> Packet<'_> {
    Packet {
        tag: Tag::Command(op),
        more: false,
        payload,
    }
}
