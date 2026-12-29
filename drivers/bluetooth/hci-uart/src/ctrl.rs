//! Common boot path and bounded transport operations.
//!
//! linux: hci_serdev.c, hci_uart_register_device and hci_uart_write_work.
//! Setup runs with the HCI host detached and owns all command replies.
//! WCN786x timing is that of the stock library
//! `android.hardware.bluetooth@1.0-impl-qti.so`, by function name.
use crate::{
    Error, Fault, Invalid, Result, Wait, bcm,
    error::serial,
    ibs,
    qca::Chip,
    transport::{Power, Queue},
    wire::{
        Decoder, Frame, Protocol, Signal,
        peri::{self, Subsystem},
        qca::{Baud, Version},
    },
};
use bt_hci::{
    BdAddr, Event, Opcode, PacketType, Quirks,
    wire::{cmd::CommandHeader, rp},
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, s, us},
    wait,
};
use uart::{Line, Uart};

/// Protocol timing.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// A setup packet or power pulse reaching the transmitter.
    pub output: Bound,
    /// HCI_INIT_TIMEOUT, per command or downloaded segment.
    pub command: Bound,
    /// WCN3990 speed acknowledgement.
    pub speed: Bound,
    /// Outstanding traffic at close.
    pub close: Bound,
    /// IBS_BTSOC_TX_IDLE_TIMEOUT.
    pub suspend: Bound,
    /// IBS_WAKE_RETRANS_TIMEOUT_MS.
    pub retransmit: Duration,
    /// IBS_HOST_TX_IDLE_TIMEOUT_MS.
    pub ibs_idle: Duration,
    /// WCN3990 baud change settle.
    pub speed_change: Duration,
    /// WCN786x pause between a speed command and the host's own change.
    /// Stock: SetBaudRateReq, SetPeriBaudRateReq.
    pub speed_hold: Duration,
    /// Interval between the wake bytes before WCN786x setup steps.
    /// Stock: WakeUpSoC.
    pub rouse: Duration,
    /// Silence from a WCN3990 before its baud changes. Every setup command
    /// is answered by a vendor event and a completion after it.
    pub quiet: Duration,
    /// WCN7850 pause between patch and NVM.
    pub nvm: Duration,
    /// WCN7850 pause between the shutdown command and power-off.
    pub shutdown: Duration,
    /// Broadcom mini-driver startup.
    pub mini: Duration,
    /// Broadcom PatchRAM activation.
    pub patch: Duration,
    /// Broadcom reset settle.
    pub reset: Duration,
    /// Broadcom wake and suspend guard.
    pub wake: Duration,
    /// Nitrous TX autosuspend delay.
    pub tx_idle: Duration,
}

impl Timeouts {
    /// linux: hci_qca.c, hci_bcm.c, btbcm.c and nitrous.c.
    pub const LINUX: Self = Self {
        output: Bound::new(ms(100), us(10)),
        command: Bound::new(s(10), us(20)),
        speed: Bound::new(ms(100), us(20)),
        close: Bound::new(s(2), us(20)),
        suspend: Bound::new(ms(200), us(20)),
        retransmit: ms(100),
        ibs_idle: ms(2000),
        speed_change: ms(1),
        speed_hold: ms(20),
        rouse: ms(10),
        quiet: ms(5),
        nvm: ms(10),
        shutdown: ms(8),
        mini: ms(50),
        patch: ms(250),
        reset: ms(100),
        wake: ms(15),
        tx_idle: ms(100),
    };
}
/// Explicit retransmission budget.
#[derive(Debug, Clone, Copy)]
pub struct Retries {
    /// Maximum wake requests including the initial indication.
    pub wake: u8,
    /// Wake bytes before a WCN786x setup step. Setup goes on without an
    /// answer. Stock: WakeUpSoC.
    pub rouse: u8,
}
impl Retries {
    /// Bound Linux's repeating wake timer by one HCI_CMD_TIMEOUT.
    pub const LINUX: Self = Self {
        wake: 20,
        rouse: 10,
    };
}
/// Host choices before probing.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Initial line for plain H:4 or Broadcom setup. WCN3990 has a
    /// fixed boot line. The later Qualcomm radios take the handshake
    /// from here and ignore the baud. Use [`uart::Flow::Ready`] if RTS and
    /// CTS are not wired.
    pub line: Line,
    /// Deadlines and settle intervals.
    pub timeouts: Timeouts,
    /// Finite wake budget.
    pub retries: Retries,
}
impl Config {
    /// Linux timing with a caller-specified line.
    #[must_use]
    pub const fn linux(line: Line) -> Self {
        Self {
            line,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    /// In-band sleep of the stock WCN786x library: 10 ms between wake
    /// bytes for about 2.6 s, sleep after 250 ms and up to a second for the
    /// radio to follow.
    /// Stock: IbsHandler::StartWackTimer, InitInt, waitUntilSleepIndRecvd.
    #[must_use]
    pub const fn wcn786x(line: Line) -> Self {
        let mut cfg = Self::linux(line);
        cfg.timeouts.retransmit = ms(10);
        cfg.timeouts.ibs_idle = ms(250);
        cfg.timeouts.suspend = Bound::new(s(1), us(20));
        cfg.retries.wake = u8::MAX;
        cfg
    }
    pub(crate) const fn ibs(self) -> ibs::Policy {
        ibs::Policy {
            idle: self.timeouts.ibs_idle,
            retransmit: self.timeouts.retransmit,
            attempts: self.retries.wake,
        }
    }
}
/// Firmware identity available after probing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Identity {
    /// Plain H:4.
    Generic,
    /// Broadcom UART.
    Broadcom(bcm::Identity),
    /// Qualcomm WCN3990.
    Qca(Version),
    /// Peripheral core of a WCN786x. Bluetooth is not running yet.
    Peripheral(Chip, Version),
    /// Qualcomm WCN7850 or WCN786x.
    Wcn(Chip, Version),
}
/// Information for the host stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Identity after setup.
    pub identity: Identity,
    /// Public address when obtained during vendor setup.
    pub address: Option<BdAddr>,
    /// Pass into bt_hci::Config::with_quirks.
    pub quirks: Quirks,
    /// Operational line.
    pub line: Line,
}
/// Link state. A cold reset is required after interrupted vendor setup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Buffers checked, no port operations.
    Attached,
    /// Reading chip identity.
    Probing,
    /// Ready for a selected image.
    Identified,
    /// Sending vendor commands.
    Loading,
    /// Bluetooth of a WCN786x runs its ROM and may be probed.
    Activated,
    /// Host core may open.
    Ready,
    /// Host core owns HCI.
    Running,
    /// Waiting for both directions to sleep.
    Suspending,
    /// Serial traffic quiesced.
    Suspended,
    /// Restoring serial settings.
    Resuming,
    /// Draining before detaching the host.
    Closing,
    /// External reset acknowledged.
    Stopped,
    /// A vendor transaction or line operation failed.
    Failed,
}
hw::staged! {State{
    Attached=>Attached,Probing=>Handoff,Identified=>Handoff,Loading=>Reset,Activated=>Handoff,
    Ready=>Configured,Running=>Running,Suspending=>Running,Suspended=>Stopped,
    Resuming=>Configured,Closing=>Running,Stopped=>Stopped,Failed=>Failed
}}

/// Latest word of the peripheral core. Notifications can overtake the
/// answer to a request, so they are kept until somebody asks.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Notes {
    /// Opcode, request byte and status of a finished request.
    pub(crate) done: Option<((u16, u8), u8)>,
    /// Opcode and status of a request refused outright.
    pub(crate) refused: Option<(u16, u8)>,
    /// Bluetooth was started or stopped.
    pub(crate) active: Option<bool>,
    /// Download results of the peripheral and the security core.
    pub(crate) patched: [Option<u8>; 2],
}

/// Exclusive H:4 state, independent of the platform UART and HCI host.
pub struct Controller<'a> {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) id: Option<Identity>,
    pub(crate) info: Option<Detected>,
    pub(crate) rx: Decoder<'a>,
    pub(crate) rx_more: bool,
    pub(crate) queue: Queue<'a>,
    pub(crate) power: Power,
    pub(crate) failure: Option<Error>,
    /// Current line speed during vendor setup.
    pub(crate) baud: Baud,
    /// A wake byte received during setup is not answered yet.
    pub(crate) ack: bool,
    pub(crate) notes: Notes,
}
impl<'a> Controller<'a> {
    /// Validate buffers and timing without touching the line. RX holds
    /// a complete packet after its indicator. TX also holds the indicator.
    /// Command TX has its own internal slot.
    pub fn new(rx: &'a mut [u8], tx: &'a mut [u8], cfg: Config) -> Result<Self> {
        if rx.len() < 257 || tx.len() < 5 {
            return Err(Invalid::Buffers.into());
        }
        if cfg.line.baud == 0 {
            return Err(Invalid::Baud.into());
        }
        let t = cfg.timeouts;
        if cfg.retries.wake == 0
            || t.retransmit.is_zero()
            || ![t.output, t.command, t.speed, t.close, t.suspend]
                .into_iter()
                .all(Bound::is_paced)
        {
            return Err(Invalid::Policy.into());
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            id: None,
            info: None,
            rx: Decoder::new(rx, Protocol::H4)?,
            rx_more: false,
            queue: Queue::new(tx),
            power: Power::Plain,
            failure: None,
            baud: Baud::BOOT,
            ack: false,
            notes: Notes::default(),
        })
    }
    /// Current lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Detected identity during or after setup.
    #[must_use]
    pub const fn identity(&self) -> Option<Identity> {
        self.id
    }
    /// Host-facing setup result.
    #[must_use]
    pub const fn detected(&self) -> Option<Detected> {
        self.info
    }
    /// Latched serial fault, if any.
    #[must_use]
    pub const fn failure(&self) -> Option<Error> {
        self.failure
    }

    /// Configure an already powered controller using standard H:4.
    pub async fn start<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<Detected> {
        self.begin(h, Protocol::H4)?;
        let result = u
            .set_line(h, self.cfg.line)
            .await
            .map_err(serial)
            .map(|()| Detected {
                identity: Identity::Generic,
                address: None,
                quirks: Quirks::NONE,
                line: self.cfg.line,
            });
        self.finish(h, result)
    }
    /// Acknowledge an external device and serial link reset. An outstanding
    /// data token is returned once by [`Self::take_sent`] with an error.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.queue.cancel(bt_hci::XportError::Io);
        self.rx.reset(Protocol::H4);
        self.rx_more = false;
        self.power = Power::Plain;
        self.failure = None;
        self.id = None;
        self.info = None;
        enter(h, &mut self.state, State::Stopped);
    }
    pub(crate) fn begin(&mut self, h: &(impl Diag + ?Sized), protocol: Protocol) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.rx.reset(protocol);
        self.baud = Baud::BOOT;
        self.ack = false;
        self.notes = Notes::default();
        enter(h, &mut self.state, State::Probing);
        Ok(())
    }
    pub(crate) fn identified(
        &mut self,
        h: &(impl Diag + ?Sized),
        id: Result<Identity>,
    ) -> Result<()> {
        match id {
            Ok(v) => {
                self.id = Some(v);
                enter(h, &mut self.state, State::Identified);
                Ok(())
            }
            Err(e) => {
                self.failed(h, e);
                Err(e)
            }
        }
    }
    pub(crate) fn failed(&mut self, h: &(impl Diag + ?Sized), error: Error) {
        self.failure = Some(error);
        enter(h, &mut self.state, State::Failed);
    }
    pub(crate) fn finish(
        &mut self,
        h: &(impl Diag + ?Sized),
        result: Result<Detected>,
    ) -> Result<Detected> {
        match result {
            Ok(info) => {
                self.id = Some(info.identity);
                self.info = Some(info);
                enter(h, &mut self.state, State::Ready);
            }
            Err(e) => self.failed(h, e),
        }
        result
    }
    /// Pull at most one frame, using direct FIFO reads into the current
    /// indicator, header and body. A split phase resumes on the next call.
    pub(crate) fn receive<U: Uart + ?Sized>(&mut self, u: &mut U) -> Result<Option<Frame>> {
        for _ in 0..3 {
            let n = u.read(self.rx.slot()).map_err(serial)?;
            self.rx_more = n != 0;
            if n == 0 {
                return Ok(None);
            }
            if let Some(frame) = self.rx.advance(n)? {
                return Ok(Some(frame));
            }
        }
        Ok(None)
    }
    /// Pull at most one frame during setup. A radio with a peripheral core
    /// may use in-band wake at any time, so its wake bytes are answered.
    pub(crate) fn poll<U: Uart + ?Sized>(&mut self, u: &mut U) -> Result<Option<Frame>> {
        let frame = self.receive(u)?;
        if self.rx.protocol() == Protocol::Peripheral {
            match frame {
                Some(Frame::Ibs(Signal::Wake)) => self.ack = true,
                Some(frame) => self.note(frame),
                None => {}
            }
        }
        if self.ack && u.write(&[Signal::Ack as u8]).map_err(serial)? != 0 {
            self.ack = false;
        }
        Ok(frame)
    }
    /// Keep the content of a peripheral event.
    pub(crate) fn note(&mut self, frame: Frame) {
        let event = self.rx.peripheral(frame).and_then(peri::Event::parse);
        let notes = &mut self.notes;
        match event {
            Some(peri::Event::Complete { id, status, .. }) => notes.done = Some((id, status)),
            Some(peri::Event::Status { status, opcode }) if status != 0 => {
                notes.refused = Some((opcode, status));
            }
            Some(peri::Event::Activated { subsystem, on })
                if subsystem == Subsystem::Bluetooth as u8 =>
            {
                notes.active = Some(on);
            }
            Some(peri::Event::Patched { status, subsystem }) => match subsystem {
                0 => notes.patched[0] = Some(status),
                3 => notes.patched[1] = Some(status),
                _ => {}
            },
            _ => {}
        }
    }
    /// Read and drop what the peer still sends, until it has been silent
    /// for a while.
    pub(crate) async fn quiesce<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<()> {
        let (quiet, bound) = (self.cfg.timeouts.quiet, self.cfg.timeouts.output);
        let mut last = h.now();
        wait::until(
            h,
            Wait::Speed,
            bound.with_limit(quiet + bound.limit),
            || {
                let more = match self.poll(u) {
                    Ok(frame) => frame.is_some() || self.rx_more,
                    Err(e) => return Some(Err(e)),
                };
                let now = h.now();
                if more {
                    last = now;
                }
                (now.since(last) >= quiet).then_some(Ok(()))
            },
        )
        .await?
    }
    pub(crate) async fn emit<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        op: Opcode,
        prefix: &[u8],
        data: &[u8],
    ) -> Result<()> {
        let n = prefix
            .len()
            .checked_add(data.len())
            .and_then(|n| u8::try_from(n).ok())
            .ok_or(Invalid::Frame)?;
        let out = &mut self.queue.command[..4 + usize::from(n)];
        out[0] = PacketType::Command as u8;
        out[1..4].copy_from_slice(
            &CommandHeader {
                opcode: op,
                plen: n,
            }
            .to_bytes(),
        );
        out[4..4 + prefix.len()].copy_from_slice(prefix);
        out[4 + prefix.len()..].copy_from_slice(data);
        output(u, h, out, self.cfg.timeouts.output).await
    }
    pub(crate) async fn response<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        expected: Reply,
    ) -> Result<&[u8]> {
        let (label, bound) = match expected {
            Reply::Complete(_) | Reply::Edl(_) => (Wait::Command, self.cfg.timeouts.command),
            Reply::Vendor(_) => (Wait::Vendor, self.cfg.timeouts.command),
            Reply::Speed => (Wait::Speed, self.cfg.timeouts.speed),
        };
        let (frame, start) = wait::until(h, label, bound, || match self.check_reply(u, expected) {
            Ok(None) => None,
            Ok(Some(reply)) => Some(Ok(reply)),
            Err(e) => Some(Err(e)),
        })
        .await??;
        let packet = self.rx.packet(frame).ok_or(Fault::Reply)?;
        packet.bytes.get(start..).ok_or_else(|| Fault::Reply.into())
    }
    fn check_reply<U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        expected: Reply,
    ) -> Result<Option<(Frame, usize)>> {
        let Some(frame) = self.poll(u)? else {
            return Ok(None);
        };
        let Some(p) = self.rx.packet(frame) else {
            return Ok(None);
        };
        if p.kind != PacketType::Event {
            return Err(Fault::Reply.into());
        }
        let event = Event::parse(p.bytes).map_err(|_| Fault::Reply)?;
        match event {
            Event::HardwareError { code } => Err(Fault::Hardware(code).into()),
            Event::CmdStatus { opcode, status, .. }
                if expected.opcode() == opcode && status != 0 =>
            {
                Err(Fault::Status(status).into())
            }
            Event::CmdComplete { opcode, params, .. } if expected.opcode() == opcode => {
                let status = *params.first().ok_or(Fault::Reply)?;
                if status != 0 {
                    return Err(Fault::Status(status).into());
                }
                Ok(match expected {
                    Reply::Complete(_) => Some((frame, 5)),
                    // Answers of one opcode differ in the echoed request.
                    Reply::Edl(request) => {
                        let echo = *params.get(1).ok_or(Fault::Reply)?;
                        (echo == request).then_some((frame, 5))
                    }
                    Reply::Vendor(_) | Reply::Speed => None,
                })
            }
            Event::Other { code: 0xff, .. }
                if matches!(expected, Reply::Vendor(_) | Reply::Speed) =>
            {
                Ok(Some((frame, 2)))
            }
            _ => Ok(None),
        }
    }
    pub(crate) async fn command<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        op: Opcode,
        params: &[u8],
    ) -> Result<&[u8]> {
        self.emit(u, h, op, &[], params).await?;
        self.response(u, h, Reply::Complete(op)).await
    }
    pub(crate) async fn address<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<BdAddr> {
        let reply = self.command(u, h, Opcode::READ_BD_ADDR, &[]).await?;
        let (_, addr) = rp::bd_addr(reply)
            .filter(|_| reply.len() == 7)
            .ok_or(Fault::Reply)?;
        Ok(addr)
    }
}

#[derive(Clone, Copy)]
pub(crate) enum Reply {
    Complete(Opcode),
    Vendor(Opcode),
    Speed,
    Edl(u8),
}
impl Reply {
    const fn opcode(self) -> Opcode {
        match self {
            Self::Complete(op) | Self::Vendor(op) => op,
            Self::Speed => Opcode(0xfc48),
            Self::Edl(_) => crate::qca::EDL,
        }
    }
}
pub(crate) async fn output<U: Uart + ?Sized, H: Sleep + Diag + ?Sized>(
    u: &mut U,
    h: &H,
    bytes: &[u8],
    bound: Bound,
) -> Result<()> {
    let mut t = uart::Transfer::write(bytes);
    wait::until(h, Wait::Output, bound, || match t.poll(u) {
        Ok(false) => None,
        Ok(true) => Some(Ok(())),
        Err(uart::Error::Gone) => Some(Err(Error::Gone)),
        Err(uart::Error::Device(uart::Fault::Count)) => Some(Err(Fault::Count.into())),
        Err(uart::Error::Device(uart::Fault::Port(kind))) => Some(Err(Fault::Serial(kind).into())),
        Err(e) => Some(Err(serial(e))),
    })
    .await?
}
pub(crate) async fn drain<U: Uart + ?Sized, H: Sleep + Diag + ?Sized>(
    u: &mut U,
    h: &H,
    bound: Bound,
) -> Result<()> {
    wait::until(h, Wait::Drain, bound, || match u.tx_idle() {
        Ok(false) => None,
        Ok(true) => Some(Ok(())),
        Err(e) => Some(Err(serial(e))),
    })
    .await?
}
