//! The PS/2 device protocol: `drivers/input/serio/libps2.c` without the
//! wait queues.
//!
//! A PS/2 device acknowledges every byte it is sent (`0xfa`), may ask for
//! a resend (`0xfe`), and answers some commands with result bytes. Linux
//! keeps that state in `struct ps2dev` and drives it from the serio
//! interrupt (`ps2_interrupt`) and the sleeping command path
//! (`__ps2_command`). Here [`Ps2Dev`] is the state, [`Ps2Dev::receive`] is
//! the interrupt half (sync, one byte), and [`command`] / [`sendbyte`] are
//! the command half: `async fn`s that write through a [`Ps2Port`], poll it
//! for the device's bytes and yield only through `Sleep::sleep`, bounded by
//! the [`Config`]'s [`Timeouts`](crate::ctrl::Timeouts) and [`Retries`](crate::ctrl::Retries).

use core::future::Future;
use core::time::Duration;

use hw::{Bound, Diag, Sleep, Timeout, log, wait};

use crate::ctrl::Config;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::wire::Cmd;
use crate::wire::cmd::{is_keyboard_id, ret};

/// `SERIO_TIMEOUT` / `SERIO_PARITY`: the controller's verdict on a byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct RxFlags {
    /// The controller timed out receiving it (`I8042_STR_TIMEOUT`).
    pub timeout: bool,
    /// Parity error (`I8042_STR_PARITY`).
    pub parity: bool,
}

impl RxFlags {
    /// A clean byte.
    pub const NONE: Self = Self {
        timeout: false,
        parity: false,
    };
    /// Any error bit set?
    #[inline(always)]
    #[must_use]
    pub const fn is_error(self) -> bool {
        self.timeout || self.parity
    }
}

/// A byte from a device with the controller's flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxByte {
    /// The byte.
    pub data: u8,
    /// The flags.
    pub flags: RxFlags,
}

/// A serio port a PS/2 device hangs off: a byte sink and a polled byte
/// source. `Controller::kbd_port` / `aux_port` implement it; so can any
/// caller with its own routing.
pub trait Ps2Port<H: Sleep + Diag> {
    /// Send `byte` to the device (`serio_write`).
    fn write(&mut self, hal: &H, byte: u8) -> impl Future<Output = Result<()>>;
    /// The next byte from the device, if one is waiting. Never waits.
    /// [`Error::Gone`] when the port's controller no longer answers (its
    /// status reads all ones), so an exchange stops at once instead of
    /// waiting out its bound for bytes that cannot come.
    fn read(&mut self) -> Result<Option<RxByte>>;
}

/// `enum ps2_disposition`: what the protocol layer says about a byte
/// before the PS/2 state machine sees it (`pre_receive_handler`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Disposition {
    /// Process normally.
    Process,
    /// Skip the byte.
    Ignore,
    /// Abort the command in progress (`ps2_cleanup`).
    Error,
}

/// A device-protocol layer (keyboard or mouse) as the PS/2 state machine
/// sees it: the pre-receive check and the handler for bytes that are not
/// part of a command exchange.
pub trait Ps2Protocol {
    /// `pre_receive_handler`.
    fn pre_receive(&self, flags: RxFlags) -> Disposition;
    /// `receive_handler`: a byte that belongs to the protocol (a scancode,
    /// a mouse packet byte), arriving while a command is in progress and
    /// so not deliverable to the caller's event loop. Implementations keep
    /// their decoder state consistent and otherwise drop it.
    fn receive(&mut self, data: u8);
}

/// What a command exchange expects after the current byte's ACK.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub enum Expect {
    /// No response bytes.
    #[default]
    Nothing,
    /// Response bytes, none received yet (`PS2_FLAG_CMD | PS2_FLAG_CMD1`).
    First,
    /// The rest of the response (`PS2_FLAG_CMD`).
    Rest,
}

/// Where one device's command exchange stands: the `PS2_FLAG_ACK`,
/// `PS2_FLAG_CMD` and `PS2_FLAG_CMD1` bits of Linux's `ps2dev->flags` as
/// one value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub enum Ps2State {
    /// No exchange: bytes belong to the protocol layer.
    #[default]
    Idle,
    /// A byte was sent and its ACK is awaited (`PS2_FLAG_ACK`); `then` is
    /// what follows it.
    Ack {
        /// The response phase after the ACK.
        then: Expect,
    },
    /// Collecting response bytes (`PS2_FLAG_CMD`); `first` while none has
    /// arrived (`PS2_FLAG_CMD1`).
    Response {
        /// No response byte has arrived yet.
        first: bool,
    },
}

impl Ps2State {
    /// The response phase this state is in or leads to.
    #[inline(always)]
    #[must_use]
    pub const fn expect(self) -> Expect {
        match self {
            Self::Idle => Expect::Nothing,
            Self::Ack { then } => then,
            Self::Response { first: true } => Expect::First,
            Self::Response { first: false } => Expect::Rest,
        }
    }
    /// The state that collects `e` (no ACK pending).
    #[inline(always)]
    #[must_use]
    pub const fn collecting(e: Expect) -> Self {
        match e {
            Expect::Nothing => Self::Idle,
            Expect::First => Self::Response { first: true },
            Expect::Rest => Self::Response { first: false },
        }
    }
}

/// How unexpected bytes are treated while an ACK is awaited, for the
/// whole command (`PS2_FLAG_WAITID`, `PS2_FLAG_PASS_NOACK`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub enum AckMode {
    /// Unexpected bytes are skipped.
    #[default]
    Plain,
    /// "Some mice do not ACK the "get ID" command": `0x00`, `0x03`,
    /// `0x04` stand in for the ACK and are the first id byte.
    WaitId,
    /// `SETLEDS`/`SETREP`: an unexpected byte (a key arriving meanwhile)
    /// is handed to the protocol layer.
    PassNoAck,
}

/// The answer to the last byte sent (`ps2dev->nak`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub enum Reply {
    /// Nothing yet, or the exchange was aborted (`nak = 1`).
    #[default]
    Pending,
    /// `PS2_RET_ACK` (or a WAITID id).
    Ack,
    /// `PS2_RET_NAK`: resend.
    Nak,
    /// `PS2_RET_ERR` after a NAK.
    Err,
}

/// `struct ps2dev`: the command-exchange state of one device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ps2Dev {
    state: Ps2State,
    mode: AckMode,
    /// The previous attempt was NAKed (`PS2_FLAG_NAK`): an `0xfc` now is
    /// the device giving up.
    resend: bool,
    reply: Reply,
    cmdbuf: [u8; 8],
    cmdcnt: u8,
}

impl Ps2Dev {
    /// Idle.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: Ps2State::Idle,
            mode: AckMode::Plain,
            resend: false,
            reply: Reply::Pending,
            cmdbuf: [0; 8],
            cmdcnt: 0,
        }
    }
    /// Where the exchange stands.
    #[inline(always)]
    #[must_use]
    pub const fn state(&self) -> Ps2State {
        self.state
    }
    /// Is a command exchange in progress (waiting for an ACK or a response)?
    #[inline(always)]
    #[must_use]
    pub const fn busy(&self) -> bool {
        !matches!(self.state, Ps2State::Idle)
    }
    /// A device in an arbitrary exchange state, for the proof harnesses.
    #[cfg(kani)]
    pub(crate) const fn from_parts(
        state: Ps2State,
        mode: AckMode,
        resend: bool,
        cmdcnt: u8,
    ) -> Self {
        Self {
            state,
            mode,
            resend,
            reply: Reply::Pending,
            cmdbuf: [0; 8],
            cmdcnt,
        }
    }
    /// Response bytes still expected.
    #[cfg(kani)]
    pub(crate) const fn cmdcnt(&self) -> u8 {
        self.cmdcnt
    }
    /// `ps2dev->flags = 0`: no exchange, no pending NAK.
    fn clear(&mut self) {
        self.state = Ps2State::Idle;
        self.mode = AckMode::Plain;
        self.resend = false;
    }
    /// Reset the exchange state (`psmouse_set_state` does `ps2dev.flags = 0`).
    pub fn reset(&mut self) {
        self.clear();
        self.cmdcnt = 0;
    }

    /// `ps2_interrupt`: feed one received byte. Returns the byte when it
    /// is not part of a command exchange and the protocol layer should see
    /// it (Linux calls `receive_handler`); `None` when consumed as an
    /// ACK/NAK/response, ignored, or dropped after an error.
    #[inline]
    pub fn receive(&mut self, b: RxByte, disp: Disposition) -> Option<u8> {
        match disp {
            Disposition::Error => {
                self.cleanup();
                None
            }
            Disposition::Ignore => None,
            Disposition::Process => match self.state {
                Ps2State::Ack { then } => self.handle_ack(then, b.data),
                Ps2State::Response { .. } => {
                    self.handle_response(b.data);
                    None
                }
                Ps2State::Idle => Some(b.data),
            },
        }
    }

    /// `ps2_handle_response`.
    fn handle_response(&mut self, data: u8) {
        if self.cmdcnt != 0 {
            self.cmdcnt -= 1;
            self.cmdbuf[usize::from(self.cmdcnt & 7)] = data;
        }
        if let Ps2State::Response { .. } = self.state {
            self.state = if self.cmdcnt == 0 {
                Ps2State::Idle
            } else {
                Ps2State::Response { first: false }
            };
        }
    }

    /// `ps2_handle_ack`, including the "mice which don't ACK the Get ID
    /// command" workaround and the pass-through of unexpected data for
    /// `PS2_FLAG_PASS_NOACK` commands (returned to the caller).
    fn handle_ack(&mut self, then: Expect, data: u8) -> Option<u8> {
        match data {
            ret::ACK => self.reply = Reply::Ack,
            ret::NAK => {
                self.resend = true;
                self.reply = Reply::Nak;
            }
            ret::ERR if self.resend => {
                self.resend = false;
                self.reply = Reply::Err;
            }
            0x00 | 0x03 | 0x04 if self.mode == AckMode::WaitId => self.reply = Reply::Ack,
            _ => {
                // Unexpected while waiting for an ACK: the device may still
                // be delivering data. Not an error; keep waiting.
                let pass = self.mode == AckMode::PassNoAck;
                self.mode = AckMode::Plain;
                return pass.then_some(data);
            }
        }
        if self.reply == Reply::Ack {
            self.resend = false;
        }
        self.state = Ps2State::collecting(then);
        if self.reply == Reply::Ack && data != ret::ACK {
            self.handle_response(data);
        }
        None
    }

    /// `ps2_cleanup`: after a communication error, reset everything but
    /// the last NAK and fail a pending ACK wait.
    fn cleanup(&mut self) {
        if let Ps2State::Ack { .. } = self.state {
            self.reply = Reply::Pending;
        }
        self.state = Ps2State::Idle;
        self.mode = AckMode::Plain;
    }
}

/// Pump bytes from `port` through `dev` until `done(dev)` or `bound`.
/// Returns how much of the bound was left (zero on timeout); a timeout is
/// reported by the caller from what `dev` holds. [`Error::Gone`] as soon
/// as the port reports its controller gone.
async fn pump<H: Sleep + Diag, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    what: Wait,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    bound: Bound,
    done: impl Fn(&Ps2Dev) -> bool,
) -> Result<Duration> {
    let t0 = hal.now();
    let r = wait::until(hal, what, bound, || {
        loop {
            let b = match port.read() {
                Ok(Some(b)) => b,
                Ok(None) => break,
                Err(e) => return Some(Err(e)),
            };
            let disp = proto.pre_receive(b.flags);
            if let Some(data) = dev.receive(b, disp) {
                proto.receive(data);
            }
            if done(dev) {
                return Some(Ok(()));
            }
        }
        done(dev).then_some(Ok(()))
    })
    .await;
    match r {
        Ok(Ok(())) => Ok(bound.limit.saturating_sub(hal.now().since(t0))),
        Ok(Err(e)) => Err(e),
        Err(_) => Ok(Duration::ZERO),
    }
}

/// `ps2_do_sendbyte`: send `byte`, wait `ack` for its ACK, retrying a
/// NAK up to `attempts` times.
#[allow(clippy::too_many_arguments)]
async fn do_sendbyte<H: Sleep + Diag, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    byte: u8,
    ack: Bound,
    attempts: u32,
) -> Result<()> {
    let mut attempt = 0;
    let then = dev.state.expect();
    loop {
        dev.reply = Reply::Pending;
        dev.state = Ps2State::Ack { then };
        if let Err(e) = port.write(hal, byte).await {
            log!(hal, Debug, "failed to write {byte:#04x}: {e}");
            dev.state = Ps2State::collecting(then);
            return Err(e);
        }
        let what = Wait::Ack { byte };
        if let Err(e) = pump(hal, what, port, dev, proto, ack, |d| {
            !matches!(d.state, Ps2State::Ack { .. })
        })
        .await
        {
            dev.state = Ps2State::collecting(then);
            return Err(e);
        }
        attempt += 1;
        if dev.reply != Reply::Nak || attempt >= attempts {
            break;
        }
    }
    if let Ps2State::Ack { then } = dev.state {
        dev.state = Ps2State::collecting(then);
    }
    let r = match dev.reply {
        Reply::Ack => Ok(()),
        Reply::Nak => Err(Fault::Nak.into()),
        Reply::Err => Err(Fault::DeviceError.into()),
        Reply::Pending => Err(Error::Timeout {
            waiting_for: Wait::Ack { byte },
            timeout: Timeout::new(ack.limit),
        }),
    };
    if r.is_err() || attempt > 1 {
        log!(
            hal,
            Debug,
            "{byte:#04x} - {r:?} ({:?}), attempt {attempt}",
            dev.reply
        );
    }
    r
}

/// `ps2_sendbyte`: one byte, one attempt, `timeout` for the ACK (polled
/// at the configured PS/2 rate).
pub async fn sendbyte<H: Sleep + Diag, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    cfg: &Config,
    byte: u8,
    timeout: Duration,
) -> Result<()> {
    let ack = cfg.timeouts.ps2_sendbyte.with_limit(timeout);
    do_sendbyte(hal, port, dev, proto, byte, ack, 1).await
}

/// `ps2_drain`: wait up to `timeout` for `maxbytes` bytes and discard them.
pub async fn drain<H: Sleep + Diag, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    cfg: &Config,
    maxbytes: u8,
    timeout: Duration,
) {
    // linux: `ps2dev->flags = PS2_FLAG_CMD` (everything else cleared).
    dev.clear();
    dev.state = Ps2State::Response { first: false };
    dev.cmdcnt = maxbytes.min(8);
    let bound = cfg.timeouts.ps2_command.with_limit(timeout);
    // A controller gone mid-drain ends it; the next command reports it.
    let _ = pump(hal, Wait::Drain, port, dev, proto, bound, |d| {
        d.state.expect() == Expect::Nothing
    })
    .await;
    dev.reset();
}

/// `ps2_adjust_timeout`: once the first response byte is in, how much
/// longer to wait for the rest.
fn adjust_timeout(dev: &mut Ps2Dev, cmd: Cmd, remaining: Duration, cfg: &Config) -> Duration {
    match cmd {
        Cmd::PS2_RESET_BAT => remaining.min(cfg.timeouts.ps2_reset_tail),
        Cmd::PS2_GETID => {
            let mut timeout = remaining;
            // "Microsoft Natural Elite keyboard responds to the GET ID
            // command as it were a mouse, with a single byte. Fail the
            // command so atkbd will use alternative probe to detect it."
            if dev.cmdbuf[1] == ret::BAT {
                dev.clear();
                timeout = Duration::ZERO;
            }
            // "If device behind the port is not a keyboard there won't be
            // 2nd byte of ID response."
            if !is_keyboard_id(dev.cmdbuf[1]) {
                dev.reset();
                timeout = Duration::ZERO;
            }
            timeout
        }
        _ => remaining,
    }
}

/// `__ps2_command`: send `cmd`'s opcode and `cmd.params()` bytes of
/// `param`, each acknowledged ([`Retries::ps2_send_attempts`] attempts
/// per byte), then collect `cmd.results()` bytes into `param`, with
/// Linux's special cases for `RESET_BAT` (longer waits, a mouse's one-byte
/// answer accepted) and `GETID` (unacknowledged mouse ids, single-byte
/// ids).
///
/// [`Retries::ps2_send_attempts`]: crate::ctrl::Retries::ps2_send_attempts
pub async fn command<H: Sleep + Diag, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    cfg: &Config,
    cmd: Cmd,
    param: &mut [u8],
) -> Result<()> {
    let send = cmd.params();
    let receive = cmd.results();
    if receive > dev.cmdbuf.len() {
        return Err(Invalid::TooManyResults(receive).into());
    }
    let need = send.max(receive);
    if param.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: param.len(),
        }
        .into());
    }

    dev.clear();
    dev.cmdcnt = receive as u8;
    dev.mode = match cmd {
        // "Some mice do not ACK the "get ID" command, prepare to handle this."
        Cmd::PS2_GETID => AckMode::WaitId,
        Cmd::PS2_SETLEDS | Cmd::PS2_EX_SETLEDS | Cmd::PS2_SETREP => AckMode::PassNoAck,
        _ => AckMode::Plain,
    };
    dev.state = if receive > 0 {
        for i in 0..receive {
            dev.cmdbuf[receive - 1 - i] = param[i];
        }
        Ps2State::Response { first: true }
    } else {
        Ps2State::Idle
    };

    let r = exchange(hal, port, dev, proto, cfg, cmd, param, send, receive).await;
    dev.clear();
    log!(
        hal,
        Debug,
        "ps2 {cmd} [{send} param] -> {r:?}, reply {:?}, {receive} result(s)",
        dev.reply
    );
    // "ps_command() handles resends itself, so do not leak -EAGAIN"
    r
}

#[allow(clippy::too_many_arguments)]
async fn exchange<H: Sleep + Diag, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    cfg: &Config,
    cmd: Cmd,
    param: &mut [u8],
    send: usize,
    receive: usize,
) -> Result<()> {
    let t = &cfg.timeouts;
    let attempts = cfg.retries.ps2_send_attempts;
    // "Some devices (Synaptics) perform the reset before ACKing the reset
    // command, and so it can take a long time before the ACK arrives."
    let ack = if cmd == Cmd::PS2_RESET_BAT {
        t.ps2_sendbyte_reset
    } else {
        t.ps2_sendbyte
    };
    do_sendbyte(hal, port, dev, proto, cmd.opcode(), ack, attempts).await?;
    for &b in &param[..send] {
        do_sendbyte(hal, port, dev, proto, b, t.ps2_sendbyte, attempts).await?;
    }

    // "The reset command takes a long time to execute."
    let bound = if cmd == Cmd::PS2_RESET_BAT {
        t.ps2_reset
    } else {
        t.ps2_command
    };
    let what = Wait::Response { cmd };
    let remaining = pump(hal, what, port, dev, proto, bound, |d| {
        d.state.expect() != Expect::First
    })
    .await?;
    if dev.cmdcnt != 0 && dev.state.expect() != Expect::First {
        let rest = bound.with_limit(adjust_timeout(dev, cmd, remaining, cfg));
        pump(hal, what, port, dev, proto, rest, |d| {
            d.state.expect() == Expect::Nothing
        })
        .await?;
    }

    for i in 0..receive {
        param[i] = dev.cmdbuf[receive - 1 - i];
    }
    if dev.cmdcnt != 0 && (cmd != Cmd::PS2_RESET_BAT || dev.cmdcnt != 1) {
        if dev.state.expect() == Expect::First {
            return Err(Error::Timeout {
                waiting_for: what,
                timeout: Timeout::new(bound.limit),
            });
        }
        return Err(Fault::ShortResponse {
            missing: dev.cmdcnt,
        }
        .into());
    }
    Ok(())
}

/// `ps2_sliced_command`: the "sliced" syntax advanced mice understand:
/// `SETSCALE11`, then `SETRES` with each 2-bit slice of `command`, high
/// bits first.
pub async fn sliced_command<H: Sleep + Diag, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    cfg: &Config,
    cmd: u8,
) -> Result<()> {
    command(hal, port, dev, proto, cfg, Cmd::PS2_SETSCALE11, &mut []).await?;
    for shift in [6u8, 4, 2, 0] {
        let mut d = [(cmd >> shift) & 3];
        command(hal, port, dev, proto, cfg, Cmd::PS2_SETRES, &mut d).await?;
    }
    Ok(())
}

/// A [`Ps2Protocol`] that accepts every byte and drops stray data; for
/// callers driving a raw port.
#[derive(Debug, Clone, Copy, Default)]
pub struct RawProtocol;

impl Ps2Protocol for RawProtocol {
    fn pre_receive(&self, _flags: RxFlags) -> Disposition {
        Disposition::Process
    }
    fn receive(&mut self, _data: u8) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::time::ms;

    fn rx(d: u8) -> RxByte {
        RxByte {
            data: d,
            flags: RxFlags::NONE,
        }
    }

    fn acking(mode: AckMode, then: Expect) -> Ps2Dev {
        Ps2Dev {
            state: Ps2State::Ack { then },
            mode,
            ..Ps2Dev::new()
        }
    }

    #[test]
    fn ack_nak_response_flow() {
        let mut d = Ps2Dev::new();
        // Idle: data passes through.
        assert_eq!(d.receive(rx(0x1c), Disposition::Process), Some(0x1c));
        // Waiting for ACK: ACK consumed.
        let mut d = acking(AckMode::Plain, Expect::Nothing);
        assert_eq!(d.receive(rx(ret::ACK), Disposition::Process), None);
        assert_eq!(d.reply, Reply::Ack);
        assert!(!d.busy());
        // NAK then ERR.
        let mut d = acking(AckMode::Plain, Expect::Nothing);
        assert_eq!(d.receive(rx(ret::NAK), Disposition::Process), None);
        assert_eq!(d.reply, Reply::Nak);
        assert!(d.resend);
        d.state = Ps2State::Ack {
            then: Expect::Nothing,
        };
        assert_eq!(d.receive(rx(ret::ERR), Disposition::Process), None);
        assert_eq!(d.reply, Reply::Err);
        // GETID without ACK: 0x00 is accepted as the id itself.
        let mut d = acking(AckMode::WaitId, Expect::First);
        d.cmdcnt = 2;
        assert_eq!(d.receive(rx(0x00), Disposition::Process), None);
        assert_eq!(d.reply, Reply::Ack);
        assert_eq!(d.cmdcnt, 1);
        assert_eq!(d.cmdbuf[1], 0);
        assert_eq!(d.state, Ps2State::Response { first: false });
        // Unexpected byte while waiting for ACK under PASS_NOACK is handed up.
        let mut d = acking(AckMode::PassNoAck, Expect::Nothing);
        assert_eq!(d.receive(rx(0x1c), Disposition::Process), Some(0x1c));
        assert_eq!(
            (d.state, d.mode),
            (
                Ps2State::Ack {
                    then: Expect::Nothing
                },
                AckMode::Plain
            )
        );
        // Error disposition fails the pending ACK.
        d.reply = Reply::Ack;
        assert_eq!(d.receive(rx(0), Disposition::Error), None);
        assert_eq!(d.reply, Reply::Pending);
        assert_eq!(d.state, Ps2State::Idle);
        assert_eq!(d.receive(rx(0), Disposition::Ignore), None);
    }

    #[test]
    fn adjust_timeout_rules() {
        let cfg = Config::LINUX;
        let mut d = Ps2Dev::new();
        assert_eq!(
            adjust_timeout(&mut d, Cmd::PS2_RESET_BAT, ms(3000), &cfg),
            cfg.timeouts.ps2_reset_tail
        );
        d.cmdbuf[1] = 0xab;
        d.cmdcnt = 1;
        d.state = Ps2State::Response { first: false };
        assert_eq!(
            adjust_timeout(&mut d, Cmd::PS2_GETID, ms(400), &cfg),
            ms(400)
        );
        d.cmdbuf[1] = 0x00;
        assert_eq!(
            adjust_timeout(&mut d, Cmd::PS2_GETID, ms(400), &cfg),
            Duration::ZERO
        );
        assert_eq!((d.state, d.cmdcnt), (Ps2State::Idle, 0));
        assert_eq!(
            adjust_timeout(&mut d, Cmd::ATKBD_ENABLE, ms(7), &cfg),
            ms(7)
        );
    }
}
