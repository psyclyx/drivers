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
//! for the device's bytes and yield only through `Hal::sleep`, bounded by
//! the controller's [`Timeouts`].

use core::future::Future;
use core::time::Duration;

use pure_hw::wait::wait_for;
use pure_hw::{Hal, Timeout, log};

use crate::ctrl::Timeouts;
use crate::error::{Error, Invalid, Result, Wait};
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
pub trait Ps2Port<H: Hal> {
    /// Send `byte` to the device (`serio_write`).
    fn write(&mut self, hal: &H, byte: u8) -> impl Future<Output = Result<()>>;
    /// The next byte from the device, if one is waiting. Never waits.
    fn read(&mut self, hal: &H) -> Option<RxByte>;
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

const FLAG_ACK: u8 = 1 << 0;
const FLAG_CMD: u8 = 1 << 1;
const FLAG_CMD1: u8 = 1 << 2;
const FLAG_WAITID: u8 = 1 << 3;
const FLAG_NAK: u8 = 1 << 4;
const FLAG_PASS_NOACK: u8 = 1 << 5;

/// `struct ps2dev`: the command-exchange state of one device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ps2Dev {
    flags: u8,
    cmdbuf: [u8; 8],
    cmdcnt: u8,
    nak: u8,
}

impl Ps2Dev {
    /// Idle.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            flags: 0,
            cmdbuf: [0; 8],
            cmdcnt: 0,
            nak: 0,
        }
    }
    /// Is a command exchange in progress (waiting for an ACK or a response)?
    #[inline(always)]
    #[must_use]
    pub const fn busy(&self) -> bool {
        self.flags & (FLAG_ACK | FLAG_CMD) != 0
    }
    /// Reset the exchange state (`psmouse_set_state` does `ps2dev.flags = 0`).
    pub fn reset(&mut self) {
        self.flags = 0;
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
            Disposition::Process => {
                if self.flags & FLAG_ACK != 0 {
                    self.handle_ack(b.data)
                } else if self.flags & FLAG_CMD != 0 {
                    self.handle_response(b.data);
                    None
                } else {
                    Some(b.data)
                }
            }
        }
    }

    /// `ps2_handle_response`.
    fn handle_response(&mut self, data: u8) {
        if self.cmdcnt != 0 {
            self.cmdcnt -= 1;
            self.cmdbuf[usize::from(self.cmdcnt)] = data;
        }
        if self.flags & FLAG_CMD1 != 0 {
            self.flags &= !FLAG_CMD1;
        }
        if self.cmdcnt == 0 {
            self.flags &= !FLAG_CMD;
        }
    }

    /// `ps2_handle_ack`, including the "mice which don't ACK the Get ID
    /// command" workaround and the pass-through of unexpected data for
    /// `PS2_FLAG_PASS_NOACK` commands (returned to the caller).
    fn handle_ack(&mut self, data: u8) -> Option<u8> {
        match data {
            ret::ACK => self.nak = 0,
            ret::NAK => {
                self.flags |= FLAG_NAK;
                self.nak = ret::NAK;
            }
            ret::ERR if self.flags & FLAG_NAK != 0 => {
                self.flags &= !FLAG_NAK;
                self.nak = ret::ERR;
            }
            0x00 | 0x03 | 0x04 if self.flags & FLAG_WAITID != 0 => self.nak = 0,
            _ => {
                // Unexpected while waiting for an ACK: the device may still
                // be delivering data. Not an error; keep waiting.
                let pass = self.flags & FLAG_PASS_NOACK != 0;
                self.flags &= !(FLAG_WAITID | FLAG_PASS_NOACK);
                return pass.then_some(data);
            }
        }
        if self.nak == 0 {
            self.flags &= !FLAG_NAK;
        }
        self.flags &= !FLAG_ACK;
        if self.nak == 0 && data != ret::ACK {
            self.handle_response(data);
        }
        None
    }

    /// `ps2_cleanup`: after a communication error, reset every flag but
    /// the last NAK and fail a pending ACK wait.
    fn cleanup(&mut self) {
        let old = self.flags;
        self.flags &= FLAG_NAK;
        if old & FLAG_ACK != 0 {
            self.nak = 1;
        }
    }
}

/// Pump bytes from `port` through `dev` until `done(dev)` or `timeout`.
/// Returns how much of `timeout` was left (zero on timeout).
async fn pump<H: Hal, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    t: &Timeouts,
    timeout: Duration,
    done: impl Fn(&Ps2Dev) -> bool,
) -> Duration {
    let t0 = hal.now();
    let r = wait_for(hal, timeout, t.ps2_poll, || {
        while let Some(b) = port.read(hal) {
            let disp = proto.pre_receive(b.flags);
            if let Some(data) = dev.receive(b, disp) {
                proto.receive(data);
            }
            if done(dev) {
                return Some(());
            }
        }
        done(dev).then_some(())
    })
    .await;
    match r {
        Ok(()) => timeout.saturating_sub(hal.now() - t0),
        Err(_) => Duration::ZERO,
    }
}

/// How [`do_sendbyte`] waits: `timeout` for each ACK, up to `attempts`
/// sends while the device NAKs (`ps2_do_sendbyte`'s `timeout` and
/// `max_attempts`).
#[derive(Clone, Copy)]
struct AckPolicy {
    timeout: Duration,
    attempts: u32,
}

/// `ps2_do_sendbyte`: send `byte`, wait `ack.timeout` for its ACK, retrying a
/// NAK up to `ack.attempts` times.
async fn do_sendbyte<H: Hal, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    t: &Timeouts,
    byte: u8,
    ack: AckPolicy,
) -> Result<()> {
    let mut attempt = 0;
    loop {
        dev.nak = 1;
        dev.flags |= FLAG_ACK;
        if let Err(e) = port.write(hal, byte).await {
            log!(hal, Debug, "i8042: failed to write {byte:#04x}: {e}");
            dev.flags &= !FLAG_ACK;
            return Err(e);
        }
        pump(hal, port, dev, proto, t, ack.timeout, |d| {
            d.flags & FLAG_ACK == 0
        })
        .await;
        attempt += 1;
        if dev.nak != ret::NAK || attempt >= ack.attempts {
            break;
        }
    }
    dev.flags &= !FLAG_ACK;
    let r = match dev.nak {
        0 => Ok(()),
        ret::NAK => Err(Error::Nak),
        ret::ERR => Err(Error::DeviceError),
        1 => Err(Error::timed_out(
            Wait::Ack { byte },
            Timeout { after: ack.timeout },
        )),
        other => Err(Error::UnexpectedReply { byte: other }),
    };
    if r.is_err() || attempt > 1 {
        log!(
            hal,
            Debug,
            "i8042: {byte:#04x} - {r:?} ({:#x}), attempt {attempt}",
            dev.nak
        );
    }
    r
}

/// `ps2_sendbyte`: one byte, one attempt, `timeout` for the ACK.
pub async fn sendbyte<H: Hal, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    t: &Timeouts,
    byte: u8,
    timeout: Duration,
) -> Result<()> {
    do_sendbyte(
        hal,
        port,
        dev,
        proto,
        t,
        byte,
        AckPolicy {
            timeout,
            attempts: 1,
        },
    )
    .await
}

/// `ps2_drain`: wait up to `timeout` for `maxbytes` bytes and discard them.
pub async fn drain<H: Hal, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    t: &Timeouts,
    maxbytes: u8,
    timeout: Duration,
) {
    dev.flags = FLAG_CMD;
    dev.cmdcnt = maxbytes.min(8);
    pump(hal, port, dev, proto, t, timeout, |d| {
        d.flags & FLAG_CMD == 0
    })
    .await;
    dev.flags = 0;
    dev.cmdcnt = 0;
}

/// `ps2_adjust_timeout`: once the first response byte is in, how much
/// longer to wait for the rest.
fn adjust_timeout(dev: &mut Ps2Dev, cmd: Cmd, remaining: Duration, t: &Timeouts) -> Duration {
    match cmd {
        Cmd::PS2_RESET_BAT => remaining.min(t.ps2_reset_tail),
        Cmd::PS2_GETID => {
            let mut timeout = remaining;
            // "Microsoft Natural Elite keyboard responds to the GET ID
            // command as it were a mouse, with a single byte. Fail the
            // command so atkbd will use alternative probe to detect it."
            if dev.cmdbuf[1] == ret::BAT {
                dev.flags = 0;
                timeout = Duration::ZERO;
            }
            // "If device behind the port is not a keyboard there won't be
            // 2nd byte of ID response."
            if !is_keyboard_id(dev.cmdbuf[1]) {
                dev.flags = 0;
                dev.cmdcnt = 0;
                timeout = Duration::ZERO;
            }
            timeout
        }
        _ => remaining,
    }
}

/// `__ps2_command`: send `cmd`'s opcode and `cmd.params()` bytes of
/// `param`, each acknowledged (two attempts per byte), then collect
/// `cmd.results()` bytes into `param`, with Linux's special cases for
/// `RESET_BAT` (longer waits, a mouse's one-byte answer accepted) and
/// `GETID` (unacknowledged mouse ids, single-byte ids).
pub async fn command<H: Hal, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    t: &Timeouts,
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

    dev.cmdcnt = receive as u8;
    dev.flags = match cmd {
        // "Some mice do not ACK the "get ID" command, prepare to handle this."
        Cmd::PS2_GETID => FLAG_WAITID,
        Cmd::PS2_SETLEDS | Cmd::PS2_EX_SETLEDS | Cmd::PS2_SETREP => FLAG_PASS_NOACK,
        _ => 0,
    };
    if receive > 0 {
        dev.flags |= FLAG_CMD | FLAG_CMD1;
        for i in 0..receive {
            dev.cmdbuf[receive - 1 - i] = param[i];
        }
    }

    let r = exchange(hal, port, dev, proto, t, cmd, param, send, receive).await;
    dev.flags = 0;
    log!(
        hal,
        Debug,
        "i8042: ps2 {:#04x} [{} param] -> {r:?}, nak {:#x}, {receive} result(s)",
        cmd.opcode(),
        send,
        dev.nak
    );
    // "ps_command() handles resends itself, so do not leak -EAGAIN"
    r
}

#[allow(clippy::too_many_arguments)]
async fn exchange<H: Hal, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    t: &Timeouts,
    cmd: Cmd,
    param: &mut [u8],
    send: usize,
    receive: usize,
) -> Result<()> {
    // "Some devices (Synaptics) perform the reset before ACKing the reset
    // command, and so it can take a long time before the ACK arrives."
    let ack_timeout = if cmd == Cmd::PS2_RESET_BAT {
        t.ps2_sendbyte_reset
    } else {
        t.ps2_sendbyte
    };
    let ack = AckPolicy {
        timeout: ack_timeout,
        attempts: 2,
    };
    do_sendbyte(hal, port, dev, proto, t, cmd.opcode(), ack).await?;
    let ack = AckPolicy {
        timeout: t.ps2_sendbyte,
        attempts: 2,
    };
    for &b in &param[..send] {
        do_sendbyte(hal, port, dev, proto, t, b, ack).await?;
    }

    // "The reset command takes a long time to execute."
    let timeout = if cmd == Cmd::PS2_RESET_BAT {
        t.ps2_reset
    } else {
        t.ps2_command
    };
    let remaining = pump(hal, port, dev, proto, t, timeout, |d| {
        d.flags & FLAG_CMD1 == 0
    })
    .await;
    if dev.cmdcnt != 0 && dev.flags & FLAG_CMD1 == 0 {
        let timeout = adjust_timeout(dev, cmd, remaining, t);
        pump(hal, port, dev, proto, t, timeout, |d| {
            d.flags & FLAG_CMD == 0
        })
        .await;
    }

    for i in 0..receive {
        param[i] = dev.cmdbuf[receive - 1 - i];
    }
    if dev.cmdcnt != 0 && (cmd != Cmd::PS2_RESET_BAT || dev.cmdcnt != 1) {
        if dev.flags & FLAG_CMD1 != 0 {
            return Err(Error::timed_out(
                Wait::Response { cmd },
                Timeout { after: timeout },
            ));
        }
        return Err(Error::ShortResponse {
            missing: dev.cmdcnt,
        });
    }
    Ok(())
}

/// `ps2_sliced_command`: the "sliced" syntax advanced mice understand:
/// `SETSCALE11`, then `SETRES` with each 2-bit slice of `command`, high
/// bits first.
pub async fn sliced_command<H: Hal, P: Ps2Port<H>, D: Ps2Protocol + ?Sized>(
    hal: &H,
    port: &mut P,
    dev: &mut Ps2Dev,
    proto: &mut D,
    t: &Timeouts,
    cmd: u8,
) -> Result<()> {
    command(hal, port, dev, proto, t, Cmd::PS2_SETSCALE11, &mut []).await?;
    for shift in [6u8, 4, 2, 0] {
        let mut d = [(cmd >> shift) & 3];
        command(hal, port, dev, proto, t, Cmd::PS2_SETRES, &mut d).await?;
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

    fn rx(d: u8) -> RxByte {
        RxByte {
            data: d,
            flags: RxFlags::NONE,
        }
    }

    #[test]
    fn ack_nak_response_flow() {
        let mut d = Ps2Dev::new();
        // Idle: data passes through.
        assert_eq!(d.receive(rx(0x1c), Disposition::Process), Some(0x1c));
        // Waiting for ACK: ACK consumed.
        d.flags = FLAG_ACK;
        d.nak = 1;
        assert_eq!(d.receive(rx(ret::ACK), Disposition::Process), None);
        assert_eq!(d.nak, 0);
        assert!(!d.busy());
        // NAK then ERR.
        d.flags = FLAG_ACK;
        d.nak = 1;
        assert_eq!(d.receive(rx(ret::NAK), Disposition::Process), None);
        assert_eq!(d.nak, ret::NAK);
        d.flags |= FLAG_ACK;
        assert_eq!(d.receive(rx(ret::ERR), Disposition::Process), None);
        assert_eq!(d.nak, ret::ERR);
        // GETID without ACK: 0x00 is accepted as the id itself.
        d.flags = FLAG_ACK | FLAG_WAITID | FLAG_CMD | FLAG_CMD1;
        d.cmdcnt = 2;
        d.nak = 1;
        assert_eq!(d.receive(rx(0x00), Disposition::Process), None);
        assert_eq!(d.nak, 0);
        assert_eq!(d.cmdcnt, 1);
        assert_eq!(d.cmdbuf[1], 0);
        assert_eq!(d.flags & FLAG_CMD1, 0);
        // Unexpected byte while waiting for ACK under PASS_NOACK is handed up.
        d.flags = FLAG_ACK | FLAG_PASS_NOACK;
        d.nak = 1;
        assert_eq!(d.receive(rx(0x1c), Disposition::Process), Some(0x1c));
        assert_eq!(d.flags, FLAG_ACK);
        // Error disposition fails the pending ACK.
        assert_eq!(d.receive(rx(0), Disposition::Error), None);
        assert_eq!(d.nak, 1);
        assert_eq!(d.flags & FLAG_ACK, 0);
        assert_eq!(d.receive(rx(0), Disposition::Ignore), None);
    }

    #[test]
    fn adjust_timeout_rules() {
        let t = Timeouts::LINUX;
        let mut d = Ps2Dev::new();
        assert_eq!(
            adjust_timeout(&mut d, Cmd::PS2_RESET_BAT, Duration::from_secs(3), &t),
            t.ps2_reset_tail
        );
        d.cmdbuf[1] = 0xab;
        d.cmdcnt = 1;
        d.flags = FLAG_CMD;
        assert_eq!(
            adjust_timeout(&mut d, Cmd::PS2_GETID, Duration::from_millis(400), &t),
            Duration::from_millis(400)
        );
        d.cmdbuf[1] = 0x00;
        assert_eq!(
            adjust_timeout(&mut d, Cmd::PS2_GETID, Duration::from_millis(400), &t),
            Duration::ZERO
        );
        assert_eq!((d.flags, d.cmdcnt), (0, 0));
        assert_eq!(
            adjust_timeout(&mut d, Cmd::ATKBD_ENABLE, Duration::from_millis(7), &t),
            Duration::from_millis(7)
        );
    }
}
