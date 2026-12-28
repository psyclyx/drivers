//! The port to the hypervisor. linux: arch/arm64/include/asm/gunyah/hcall.h
//! and include/linux/gunyah/gh_errno.h.
use crate::{Error, Fault, Result, Unsupported};
use core::fmt;

/// `hvc` with a function number as its immediate. Arguments go to `x0` and
/// up, with zero in the rest up to `x7`. Results come back from `x0` on.
pub trait Hypervisor {
    /// A call with numbers only.
    fn call(&self, function: u16, args: [u64; 4]) -> [u64; 4];
    /// Send a message: capability, length, address and flags. Returns `x0`
    /// and `x1`.
    fn send(&self, function: u16, capability: u64, data: &[u8], flags: u64) -> [u64; 2];
    /// Receive a message: capability, address and length. Returns `x0` to
    /// `x2`.
    fn receive(&self, function: u16, capability: u64, data: &mut [u8]) -> [u64; 3];
}
impl<H: Hypervisor + ?Sized> Hypervisor for &H {
    fn call(&self, function: u16, args: [u64; 4]) -> [u64; 4] {
        (**self).call(function, args)
    }
    fn send(&self, function: u16, capability: u64, data: &[u8], flags: u64) -> [u64; 2] {
        (**self).send(function, capability, data, flags)
    }
    fn receive(&self, function: u16, capability: u64, data: &mut [u8]) -> [u64; 3] {
        (**self).receive(function, capability, data)
    }
}
pub(crate) const IDENTIFY: u16 = 0x6000;
pub(crate) const BELL_SEND: u16 = 0x6012;
pub(crate) const BELL_RECEIVE: u16 = 0x6013;
pub(crate) const BELL_RESET: u16 = 0x6014;
pub(crate) const BELL_MASK: u16 = 0x6015;
pub(crate) const QUEUE_SEND: u16 = 0x601b;
pub(crate) const QUEUE_RECEIVE: u16 = 0x601c;
pub(crate) const QUEUE_FLUSH: u16 = 0x601d;
pub(crate) const QUEUE_CONFIGURE_SEND: u16 = 0x601f;
pub(crate) const QUEUE_CONFIGURE_RECEIVE: u16 = 0x6020;

/// Why the hypervisor refused a call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Code {
    /// Try again.
    Retry,
    /// Bad argument.
    Argument,
    /// Bad size.
    Size,
    /// Bad alignment.
    Alignment,
    /// Out of memory.
    Memory,
    /// Bad address.
    Address,
    /// Not allowed.
    Denied,
    /// The object is busy.
    Busy,
    /// The object is idle.
    Idle,
    /// The interrupt is bound already, or not bound.
    Interrupt,
    /// No object with this number, or no right to do this with it.
    Capability,
    /// The queue has no message.
    Empty,
    /// The queue has no room.
    Full,
    /// Another code.
    Other(i32),
}
impl fmt::Display for Code {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Retry => "retry",
            Self::Argument => "invalid argument",
            Self::Size => "invalid size",
            Self::Alignment => "invalid alignment",
            Self::Memory => "out of memory",
            Self::Address => "invalid address",
            Self::Denied => "denied",
            Self::Busy => "busy",
            Self::Idle => "idle",
            Self::Interrupt => "wrong interrupt binding",
            Self::Capability => "invalid capability",
            Self::Empty => "queue empty",
            Self::Full => "queue full",
            Self::Other(v) => return write!(f, "code {v}"),
        })
    }
}
/// Decode `x0`. A revoked capability means that the other machine is gone.
pub(crate) const fn check(x0: u64) -> Result<()> {
    let code = match (x0 as u32).cast_signed() {
        0 => return Ok(()),
        -1 => return Err(Error::Unsupported(Unsupported::Call)),
        51 => return Err(Error::Gone),
        -2 => Code::Retry,
        1 => Code::Argument,
        2 => Code::Size,
        3 => Code::Alignment,
        10 => Code::Memory,
        20..=22 => Code::Address,
        30 => Code::Denied,
        31 => Code::Busy,
        32 => Code::Idle,
        40 | 41 => Code::Interrupt,
        50 | 52..=54 => Code::Capability,
        60 => Code::Empty,
        61 => Code::Full,
        v => Code::Other(v),
    };
    Err(Error::Device(Fault::Hypervisor(code)))
}
/// What the hypervisor says about itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Api {
    /// Version and variant.
    pub info: u64,
    /// Which groups of calls it has.
    pub features: [u64; 3],
}
/// Identify the hypervisor. Fails for another interface than version 1.
/// Check first that there is a hypervisor at all, for example in the device
/// tree. linux: `gh_ctrl_init()`.
pub fn identify(hyp: &(impl Hypervisor + ?Sized)) -> Result<Api> {
    let [info, features @ ..] = hyp.call(IDENTIFY, [0; 4]);
    match (info & 0x3fff) as u16 {
        1 => Ok(Api { info, features }),
        v => Err(Unsupported::Version(v).into()),
    }
}
