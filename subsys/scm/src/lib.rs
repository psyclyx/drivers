//! Qualcomm secure channel requests and memory ownership transactions.
//!
//! ## Layers
//!
//! [`Scm`] is the transport boundary. [`Request`] encodes the SCM
//! argument descriptor. [`service`] names operations and [`memory`]
//! owns assignment-list construction and publication. [`bridge`]
//! encodes shared-memory registration for secure-service clients. [`display`]
//! manages protected display streams during context-bank handoff.
//! [`aperture`] lets the GPU switch its own SMMU page tables.
//!
//! ## Who owns what
//!
//! The caller supplies mapped physical addresses for arguments and
//! keeps them valid until firmware releases them. The transport owns
//! its additional argument area and all monitor continuations.
//! Clients own any persistent firmware session or VM grant.
//!
//! ## Concurrency contract
//!
//! Serialize a transport and its scratch storage. Calls may yield
//! between rejected attempts. A transport must not return Pending
//! while firmware is processing an accepted request.
//!
//! ## Lifecycle
//!
//! Start the transport before making calls. Release retained resources
//! and revoke memory grants before shutdown.
#![no_std]
#![forbid(unsafe_code)]
pub mod aperture;
pub mod bridge;
pub mod display;
pub mod error;
pub mod io;
pub mod memory;
#[cfg(kani)]
mod proofs;
pub mod qtee;
pub mod service;
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{BusAddr, Hal, error::BusError};
/// Diagnostic name.
pub const DEVICE: &str = "scm";
/// Maximum arguments including the extended area.
pub const MAX_ARGS: usize = 10;
/// Arguments fitting directly in the register frame.
pub const REGISTER_ARGS: usize = 4;
/// The last argument register holds a pointer when used indirectly.
pub const INDIRECT_START: usize = REGISTER_ARGS - 1;
/// One operation in an owning entity's namespace.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Command(u32);
impl Command {
    /// Choose a six-bit owner, service and function.
    pub const fn new(owner: u8, service: u8, command: u8) -> Option<Self> {
        if owner < 64 {
            Some(Self(
                ((owner as u32) << 24) | ((service as u32) << 8) | command as u32,
            ))
        } else {
            None
        }
    }
    /// Standard silicon-provider command.
    pub const fn sip(service: u8, command: u8) -> Self {
        Self(0x0200_0000 | ((service as u32) << 8) | command as u32)
    }
    /// ID without convention or fast-call flags.
    pub const fn id(self) -> u32 {
        self.0
    }
    /// SMCCC owner.
    pub const fn owner(self) -> u8 {
        (self.0 >> 24) as u8
    }
    /// Encoded function number.
    pub const fn number(self) -> u16 {
        self.0 as u16
    }
}
/// Argument type in the secure firmware ABI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Arg {
    /// Scalar.
    Value(u64),
    /// Read-only memory address.
    ReadOnly(BusAddr),
    /// Writable memory address.
    ReadWrite(BusAddr),
    /// Scalar describing a buffer.
    BufferValue(u64),
}

impl Arg {
    /// Encoding from QCOM_SCM_ARGS_IMPL.
    #[inline]
    pub const fn kind(self) -> u32 {
        match self {
            Self::Value(_) => 0,
            Self::ReadOnly(_) => 1,
            Self::ReadWrite(_) => 2,
            Self::BufferValue(_) => 3,
        }
    }
    /// Physical register or array word.
    #[inline]
    pub const fn word(self) -> u64 {
        match self {
            Self::Value(v) | Self::BufferValue(v) => v,
            Self::ReadOnly(a) | Self::ReadWrite(a) => a.0,
        }
    }
}
/// Dispatch policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Standard call with bounded busy retry.
    Standard,
    /// Standard call without busy retry.
    Once,
    /// Fast call without sleeping.
    Fast,
}

/// A checked descriptor, including zeros in every unused argument.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// Owning entity and function.
    pub command: Command,
    /// Transport behavior.
    pub mode: Mode,
    info: u32,
    args: [u64; MAX_ARGS],
}
impl Request {
    /// Assemble a statically bounded list.
    pub const fn new<const N: usize>(command: Command, args: [Arg; N]) -> Self {
        const {
            assert!(N <= MAX_ARGS);
        }
        Self::encode(command, &args)
    }
    const fn encode(command: Command, args: &[Arg]) -> Self {
        let mut r = Self {
            command,
            mode: Mode::Standard,
            info: args.len() as u32,
            args: [0; MAX_ARGS],
        };
        let mut i = 0;
        while i < args.len() {
            r.info |= args[i].kind() << (4 + 2 * i);
            r.args[i] = args[i].word();
            i += 1;
        }
        r
    }
    /// Convert a dynamically sized list, rejecting oversized requests.
    pub fn from_slice(command: Command, args: &[Arg]) -> Result<Self> {
        if args.len() > MAX_ARGS {
            return Err(Error::Invalid(Invalid::Args));
        }
        Ok(Self::encode(command, args))
    }
    /// Replace the dispatch policy.
    #[must_use]
    pub const fn with_mode(mut self, mode: Mode) -> Self {
        self.mode = mode;
        self
    }
    /// Number of populated arguments.
    pub const fn count(&self) -> usize {
        (self.info & 15) as usize
    }
    /// Argument count and two-bit types.
    pub const fn arginfo(&self) -> u32 {
        self.info
    }
    /// Padded argument vector.
    pub const fn words(&self) -> &[u64; MAX_ARGS] {
        &self.args
    }
    /// Require an extended argument area.
    pub const fn indirect(&self) -> bool {
        self.count() > REGISTER_ARGS
    }
}
/// Service returns (a1 to a3). Transport status is handled separately.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reply(pub [u64; 3]);
impl Reply {
    /// Interpret a1 for commands returning zero on success.
    pub const fn check(self) -> Result<()> {
        if self.0[0] == 0 {
            Ok(())
        } else {
            Err(Error::Device(Fault::Service(self.0[0])))
        }
    }
}
/// Serialized secure firmware service.
pub trait Scm {
    /// Transport errors retain their own vocabulary.
    type Error: BusError;
    /// True only for an explicit transport rejection before the firmware
    /// accepted the call. Uncertain or timed-out replies must return false.
    fn rejected_busy(&self, _error: &Self::Error) -> bool {
        false
    }
    /// Issue the call, completing any firmware continuation before yielding.
    fn call<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        r: &Request,
    ) -> impl core::future::Future<Output = core::result::Result<Reply, Self::Error>>;
}
/// Dispatch a command and retain its three service words.
pub async fn invoke<S: Scm + ?Sized, H: Hal + ?Sized>(
    s: &mut S,
    h: &H,
    r: &Request,
) -> Result<Reply> {
    s.call(h, r).await.map_err(transport)
}
/// The vocabulary for a call the monitor did not complete.
pub(crate) fn transport(e: impl BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
/// Query a firmware operation.
pub async fn available<S: Scm + ?Sized, H: Hal + ?Sized>(
    s: &mut S,
    h: &H,
    command: Command,
) -> Result<bool> {
    Ok(invoke(s, h, &service::available(command)).await?.0[0] != 0)
}
