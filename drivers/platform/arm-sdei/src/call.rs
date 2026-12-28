//! The functions of the interface, Arm DEN0054. linux:
//! include/uapi/linux/arm_sdei.h, drivers/firmware/arm_sdei.c.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use core::fmt;
use hw::error::BusError;
use smccc::{Monitor, Registers, Version};

/// Event that [`signal`] raises on another CPU.
pub const SOFTWARE: u32 = 0;
/// Last event before the watchdog resets a Qualcomm SM8850. linux:
/// `SDEI_EVENT_WDG_BITE` in drivers/soc/qcom/qcom_sdei.c.
pub const QCOM_WATCHDOG_BITE: u32 = 0x4000_0000;

// SDEI_1_0_FN(n), a fast 64-bit call of the standard services.
const fn frame(function: u8, args: [u64; 5]) -> Registers {
    let code = 0xc400_0020 + function as u64;
    [code, args[0], args[1], args[2], args[3], args[4], 0, 0]
}
/// Why the firmware refused a call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Bad argument, or an event that does not exist.
    Parameters,
    /// Not in this state of the event.
    Denied,
    /// The handler still runs. An unregister takes effect after it.
    Pending,
    /// No memory in the firmware.
    Resources,
    /// Another code.
    Other(i64),
}
impl fmt::Display for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Parameters => "invalid parameters",
            Self::Denied => "denied",
            Self::Pending => "pending",
            Self::Resources => "out of resources",
            Self::Other(v) => return write!(f, "code {v}"),
        })
    }
}
/// Decode the first result. Every negative number is an error.
pub(crate) const fn check(x0: u64) -> Result<u64> {
    let status = match x0.cast_signed() {
        0.. => return Ok(x0),
        -1 => return Err(Error::Unsupported(Unsupported::Function)),
        -2 => Status::Parameters,
        -3 => Status::Denied,
        -5 => Status::Pending,
        -10 => Status::Resources,
        v => Status::Other(v),
    };
    Err(Error::Device(Fault::Refused(status)))
}
fn raw<M: Monitor + ?Sized>(m: &mut M, function: u8, args: [u64; 5]) -> Result<u64> {
    match m.invoke(frame(function, args)) {
        Ok(r) => Ok(r[0]),
        Err(e) => Err(match e.bus_kind() {
            hw::Kind::Gone => Error::Gone,
            kind => Fault::Conduit(kind).into(),
        }),
    }
}
fn invoke<M: Monitor + ?Sized>(m: &mut M, function: u8, args: [u64; 5]) -> Result<u64> {
    check(raw(m, function, args)?)
}
fn event<M: Monitor + ?Sized>(m: &mut M, function: u8, id: u32) -> Result<()> {
    invoke(m, function, [u64::from(id), 0, 0, 0, 0]).map(|_| ())
}
/// Where an event goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Handler {
    /// Virtual address of the entry point.
    pub entry: u64,
    /// Value for its second register.
    pub argument: u64,
}
/// What the firmware says about an event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// One for the system. A private event exists on each CPU.
    pub shared: bool,
    /// It can interrupt the handler of a normal event.
    pub critical: bool,
}
/// Version of the interface.
pub fn version<M: Monitor + ?Sized>(m: &mut M) -> Result<Version> {
    let v = invoke(m, 0, [0; 5])?;
    Ok(Version {
        major: (v >> 48) as u16,
        minor: (v >> 32) as u16,
    })
}
/// Ask for the kind and the priority of an event.
pub fn info<M: Monitor + ?Sized>(m: &mut M, id: u32) -> Result<Info> {
    let mut ask = |what| invoke(m, 9, [u64::from(id), what, 0, 0, 0]);
    let critical = ask(2)? == 1;
    let shared = ask(0)? == 1;
    Ok(Info { shared, critical })
}
/// Set the handler. A private event is set for this CPU, a shared one may
/// come up on any CPU.
pub fn register<M: Monitor + ?Sized>(m: &mut M, id: u32, h: Handler) -> Result<()> {
    invoke(m, 1, [u64::from(id), h.entry, h.argument, 0, 0]).map(|_| ())
}
/// Let an event come.
pub fn enable<M: Monitor + ?Sized>(m: &mut M, id: u32) -> Result<()> {
    event(m, 2, id)
}
/// Hold an event back.
pub fn disable<M: Monitor + ?Sized>(m: &mut M, id: u32) -> Result<()> {
    event(m, 3, id)
}
/// Remove the handler. [`Status::Pending`] when it runs right now.
pub fn unregister<M: Monitor + ?Sized>(m: &mut M, id: u32) -> Result<()> {
    event(m, 7, id)
}
/// A register of the interrupted code, 0 to 17. Only inside of an event.
pub fn context<M: Monitor + ?Sized>(m: &mut M, register: u8) -> Result<u64> {
    if register > 17 {
        return Err(Invalid::Register(register).into());
    }
    // Any value is possible, so no error code can be told from it.
    raw(m, 4, [u64::from(register), 0, 0, 0, 0])
}
/// Raise [`SOFTWARE`] on a CPU, by its affinity bits of `MPIDR_EL1`.
pub fn signal<M: Monitor + ?Sized>(m: &mut M, mpidr: u64) -> Result<()> {
    invoke(m, 15, [SOFTWARE.into(), mpidr, 0, 0, 0]).map(|_| ())
}
/// Hold back all events of this CPU, as before idle.
pub fn mask<M: Monitor + ?Sized>(m: &mut M) -> Result<()> {
    invoke(m, 11, [0; 5]).map(|_| ())
}
/// Let events come to this CPU. After a reset of the CPU they are masked.
pub fn unmask<M: Monitor + ?Sized>(m: &mut M) -> Result<()> {
    invoke(m, 12, [0; 5]).map(|_| ())
}
/// Remove all private events of this CPU.
pub fn reset_cpu<M: Monitor + ?Sized>(m: &mut M) -> Result<()> {
    invoke(m, 17, [0; 5]).map(|_| ())
}
/// Remove all shared events.
pub fn reset_shared<M: Monitor + ?Sized>(m: &mut M) -> Result<()> {
    invoke(m, 18, [0; 5]).map(|_| ())
}
/// Registers of the call that ends a handler and goes back to the
/// interrupted code. It does not return.
pub const fn complete(handled: bool) -> Registers {
    frame(5, [!handled as u64, 0, 0, 0, 0])
}
/// Registers of the call that ends a handler and goes on at `address`, as
/// if an interrupt had come. It does not return.
pub const fn resume(address: u64) -> Registers {
    frame(6, [address, 0, 0, 0, 0])
}
