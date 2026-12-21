//! Trusty call IDs and argument layouts, linux: trusty/smcall.h.
use smccc::{Function, Kind, Registers, Width, owner};
use trusty::{Request, Service};
/// Trusty secure monitor API owner.
pub const MONITOR: u8 = 60;
/// Secure log owner.
pub const LOG: u8 = 51;
/// Resume an interrupted standard call.
pub const INTERRUPTED: i32 = -3;
/// Retry unaccepted call.
pub const BUSY: i32 = -5;
/// Secure OS panicked.
pub const PANIC: i32 = -11;
/// Resume on the current CPU.
pub const FIQ_INTERRUPTED: i32 = -12;
/// Another CPU must run Trusty.
pub const CPU_IDLE: i32 = -13;
/// Enter a fresh NOP.
pub const NOP_INTERRUPTED: i32 = -14;
/// NOP returned to idle.
pub const NOP_DONE: i32 = -15;
/// Standard call and three arguments, kept over interrupted transitions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Call {
    /// SMCCC function ID.
    pub id: Function,
    /// Words 1, 2 and 3.
    pub args: [u32; 3],
}
impl Call {
    const fn build(kind: Kind, owner: u8, nr: u16, args: [u32; 3]) -> Self {
        let Some(id) = Function::new(kind, Width::Smc32, owner, nr) else {
            unreachable!()
        };
        Self { id, args }
    }
    /// Fast Trusty monitor call.
    pub const fn fast(nr: u16, args: [u32; 3]) -> Self {
        Self::build(Kind::Fast, MONITOR, nr, args)
    }
    const fn monitor(nr: u16, args: [u32; 3]) -> Self {
        Self::build(Kind::Standard, MONITOR, nr, args)
    }
    /// Enter the monitor to complete an interrupted call.
    pub const RESTART_LAST: Self = Self::monitor(0, [0; 3]);
    /// Re-enter immediately on the interrupted CPU.
    pub const RESTART_FIQ: Self = Self::monitor(2, [0; 3]);
    /// Per-CPU NOP.
    pub const NOP: Self = Self::monitor(3, [0; 3]);
    /// Select the service ABI for the negotiated API.
    pub const fn request(api: u32, r: Request) -> Self {
        let (owner, n) = match r.service {
            Service::Schedule => (MONITOR, 4),
            Service::Unschedule => (MONITOR, 5),
            Service::LogVersion => (LOG, 0),
            Service::LogAdd => (LOG, 1),
            Service::LogRemove => (LOG, 2),
            Service::GetDescriptor => (owner::TRUSTED_OS, 20),
            Service::Start => (owner::TRUSTED_OS, 21),
            Service::Stop => (owner::TRUSTED_OS, 22),
            Service::Reset => (owner::TRUSTED_OS, 23),
            Service::Kick if api >= 3 => {
                let op = Self::build(Kind::Standard, owner::TRUSTED_OS, 25, [0; 3]);
                return Self::monitor(3, [op.id.raw(), r.args[0], r.args[1]]);
            }
            Service::Kick => (owner::TRUSTED_OS, 24),
            Service::Nop => {
                return if api >= 2 {
                    Self::NOP
                } else {
                    Self::monitor(1, [0; 3])
                };
            }
        };
        Self::build(Kind::Standard, owner, n, r.args)
    }
    /// Integer register frame.
    pub const fn frame(self) -> Registers {
        let [a, b, c] = self.args;
        self.id.frame([a as u64, b as u64, c as u64, 0, 0, 0, 0])
    }
    /// Only the SMP NOP can overlap an in-flight standard call.
    pub const fn concurrent(self) -> bool {
        self.id.raw() == Self::NOP.id.raw()
    }
}
