//! Booker CI node identity and paired-register access through the
//! Samsung register service. linux: read_bci_reg, write_bci_reg.
use crate::{Error, Fault, Result, regs};
use hw::{Reg, error::BusError};
use smccc::{Monitor, exynos::Access};
/// Error record security state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Domain {
    /// Secure record.
    Secure,
    /// Non-secure record.
    NonSecure,
}

/// Register banks delegated to this client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domains {
    /// One permitted domain.
    One(Domain),
    /// Both secure and non-secure banks.
    Both,
}

impl Domains {
    /// Check the selected monitor bank.
    #[must_use]
    pub fn contains(self, domain: Domain) -> bool {
        match self {
            Self::One(d) => d == domain,
            Self::Both => true,
        }
    }
}
/// Summary class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line {
    /// Error interrupt.
    Error,
    /// Fault interrupt.
    Fault,
}

/// Parent line identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupt {
    /// Security state.
    pub domain: Domain,
    /// Error or fault.
    pub line: Line,
}

impl Interrupt {
    /// First 64-bit summary for this interrupt.
    #[must_use]
    pub const fn summary(self) -> Reg<u64> {
        match (self.domain, self.line) {
            (Domain::Secure, Line::Error) => regs::ERRGSR,
            (Domain::Secure, Line::Fault) => regs::FAULTGSR,
            (Domain::NonSecure, Line::Error) => regs::ERRGSR_NS,
            (Domain::NonSecure, Line::Fault) => regs::FAULTGSR_NS,
        }
    }
}
pub use arm_ci::Kind;
/// Location of one pending bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot {
    /// Global summary index.
    pub bank: u8,
    /// Logical ID.
    pub id: u8,
}

impl Slot {
    /// Bit in the selected word.
    pub const fn bit(self) -> Option<u64> {
        if self.bank < regs::COUNT as u8 && self.id < 64 {
            Some(1u64 << self.id)
        } else {
            None
        }
    }
}
/// Discovered node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Node {
    /// Platform routing ID.
    pub id: u16,
    /// NODE_INFO.
    pub info: u64,
    /// Validated node base.
    pub address: u32,
}

impl Node {
    /// Hardware class.
    pub const fn kind(self) -> Kind {
        arm_ci::NodeInfo::parse(self.info).kind
    }
    /// Logical identifier from NODE_INFO.
    #[must_use]
    pub const fn logical(self) -> u16 {
        arm_ci::NodeInfo::parse(self.info).logical
    }
    /// Corresponding summary word and bit on RAS nodes.
    pub const fn slot(self) -> Option<Slot> {
        if let Some(bank) = self.kind().bank()
            && self.logical() < 64
        {
            Some(Slot {
                bank,
                id: self.logical() as u8,
            })
        } else {
            None
        }
    }
}
pub(crate) use arm_ci::address;
#[inline]
fn call(s: &mut (impl Monitor + ?Sized), op: Access) -> Result<u32> {
    let result = s.invoke(op.frame()).map_err(|e| match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    })?;
    Ok(result[0] as u32)
}
/// The high lane is read first, even when just the low bits are used.
#[inline]
pub(crate) fn payload(s: &mut (impl Monitor + ?Sized), base: u32, r: Reg<u64>) -> Result<u64> {
    let addr = base + r.offset as u32;
    let high = call(s, Access::read(addr + 4))?;
    let low = call(s, Access::read(addr))?;
    Ok(u64::from(low) | u64::from(high) << 32)
}
#[inline]
pub(crate) fn status(s: &mut (impl Monitor + ?Sized), base: u32, r: Reg<u64>) -> Result<u64> {
    match payload(s, base, r)? {
        u64::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
/// Writes are issued in the reverse order. Check both firmware replies.
#[inline]
pub(crate) fn store(
    s: &mut (impl Monitor + ?Sized),
    base: u32,
    r: Reg<u64>,
    value: u64,
) -> Result<()> {
    let addr = base + r.offset as u32;
    for (at, v) in [(addr, value as u32), (addr + 4, (value >> 32) as u32)] {
        let code = call(s, Access::write(at, v))?.cast_signed();
        if code != 0 {
            return Err(Fault::Firmware(code).into());
        }
    }
    Ok(())
}
