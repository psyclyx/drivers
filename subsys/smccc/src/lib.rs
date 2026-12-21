//! Arm Secure Monitor Call Calling Convention (SMCCC) v1.0 and v1.1.
//!
//! ## Layers
//!
//! [`Function`] packs the Linux `ARM_SMCCC_CALL_VAL` fields. [`Monitor`]
//! is the register exchange implemented by a kernel or emulator. Return
//! all eight words to support continuations that preserve a6.
//!
//! ## Who owns what
//!
//! The caller selects the SMC or HVC conduit, executes the instruction
//! and manages exception-level and CPU affinity. Firmware statuses travel
//! in registers. Only a transport failure returns an error.
//!
//! ## Lifecycle
//!
//! Probe [`version`] after the platform confirms an accessible conduit.
//! [`feature`] queries an architectural operation on v1.1 and later.
//! Serialize continuations according to the service protocol.
#![no_std]
#![forbid(unsafe_code)]
pub mod exynos;
#[cfg(kani)]
mod proofs;
pub mod psci;
/// Diagnostic name.
pub const DEVICE: &str = "smccc";
/// Register arguments and results, a0 through a7 in order.
pub type Registers = [u64; 8];
/// A platform SMC or HVC conduit.
pub trait Monitor {
    /// Conduit failures, separate from firmware status codes.
    type Error: hw::error::BusError;
    /// Synchronous exception-level transition.
    fn invoke(&mut self, registers: Registers) -> Result<Registers, Self::Error>;
}
/// Argument width.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Width {
    /// W0 through W7.
    Smc32,
    /// X0 through X7.
    Smc64,
}

impl Width {
    /// Strip undefined high bits for 32-bit results.
    #[inline]
    pub const fn word(self, n: u64) -> u64 {
        match self {
            Self::Smc32 => n as u32 as u64,
            Self::Smc64 => n,
        }
    }
}
/// Call type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Yielding call.
    Standard,
    /// Fast call.
    Fast,
}

/// SMCCC function identifier. Bits 23 through 16 are reserved in v1.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Function(u32);
impl Function {
    /// Compose an ID. Owners outside the six-bit namespace are rejected.
    #[inline]
    pub const fn new(kind: Kind, width: Width, owner: u8, number: u16) -> Option<Self> {
        if owner >= 64 {
            return None;
        }
        Some(Self(
            ((kind as u32) << 31) | ((width as u32) << 30) | ((owner as u32) << 24) | number as u32,
        ))
    }
    /// Parse a v1.0 or v1.1 ID.
    pub const fn parse(v: u32) -> Option<Self> {
        if v & 0x00ff_0000 == 0 {
            Some(Self(v))
        } else {
            None
        }
    }
    /// Raw function identifier.
    pub const fn raw(self) -> u32 {
        self.0
    }
    /// Owning entity number.
    pub const fn owner(self) -> u8 {
        ((self.0 >> 24) & 63) as u8
    }
    /// Service-local function number.
    pub const fn number(self) -> u16 {
        self.0 as u16
    }
    /// Register convention.
    pub const fn width(self) -> Width {
        if self.0 & (1 << 30) == 0 {
            Width::Smc32
        } else {
            Width::Smc64
        }
    }
    /// Call type.
    pub const fn kind(self) -> Kind {
        if self.0 >> 31 == 0 {
            Kind::Standard
        } else {
            Kind::Fast
        }
    }
    /// Pack all seven arguments with the selected convention.
    #[inline]
    pub const fn frame(self, args: [u64; 7]) -> Registers {
        let mut r = [0; 8];
        r[0] = self.0 as u64;
        let mut i = 0;
        while i < 7 {
            r[i + 1] = self.width().word(args[i]);
            i += 1;
        }
        r
    }
}
/// Common owner numbers, linux: include/linux/arm-smccc.h.
pub mod owner {
    /// Architecture.
    pub const ARCH: u8 = 0;
    /// CPU implementation.
    pub const CPU: u8 = 1;
    /// Silicon provider.
    pub const SIP: u8 = 2;
    /// Original equipment manufacturer.
    pub const OEM: u8 = 3;
    /// Standard service.
    pub const STANDARD: u8 = 4;
    /// Standard hypervisor.
    pub const STANDARD_HYP: u8 = 5;
    /// Vendor hypervisor.
    pub const VENDOR_HYP: u8 = 6;
    /// First trusted application.
    pub const TRUSTED_APP: u8 = 48;
    /// First trusted operating system.
    pub const TRUSTED_OS: u8 = 50;
}
/// Revision of an Arm firmware interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Version {
    /// Major revision.
    pub major: u16,
    /// Minor revision.
    pub minor: u16,
}

impl Version {
    /// Version before the discovery call.
    pub const V1_0: Self = Self { major: 1, minor: 0 };
    /// First revision supporting architectural discovery.
    pub const V1_1: Self = Self { major: 1, minor: 1 };
}
/// linux: ARM_SMCCC_VERSION_FUNC_ID.
pub const VERSION: Function = Function(0x8000_0000);
/// linux: ARM_SMCCC_ARCH_FEATURES_FUNC_ID.
pub const ARCH_FEATURES: Function = Function(0x8000_0001);
/// Discover the revision, treating unimplemented discovery as v1.0.
pub fn version<M: Monitor + ?Sized>(m: &mut M) -> Result<Version, M::Error> {
    let id = m.invoke(VERSION.frame([0; 7]))?[0] as u32;
    Ok(if id >> 31 != 0 || id < 0x1_0000 {
        Version::V1_0
    } else {
        Version {
            major: (id >> 16) as u16,
            minor: id as u16,
        }
    })
}
/// Query an architectural function. Return the signed feature response.
pub fn feature<M: Monitor + ?Sized>(m: &mut M, f: Function) -> Result<i32, M::Error> {
    Ok(m.invoke(ARCH_FEATURES.frame([u64::from(f.raw()), 0, 0, 0, 0, 0, 0]))?[0] as i32)
}
