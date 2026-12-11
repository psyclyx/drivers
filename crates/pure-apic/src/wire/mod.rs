//! Pure encodings, usable without the driver: vectors and their IRR/ISR
//! positions, the interrupt command register, I/O APIC redirection
//! entries, x86 MSI messages, MP/ACPI interrupt flags, x2APIC cluster
//! addressing, timer arithmetic and CPUID decoding. Nothing here touches
//! a register.

pub mod cluster;
pub mod cpuid;
pub mod icr;
pub mod inti;
pub mod msi;
pub mod rte;
pub mod timer;
pub mod vector;

pub use cluster::{ClusterTargets, x2apic_cluster, x2apic_logical_id};
pub use cpuid::{CpuId, Features, Vendor};
pub use icr::{Dest, Ipi, prepare_icr};
pub use msi::{MsiDest, compose_msi, decode_msi};
pub use rte::Route;
pub use timer::Divide;

/// `APIC_DELIVERY_MODE_*` / `APIC_DM_* >> 8`: how an interrupt message is
/// delivered.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DeliveryMode {
    /// `APIC_DELIVERY_MODE_FIXED`: to the vector.
    Fixed,
    /// `APIC_DELIVERY_MODE_LOWESTPRIO`: to the lowest-priority destination.
    LowestPrio,
    /// `APIC_DELIVERY_MODE_SMI`.
    Smi,
    /// `APIC_DM_REMRD`: remote read (ICR only, 82489DX).
    RemoteRead,
    /// `APIC_DELIVERY_MODE_NMI`.
    Nmi,
    /// `APIC_DELIVERY_MODE_INIT`.
    Init,
    /// `APIC_DM_STARTUP` (ICR only): the vector is the start page.
    StartUp,
    /// `APIC_DELIVERY_MODE_EXTINT`: the 8259 supplies the vector.
    ExtInt,
}

impl DeliveryMode {
    /// The three-bit field value.
    #[must_use]
    #[inline]
    pub const fn bits(self) -> u32 {
        match self {
            Self::Fixed => 0,
            Self::LowestPrio => 1,
            Self::Smi => 2,
            Self::RemoteRead => 3,
            Self::Nmi => 4,
            Self::Init => 5,
            Self::StartUp => 6,
            Self::ExtInt => 7,
        }
    }
    /// From the three-bit field (the high bits are ignored).
    #[must_use]
    #[inline]
    pub const fn from_bits(v: u32) -> Self {
        match v & 7 {
            0 => Self::Fixed,
            1 => Self::LowestPrio,
            2 => Self::Smi,
            3 => Self::RemoteRead,
            4 => Self::Nmi,
            5 => Self::Init,
            6 => Self::StartUp,
            _ => Self::ExtInt,
        }
    }
    /// Does the vector field carry a vector (fixed and lowest priority)?
    /// SMI, NMI, INIT and ExtINT ignore it.
    #[must_use]
    #[inline]
    pub const fn uses_vector(self) -> bool {
        matches!(self, Self::Fixed | Self::LowestPrio | Self::StartUp)
    }
}

/// Edge or level.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Trigger {
    /// Edge-triggered: fire and forget.
    Edge,
    /// Level-triggered: the source stays asserted until serviced, and the
    /// I/O APIC holds remote IRR until the EOI.
    Level,
}

/// Input polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Polarity {
    /// Active high (ISA's default).
    High,
    /// Active low (PCI's default).
    Low,
}
