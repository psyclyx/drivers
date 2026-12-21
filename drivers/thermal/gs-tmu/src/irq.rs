//! Shared interrupt monitoring without an ACPM round trip.
use crate::{Error, Invalid, Result};
use hw::Mmio;
hw::regs! {
    /// Zuma TMU probe registers.
    pub map ZUMA {
        /// Pending probe trip interrupts.
        PENDING: u32 = 0x128, array(16, 64), unordered;
    }
}
hw::regs! {
    /// Earlier TMU probe registers.
    pub map LEGACY {
        /// Pending probe trip interrupts.
        OLD_PENDING: u32 = 0xf8, array(16, 80), unordered;
    }
}
/// Probe stride and interrupt register layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// 64-byte sensor banks.
    Zuma,
    /// 80-byte sensor banks.
    Legacy,
}

/// One shared IRQ snapshot, ORing simultaneous trips across probes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pending {
    /// Bitmap of sources that require service.
    pub probes: u16,
    /// Raw union of pending causes.
    pub bits: u32,
}

impl Pending {
    /// One bit per rising temperature trip.
    pub const fn rising(self) -> u8 {
        self.bits as u8
    }
}
/// Read-only window, safe to share with the hard interrupt handler.
pub struct Monitor<M> {
    m: M,
    layout: Layout,
}
impl<M: Mmio> Monitor<M> {
    /// Attach to the thermal block without reading it.
    pub const fn new(m: M, layout: Layout) -> Self {
        Self { m, layout }
    }
    /// Sample just the probes owned by the zone. Acknowledge through
    /// the firmware worker after collecting the zone temperature.
    pub fn pending(&self, mut probes: u16) -> Result<Pending> {
        if probes == 0 {
            return Err(Error::Invalid(Invalid::Probes));
        }
        let mut result = Pending { probes: 0, bits: 0 };
        while probes != 0 {
            let i = probes.trailing_zeros() as usize;
            probes &= probes - 1;
            let reg = match self.layout {
                Layout::Zuma => PENDING.at(i, 64),
                Layout::Legacy => OLD_PENDING.at(i, 80),
            };
            match self.m.read(reg) {
                u32::MAX => return Err(Error::Gone),
                0 => (),
                value => {
                    result.probes |= 1 << i;
                    result.bits |= value;
                }
            }
        }
        Ok(result)
    }
}
