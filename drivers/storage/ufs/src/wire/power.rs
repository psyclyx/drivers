//! UFS power and health descriptor fields. See Linux
//! `ufshcd_get_max_icc_level`, `ufshcd_find_max_sup_active_icc_level`,
//! `enum power_desc_param` and `enum health_desc_param`.
use super::desc::{self, DescError, desc_idn};

/// Each ICC table in the power descriptor has sixteen entries.
pub const LEVELS: usize = 16;

/// Current per rail, in microamps. Use zero for an unused rail when
/// only levels drawing no current on that rail are acceptable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Currents {
    /// Main supply.
    pub vcc: u32,
    /// I/O supply.
    pub vccq: u32,
    /// Secondary I/O supply.
    pub vccq2: u32,
}
impl Currents {
    /// All rails meet their respective ceilings.
    #[must_use]
    pub const fn fits(self, budget: Self) -> bool {
        self.vcc <= budget.vcc && self.vccq <= budget.vccq && self.vccq2 <= budget.vccq2
    }
}

/// Current selector bits 15:14 and value bits 9:0. Round nanoamps up
/// so a fractional microamp cannot push a rail beyond its budget.
#[must_use]
pub const fn microamps(raw: u16) -> u32 {
    let n = (raw & 0x3ff) as u32;
    match raw >> 14 {
        0 => n.div_ceil(1000),
        1 => n,
        2 => n * 1000,
        _ => n * 1_000_000,
    }
}

/// An entry in the active-current table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Icc {
    /// `bActiveICCLevel`.
    pub level: u8,
    /// Declared current draw at this level.
    pub current: Currents,
}

/// Three current tables in the power descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PowerDesc(pub [Currents; LEVELS]);
impl PowerDesc {
    /// Parse all 48 big-endian table entries.
    pub fn parse(data: &[u8]) -> Result<Self, DescError> {
        let b = desc::complete(data, desc_idn::POWER)?;
        desc::check_header(b, desc_idn::POWER, 0x62)?;
        let read = |start: usize, i: usize| {
            let off = start + i * 2;
            microamps(u16::from_be_bytes([b[off], b[off + 1]]))
        };
        Ok(Self(core::array::from_fn(|i| Currents {
            vcc: read(2, i),
            vccq: read(0x22, i),
            vccq2: read(0x42, i),
        })))
    }
    /// Highest permitted ICC level. Check all rails at every level
    /// even if the device supplies a nonmonotonic table.
    #[must_use]
    pub fn select(&self, limits: Currents) -> Option<Icc> {
        self.0.iter().enumerate().rev().find_map(|(i, &current)| {
            current.fits(limits).then_some(Icc {
                level: i as u8,
                current,
            })
        })
    }
}

/// Raw health estimates. A value of zero can indicate no estimate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Health {
    /// `bPreEOLInfo`.
    pub pre_eol: u8,
    /// `bDeviceLifeTimeEstA`.
    pub lifetime_a: u8,
    /// `bDeviceLifeTimeEstB`.
    pub lifetime_b: u8,
    /// Vendor byte at 0x24. Interpret as estimate C only when that
    /// extension is supported (Google GS `ufs-pixel.h`).
    pub vendor_24: Option<u8>,
}
impl Health {
    /// Parse the three standard fields and optional extension byte.
    pub fn parse(data: &[u8]) -> Result<Self, DescError> {
        let b = desc::complete(data, desc_idn::HEALTH)?;
        desc::check_header(b, desc_idn::HEALTH, 5)?;
        Ok(Self {
            pre_eol: b[2],
            lifetime_a: b[3],
            lifetime_b: b[4],
            vendor_24: b.get(0x24).copied(),
        })
    }
}

#[cfg(kani)]
#[kani::proof]
fn icc_units_are_conservative() {
    let raw: u16 = kani::any();
    let factor = match raw >> 14 {
        0 => 1u64,
        1 => 1000,
        2 => 1_000_000,
        _ => 1_000_000_000,
    };
    let nano = u64::from(raw & 0x3ff) * factor;
    let represented = u64::from(microamps(raw)) * 1000;
    assert!(represented >= nano && represented - nano < 1000);
}
