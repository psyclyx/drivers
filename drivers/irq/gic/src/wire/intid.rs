//! Interrupt identifiers and where their state lives: the INTID ranges
//! (`__get_intid_range`), the bank and index an INTID occupies
//! (`convert_offset_index`), the bit, two-bit and byte positions inside a
//! bank (`gic_poke_irq`, `gic_configure_irq`, `gic_irq_set_prio`), the
//! counts `GICD_TYPER`/`GICR_TYPER` describe, and the device-tree
//! interrupt specifier (`gic_irq_domain_translate`).

use crate::regs::{GicdTyper, GicrTyper, bank, espi};

/// SGIs per PE (`SGI_NR`).
pub const SGI_NR: u32 = 16;
/// First PPI.
pub const PPI_BASE: u32 = 16;
/// First SPI.
pub const SPI_BASE: u32 = 32;
/// `EPPI_BASE_INTID`.
pub const EPPI_BASE_INTID: u32 = 1056;
/// `ESPI_BASE_INTID`.
pub const ESPI_BASE_INTID: u32 = 4096;
/// First LPI.
pub const LPI_BASE: u32 = 8192;
/// Largest SPI INTID + 1 the architecture allows (`min(.., 1020)`).
pub const SPI_LIMIT: u32 = 1020;

/// `enum gic_intid_range`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Range {
    /// 0..=15: software-generated, banked per PE, edge only.
    Sgi,
    /// 16..=31: private peripheral, banked per PE.
    Ppi,
    /// 32..=1019: shared peripheral.
    Spi,
    /// 1056..=1119: extended PPI (GICv3.1).
    Eppi,
    /// 4096..=5119: extended SPI (GICv3.1).
    Espi,
    /// 8192 and up: locality-specific (ITS); not handled by this crate.
    Lpi,
}

impl Range {
    /// `__get_intid_range`; `None` for the reserved and special INTIDs.
    #[must_use]
    pub const fn of(intid: u32) -> Option<Self> {
        match intid {
            0..=15 => Some(Self::Sgi),
            16..=31 => Some(Self::Ppi),
            32..=1019 => Some(Self::Spi),
            EPPI_BASE_INTID..=1119 => Some(Self::Eppi),
            ESPI_BASE_INTID..=5119 => Some(Self::Espi),
            LPI_BASE..=0x00ff_ffff => Some(Self::Lpi),
            _ => None,
        }
    }
    /// `gic_irq_in_rdist`: is the state in the PE's redistributor (or,
    /// on GICv2, banked in the distributor)?
    #[must_use]
    pub const fn in_rdist(self) -> bool {
        matches!(self, Self::Sgi | Self::Ppi | Self::Eppi)
    }
    /// Is the state in the distributor proper (SPI, ESPI)?
    #[must_use]
    pub const fn in_dist(self) -> bool {
        matches!(self, Self::Spi | Self::Espi)
    }
}

/// `1020..=1023`: the acknowledge registers' "nothing to do" values
/// (`gic_irqnr_is_special`).
#[must_use]
pub const fn is_special(intid: u32) -> bool {
    intid >= 1020 && intid <= 1023
}

/// The per-interrupt banks an INTID's state lives in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Bank {
    /// `GICD_IGROUPR`/`GICR_IGROUPR0` ... (SGI, PPI, SPI, EPPI).
    Normal,
    /// `GICD_IGROUPRnE` ... (ESPI).
    Extended,
}

impl Bank {
    /// `convert_offset_index`'s offset half: `GICD_X` → `GICD_XnE` for
    /// the extended bank. `offset` is one of the [`bank`] constants or
    /// `GICD_IROUTER`; anything else passes through unchanged.
    #[must_use]
    pub const fn offset(self, offset: usize) -> usize {
        match self {
            Self::Normal => offset,
            Self::Extended => match offset {
                bank::IGROUPR => espi::IGROUPR,
                bank::ISENABLER => espi::ISENABLER,
                bank::ICENABLER => espi::ICENABLER,
                bank::ISPENDR => espi::ISPENDR,
                bank::ICPENDR => espi::ICPENDR,
                bank::ISACTIVER => espi::ISACTIVER,
                bank::ICACTIVER => espi::ICACTIVER,
                bank::IPRIORITYR => espi::IPRIORITYR,
                bank::ICFGR => espi::ICFGR,
                o if o == crate::regs::gicd::IROUTER.offset => espi::IROUTER,
                o => o,
            },
        }
    }
}

/// `convert_offset_index`: the bank and the index inside it. EPPIs follow
/// the PPIs in the redistributor's banks ("Consistency is overrated");
/// ESPIs are indexed from zero in the extended banks. `None` for LPIs and
/// reserved INTIDs.
#[must_use]
pub const fn locate(intid: u32) -> Option<(Bank, u32)> {
    match Range::of(intid) {
        Some(Range::Sgi | Range::Ppi | Range::Spi) => Some((Bank::Normal, intid)),
        Some(Range::Eppi) => Some((Bank::Normal, intid - EPPI_BASE_INTID + 32)),
        Some(Range::Espi) => Some((Bank::Extended, intid - ESPI_BASE_INTID)),
        Some(Range::Lpi) | None => None,
    }
}

/// One bit per interrupt (`gic_poke_irq`/`gic_peek_irq`): the byte offset
/// of the word holding `index` in the bank at `base`, and its mask.
#[inline]
#[must_use]
pub const fn bit_reg(base: usize, index: u32) -> (usize, u32) {
    (base + (index / 32) as usize * 4, 1 << (index % 32))
}

/// Two bits per interrupt (`gic_configure_irq`): the byte offset of the
/// `ICFGR` word holding `index` and the mask of its edge bit
/// (`confmask = BIT((irq % 16) * 2 + 1)`).
#[inline]
#[must_use]
pub const fn cfg_reg(base: usize, index: u32) -> (usize, u32) {
    (
        base + (index / 16) as usize * 4,
        1 << ((index % 16) * 2 + 1),
    )
}

/// One byte per interrupt (`gic_irq_set_prio`, `GIC_DIST_TARGET`).
#[inline]
#[must_use]
pub const fn byte_reg(base: usize, index: u32) -> usize {
    base + index as usize
}

/// One 64-bit word per interrupt (`GICD_IROUTER`, indexed from INTID 0).
#[inline]
#[must_use]
pub const fn router_reg(base: usize, index: u32) -> usize {
    base + index as usize * 8
}

/// How an interrupt is signalled (`IRQ_TYPE_LEVEL_HIGH`/`IRQ_TYPE_EDGE_RISING`;
/// the GIC has no inversion, so Linux folds `LEVEL_LOW`/`EDGE_FALLING`
/// into the same bit).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Trigger {
    /// Level-sensitive: `ICFGR` edge bit clear.
    Level,
    /// Edge-triggered: `ICFGR` edge bit set.
    Edge,
}

impl Trigger {
    /// The device-tree/`IRQ_TYPE_*` sense bits (`IRQ_TYPE_SENSE_MASK`):
    /// 1/2 edge, 4/8 level. `None` for `IRQ_TYPE_NONE` or both kinds.
    #[must_use]
    pub const fn from_irq_type(ty: u32) -> Option<Self> {
        let edge = ty & 0x3 != 0;
        let level = ty & 0xc != 0;
        match (edge, level) {
            (true, false) => Some(Self::Edge),
            (false, true) => Some(Self::Level),
            _ => None,
        }
    }
    /// `gic_configure_irq`: the `ICFGR` word `old` with `confmask` set for
    /// an edge, cleared for a level.
    #[inline]
    #[must_use]
    pub const fn apply(self, old: u32, confmask: u32) -> u32 {
        match self {
            Self::Level => old & !confmask,
            Self::Edge => old | confmask,
        }
    }
    /// Read back from an `ICFGR` word.
    #[must_use]
    pub const fn read(cfg: u32, confmask: u32) -> Self {
        if cfg & confmask != 0 {
            Self::Edge
        } else {
            Self::Level
        }
    }
}

/// `GIC_LINE_NR`: one past the last SPI INTID (`min(GICD_TYPER_SPIS, 1020)`),
/// also GICv2's `gic_irqs`.
#[must_use]
pub const fn line_nr(typer: GicdTyper) -> u32 {
    let n = (typer.get(GicdTyper::IT_LINES) + 1) * 32;
    if n > SPI_LIMIT { SPI_LIMIT } else { n }
}

/// `GIC_ESPI_NR`: extended SPIs implemented (`GICD_TYPER_ESPIS`).
#[must_use]
pub const fn espi_nr(typer: GicdTyper) -> u32 {
    if typer.is_set(GicdTyper::ESPI) {
        (typer.get(GicdTyper::ESPI_RANGE) + 1) * 32
    } else {
        0
    }
}

/// `GIC_ID_NR`: the INTID space (`1 << GICD_TYPER_ID_BITS`).
#[must_use]
pub const fn id_nr(typer: GicdTyper) -> u32 {
    1 << (typer.get(GicdTyper::ID_BITS) + 1)
}

/// `GICR_TYPER_NR_PPIS`: PPIs including EPPIs (16, 48 or 80).
#[must_use]
pub const fn nr_ppis(typer: GicrTyper) -> u32 {
    match typer.get(GicrTyper::PPI_NUM) {
        n @ (1 | 2) => 16 + n as u32 * 32,
        _ => 16,
    }
}

/// The highest valid INTID in the distributor, for validation: the SPIs
/// below [`line_nr`] and the ESPIs below `ESPI_BASE_INTID + espi_nr`.
#[must_use]
pub const fn dist_has(typer: GicdTyper, intid: u32) -> bool {
    match Range::of(intid) {
        Some(Range::Spi) => intid < line_nr(typer),
        Some(Range::Espi) => intid < ESPI_BASE_INTID + espi_nr(typer),
        _ => false,
    }
}

/// Does a redistributor with `GICR_TYPER` = `typer` hold `intid`?
#[must_use]
pub const fn rdist_has(typer: GicrTyper, intid: u32) -> bool {
    match Range::of(intid) {
        Some(Range::Sgi | Range::Ppi) => true,
        Some(Range::Eppi) => intid - EPPI_BASE_INTID + 16 < nr_ppis(typer),
        _ => false,
    }
}

/// A device-tree `interrupts` cell pair (`gic_irq_domain_translate` for
/// an OF node): `kind` 0 SPI, 1 PPI, 2 ESPI, 3 EPPI; `None` for an
/// unknown kind or a number outside its range (Linux warns and goes on;
/// here the caller decides).
#[must_use]
pub const fn from_dt(kind: u32, num: u32) -> Option<u32> {
    match kind {
        0 if num <= 987 => Some(num + SPI_BASE),
        1 if num <= 15 => Some(num + PPI_BASE),
        2 if num <= 1023 => Some(num + ESPI_BASE_INTID),
        3 if num <= 63 => Some(num + EPPI_BASE_INTID),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn ranges_match_linux() {
        assert_eq!(Range::of(0), Some(Range::Sgi));
        assert_eq!(Range::of(15), Some(Range::Sgi));
        assert_eq!(Range::of(16), Some(Range::Ppi));
        assert_eq!(Range::of(31), Some(Range::Ppi));
        assert_eq!(Range::of(32), Some(Range::Spi));
        assert_eq!(Range::of(1019), Some(Range::Spi));
        assert_eq!(Range::of(1020), None);
        assert_eq!(Range::of(1056), Some(Range::Eppi));
        assert_eq!(Range::of(1120), None);
        assert_eq!(Range::of(4096), Some(Range::Espi));
        assert_eq!(Range::of(5120), None);
        assert_eq!(Range::of(8192), Some(Range::Lpi));
        assert_eq!(Range::of(1 << 24), None);
        assert!(Range::Eppi.in_rdist() && !Range::Espi.in_rdist() && !Range::Lpi.in_rdist());
        assert!(Range::Espi.in_dist() && !Range::Ppi.in_dist());
        assert!(is_special(1023) && is_special(1020) && !is_special(1019) && !is_special(1024));
    }

    #[test]
    fn locate_and_offsets() {
        assert_eq!(locate(27), Some((Bank::Normal, 27)));
        assert_eq!(locate(1056), Some((Bank::Normal, 32)));
        assert_eq!(locate(4097), Some((Bank::Extended, 1)));
        assert_eq!(locate(8192), None);
        assert_eq!(Bank::Extended.offset(bank::ISENABLER), espi::ISENABLER);
        assert_eq!(Bank::Extended.offset(bank::ICENABLER), espi::ICENABLER);
        assert_eq!(Bank::Extended.offset(bank::ISPENDR), espi::ISPENDR);
        assert_eq!(Bank::Extended.offset(bank::ICPENDR), espi::ICPENDR);
        assert_eq!(Bank::Extended.offset(bank::ISACTIVER), espi::ISACTIVER);
        assert_eq!(Bank::Extended.offset(bank::ICACTIVER), espi::ICACTIVER);
        assert_eq!(Bank::Extended.offset(bank::IPRIORITYR), espi::IPRIORITYR);
        assert_eq!(Bank::Extended.offset(bank::ICFGR), espi::ICFGR);
        assert_eq!(Bank::Extended.offset(bank::IGROUPR), espi::IGROUPR);
        assert_eq!(Bank::Extended.offset(0x6000), espi::IROUTER);
        assert_eq!(Bank::Extended.offset(bank::NSACR), bank::NSACR);
        assert_eq!(Bank::Normal.offset(bank::ICFGR), bank::ICFGR);
        // INTID 27 (the virtual timer): ISENABLER0 bit 27, ICFGR1 bit 23, byte 27.
        assert_eq!(bit_reg(bank::ISENABLER, 27), (0x100, 1 << 27));
        assert_eq!(cfg_reg(bank::ICFGR, 27), (0xc04, 1 << 23));
        assert_eq!(byte_reg(bank::IPRIORITYR, 27), 0x41b);
        assert_eq!(router_reg(0x6000, 40), 0x6140);
    }

    #[test]
    fn typer_counts() {
        let t = GicdTyper(0)
            .with(GicdTyper::IT_LINES, 8)
            .with(GicdTyper::ID_BITS, 15);
        assert_eq!(line_nr(t), 288);
        assert_eq!(id_nr(t), 1 << 16);
        assert_eq!(espi_nr(t), 0);
        assert_eq!(line_nr(GicdTyper(0x1f)), 1020);
        let e = t.with(GicdTyper::ESPI, 1).with(GicdTyper::ESPI_RANGE, 1);
        assert_eq!(espi_nr(e), 64);
        assert!(dist_has(e, 4096 + 63) && !dist_has(e, 4096 + 64));
        assert!(dist_has(t, 287) && !dist_has(t, 288) && !dist_has(t, 31));
        assert_eq!(nr_ppis(GicrTyper(0)), 16);
        assert_eq!(nr_ppis(GicrTyper(0).with(GicrTyper::PPI_NUM, 1)), 48);
        assert_eq!(nr_ppis(GicrTyper(0).with(GicrTyper::PPI_NUM, 2)), 80);
        assert_eq!(nr_ppis(GicrTyper(0).with(GicrTyper::PPI_NUM, 3)), 16);
        let r = GicrTyper(0).with(GicrTyper::PPI_NUM, 1);
        assert!(rdist_has(r, 1056 + 31) && !rdist_has(r, 1056 + 32));
        assert!(!rdist_has(GicrTyper(0), 1056) && rdist_has(GicrTyper(0), 31));
        assert!(!rdist_has(r, 32));
    }

    #[test]
    fn dt_and_trigger() {
        assert_eq!(from_dt(1, 11), Some(27), "QEMU virt's virtual timer PPI");
        assert_eq!(from_dt(0, 1), Some(33), "QEMU virt's PL011");
        assert_eq!(from_dt(2, 0), Some(4096));
        assert_eq!(from_dt(3, 63), Some(1119));
        assert_eq!(from_dt(1, 16), None);
        assert_eq!(from_dt(0, 988), None);
        assert_eq!(from_dt(4, 0), None);
        assert_eq!(Trigger::from_irq_type(4), Some(Trigger::Level));
        assert_eq!(Trigger::from_irq_type(8), Some(Trigger::Level));
        assert_eq!(Trigger::from_irq_type(1), Some(Trigger::Edge));
        assert_eq!(Trigger::from_irq_type(0), None);
        assert_eq!(Trigger::from_irq_type(5), None);
        assert_eq!(Trigger::Edge.apply(0, 1 << 23), 1 << 23);
        assert_eq!(Trigger::Level.apply(!0, 1 << 23), !(1 << 23));
        assert_eq!(Trigger::read(1 << 23, 1 << 23), Trigger::Edge);
        assert_eq!(Trigger::read(0, 1 << 23), Trigger::Level);
    }

    proptest! {
        /// Every SGI/PPI/SPI/EPPI/ESPI lands in exactly one bank slot, the
        /// mapping is injective within a bank, and the bit/cfg/byte
        /// positions stay inside the word they name.
        #[test]
        fn locate_is_injective_and_in_bounds(a in 0u32..6000, b in 0u32..6000) {
            if let (Some(la), Some(lb)) = (locate(a), locate(b)) {
                if a != b {
                    prop_assert_ne!(la, lb);
                }
                let (bk, i) = la;
                let max = match bk { Bank::Normal => 1020 + 64, Bank::Extended => 1024 };
                prop_assert!(i < max);
                let (off, mask) = bit_reg(0, i);
                prop_assert_eq!(off % 4, 0);
                prop_assert_eq!(mask.count_ones(), 1);
                prop_assert_eq!(off as u32 * 8 + mask.trailing_zeros(), i);
                let (coff, cmask) = cfg_reg(0, i);
                prop_assert_eq!(cmask.count_ones(), 1);
                prop_assert_eq!(coff as u32 * 4 + (cmask.trailing_zeros() - 1) / 2, i);
            }
        }

        #[test]
        fn trigger_apply_touches_one_bit(old: u32, idx in 0u32..1024, edge: bool) {
            let (_, m) = cfg_reg(0, idx);
            let t = if edge { Trigger::Edge } else { Trigger::Level };
            let new = t.apply(old, m);
            prop_assert_eq!(new & !m, old & !m);
            prop_assert_eq!(Trigger::read(new, m), t);
        }
    }
}
