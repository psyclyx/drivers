//! The RX/TX threshold fields of `GRXTHRCFG` / `GTXTHRCFG`
//! (`dwc3_config_threshold()`): where the packet count and burst size go
//! depends on the core (DWC_usb3 vs DWC_usb31/32) and, for DWC_usb31 in
//! host role, on whether the periodic (`_PRD`) thresholds are meant.
//! Both a count and a burst must be given for a threshold to be enabled.

/// Which layout of the threshold registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Layout {
    /// DWC_usb3: `DWC3_GRXTHRCFG_*` / `DWC3_GTXTHRCFG_*`.
    Dwc3Rx,
    /// DWC_usb3 TX.
    Dwc3Tx,
    /// DWC_usb31: `DWC31_GRXTHRCFG_*` / `DWC31_GTXTHRCFG_*` (same for TX).
    Dwc31,
    /// DWC_usb31 periodic: `DWC31_*THRNUMPKTSEL_PRD`, `DWC31_*THRNUMPKT_PRD`,
    /// `DWC31_MAX*BURSTSIZE_PRD`.
    Dwc31Periodic,
}

impl Layout {
    /// `(select bit, count shift, count mask, burst shift, burst mask)`.
    const fn fields(self) -> (u32, u32, u32, u32, u32) {
        match self {
            Self::Dwc3Rx => (1 << 29, 24, 0xf, 19, 0x1f),
            Self::Dwc3Tx => (1 << 29, 24, 0xf, 16, 0xff),
            Self::Dwc31 => (1 << 26, 21, 0x1f, 16, 0x1f),
            Self::Dwc31Periodic => (1 << 10, 5, 0x1f, 0, 0x1f),
        }
    }
}

/// The new register value with the threshold set, or `None` when either
/// `num_pkt` or `max_burst` is 0 (Linux leaves the register alone).
#[must_use]
pub const fn apply(reg: u32, layout: Layout, num_pkt: u8, max_burst: u8) -> Option<u32> {
    if num_pkt == 0 || max_burst == 0 {
        return None;
    }
    let (sel, cs, cm, bs, bm) = layout.fields();
    let mut v = reg | sel;
    v &= !(cm << cs);
    v |= (num_pkt as u32 & cm) << cs;
    v &= !(bm << bs);
    v |= (max_burst as u32 & bm) << bs;
    Some(v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn linux_layouts() {
        assert_eq!(
            apply(0, Layout::Dwc3Rx, 3, 2),
            Some((1 << 29) | (3 << 24) | (2 << 19))
        );
        assert_eq!(
            apply(0, Layout::Dwc3Tx, 3, 0x10),
            Some((1 << 29) | (3 << 24) | (0x10 << 16))
        );
        assert_eq!(
            apply(0, Layout::Dwc31, 0x11, 2),
            Some((1 << 26) | (0x11 << 21) | (2 << 16))
        );
        assert_eq!(
            apply(0, Layout::Dwc31Periodic, 4, 5),
            Some((1 << 10) | (4 << 5) | 5)
        );
        assert_eq!(apply(7, Layout::Dwc3Rx, 0, 2), None);
    }

    proptest! {
        /// Bits outside the select, count and burst fields are kept.
        #[test]
        fn keeps_other_bits(reg: u32, n in 1u8.., b in 1u8..,
                            l in prop::sample::select(vec![Layout::Dwc3Rx, Layout::Dwc3Tx, Layout::Dwc31, Layout::Dwc31Periodic])) {
            let (sel, cs, cm, bs, bm) = l.fields();
            let mask = sel | (cm << cs) | (bm << bs);
            let v = apply(reg, l, n, b).unwrap();
            prop_assert_eq!(v & !mask, reg & !mask);
            prop_assert_eq!((v >> cs) & cm, u32::from(n) & cm);
            prop_assert_eq!((v >> bs) & bm, u32::from(b) & bm);
            prop_assert!(v & sel != 0);
        }
    }
}
