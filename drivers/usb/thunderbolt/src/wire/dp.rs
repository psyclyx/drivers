//! DisplayPort tunnelling arithmetic (Linux `tunnel.c`, `usb4.c`, `tb.c`):
//! the rate and lane encodings of the DP capability registers, the
//! bandwidth a link configuration consumes once tunnelled, the
//! reduction table used when a tunnel's bandwidth is capped, the
//! bandwidth allocation mode's granularity and units, and a USB4 link's
//! usable bandwidth.

use super::config::{AdpDpCs2, DpCap, DpStatus};

/// `DP_COMMON_CAP_RATE_RBR` .. `HBR3`: link rates in Mb/s per lane by
/// their 4-bit encoding.
const RATES: [u32; 4] = [1620, 2700, 5400, 8100];

/// The rate of a capability (`tb_dp_cap_get_rate()`): DP 2.0 and below,
/// 0 for an unknown encoding.
#[must_use]
pub const fn cap_rate(cap: DpCap) -> u32 {
    let r = cap.get(DpCap::RATE) as usize;
    if r < RATES.len() { RATES[r] } else { 0 }
}

/// The rate of a capability counting the UHBR rates
/// (`tb_dp_cap_get_rate_ext()`, bandwidth allocation mode only).
#[must_use]
pub const fn cap_rate_ext(cap: DpCap) -> u32 {
    if cap.is_set(DpCap::UHBR20) {
        20_000
    } else if cap.is_set(DpCap::UHBR13_5) {
        13_500
    } else if cap.is_set(DpCap::UHBR10) {
        10_000
    } else {
        cap_rate(cap)
    }
}

/// A rate's encoding (`tb_dp_cap_set_rate()`): RBR for anything unknown,
/// as Linux defaults after its warning.
#[must_use]
pub const fn rate_code(rate: u32) -> u32 {
    match rate {
        2700 => 1,
        5400 => 2,
        8100 => 3,
        _ => 0,
    }
}

/// `tb_dp_cap_set_rate()`.
#[must_use]
pub const fn cap_set_rate(cap: DpCap, rate: u32) -> DpCap {
    cap.with(DpCap::RATE, rate_code(rate))
}

/// The lane count of a capability (`tb_dp_cap_get_lanes()`), 0 for an
/// unknown encoding.
#[must_use]
pub const fn cap_lanes(cap: DpCap) -> u32 {
    match cap.get(DpCap::LANES) {
        0 => 1,
        1 => 2,
        2 => 4,
        _ => 0,
    }
}

/// A lane count's encoding (`tb_dp_cap_set_lanes()`): one lane for
/// anything unknown.
#[must_use]
pub const fn lanes_code(lanes: u32) -> u32 {
    match lanes {
        2 => 1,
        4 => 2,
        _ => 0,
    }
}

/// `tb_dp_cap_set_lanes()`.
#[must_use]
pub const fn cap_set_lanes(cap: DpCap, lanes: u32) -> DpCap {
    cap.with(DpCap::LANES, lanes_code(lanes))
}

/// Is `rate` a UHBR rate (`tb_dp_is_uhbr_rate()`)?
#[must_use]
pub const fn is_uhbr(rate: u32) -> bool {
    rate >= 10_000
}

/// Bandwidth in Mb/s of `lanes` at `rate` once tunnelled
/// (`tb_dp_bandwidth()`): tunnelling removes the 8b/10b (or 128b/132b)
/// line coding.
#[must_use]
pub const fn bandwidth(rate: u32, lanes: u32) -> u32 {
    let raw = rate as u64 * lanes as u64;
    if is_uhbr(rate) {
        (raw * 128 / 132) as u32
    } else {
        (raw * 8 / 10) as u32
    }
}

/// The reduction table of `tb_dp_reduce_bandwidth()`: (Mb/s per lane,
/// lanes), largest bandwidth first.
pub const REDUCTIONS: [(u32, u32); 12] = [
    (8100, 4),
    (5400, 4),
    (8100, 2),
    (2700, 4),
    (5400, 2),
    (8100, 1),
    (1620, 4),
    (5400, 1),
    (2700, 2),
    (1620, 2),
    (2700, 1),
    (1620, 1),
];

/// The largest configuration both adapters support that fits `max_bw`
/// (`tb_dp_reduce_bandwidth()`), or `None` (`-ENOSR`).
#[must_use]
pub fn reduce_bandwidth(
    max_bw: u32,
    in_rate: u32,
    in_lanes: u32,
    out_rate: u32,
    out_lanes: u32,
) -> Option<(u32, u32)> {
    REDUCTIONS.iter().copied().find(|&(rate, lanes)| {
        rate <= out_rate
            && lanes <= out_lanes
            && rate <= in_rate
            && lanes <= in_lanes
            && bandwidth(rate, lanes) <= max_bw
    })
}

/// The bandwidth allocation granularity for a maximum of `max_bw` Mb/s
/// (`tb_dp_bandwidth_alloc_mode_enable()`): the smallest of 250, 500 and
/// 1000 Mb/s at which `max_bw` fits the 8-bit fields; 2000 if none does
/// (which [`granularity_code`] then refuses, as Linux's
/// `usb4_dp_port_set_granularity()` does with `-EINVAL`).
#[must_use]
pub const fn granularity_for(max_bw: u32) -> u32 {
    let mut g = 250;
    while max_bw / g > 255 && g <= 1000 {
        g *= 2;
    }
    g
}

/// The `ADP_DP_CS_2.GR` encoding of a granularity, or `None` for one
/// the adapter does not have.
#[must_use]
pub const fn granularity_code(granularity: u32) -> Option<u32> {
    match granularity {
        250 => Some(0),
        500 => Some(1),
        1000 => Some(2),
        _ => None,
    }
}

/// The granularity `ADP_DP_CS_2.GR` holds (`usb4_dp_port_granularity()`),
/// or `None` for the reserved encoding.
#[must_use]
pub const fn granularity(cs2: AdpDpCs2) -> Option<u32> {
    match cs2.get(AdpDpCs2::GR) {
        0 => Some(250),
        1 => Some(500),
        2 => Some(1000),
        _ => None,
    }
}

/// The non-reduced rate and lane fields of `ADP_DP_CS_2`
/// (`usb4_dp_port_set_nrd()`), or `None` (`-EINVAL`) for a rate or lane
/// count the fields cannot carry.
#[must_use]
pub const fn set_nrd(cs2: AdpDpCs2, rate: u32, lanes: u32) -> Option<AdpDpCs2> {
    let r = match rate {
        1620 => 0,
        2700 => 1,
        5400 => 2,
        8100 => 3,
        _ => return None,
    };
    let l = match lanes {
        1 => 0,
        2 => 1,
        4 => 2,
        _ => return None,
    };
    Some(cs2.with(AdpDpCs2::NRD_MLR, r).with(AdpDpCs2::NRD_MLC, l))
}

/// Bandwidth in Mb/s to granularity units, rounded down (the 8-bit
/// fields of `ADP_DP_CS_2.ESTIMATED_BW` and `DP_STATUS.ALLOCATED_BW`;
/// Linux shifts without masking, so a value past 255 units spills into
/// the reserved bits; here it saturates).
#[must_use]
pub const fn to_units(bw: u32, granularity: u32) -> u32 {
    let u = bw / granularity;
    if u > 255 { 255 } else { u }
}

/// `DP_STATUS.ALLOCATED_BW` in Mb/s (`usb4_dp_port_allocated_bandwidth()`).
#[must_use]
pub const fn allocated(status: DpStatus, granularity: u32) -> u32 {
    status.get(DpStatus::ALLOCATED_BW) * granularity
}

/// `roundup(bw, granularity)`.
#[must_use]
pub const fn round_up(bw: u32, granularity: u32) -> u32 {
    if granularity == 0 {
        bw
    } else {
        bw.div_ceil(granularity).saturating_mul(granularity)
    }
}

/// The usable bandwidth of a symmetric link in Mb/s, each direction
/// (`tb_maximum_bandwidth()` without asymmetric links): `speed` Gb/s per
/// lane times `width` lanes, less the 10 % guard band.
#[must_use]
pub const fn link_bandwidth(speed: u8, width: u8) -> u32 {
    let bw = speed as u32 * width as u32 * 1000;
    bw - bw / 10
}

/// What a USB3 tunnel with `allocated` Mb/s of isochronous bandwidth
/// consumes on a link (`tb_usb3_consumed_bandwidth()`): PCIe, when it may
/// be tunnelled, shares USB3's priority with weight 1 to its 2.
#[must_use]
pub const fn usb3_consumed(allocated: u32, pcie: bool) -> u32 {
    let pcie_weight = if pcie { 1 } else { 0 };
    (allocated as u64 * (2 + pcie_weight) / 2) as u32
}

/// Maximum DP bandwidth groups (`MAX_GROUPS`); group ids are `1..=7`.
pub const MAX_GROUPS: u8 = 7;

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn rates_and_lanes_follow_linux() {
        let c = DpCap(0).with(DpCap::RATE, 2).with(DpCap::LANES, 2);
        assert_eq!((cap_rate(c), cap_lanes(c)), (5400, 4));
        assert_eq!(bandwidth(5400, 4), 17_280);
        assert_eq!(bandwidth(8100, 4), 25_920);
        assert_eq!(bandwidth(10_000, 4), 38_787);
        assert_eq!(cap_rate_ext(c.with(DpCap::UHBR10, 1)), 10_000);
        assert_eq!(cap_rate(cap_set_rate(c, 8100)), 8100);
        assert_eq!(cap_lanes(cap_set_lanes(c, 2)), 2);
        // An HBR3 x4 sink behind a link with 17 Gb/s left gets HBR3 x2
        // (12960), the first row that fits (HBR2 x4 needs 17280).
        assert_eq!(reduce_bandwidth(17_000, 8100, 4, 8100, 4), Some((8100, 2)));
        assert_eq!(reduce_bandwidth(1000, 8100, 4, 8100, 4), None);
        // Granularity: 80000 / 250 > 255 -> 500 (160 units fit).
        assert_eq!(granularity_for(80_000), 500);
        assert_eq!(granularity_for(25_920), 250);
        assert_eq!(granularity_for(17_280), 250);
        assert_eq!(granularity_code(granularity_for(300_000)), None);
        assert_eq!(link_bandwidth(20, 2), 36_000);
        assert_eq!(link_bandwidth(20, 1), 18_000);
        assert_eq!(usb3_consumed(18_000, true), 27_000);
        let cs2 = set_nrd(AdpDpCs2(0), 8100, 4).unwrap();
        assert_eq!(
            (cs2.get(AdpDpCs2::NRD_MLR), cs2.get(AdpDpCs2::NRD_MLC)),
            (3, 2)
        );
        assert_eq!(set_nrd(AdpDpCs2(0), 1000, 4), None);
        assert_eq!(round_up(17_280, 250), 17_500);
    }

    proptest! {
        #[test]
        fn reduction_fits_both_ends_and_the_budget(max in 0u32..40_000, ir in 0usize..4, il in 0u32..3,
                                                    or in 0usize..4, ol in 0u32..3) {
            let (ir, or) = (RATES[ir], RATES[or]);
            let (il, ol) = (1 << il, 1 << ol);
            match reduce_bandwidth(max, ir, il, or, ol) {
                Some((r, l)) => {
                    prop_assert!(r <= ir && r <= or && l <= il && l <= ol);
                    prop_assert!(bandwidth(r, l) <= max);
                }
                None => prop_assert!(bandwidth(1620, 1) > max),
            }
        }

        #[test]
        fn capability_encodings_round_trip(rate in 0usize..4, lanes in 0u32..3, raw: u32) {
            let c = cap_set_lanes(cap_set_rate(DpCap(raw), RATES[rate]), 1 << lanes);
            prop_assert_eq!(cap_rate(c), RATES[rate]);
            prop_assert_eq!(cap_lanes(c), 1 << lanes);
        }

        #[test]
        fn granularity_fits_the_fields(max in 0u32..255_000) {
            let g = granularity_for(max);
            prop_assert!(granularity_code(g).is_some());
            prop_assert!(max / g <= 255);
            prop_assert!(round_up(max, g) >= max && round_up(max, g) - max < g);
        }
    }
}
