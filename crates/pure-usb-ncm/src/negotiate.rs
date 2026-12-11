//! Parameter negotiation as pure arithmetic: what `cdc_ncm_init`,
//! `cdc_ncm_check_rx_max`/`_tx_max`, `cdc_ncm_update_rxtx_max`,
//! `cdc_ncm_fix_modulus` and `cdc_ncm_set_dgram_size` decide from the
//! device's NTB parameters, before and between the requests that tell
//! the device. The requests themselves are in [`ncm`](crate::ncm).

use crate::wire::ntb::{ETH_HLEN, NtbFormat};
use crate::wire::params::NtbParameters;

/// Linux's size limits (`include/linux/usb/cdc_ncm.h`,
/// `include/uapi/linux/usb/cdc.h`), carried in
/// [`Config::limits`](crate::Config::limits).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Limits {
    /// `CDC_NCM_NTB_MAX_SIZE_TX` (65536).
    pub ntb_max_tx: u32,
    /// `CDC_NCM_NTB_MAX_SIZE_RX` (65536).
    pub ntb_max_rx: u32,
    /// `CDC_NCM_NTB_DEF_SIZE_TX`: the initial tx NTB size (16384).
    pub ntb_def_tx: u32,
    /// `CDC_NCM_NTB_DEF_SIZE_RX`: the initial rx NTB size (16384).
    pub ntb_def_rx: u32,
    /// `USB_CDC_NCM_NTB_MIN_IN_SIZE` (2048).
    pub ntb_min_in: u32,
    /// `USB_CDC_NCM_NTB_MIN_OUT_SIZE` (2048).
    pub ntb_min_out: u32,
    /// `CDC_NCM_MIN_DATAGRAM_SIZE` (1514).
    pub min_datagram: u32,
    /// `CDC_NCM_MAX_DATAGRAM_SIZE` (8192).
    pub max_datagram: u32,
    /// `CDC_NCM_DPT_DATAGRAMS_MAX`: datagrams per tx NTB (40).
    pub dpt_datagrams_max: u16,
    /// `CDC_NCM_MIN_TX_PKT` (512).
    pub min_tx_pkt: u32,
    /// `USB_CDC_NCM_NDP_ALIGN_MIN_SIZE` (4).
    pub ndp_align_min: u16,
    /// `cdc_ncm_rx_fixup`'s `loopcount`: further NDPs followed per NTB (50).
    pub rx_ndp_loops: u16,
    /// `CDC_NCM_RESTART_TIMER_DATAGRAM_CNT` (3): below this many queued
    /// datagrams the tx timer is re-armed `tx_timer_pending` times.
    pub restart_timer_datagrams: u16,
    /// `CDC_NCM_TIMER_PENDING_CNT` (2).
    pub tx_timer_pending: u8,
    /// `ETH_DATA_LEN`: the MTU before negotiation (1500).
    pub initial_mtu: u32,
}

impl Limits {
    /// Linux's values.
    pub const LINUX: Self = Self {
        ntb_max_tx: 65536,
        ntb_max_rx: 65536,
        ntb_def_tx: 16384,
        ntb_def_rx: 16384,
        ntb_min_in: 2048,
        ntb_min_out: 2048,
        min_datagram: 1514,
        max_datagram: 8192,
        dpt_datagrams_max: 40,
        min_tx_pkt: 512,
        ndp_align_min: 4,
        rx_ndp_loops: 50,
        restart_timer_datagrams: 3,
        tx_timer_pending: 2,
        initial_mtu: 1500,
    };
}

impl Default for Limits {
    fn default() -> Self {
        Self::LINUX
    }
}

/// The largest datagram table this crate builds: header, 40 entries and
/// the null entry of the 32-bit form.
pub const MAX_NDP_BYTES: usize = 16 + (40 + 1) * 8;

/// `cdc_ncm_init`: `wNtbOutMaxDatagrams`, with 0 (pre-errata devices)
/// and anything above `CDC_NCM_DPT_DATAGRAMS_MAX` meaning the maximum.
#[inline]
#[must_use]
pub const fn tx_max_datagrams(lim: &Limits, announced: u16) -> u16 {
    if announced == 0 || announced > lim.dpt_datagrams_max {
        lim.dpt_datagrams_max
    } else {
        announced
    }
}

/// `cdc_ncm_init`: `ctx->max_ndp_size`, the bytes reserved for the one
/// NDP of a tx NTB: header plus `datagrams + 1` entries.
#[inline]
#[must_use]
pub const fn max_ndp_size(format: NtbFormat, datagrams: u16) -> u32 {
    format.ndp_length(datagrams as usize) as u32
}

/// `cdc_ncm_check_rx_max`: clamp a requested rx NTB size to
/// `[USB_CDC_NCM_NTB_MIN_IN_SIZE, min(CDC_NCM_NTB_MAX_SIZE_RX,
/// dwNtbInMaxSize)]`, using the minimum for both bounds when the device
/// announces less ("dwNtbInMaxSize=%u is too small").
#[inline]
#[must_use]
pub const fn check_rx_max(lim: &Limits, ntb_in_max_size: u32, new_rx: u32) -> u32 {
    let min = lim.ntb_min_in;
    let mut max = if ntb_in_max_size < lim.ntb_max_rx {
        ntb_in_max_size
    } else {
        lim.ntb_max_rx
    };
    if max < min {
        max = min;
    }
    clamp(new_rx, min, max)
}

/// `cdc_ncm_check_tx_max`: clamp a requested tx NTB size to
/// `[max_datagram_size + max_ndp_size + NTH, max]` where `max` is
/// `dwNtbOutMaxSize` clamped to `[2048, 65536]` (65536 when the device
/// says 0), and the lower bound gives way to `max` ("some devices set
/// dwNtbOutMaxSize too low").
///
/// One deviation: with NTB16 the upper bound is also capped at 65535,
/// the largest `wBlockLength` (Linux would truncate the header field).
#[inline]
#[must_use]
pub const fn check_tx_max(
    lim: &Limits,
    format: NtbFormat,
    max_datagram_size: u32,
    max_ndp_size: u32,
    ntb_out_max_size: u32,
    new_tx: u32,
) -> u32 {
    let mut min = max_datagram_size
        .saturating_add(max_ndp_size)
        .saturating_add(format.nth_size() as u32);
    let mut max = if ntb_out_max_size == 0 {
        lim.ntb_max_tx
    } else {
        clamp(ntb_out_max_size, lim.ntb_min_out, lim.ntb_max_tx)
    };
    if max > format.max_block_length() {
        max = format.max_block_length();
    }
    if min > max {
        min = max;
    }
    clamp(new_tx, min, max)
}

/// `cdc_ncm_update_rxtx_max`'s pad byte: a tx size that is a multiple of
/// the bulk OUT max packet size, and not exactly what the device
/// announced, gets one more byte, so a full NTB ends in a short packet
/// without a ZLP.
#[inline]
#[must_use]
pub const fn tx_max_with_pad(val: u32, ntb_out_max_size: u32, maxpacket: u16) -> u32 {
    if maxpacket != 0 && val != ntb_out_max_size && val.is_multiple_of(maxpacket as u32) {
        val + 1
    } else {
        val
    }
}

/// `cdc_ncm_update_rxtx_max`: `min_tx_pkt`, "never pad more than 3 full
/// USB packets per transfer": `clamp(tx_max - 3 * maxpacket,
/// CDC_NCM_MIN_TX_PKT, tx_max)`, computed without wrapping (Linux does it
/// in `u16`, which is the same for every `tx_max` below 65536).
#[inline]
#[must_use]
pub const fn min_tx_pkt(lim: &Limits, tx_max: u32, maxpacket: u16) -> u32 {
    let v = tx_max.saturating_sub(3 * maxpacket as u32);
    let lo = lim.min_tx_pkt;
    if v < lo {
        if lo < tx_max { lo } else { tx_max }
    } else if v > tx_max {
        tx_max
    } else {
        v
    }
}

/// Is `v` a power of two no smaller than 4 and below `tx_max`
/// (`cdc_ncm_fix_modulus`'s test)?
#[inline]
const fn modulus_ok(lim: &Limits, v: u16, tx_max: u32) -> bool {
    v >= lim.ndp_align_min && v.is_power_of_two() && (v as u32) < tx_max
}

/// The tx alignment rules after `cdc_ncm_fix_modulus`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TxAlignment {
    /// `ctx->tx_ndp_modulus`: NDP alignment.
    pub ndp_modulus: u16,
    /// `ctx->tx_modulus`: datagram divisor.
    pub modulus: u16,
    /// `ctx->tx_remainder`: payload remainder, adjusted so the IP header
    /// (after the 14-byte Ethernet header) lands on the device's boundary.
    pub remainder: u16,
}

/// `cdc_ncm_fix_modulus`: replace a `wNdpOutAlignment` or
/// `wNdpOutDivisor` that is not a power of two in `[4, tx_max)` by 4, a
/// remainder not below the divisor by 0, then move the remainder back by
/// the Ethernet header (`(rem - ETH_HLEN) & (modulus - 1)`).
#[inline]
#[must_use]
pub const fn fix_modulus(
    lim: &Limits,
    ndp_alignment: u16,
    divisor: u16,
    remainder: u16,
    tx_max: u32,
) -> TxAlignment {
    let ndp_modulus = if modulus_ok(lim, ndp_alignment, tx_max) {
        ndp_alignment
    } else {
        lim.ndp_align_min
    };
    let modulus = if modulus_ok(lim, divisor, tx_max) {
        divisor
    } else {
        lim.ndp_align_min
    };
    let rem = if remainder >= modulus { 0 } else { remainder };
    TxAlignment {
        ndp_modulus,
        modulus,
        remainder: rem.wrapping_sub(ETH_HLEN as u16) & (modulus - 1),
    }
}

/// `cdc_ncm_set_dgram_size`'s clamp: `[CDC_NCM_MIN_DATAGRAM_SIZE,
/// CDC_NCM_MAX_DATAGRAM_SIZE]`.
#[inline]
#[must_use]
pub const fn datagram_size(lim: &Limits, new_size: u32) -> u32 {
    clamp(new_size, lim.min_datagram, lim.max_datagram)
}

/// `cdc_ncm_max_dgram_size` for NCM: the Ethernet descriptor's
/// `wMaxSegmentSize`, else `CDC_NCM_MAX_DATAGRAM_SIZE`.
#[inline]
#[must_use]
pub const fn max_dgram_size(lim: &Limits, max_segment_size: Option<u16>) -> u32 {
    match max_segment_size {
        Some(s) => s as u32,
        None => lim.max_datagram,
    }
}

/// `clamp_t(u32, v, lo, hi)` (with `lo <= hi`).
#[inline]
const fn clamp(v: u32, lo: u32, hi: u32) -> u32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

/// What `cdc_ncm_setup` starts from: the conservative initial sizes
/// `min(CDC_NCM_NTB_DEF_SIZE_*, dw*MaxSize)`.
#[inline]
#[must_use]
pub const fn default_sizes(lim: &Limits, p: &NtbParameters) -> (u32, u32) {
    let rx = if p.ntb_in_max_size < lim.ntb_def_rx {
        p.ntb_in_max_size
    } else {
        lim.ntb_def_rx
    };
    let tx = if p.ntb_out_max_size < lim.ntb_def_tx {
        p.ntb_out_max_size
    } else {
        lim.ntb_def_tx
    };
    (rx, tx)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const L: Limits = Limits::LINUX;

    #[test]
    fn linux_examples() {
        // A device announcing 32 KiB in, asked for the 16 KiB default.
        assert_eq!(check_rx_max(&L, 32768, 16384), 16384);
        // Announcing too little: the minimum for both bounds.
        assert_eq!(check_rx_max(&L, 1000, 16384), 2048);
        // Tx: 16 KiB within [8192+172+12, 16384].
        let ndp = max_ndp_size(NtbFormat::Ntb16, 40);
        assert_eq!(ndp, 8 + 41 * 4);
        assert_eq!(
            check_tx_max(&L, NtbFormat::Ntb16, 0, ndp, 16384, 16384),
            16384
        );
        // dwNtbOutMaxSize 0 means 65536 (capped at 65535 for NTB16).
        assert_eq!(
            check_tx_max(&L, NtbFormat::Ntb32, 0, ndp, 0, 100_000),
            65536
        );
        assert_eq!(
            check_tx_max(&L, NtbFormat::Ntb16, 0, ndp, 0, 100_000),
            65535
        );
        // Devices announcing too little: the low bound yields.
        assert_eq!(
            check_tx_max(&L, NtbFormat::Ntb16, 8192, ndp, 2048, 16384),
            2048
        );
        // Pad byte.
        assert_eq!(tx_max_with_pad(16384, 32768, 512), 16385);
        assert_eq!(tx_max_with_pad(16384, 16384, 512), 16384);
        assert_eq!(min_tx_pkt(&L, 16385, 512), 16385 - 1536);
        assert_eq!(min_tx_pkt(&L, 2048, 1024), 512);
        // Modulus fix-ups.
        let a = fix_modulus(&L, 4, 4, 0, 16385);
        assert_eq!((a.ndp_modulus, a.modulus, a.remainder), (4, 4, 2));
        let a = fix_modulus(&L, 3, 0, 9, 16385);
        assert_eq!((a.ndp_modulus, a.modulus, a.remainder), (4, 4, 2));
        let a = fix_modulus(&L, 64, 32, 2, 16385);
        assert_eq!((a.ndp_modulus, a.modulus, a.remainder), (64, 32, 20));
        assert_eq!(tx_max_datagrams(&L, 0), 40);
        assert_eq!(tx_max_datagrams(&L, 41), 40);
        assert_eq!(tx_max_datagrams(&L, 8), 8);
        assert_eq!(datagram_size(&L, 1500), 1514);
        assert_eq!(datagram_size(&L, 9000), 8192);
    }

    proptest! {
        #[test]
        fn rx_max_in_bounds(inmax: u32, req: u32) {
            let v = check_rx_max(&L, inmax, req);
            prop_assert!(v >= 2048);
            prop_assert!(v <= 65536.min(inmax).max(2048));
            if (2048..=inmax.min(65536)).contains(&req) {
                prop_assert_eq!(v, req);
            }
        }

        #[test]
        fn tx_max_in_bounds(f in prop_oneof![Just(NtbFormat::Ntb16), Just(NtbFormat::Ntb32)],
                            dg in 0u32..10_000, n in 1u16..=40, outmax: u32, req: u32, mp in prop_oneof![Just(8u16), Just(64), Just(512), Just(1024)]) {
            let ndp = max_ndp_size(f, n);
            let v = check_tx_max(&L, f, dg, ndp, outmax, req);
            let max = if outmax == 0 { 65536 } else { outmax.clamp(2048, 65536) }.min(f.max_block_length());
            prop_assert!(v <= max);
            prop_assert!(v >= (dg + ndp + f.nth_size() as u32).min(max));
            let p = tx_max_with_pad(v, outmax, mp);
            prop_assert!(p == v || (p == v + 1 && v.is_multiple_of(u32::from(mp))));
            prop_assert!(p <= f.max_block_length());
            let m = min_tx_pkt(&L, p, mp);
            prop_assert!(m <= p);
            prop_assert!(m >= 512.min(p));
        }

        #[test]
        fn modulus_sane(na: u16, d: u16, r: u16, tx in 2048u32..70_000) {
            let a = fix_modulus(&L, na, d, r, tx);
            prop_assert!(a.ndp_modulus.is_power_of_two() && a.ndp_modulus >= 4);
            prop_assert!(a.modulus.is_power_of_two() && a.modulus >= 4);
            prop_assert!(u32::from(a.modulus) < tx);
            prop_assert!(a.remainder < a.modulus);
            // (remainder + ETH_HLEN) is the device's remainder modulo the divisor.
            let dev_rem = if r >= a.modulus { 0 } else { r };
            prop_assert_eq!((u32::from(a.remainder) + 14) % u32::from(a.modulus), u32::from(dev_rem) % u32::from(a.modulus));
        }
    }
}
