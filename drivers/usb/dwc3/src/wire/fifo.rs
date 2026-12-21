//! TX FIFO sizing (`gadget.c`: `dwc3_gadget_calc_tx_fifo_size()`,
//! `dwc3_gadget_calc_ram_depth()`, `dwc3_gadget_resize_tx_fifos()`,
//! `dwc3_gadget_check_config()`), the arithmetic behind the
//! `tx-fifo-resize` property. Pure: the gadget reads `GTXFIFOSIZ(0)` and
//! writes the results.
//!
//! Depths are in MDWIDTH-wide words of the TX RAM (RAM1, or RAM0 when the
//! core has a single-port RAM shared with the RX FIFOs).

use usb::wire::ch9::Speed;

use crate::wire::cmd::EpType;
use crate::wire::hwparams::HwParams;

/// `DWC3_GTXFIFOSIZ_TXFDEP(n)`: the depth field on DWC_usb3.
pub const TXFDEP_DWC3: u32 = 0xffff;
/// `DWC31_GTXFIFOSIZ_TXFDEP(n)`: the depth field on DWC_usb31 and later.
pub const TXFDEP_DWC31: u32 = 0x7fff;
/// `DWC31_GTXFIFOSIZ_TXFRAMNUM`: kept when a FIFO is cleared (DWC_usb31+).
pub const TXFRAMNUM: u32 = 1 << 15;
/// `DWC3_GTXFIFOSIZ_TXFSTADDR(n)`: the start address field, in place.
pub const TXFSTADDR: u32 = 0xffff_0000;

/// `dwc3_gadget_calc_tx_fifo_size()`: words for `mult` packets of 1024
/// bytes ("the txfifo requirements mainly apply to super speed"):
/// `mult * (1024 / mdwidth) + 1` before DWC_usb3 2.90a,
/// `mult * ((1024 + mdwidth) / mdwidth) + 1` after, `mdwidth` in bytes.
#[must_use]
pub const fn tx_fifo_size(mdwidth_bits: u32, mult: u32, prior_290a: bool) -> u32 {
    let w = mdwidth_bits >> 3;
    let w = if w == 0 { 1 } else { w };
    if prior_290a {
        mult.wrapping_mul(1024 / w).wrapping_add(1)
    } else {
        mult.wrapping_mul((1024 + w) / w).wrapping_add(1)
    }
}

/// Mobile fixed-budget allocation, in MDWIDTH-wide words. Linux
/// `dwc3_gadget_resize_tx_fifos` in the MSM implementation reserves
/// six packets for large isochronous bursts and large USB 3.1 bulk
/// bursts, three for other isochronous and bursting bulk endpoints.
/// A zero width or a malformed bus width has no encoding.
#[must_use]
pub const fn fixed_words(
    mdwidth_bits: u32,
    kind: EpType,
    max_burst: u8,
    usb31: bool,
) -> Option<u32> {
    if mdwidth_bits == 0 || mdwidth_bits > 1024 || !mdwidth_bits.is_multiple_of(8) {
        return None;
    }
    let word = mdwidth_bits >> 3;
    let mult = match kind {
        EpType::Isochronous if max_burst > 6 => 6,
        EpType::Bulk if max_burst > 6 && usb31 => 6,
        EpType::Isochronous => 3,
        EpType::Bulk if max_burst > 1 => 3,
        _ => 1,
    };
    Some(((1024 + word) * mult + word).div_ceil(word))
}

/// Place a fixed-size FIFO and update the exclusive end in words.
/// Reserve the last byte as in the vendor RAM check. Reject truncation
/// of either the start address or the depth field.
#[must_use]
pub const fn place_fixed(first: u32, used: u32, size: u32, limit: u32) -> Option<(u32, u32)> {
    let last = used as u64 + size as u64;
    let offset = ((first & TXFSTADDR) >> 16) as u64;
    if size == 0 || size > TXFDEP_DWC31 || last >= limit as u64 || offset + last > 0x1_0000 {
        return None;
    }
    Some((((offset as u32 + used) << 16) | size, last as u32))
}

/// `dwc3_gadget_calc_ram_depth()`: the TX RAM's depth. With a single-port
/// RAM (`GHWPARAMS1` bit 23) it is RAM0, less where `GTXFIFOSIZ(0)` says
/// the TX FIFOs start; otherwise RAM1. Linux's `int` cannot go below zero
/// usefully; here it saturates.
#[must_use]
pub const fn ram_depth(hw: &HwParams, gtxfifosiz0: u32) -> u32 {
    if hw.single_port_ram() {
        hw.ram0_depth()
            .saturating_sub((gtxfifosiz0 & TXFSTADDR) >> 16)
    } else {
        hw.ram1_depth()
    }
}

/// How many packets' worth of FIFO an IN endpoint asks for
/// (`dwc3_gadget_resize_tx_fifos()`): its burst at SuperSpeed (bulk and
/// isochronous), its `mult` for high-speed isochronous, two for bulk at
/// high and full speed, one otherwise; never more than `max_num`
/// (`tx-fifo-max-num`) where Linux caps it.
#[must_use]
pub const fn num_fifos(
    speed: Option<Speed>,
    kind: EpType,
    max_burst: u8,
    mult: u8,
    max_num: u8,
) -> u32 {
    let bulk = matches!(kind, EpType::Bulk);
    let isoc = matches!(kind, EpType::Isochronous);
    match speed {
        Some(Speed::SuperPlus | Speed::Super) => {
            if bulk || isoc {
                min_u8(max_burst, max_num)
            } else {
                1
            }
        }
        Some(Speed::High) if isoc => min_u8(mult, max_num),
        Some(Speed::High | Speed::Full) if bulk => 2,
        _ => 1,
    }
}

const fn min_u8(a: u8, b: u8) -> u32 {
    (if a < b { a } else { b }) as u32
}

/// What resizing one IN endpoint's FIFO needs to know.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FifoBudget {
    /// [`ram_depth`].
    pub ram_depth: u32,
    /// One packet's FIFO: [`tx_fifo_size`] with `mult` 1.
    pub fifo: u32,
    /// IN endpoints still without a FIFO (`max_cfg_eps - num_ep_resized`).
    pub unsized_eps: u32,
    /// Words already given out (`dwc->last_fifo_depth`, ep0's included).
    pub last_depth: u32,
    /// `GTXFIFOSIZ(0) & TXFSTADDR`: where the TX FIFOs start.
    pub fifo0_start: u32,
    /// DWC_usb3 (16-bit depth field) rather than DWC_usb31/32 (15-bit).
    pub dwc3: bool,
}

impl FifoBudget {
    /// The depth field of a `GTXFIFOSIZ` value.
    #[must_use]
    pub const fn depth_of(&self, reg: u32) -> u32 {
        reg & if self.dwc3 { TXFDEP_DWC3 } else { TXFDEP_DWC31 }
    }

    /// `dwc3_gadget_resize_tx_fifos()` for an endpoint wanting
    /// `num_fifos` packets: after reserving one packet (plus one word) for
    /// every endpoint still without a FIFO, give it what is left up to
    /// its want, placed after the FIFOs already given out. Returns the
    /// `GTXFIFOSIZ` value and the new `last_depth`, or `None` when it does
    /// not fit in the RAM (Linux's `-ENOMEM`).
    #[must_use]
    pub const fn resize(&self, num_fifos: u32) -> Option<(u32, u32)> {
        let min_depth = self.unsized_eps as u64 * (self.fifo as u64 + 1);
        let used = min_depth + self.last_depth as u64;
        let remaining = (self.ram_depth as u64).saturating_sub(used);
        let want = if num_fifos == 0 {
            0
        } else {
            num_fifos as u64 - 1
        } * self.fifo as u64;
        let mut size = if remaining < want { remaining } else { want };
        size += self.fifo as u64 + 1;
        let place = (self.fifo0_start as u64).wrapping_add((self.last_depth as u64) << 16);
        let reg = ((size | place) & 0xffff_ffff) as u32;
        let last = self.last_depth as u64 + self.depth_of(reg) as u64;
        if last >= self.ram_depth as u64 {
            return None;
        }
        Some((reg, last as u32))
    }
}

/// `dwc3_gadget_check_config()`: can `in_eps` IN endpoints each have one
/// packet's FIFO (`tx_fifo_size(.., in_eps, ..) + in_eps` words)?
#[must_use]
pub const fn fits(ram_depth: u32, mdwidth_bits: u32, prior_290a: bool, in_eps: u32) -> bool {
    let need = tx_fifo_size(mdwidth_bits, in_eps, prior_290a) as u64 + in_eps as u64;
    need <= ram_depth as u64
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_sizes() {
        // 64-bit bus: 1024 / 8 = 128 words before 2.90a, 129 after.
        assert_eq!(tx_fifo_size(64, 1, true), 129);
        assert_eq!(tx_fifo_size(64, 1, false), 130);
        assert_eq!(tx_fifo_size(64, 3, false), 388);
        assert_eq!(num_fifos(Some(Speed::Super), EpType::Bulk, 16, 1, 6), 6);
        assert_eq!(
            num_fifos(Some(Speed::Super), EpType::Interrupt, 16, 1, 6),
            1
        );
        assert_eq!(
            num_fifos(Some(Speed::High), EpType::Isochronous, 1, 3, 6),
            3
        );
        assert_eq!(num_fifos(Some(Speed::High), EpType::Bulk, 1, 1, 6), 2);
        assert_eq!(num_fifos(Some(Speed::Full), EpType::Interrupt, 1, 1, 6), 1);
        // 1024 words, ep0 IN holding 0x42, two IN endpoints unsized.
        let b = FifoBudget {
            ram_depth: 1024,
            fifo: 130,
            unsized_eps: 2,
            last_depth: 0x42,
            fifo0_start: 0,
            dwc3: true,
        };
        // Wants 4 packets: 3 * 130 = 390 more, 1024 - 262 - 66 = 696 left.
        assert_eq!(b.resize(4), Some((0x0042_0000 + 521, 0x42 + 521)));
        // Wants 6: 650 more than one, only 696 left: gets 650.
        assert_eq!(b.resize(6), Some((0x0042_0000 + 781, 0x42 + 781)));
        let full = FifoBudget {
            last_depth: 900,
            ..b
        };
        assert_eq!(full.resize(1), None);
        assert!(fits(1024, 64, false, 4));
        assert!(!fits(1024, 64, false, 8));
    }

    proptest! {
        /// A granted FIFO starts after the ones before it, has at least
        /// one packet and at most the want, and stays inside the RAM.
        #[test]
        fn resize_stays_in_ram(ram in 0u32..0x7000, fifo in 1u32..600, pending in 0u32..16,
                               last in 0u32..0x1_0000, n in 1u32..16, dwc3: bool) {
            let b = FifoBudget { ram_depth: ram, fifo, unsized_eps: pending, last_depth: last,
                                 fifo0_start: 0, dwc3 };
            if let Some((reg, new_last)) = b.resize(n) {
                let depth = b.depth_of(reg);
                prop_assert!(new_last < ram);
                prop_assert_eq!(new_last, last + depth);
                prop_assert_eq!(reg >> 16, last & 0xffff);
                prop_assert!(depth > fifo);
                prop_assert!(depth <= n * fifo + 1);
            }
        }
    }
}
