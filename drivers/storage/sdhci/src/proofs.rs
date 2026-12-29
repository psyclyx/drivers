//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-sdhci`. Each harness states a property over
//! all inputs of the given width; symbolic widths are bounded before any
//! arithmetic on them.

#![allow(dead_code)]

use crate::card::io::rw_shape;
use crate::card::ops::card_busy;
use crate::card::{Card, CardKind};
use crate::clock::{self, ClockInfo};
use crate::regs::{BlockSize, ClockControl, CommandReg, SPEC_200, SPEC_300};
use crate::wire::adma::{self, AdmaDesc, AdmaLayout, MAX_ADMA, MAX_ADMA_NO_ZEROLEN};
use crate::wire::cid::{stuff_bits, unstuff_bits};
use crate::wire::cmd::{CardStatus, Response};
use crate::wire::csd::Csd;
use crate::wire::ext_csd::switch_arg;
use crate::wire::ocr;
use crate::wire::scr::switch;
use crate::wire::{Direction, SwitchStatus};
use crate::{Error, Invalid, Unsupported};

/// `stuff_bits` then `unstuff_bits` returns the value truncated to the
/// field and leaves every other bit alone, for every field position.
#[kani::proof]
fn unstuff_stuff_roundtrip() {
    let start: u32 = kani::any();
    let size: u32 = kani::any();
    kani::assume(size >= 1 && size <= 32 && start < 128 && start + size <= 128);
    let orig: [u32; 4] = kani::any();
    let v: u32 = kani::any();
    let mut w = orig;
    stuff_bits(&mut w, start, size, v);
    let mask = if size == 32 {
        u32::MAX
    } else {
        (1 << size) - 1
    };
    assert_eq!(unstuff_bits(&w, start, size), v & mask);
    // A bit outside the field is unchanged.
    let probe: u32 = kani::any();
    kani::assume(probe < 128 && (probe < start || probe >= start + size));
    assert_eq!(unstuff_bits(&w, probe, 1), unstuff_bits(&orig, probe, 1));
}

/// The 136-bit response unshift is the inverse of the model packing for
/// the 120 bits the controller keeps.
#[kani::proof]
fn response_136_roundtrip() {
    let raw: [u32; 4] = kani::any();
    kani::assume(raw[3] >> 24 == 0);
    let r = Response::from_raw_136(raw, false);
    assert_eq!(r.words[3] & 0xff, 0);
    assert_eq!(r.to_raw_136(), raw);
}

/// The CSD decoders never panic, and a v2.0 SD CSD's capacity is
/// `(C_SIZE + 1) * 1024` sectors.
#[kani::proof]
fn csd_decoders_total() {
    let w: [u32; 4] = kani::any();
    let sduc: bool = kani::any();
    if let Some(c) = Csd::decode_sd(&w, sduc) {
        if c.structure == 1 {
            assert_eq!(c.sectors(), (u64::from(c.c_size) + 1) * 1024);
            assert!(c.blockaddr);
        }
        assert!(c.structure <= 2);
    }
    if let Some(c) = Csd::decode_mmc(&w) {
        assert!(c.structure != 0);
    }
}

/// `mmc_select_voltage`: the result is the highest common bit and the one
/// below it, within both windows; `None` exactly when nothing is shared
/// above the low-voltage bits.
#[kani::proof]
fn select_voltage() {
    let host: u32 = kani::any();
    let card: u32 = kani::any();
    let common = host & card & !0x7f;
    match ocr::select_voltage(host, card) {
        None => assert_eq!(common, 0),
        Some((o, bit)) => {
            assert!(bit >= 7 && bit <= 31);
            assert_eq!(u32::from(bit), 31 - common.leading_zeros());
            assert_eq!(o & !common, 0);
            assert!(o & (1 << bit) != 0);
        }
    }
}

/// Every power-register voltage maps from an OCR bit in its range, and
/// `vdd_bit` is `fls - 1`.
#[kani::proof]
fn vdd_mapping() {
    let bit: u8 = kani::any();
    kani::assume(bit < 32);
    if let Some(v) = ocr::power_control_voltage(bit) {
        assert!(v == 0x0a || v == 0x0c || v == 0x0e);
    }
    let o: u32 = kani::any();
    kani::assume(o != 0);
    assert_eq!(u32::from(ocr::vdd_bit(o)), 31 - o.leading_zeros());
}

/// The CMD6 arguments: SD sets exactly one group nibble; eMMC packs
/// access mode, index, value and command set.
#[kani::proof]
fn switch_arguments() {
    let set: bool = kani::any();
    let group: u8 = kani::any();
    let value: u8 = kani::any();
    kani::assume(group < 6);
    let a = switch::arg(set, group, value);
    assert_eq!(a >> 31, u32::from(set));
    assert_eq!((a >> (4 * group)) & 0xf, u32::from(value & 0xf));
    let other: u8 = kani::any();
    kani::assume(other < 6 && other != group);
    assert_eq!((a >> (4 * other)) & 0xf, 0xf);
    let (cs, idx, v): (u8, u8, u8) = (kani::any(), kani::any(), kani::any());
    let m = switch_arg(cs, idx, v);
    assert_eq!(m >> 24, 3);
    assert_eq!((m >> 16) as u8, idx);
    assert_eq!((m >> 8) as u8, v);
    assert_eq!(m as u8, cs);
}

/// The CMD6 status accessors index inside the 64 bytes for every group.
#[kani::proof]
fn switch_status_in_bounds() {
    let b: [u8; 64] = kani::any();
    let g: u8 = kani::any();
    kani::assume(g < 6);
    let st = SwitchStatus(&b);
    let _ = st.supported(g);
    assert!(st.selected(g) <= 0xf);
}

/// `SDHCI_MAKE_CMD` and `SDHCI_MAKE_BLKSZ` round-trip their fields.
#[kani::proof]
fn command_and_block_size_encoding() {
    let op: u8 = kani::any();
    let flags: u8 = kani::any();
    kani::assume(op < 64);
    let c = CommandReg::make(op, flags);
    assert_eq!(c.opcode(), op);
    assert_eq!(c.0 as u8, flags);
    let boundary: u16 = kani::any();
    let blksz: u16 = kani::any();
    kani::assume(boundary < 8 && blksz < 4096);
    let b = BlockSize::make(boundary, blksz);
    assert_eq!(b.get(BlockSize::BLKSZ), blksz);
    assert_eq!(b.get(BlockSize::SDMA_BOUNDARY), boundary);
}

/// The clock divider field round-trips its 10 bits.
#[kani::proof]
fn clock_divider_roundtrip() {
    let d: u16 = kani::any();
    kani::assume(d < 1024);
    let raw: u16 = kani::any();
    let c = ClockControl(raw).with_divider(d);
    assert_eq!(c.divider(), d);
}

/// `sdhci_calc_clk` on a v2.00 host: the divisor is a power of two up to
/// 256 and the card clock never exceeds the request (unless the request
/// is below the slowest the host can do).
#[kani::proof]
#[kani::unwind(10)]
fn calc_clk_v2_never_overclocks() {
    let max_mhz: u32 = kani::any();
    kani::assume(max_mhz >= 1 && max_mhz <= 255);
    let clock: u32 = kani::any();
    kani::assume(clock >= 100_000 && clock <= 255_000_000);
    let info = ClockInfo {
        version: SPEC_200,
        max_clk: max_mhz * 1_000_000,
        clk_mul: 0,
        div_zero_broken: false,
    };
    let c = clock::calc_clk(&info, clock, None, ClockControl(0));
    assert!(c.real_div.is_power_of_two() && c.real_div <= 256);
    if c.real_div < 256 {
        assert!(c.actual <= clock);
    }
}

/// `sdhci_calc_clk` on a v3.00 host without a multiplier: even divisors
/// (or 1), never overclocking. Bounded to card clocks of 10 MHz and up so
/// the divisor search unwinds in 13 steps (the 400 kHz identification
/// clock is covered by the unit tests and proptests).
#[kani::proof]
#[kani::unwind(15)]
fn calc_clk_v3_never_overclocks() {
    let max_mhz: u32 = kani::any();
    kani::assume(max_mhz >= 1 && max_mhz <= 255);
    let clock: u32 = kani::any();
    kani::assume(clock >= 10_000_000 && clock <= 255_000_000);
    let info = ClockInfo {
        version: SPEC_300,
        max_clk: max_mhz * 1_000_000,
        clk_mul: 0,
        div_zero_broken: false,
    };
    let c = clock::calc_clk(&info, clock, None, ClockControl(0));
    assert!(c.real_div == 1 || c.real_div % 2 == 0);
    assert!(c.real_div <= 26);
    assert!(c.actual <= clock);
}

/// `sdhci_calc_timeout`: the count never exceeds the maximum, and when it
/// is not "too big" the programmed timeout covers the target.
#[kani::proof]
#[kani::unwind(17)]
fn calc_timeout_covers_target() {
    let khz: u32 = kani::any();
    let max: u8 = kani::any();
    let target: u32 = kani::any();
    kani::assume(khz > 0 && max <= 14);
    let (count, too_big) = clock::calc_timeout(khz, max, Some(target), false);
    assert!(count <= max);
    if !too_big && target != 0 {
        let t = (((1u64 << 13) * 1000) / u64::from(khz)) << count;
        assert!(t >= u64::from(target));
    }
}

/// `mmc_set_data_timeout` never panics, and SD cards stay under Linux's
/// caps (100 ms read, 3 s write).
#[kani::proof]
fn data_timeout_bounds() {
    let sd: bool = kani::any();
    let write: bool = kani::any();
    let taac_ns: u32 = kani::any();
    let taac_clks: u16 = kani::any();
    let r2w: u32 = kani::any();
    let clock: u32 = kani::any();
    kani::assume(r2w < 8);
    let dir = if write {
        Direction::Write
    } else {
        Direction::Read
    };
    let (ns, clks) = clock::data_timeout(sd, taac_ns, taac_clks, r2w, dir, clock, false);
    if sd {
        let limit: u32 = if write { 3_000_000_000 } else { 100_000_000 };
        let _ = clks;
        assert!(ns <= limit + 999);
    }
}

/// `mmc_blk_rw_rq_prep`'s shape: a valid request never reaches past the
/// card, uses the multi-block opcode exactly when `blocks > 1`, and asks
/// for CMD12 exactly when it does not use CMD23.
#[kani::proof]
fn rw_shape_properties() {
    let mut c = Card::blank(
        if kani::any() {
            CardKind::Sd
        } else {
            CardKind::Mmc
        },
        0,
    );
    c.sectors = kani::any();
    c.blockaddr = kani::any();
    c.readonly = kani::any();
    let lba: u64 = kani::any();
    let blocks: u16 = kani::any();
    let host23: bool = kani::any();
    let write: bool = kani::any();
    let dir = if write {
        Direction::Write
    } else {
        Direction::Read
    };
    match rw_shape(&c, dir, lba, blocks, host23) {
        Ok(s) => {
            assert!(blocks > 0);
            assert!(lba + u64::from(blocks) <= c.sectors);
            let multi = blocks > 1;
            assert_eq!(s.cmd.opcode == 18 || s.cmd.opcode == 25, multi);
            assert_eq!(s.cmd.opcode >= 24, write);
            assert_eq!(s.stop, multi && s.sbc.is_none());
            if let Some(n) = s.sbc {
                assert_eq!(n, u32::from(blocks));
            }
            if c.blockaddr {
                assert_eq!(u64::from(s.cmd.arg), lba);
            } else {
                assert_eq!(u64::from(s.cmd.arg), lba * 512);
            }
            assert!(!(write && c.readonly));
        }
        Err(Error::Invalid(Invalid::BlockGeometry { .. })) => assert_eq!(blocks, 0),
        Err(Error::Unsupported(Unsupported::ReadOnly)) => assert!(write && c.readonly),
        Err(Error::Invalid(Invalid::Address)) => {}
        Err(_) => panic!("unexpected error"),
    }
}

/// `mmc_busy_cb`'s CMD13 test is decided by the two fields alone.
#[kani::proof]
fn card_busy_decision() {
    let raw: u32 = kani::any();
    let st = CardStatus(raw);
    let state = (raw >> 9) & 0xf;
    let ready = raw & (1 << 8) != 0;
    assert_eq!(card_busy(st), !(ready && state == 4));
}

/// ADMA descriptors round-trip through their bytes in every layout.
#[kani::proof]
fn adma_desc_roundtrip() {
    let attr: u16 = kani::any();
    let len: u16 = kani::any();
    let addr: u64 = kani::any();
    let which: u8 = kani::any();
    let layout = match which % 3 {
        0 => AdmaLayout::Addr32,
        1 => AdmaLayout::Addr64,
        _ => AdmaLayout::Addr64V4,
    };
    let addr = if layout.is_64() {
        addr
    } else {
        addr & 0xffff_ffff
    };
    let d = AdmaDesc { attr, len, addr };
    let (b, n) = d.to_le_bytes(layout);
    assert_eq!(n, layout.desc_size());
    assert_eq!(AdmaDesc::from_le_bytes(b, layout), d);
}

/// `descs_for`: each descriptor carries at most `max_adma` bytes and the
/// count is the fewest 32 KiB chunks plus the remainder.
#[kani::proof]
#[kani::unwind(5)]
fn adma_descs_for() {
    let len: u32 = kani::any();
    kani::assume(len <= 2 * adma::CHUNK + MAX_ADMA);
    let zerolen: bool = kani::any();
    let max = if zerolen {
        MAX_ADMA_NO_ZEROLEN
    } else {
        MAX_ADMA
    };
    let n = adma::descs_for(len, max);
    if len == 0 {
        assert_eq!(n, 0);
    } else {
        assert!(n >= 1);
        assert!(u64::from(len) <= (n as u64 - 1) * u64::from(adma::CHUNK) + u64::from(max));
    }
}

/// Every nonempty circular tuning window yields a passing tap in 0..16.
#[kani::proof]
#[kani::unwind(17)]
fn msm_phase() {
    let bits: u16 = kani::any();
    if let Some(tap) = crate::msm::choose_phase(bits) {
        assert!(tap < 16);
        assert!(bits & (1 << tap) != 0);
    } else {
        assert_eq!(bits, 0);
    }
}

/// Successful feedback counts are nearest integers with no truncation or
/// overflow even for an out-of-range rate supplied by a clock provider.
#[kani::proof]
fn msm_dll() {
    let hz: u32 = kani::any();
    let eight: bool = kani::any();
    let n = u64::from(hz) * if eight { 8 } else { 4 };
    if let Some(count) = crate::msm::feedback_count(hz, eight) {
        assert!(count > 0);
        assert!(n.abs_diff(u64::from(count) * 19_200_000) <= 9_600_000);
    } else {
        assert!(n < 9_600_000 || n >= 255 * 19_200_000 + 9_600_000);
    }
}

/// Host/current arithmetic is total for an unchecked VDD bit index.
#[kani::proof]
fn sdhci_supply() {
    let bit: u8 = kani::any();
    let raw: u32 = kani::any();
    let v = ocr::power_control_voltage(bit);
    let ma = ocr::host_max_current(bit, crate::regs::MaxCurrent(raw));
    assert!(ma <= 1020);
    if bit >= 32 {
        assert!(v.is_none() && ma == 0);
    }
}

/// Every data tag has disjoint task, link and payload records, each
/// entirely contained in the required allocation.
#[kani::proof]
fn cqhci_layout() {
    use crate::wire::cqhci::{DIRECT, Layout};
    let layout = Layout::new(kani::any(), kani::any(), kani::any());
    let tag: u8 = kani::any();
    kani::assume(tag < DIRECT);
    let off = layout.task_offset(tag);
    assert_eq!(off % 8, 0);
    assert_eq!(
        off + layout.task() + layout.link(),
        layout.task_offset(tag + 1)
    );
    assert!(layout.task_offset(tag + 1) < layout.list());
    let data = layout.data_offset(tag);
    assert_eq!(data % 8, 0);
    assert!(data >= layout.list());
    assert_eq!(data + layout.transfers(), layout.data_offset(tag + 1));
    assert!(layout.data_offset(tag + 1) <= layout.bytes());
    assert_eq!(layout.adma().desc_size(), layout.link());
}

/// CQHCI direction, priorities, count and crypto context occupy disjoint
/// wire bits for every valid 32-bit DUN.
#[kani::proof]
fn cqhci_task() {
    use crate::wire::cqhci::{Flags, Task};
    let read: bool = kani::any();
    let dir = if read {
        Direction::Read
    } else {
        Direction::Write
    };
    let blocks: u16 = kani::any();
    let lba: u32 = kani::any();
    let flags = Flags(kani::any());
    let slot: u8 = kani::any();
    let dun: u32 = kani::any();
    let ctx = qcom_ice::Context {
        slot,
        data_unit: 512,
        dun: u64::from(dun),
    };
    let t = Task::data(lba, blocks, dir, flags, Some(ctx));
    assert_eq!(t.control >> 16, u32::from(blocks));
    assert_eq!((t.control >> 12) & 1, u32::from(read));
    assert_eq!(t.control & 63, 47);
    assert_eq!(t.argument, lba);
    assert_eq!(t.crypto as u32, dun);
    assert_eq!((t.crypto >> 32) as u8, slot);
    assert_eq!(t.crypto >> 40, 128);
}

#[kani::proof]
fn sdcc_byte_rate() {
    use crate::{BusWidth, msm::byte_rate};
    let hz: u32 = kani::any();
    let w = match kani::any::<u8>() {
        0 => BusWidth::W1,
        1 => BusWidth::W4,
        _ => BusWidth::W8,
    };
    let rate = byte_rate(hz, w);
    assert!(rate <= hz);
    assert_eq!(u64::from(rate), (u64::from(hz) * u64::from(w.lines())) / 8);
}
