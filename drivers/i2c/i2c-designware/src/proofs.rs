//! Kani bounded proofs of the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-i2c-designware`. Each harness states a
//! property over every input of the given width. The SCL count formulas
//! divide a 64-bit product by 10^6, which CBMC bit-blasts slowly; their
//! harness bounds the clock and period so it finishes, and the proptests
//! in `timing` cover the full widths (see the README).

#![allow(dead_code)]

use crate::abort::{AbortSource, CAUSE_MASK, Cause};
use crate::regs::{CompParam1, Con, SDA_HOLD_MIN_VERS, SDA_HOLD_RX_MASK};
use crate::timing::{
    I2C_MAX_FAST_MODE_FREQ, SUPPORTED_SPEEDS, SclCounts, Speed, TimingInputs, cycles, fifo_depths,
    master_cfg, queue_budget, recv_len, round_bus_speed, rx_threshold, scl_hcnt, scl_lcnt,
    sda_hold, set_timings_master,
};
use i2c::ErrorKind;

/// `i2c_dw_handle_tx_abort`'s classification is total and ordered: any
/// NOACK wins (address NOACK over data NOACK), then arbitration loss,
/// then a general-call read, else I/O.
#[kani::proof]
fn abort_classification() {
    let raw: u32 = kani::any();
    let a = AbortSource(raw);
    let k = a.kind();
    if raw & 0x1f != 0 {
        assert!(k == ErrorKind::NoAck || k == ErrorKind::DataNak);
        assert!((k == ErrorKind::DataNak) == (raw & 0x17 == 0));
    } else if raw & (1 << 12) != 0 {
        assert!(k == ErrorKind::ArbitrationLost);
    } else if raw & (1 << 5) != 0 {
        assert!(k == ErrorKind::Invalid);
    } else {
        assert!(k == ErrorKind::Io);
    }
    assert!(a.flush_count() == raw >> 23);
}

/// Every cause bit maps to a cause and back.
#[kani::proof]
fn abort_cause_bits_roundtrip() {
    let bit: u32 = kani::any();
    match Cause::from_bit(bit) {
        Some(c) => {
            assert!(bit < 18 && c.bit() == bit);
            assert!(AbortSource(1 << bit).has(c));
            assert!(CAUSE_MASK & (1 << bit) != 0);
            assert!(!c.description().is_empty());
        }
        None => assert!(bit >= 18),
    }
}

/// `i2c_dw_set_fifo_size`: the depths are 1..=256 from the register, and
/// a preset never exceeds what a register reporting at least 2 allows.
#[kani::proof]
fn fifo_depths_bounded() {
    let raw: u32 = kani::any();
    let p = CompParam1(raw);
    let (tx, rx) = fifo_depths(p, None);
    assert!((1..=256).contains(&tx) && (1..=256).contains(&rx));
    let ptx: u32 = kani::any();
    let prx: u32 = kani::any();
    kani::assume(ptx != 0);
    let (t2, r2) = fifo_depths(p, Some((ptx, prx)));
    if tx >= 2 {
        assert!(t2 <= tx && r2 <= rx && t2 <= ptx && r2 <= prx);
    } else {
        assert!(t2 == ptx && r2 == prx);
    }
}

/// `i2c_dw_xfer_msg`'s inner loop never overfills a FIFO: the commands
/// one pass queues fit the TX room and the remaining message, a read's
/// fit the RX room and keep `rx_outstanding` within the RX depth, a
/// `RECV_LEN` read queues only its count byte, and nothing is queued
/// while the RX FIFO is full.
#[kani::proof]
fn queue_budget_never_overflows() {
    let remaining: usize = kani::any();
    let depth: u32 = kani::any();
    let txflr: u32 = kani::any();
    let rxflr: u32 = kani::any();
    let out: u32 = kani::any();
    let read: bool = kani::any();
    let recv: Option<bool> = if kani::any() { Some(kani::any()) } else { None };
    kani::assume(depth >= 1 && depth <= 256);
    kani::assume(txflr <= depth && rxflr <= depth && out <= depth);
    kani::assume(remaining <= 1 << 16);
    let n = queue_budget(
        remaining,
        depth - txflr,
        depth - rxflr,
        read,
        out,
        depth,
        recv,
    );
    assert!(n <= remaining);
    assert!(txflr as usize + n <= depth as usize);
    if rxflr == depth {
        assert!(n == 0);
    }
    if read {
        assert!(rxflr as usize + n <= depth as usize);
        assert!(out as usize + n <= depth as usize);
        if let Some(head) = recv {
            assert!(n <= usize::from(head));
        }
    }
}

/// The `IC_RX_TL` value always fits the register's range (below the RX
/// depth when the reads queued do) and is capped at half the FIFO while
/// more remains to be queued.
#[kani::proof]
fn rx_threshold_fits() {
    let out: u32 = kani::any();
    let depth: u32 = kani::any();
    let more: bool = kani::any();
    kani::assume(depth >= 1 && depth <= 256 && out <= depth);
    let tl = rx_threshold(out, depth, more);
    assert!(tl < depth);
    assert!(tl <= out.saturating_sub(1));
    if more && out > 0 && depth >= 2 {
        assert!(tl < depth / 2);
    }
}

/// `i2c_dw_recv_len`: whatever byte the target sends, the count is
/// 1..=32, the message is count + 1 (+ PEC) bytes and the reads still to
/// queue never exceed it.
#[kani::proof]
fn recv_len_total() {
    let raw: u8 = kani::any();
    let pec: bool = kani::any();
    let out: u32 = kani::any();
    let r = recv_len(raw, pec, out);
    assert!(r.count >= 1 && r.count <= 32);
    assert!(r.len == r.count as usize + 1 + usize::from(pec));
    assert!(r.len <= 34);
    assert!(r.to_queue <= r.len);
    if raw >= 1 && raw <= 32 {
        assert!(r.count == raw);
    }
}

/// `i2c_dw_configure_master` + the `BUS_CLEAR_CTRL` carry-over: master,
/// slave disabled, RESTART enabled, a valid speed, the firmware's bus
/// clear bit and nothing else.
#[kani::proof]
fn master_cfg_bits() {
    let hz: u32 = kani::any();
    let fw: u32 = kani::any();
    let c = master_cfg(hz, Con(fw));
    assert!(c.is_set(Con::MASTER) && c.is_set(Con::SLAVE_DISABLE) && c.is_set(Con::RESTART_EN));
    let s = c.get(Con::SPEED);
    assert!(s >= 1 && s <= 3);
    assert!((s == 1) == (hz == 100_000));
    assert!((s == 3) == (hz == 3_400_000));
    assert!(c.is_set(Con::BUS_CLEAR_CTRL) == Con(fw).is_set(Con::BUS_CLEAR_CTRL));
    assert!(c.0 & !(0x67 | 1 << 11) == 0);
}

/// `i2c_dw_acpi_round_bus_speed` returns a supported speed at or below
/// the input (or 0), and `Speed` round-trips every supported frequency.
#[kani::proof]
#[kani::unwind(6)]
fn bus_speed_rounding() {
    let hz: u32 = kani::any();
    let r = round_bus_speed(hz);
    if r == 0 {
        assert!(hz < 100_000);
    } else {
        assert!(r <= hz);
        assert!(SUPPORTED_SPEEDS.contains(&r));
        assert!(Speed::from_hz(r).map(Speed::hz) == Some(r));
    }
    if let Some(s) = Speed::from_hz(hz) {
        assert!(s.hz() == hz);
    }
}

/// `i2c_dw_set_sda_hold`: on a new enough controller the RX hold is never
/// zero and a requested TX hold is kept; on an old one nothing is written.
#[kani::proof]
fn sda_hold_rules() {
    let ver: u32 = kani::any();
    let cur: u32 = kani::any();
    let req: u32 = kani::any();
    let h = sda_hold(ver, cur, req);
    if ver >= SDA_HOLD_MIN_VERS {
        assert!(h.value & SDA_HOLD_RX_MASK != 0);
        let base = if req == 0 { cur } else { req };
        assert!(h.value & !SDA_HOLD_RX_MASK == base & !SDA_HOLD_RX_MASK);
        assert!(!h.too_old);
    } else {
        assert!(h.value == 0 && h.too_old == (req != 0));
    }
}

/// `i2c_dw_set_timings_master` with no input clock: every count comes
/// from the platform's preset or, where Linux would compute it, the
/// register's current value; high speed falls back to fast exactly when
/// `IC_COMP_PARAM_1` lacks it, zeroing the HS counts.
#[kani::proof]
fn timings_without_clock() {
    let i: u8 = kani::any();
    kani::assume(i < 4);
    let hz = SUPPORTED_SPEEDS[i as usize];
    let preset = SclCounts {
        ss_hcnt: kani::any(),
        ss_lcnt: kani::any(),
        fs_hcnt: kani::any(),
        fs_lcnt: kani::any(),
        fp_hcnt: kani::any(),
        fp_lcnt: kani::any(),
        hs_hcnt: kani::any(),
        hs_lcnt: kani::any(),
    };
    let current = SclCounts {
        ss_hcnt: kani::any(),
        ss_lcnt: kani::any(),
        fs_hcnt: kani::any(),
        fs_lcnt: kani::any(),
        fp_hcnt: 0,
        fp_lcnt: 0,
        hs_hcnt: kani::any(),
        hs_lcnt: kani::any(),
    };
    let param1 = CompParam1(kani::any());
    let t = set_timings_master(&TimingInputs {
        bus_freq_hz: hz,
        clk_khz: None,
        sda_fall_ns: kani::any(),
        scl_fall_ns: kani::any(),
        bus_capacitance_pf: kani::any(),
        clk_freq_optimized: kani::any(),
        preset,
        current,
        param1,
    });
    let c = t.counts;
    if preset.ss_hcnt != 0 && preset.ss_lcnt != 0 {
        assert!(c.ss_hcnt == preset.ss_hcnt && c.ss_lcnt == preset.ss_lcnt);
    } else {
        assert!(c.ss_hcnt == current.ss_hcnt && c.ss_lcnt == current.ss_lcnt);
    }
    let hs_capable = param1.get(CompParam1::MAX_SPEED_MODE) == 3;
    assert!(t.hs_fallback == (hz == 3_400_000 && !hs_capable));
    if t.hs_fallback {
        assert!(t.bus_freq_hz == I2C_MAX_FAST_MODE_FREQ && t.con_speed == 2);
        assert!(c.hs_hcnt == 0 && c.hs_lcnt == 0);
    } else {
        assert!(t.bus_freq_hz == hz);
    }
    if hz == 1_000_000 && preset.fp_hcnt != 0 && preset.fp_lcnt != 0 {
        assert!(c.fs_hcnt == preset.fp_hcnt && c.fs_lcnt == preset.fp_lcnt);
    }
}

/// The SCL count formulas: `HCNT + 3` and `LCNT + 1` are the cycles of
/// `ic_clk` in `tSYMBOL + tf`, plus the offset, for any clock and times
/// (they wrap as Linux's do), whatever [`cycles`] gives.
#[kani::proof]
#[kani::stub(cycles, any_cycles)]
fn scl_counts_round_to_nearest() {
    let (clk, t, tf): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    let offset: i32 = kani::any();
    let want = any_cycles(clk, t.wrapping_add(tf)).wrapping_add_signed(offset);
    assert_eq!(scl_hcnt(clk, t, tf, offset).wrapping_add(3), want);
    assert_eq!(scl_lcnt(clk, t, tf, offset).wrapping_add(1), want);
}

/// A number that depends on both.
fn any_cycles(clk: u32, ns: u32) -> u32 {
    clk.rotate_left(16) ^ ns
}

/// [`cycles`] rounds to the closest one: what is left of `clk * ns` and
/// half a million is from `0..10^6`. Bounded to clocks up to 2^20 kHz
/// (1 GHz) and 2^15 ns; the proptests cover the full widths.
#[kani::proof]
#[kani::solver(kissat)]
fn cycles_round_to_nearest() {
    let (clk, ns): (u32, u32) = (kani::any(), kani::any());
    kani::assume(clk < 1 << 20 && ns < 1 << 15);
    let up = u64::from(clk) * u64::from(ns) + 500_000;
    let left = up.wrapping_sub(u64::from(cycles(clk, ns)) * 1_000_000);
    assert!(left < 1_000_000);
}
