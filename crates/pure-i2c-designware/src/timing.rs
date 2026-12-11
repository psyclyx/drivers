//! The pure arithmetic of the driver: SCL high/low counts
//! (`i2c_dw_scl_hcnt`, `i2c_dw_scl_lcnt`, `i2c_dw_set_timings_master`),
//! the speed selection (`i2c_dw_configure_master`,
//! `i2c_dw_validate_speed`, `i2c_dw_adjust_bus_speed`), the SDA hold
//! value (`i2c_dw_set_sda_hold`, the platform driver's ns conversion),
//! the FIFO depths (`i2c_dw_set_fifo_size`) and the per-step FIFO
//! budgets of the transfer state machine (`i2c_dw_xfer_msg`,
//! `i2c_dw_recv_len`). Nothing here touches a register.

use crate::regs::{
    COMP_PARAM_1_SPEED_MODE_HIGH, CompParam1, Con, FIFO_MIN_DEPTH, SDA_HOLD_MIN_VERS,
    SDA_HOLD_RX_MASK, SDA_HOLD_RX_SHIFT, SPEED_FAST, SPEED_HIGH, SPEED_STD,
};

/// `I2C_MAX_STANDARD_MODE_FREQ`.
pub const I2C_MAX_STANDARD_MODE_FREQ: u32 = 100_000;
/// `I2C_MAX_FAST_MODE_FREQ`.
pub const I2C_MAX_FAST_MODE_FREQ: u32 = 400_000;
/// `I2C_MAX_FAST_MODE_PLUS_FREQ`.
pub const I2C_MAX_FAST_MODE_PLUS_FREQ: u32 = 1_000_000;
/// `I2C_MAX_HIGH_SPEED_MODE_FREQ`.
pub const I2C_MAX_HIGH_SPEED_MODE_FREQ: u32 = 3_400_000;

/// `supported_speeds[]`, fastest first.
pub const SUPPORTED_SPEEDS: [u32; 4] = [
    I2C_MAX_HIGH_SPEED_MODE_FREQ,
    I2C_MAX_FAST_MODE_PLUS_FREQ,
    I2C_MAX_FAST_MODE_FREQ,
    I2C_MAX_STANDARD_MODE_FREQ,
];

/// The fall time Linux assumes when the firmware gives none (300 ns).
pub const DEFAULT_FALL_NS: u32 = 300;

/// `DW_IC_DEFAULT_BUS_CAPACITANCE_pF`.
pub const DEFAULT_BUS_CAPACITANCE_PF: u32 = 100;

/// `MICRO`.
const MICRO: u64 = 1_000_000;

/// `DIV_ROUND_CLOSEST_ULL(x, MICRO)`.
#[inline]
#[must_use]
pub const fn div_round_closest_micro(x: u64) -> u64 {
    // x <= (2^32-1)^2 for every caller, so the addition cannot overflow;
    // wrapping keeps C's semantics for any other input.
    x.wrapping_add(MICRO / 2) / MICRO
}

/// `i2c_dw_scl_hcnt` with a known clock: `IC_[FS]S_SCL_HCNT + 3 >=
/// IC_CLK * (tHD;STA + tf)`, rounded to the closest count. `ic_clk_khz`
/// is the input clock in kHz, the times in ns. Linux's unsigned
/// arithmetic wraps; so does this (the result is truncated to 16 bits
/// where it is stored).
#[inline]
#[must_use]
pub const fn scl_hcnt(ic_clk_khz: u32, t_symbol_ns: u32, tf_ns: u32, offset: i32) -> u32 {
    let cycles =
        div_round_closest_micro(ic_clk_khz as u64 * t_symbol_ns.wrapping_add(tf_ns) as u64);
    (cycles as u32)
        .wrapping_sub(3)
        .wrapping_add(offset.cast_unsigned())
}

/// `i2c_dw_scl_lcnt` with a known clock: `IC_[FS]S_SCL_LCNT + 1 >=
/// IC_CLK * (tLOW + tf)`.
#[inline]
#[must_use]
pub const fn scl_lcnt(ic_clk_khz: u32, t_low_ns: u32, tf_ns: u32, offset: i32) -> u32 {
    let cycles = div_round_closest_micro(ic_clk_khz as u64 * t_low_ns.wrapping_add(tf_ns) as u64);
    (cycles as u32)
        .wrapping_sub(1)
        .wrapping_add(offset.cast_unsigned())
}

/// The I2C bus modes Linux's DesignWare driver supports.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Speed {
    /// 100 kHz.
    Standard,
    /// 400 kHz.
    Fast,
    /// 1 MHz (programmed as fast mode with its own counts).
    FastPlus,
    /// 3.4 MHz.
    High,
}

impl Speed {
    /// `i2c_dw_validate_speed`: one of the four supported frequencies.
    #[must_use]
    pub const fn from_hz(hz: u32) -> Option<Self> {
        match hz {
            I2C_MAX_STANDARD_MODE_FREQ => Some(Speed::Standard),
            I2C_MAX_FAST_MODE_FREQ => Some(Speed::Fast),
            I2C_MAX_FAST_MODE_PLUS_FREQ => Some(Speed::FastPlus),
            I2C_MAX_HIGH_SPEED_MODE_FREQ => Some(Speed::High),
            _ => None,
        }
    }

    /// The bus frequency.
    #[must_use]
    pub const fn hz(self) -> u32 {
        match self {
            Speed::Standard => I2C_MAX_STANDARD_MODE_FREQ,
            Speed::Fast => I2C_MAX_FAST_MODE_FREQ,
            Speed::FastPlus => I2C_MAX_FAST_MODE_PLUS_FREQ,
            Speed::High => I2C_MAX_HIGH_SPEED_MODE_FREQ,
        }
    }

    /// The `IC_CON.SPEED` value `i2c_dw_configure_master` picks: standard
    /// for 100 kHz, high for 3.4 MHz, fast for everything else.
    #[must_use]
    pub const fn con_speed(self) -> u32 {
        match self {
            Speed::Standard => SPEED_STD,
            Speed::High => SPEED_HIGH,
            Speed::Fast | Speed::FastPlus => SPEED_FAST,
        }
    }
}

/// `i2c_dw_configure_master`'s `master_cfg`: master, slave disabled,
/// RESTART enabled, the speed bits for `bus_freq_hz`; plus
/// `BUS_CLEAR_CTRL` when the firmware left it set in `IC_CON`
/// (`i2c_dw_probe_master`).
#[must_use]
pub const fn master_cfg(bus_freq_hz: u32, firmware_con: Con) -> Con {
    let speed = match bus_freq_hz {
        I2C_MAX_STANDARD_MODE_FREQ => SPEED_STD,
        I2C_MAX_HIGH_SPEED_MODE_FREQ => SPEED_HIGH,
        _ => SPEED_FAST,
    };
    let mut c = Con(0)
        .with(Con::MASTER, 1)
        .with(Con::SLAVE_DISABLE, 1)
        .with(Con::RESTART_EN, 1)
        .with(Con::SPEED, speed);
    if firmware_con.is_set(Con::BUS_CLEAR_CTRL) {
        c = c.with(Con::BUS_CLEAR_CTRL, 1);
    }
    c
}

/// `i2c_dw_acpi_round_bus_speed`: an ACPI `I2cSerialBus` speed rounded
/// down to the nearest supported one (0 if below 100 kHz or absent).
#[must_use]
pub const fn round_bus_speed(acpi_hz: u32) -> u32 {
    let mut i = 0;
    while i < SUPPORTED_SPEEDS.len() {
        if acpi_hz >= SUPPORTED_SPEEDS[i] {
            return SUPPORTED_SPEEDS[i];
        }
        i += 1;
    }
    0
}

/// `i2c_dw_adjust_bus_speed`: combine the `clock-frequency` property
/// (`prop_hz`, 0 if absent) with the rounded ACPI speed: the lower of
/// the two when both exist, whichever exists otherwise, else fast mode.
#[must_use]
pub const fn adjust_bus_speed(prop_hz: u32, acpi_hz: u32) -> u32 {
    let acpi = round_bus_speed(acpi_hz);
    if acpi != 0 && prop_hz != 0 {
        if prop_hz < acpi { prop_hz } else { acpi }
    } else if acpi != 0 || prop_hz != 0 {
        if prop_hz > acpi { prop_hz } else { acpi }
    } else {
        I2C_MAX_FAST_MODE_FREQ
    }
}

/// `10 / bus_freq` seconds in µs, rounded (`__i2c_dw_disable`'s wait
/// after setting `IC_ENABLE` before `ABORT`: "10 times the signaling
/// period"). 25 µs at 400 kHz.
#[must_use]
pub const fn enable_settle_us(bus_freq_hz: u32) -> u64 {
    if bus_freq_hz == 0 {
        return 0;
    }
    let d = bus_freq_hz as u64;
    (10 * MICRO + d / 2) / d
}

/// The SCL high/low counts for every mode (`dev->ss_hcnt` and friends;
/// a zero means "not given").
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SclCounts {
    /// Standard mode HCNT.
    pub ss_hcnt: u16,
    /// Standard mode LCNT.
    pub ss_lcnt: u16,
    /// Fast mode HCNT.
    pub fs_hcnt: u16,
    /// Fast mode LCNT.
    pub fs_lcnt: u16,
    /// Fast mode plus HCNT (programmed into the FS registers).
    pub fp_hcnt: u16,
    /// Fast mode plus LCNT.
    pub fp_lcnt: u16,
    /// High speed HCNT.
    pub hs_hcnt: u16,
    /// High speed LCNT.
    pub hs_lcnt: u16,
}

/// The inputs of `i2c_dw_set_timings_master`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimingInputs {
    /// `t->bus_freq_hz` (validated).
    pub bus_freq_hz: u32,
    /// `i2c_dw_clk_rate`: the input clock in kHz; `None` makes every
    /// count Linux would compute come from the register's current value
    /// instead.
    pub clk_khz: Option<u32>,
    /// `t->sda_fall_ns` (0 = [`DEFAULT_FALL_NS`]).
    pub sda_fall_ns: u32,
    /// `t->scl_fall_ns` (0 = [`DEFAULT_FALL_NS`]).
    pub scl_fall_ns: u32,
    /// `dev->bus_capacitance_pF`.
    pub bus_capacitance_pf: u32,
    /// `dev->clk_freq_optimized`.
    pub clk_freq_optimized: bool,
    /// Counts the platform supplied (`dw_scl_sda_cfg`, ACPI `SSCN`...).
    pub preset: SclCounts,
    /// The current register values (read when `clk_khz` is `None`).
    pub current: SclCounts,
    /// `IC_COMP_PARAM_1`.
    pub param1: CompParam1,
}

/// What `i2c_dw_set_timings_master` settles on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MasterTimings {
    /// The SS, FS and HS counts to program (FS holds the fast-plus counts
    /// at 1 MHz).
    pub counts: SclCounts,
    /// The bus frequency after the high-speed fallback.
    pub bus_freq_hz: u32,
    /// The `IC_CON.SPEED` value after the fallback.
    pub con_speed: u32,
    /// High speed was requested but `IC_COMP_PARAM_1` does not offer it
    /// ("High Speed not supported!"): fell back to fast mode.
    pub hs_fallback: bool,
}

/// `i2c_dw_set_timings_master` as a pure function.
#[must_use]
pub fn set_timings_master(inp: &TimingInputs) -> MasterTimings {
    let sda_f = if inp.sda_fall_ns == 0 {
        DEFAULT_FALL_NS
    } else {
        inp.sda_fall_ns
    };
    let scl_f = if inp.scl_fall_ns == 0 {
        DEFAULT_FALL_NS
    } else {
        inp.scl_fall_ns
    };
    // i2c_dw_scl_[hl]cnt with ic_clk == 0 reads the register instead.
    let hcnt = |cur: u16, t: u32| match inp.clk_khz {
        Some(k) if k != 0 => scl_hcnt(k, t, sda_f, 0) as u16,
        _ => cur,
    };
    let lcnt = |cur: u16, t: u32| match inp.clk_khz {
        Some(k) if k != 0 => scl_lcnt(k, t, scl_f, 0) as u16,
        _ => cur,
    };
    let mut c = inp.preset;
    let cur = inp.current;
    if c.ss_hcnt == 0 || c.ss_lcnt == 0 {
        c.ss_hcnt = hcnt(cur.ss_hcnt, 4000); // tHD;STA = tHIGH = 4.0 us
        c.ss_lcnt = lcnt(cur.ss_lcnt, 4700); // tLOW = 4.7 us
    }
    if inp.bus_freq_hz == I2C_MAX_FAST_MODE_PLUS_FREQ {
        if c.fp_hcnt != 0 && c.fp_lcnt != 0 {
            c.fs_hcnt = c.fp_hcnt;
            c.fs_lcnt = c.fp_lcnt;
        } else {
            c.fs_hcnt = hcnt(cur.fs_hcnt, 260); // tHIGH = 260 ns
            c.fs_lcnt = lcnt(cur.fs_lcnt, 500); // tLOW = 500 ns
        }
    }
    if c.fs_hcnt == 0 || c.fs_lcnt == 0 {
        c.fs_hcnt = hcnt(cur.fs_hcnt, 600); // tHD;STA = tHIGH = 0.6 us
        c.fs_lcnt = lcnt(cur.fs_lcnt, 1300); // tLOW = 1.3 us
    }
    let mut out = MasterTimings {
        counts: c,
        bus_freq_hz: inp.bus_freq_hz,
        con_speed: master_cfg(inp.bus_freq_hz, Con(0)).get(Con::SPEED),
        hs_fallback: false,
    };
    if out.con_speed == SPEED_HIGH {
        if inp.param1.get(CompParam1::MAX_SPEED_MODE) != COMP_PARAM_1_SPEED_MODE_HIGH {
            out.bus_freq_hz = I2C_MAX_FAST_MODE_FREQ;
            out.con_speed = SPEED_FAST;
            out.counts.hs_hcnt = 0;
            out.counts.hs_lcnt = 0;
            out.hs_fallback = true;
        } else if c.hs_hcnt == 0 || c.hs_lcnt == 0 {
            // The databook's legal bus capacitances are 100 pF and 400 pF.
            let (t_high, t_low) = if inp.bus_capacitance_pf >= 400 {
                (if inp.clk_freq_optimized { 160 } else { 120 }, 320)
            } else {
                (60, if inp.clk_freq_optimized { 120 } else { 160 })
            };
            out.counts.hs_hcnt = hcnt(cur.hs_hcnt, t_high);
            out.counts.hs_lcnt = lcnt(cur.hs_lcnt, t_low);
        }
    }
    out
}

/// What `i2c_dw_set_sda_hold` decides.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SdaHold {
    /// The `IC_SDA_HOLD` value to program (0 = leave the register alone).
    pub value: u32,
    /// A hold time was requested on a controller older than 1.11a
    /// ("Hardware too old to adjust SDA hold time.").
    pub too_old: bool,
}

/// `i2c_dw_set_sda_hold`: on a controller of version
/// [`SDA_HOLD_MIN_VERS`] or later, keep the register's value if nothing
/// was requested, and force a non-zero RX hold (the workaround for
/// "TX arbitration lost in case I2C slave pulls SDA down too quickly");
/// on an older one a request is dropped.
#[must_use]
pub const fn sda_hold(comp_version: u32, current: u32, requested: u32) -> SdaHold {
    if comp_version >= SDA_HOLD_MIN_VERS {
        let mut v = if requested == 0 { current } else { requested };
        if v & SDA_HOLD_RX_MASK == 0 {
            v |= 1 << SDA_HOLD_RX_SHIFT;
        }
        SdaHold {
            value: v,
            too_old: false,
        }
    } else {
        SdaHold {
            value: 0,
            too_old: requested != 0,
        }
    }
}

/// `dw_i2c_plat_probe`: an `i2c-sda-hold-time-ns` property in clock
/// cycles, `DIV_S64_ROUND_CLOSEST(clk_khz * sda_hold_ns, MICRO)`.
#[must_use]
pub const fn sda_hold_from_ns(clk_khz: u32, sda_hold_ns: u32) -> u32 {
    div_round_closest_micro(clk_khz as u64 * sda_hold_ns as u64) as u32
}

/// `i2c_dw_set_fifo_size`: the TX and RX depths from `IC_COMP_PARAM_1`
/// (field + 1, so 1..=256), or the interface driver's preset clamped to
/// what the hardware reports when it reports at least
/// [`FIFO_MIN_DEPTH`].
#[must_use]
pub const fn fifo_depths(param1: CompParam1, preset: Option<(u32, u32)>) -> (u32, u32) {
    let tx = param1.get(CompParam1::TX_BUFFER_DEPTH) + 1;
    let rx = param1.get(CompParam1::RX_BUFFER_DEPTH) + 1;
    match preset {
        None | Some((0, _)) => (tx, rx),
        Some((ptx, prx)) => {
            if tx >= FIFO_MIN_DEPTH {
                (
                    if ptx < tx { ptx } else { tx },
                    if prx < rx { prx } else { rx },
                )
            } else {
                (ptx, prx)
            }
        }
    }
}

/// How many commands one pass of `i2c_dw_xfer_msg`'s inner loop queues
/// for the current message: bounded by what is left of it, the room in
/// the TX FIFO (`tx_room`) and, for every command (Linux tests
/// `rx_limit > 0` for writes too), the room in the RX FIFO (`rx_room`);
/// a read is further bounded by the RX FIFO room and by
/// `rx_fifo_depth - rx_outstanding` ("Avoid rx buffer overrun"), and a
/// `RECV_LEN` read whose length byte has not arrived queues only that
/// byte (`recv_len_head`: nothing of it queued yet).
#[inline]
#[must_use]
pub const fn queue_budget(
    remaining: usize,
    tx_room: u32,
    rx_room: u32,
    read: bool,
    rx_outstanding: u32,
    rx_fifo_depth: u32,
    recv_len: Option<bool>,
) -> usize {
    if rx_room == 0 {
        return 0;
    }
    let mut n = min_usize(remaining, tx_room as usize);
    if read {
        n = min_usize(n, rx_room as usize);
        n = min_usize(n, rx_fifo_depth.saturating_sub(rx_outstanding) as usize);
        if let Some(head) = recv_len {
            n = min_usize(n, if head { 1 } else { 0 });
        }
    }
    n
}

#[inline(always)]
const fn min_usize(a: usize, b: usize) -> usize {
    if a < b { a } else { b }
}

/// The `IC_RX_TL` value `i2c_dw_xfer_msg` programs: the reads queued, so
/// one `RX_FULL` covers the burst, capped at half the FIFO while messages
/// remain to be queued; minus one (the register counts from 0).
#[inline]
#[must_use]
pub const fn rx_threshold(rx_outstanding: u32, rx_fifo_depth: u32, more_to_queue: bool) -> u32 {
    let mut tl = rx_outstanding;
    if more_to_queue && tl > rx_fifo_depth / 2 {
        tl = rx_fifo_depth / 2;
    }
    if tl == 0 { 0 } else { tl - 1 }
}

/// `i2c_dw_recv_len` and the length check before it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecvLen {
    /// The count byte as stored (an invalid count, 0 or above 32, is
    /// replaced by 1 so the transaction can still end with a STOP).
    pub count: u8,
    /// The message's length now: count byte, data, PEC.
    pub len: usize,
    /// Read commands still to queue (`dev->tx_buf_len`).
    pub to_queue: usize,
}

/// The length byte `raw` of an `I2C_M_RECV_LEN` read arrived with
/// `rx_outstanding` reads queued (itself included).
#[inline]
#[must_use]
pub const fn recv_len(raw: u8, pec: bool, rx_outstanding: u32) -> RecvLen {
    let count = if raw == 0 || raw as usize > pure_i2c::I2C_SMBUS_BLOCK_MAX {
        1
    } else {
        raw
    };
    let len = count as usize + if pec { 2 } else { 1 };
    let out = rx_outstanding as usize;
    RecvLen {
        count,
        len,
        to_queue: len - min_usize(len, out),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// The Linux formula in 128-bit signed arithmetic, then C's wrap.
    fn ref_cnt(clk: u32, t: u32, tf: u32, sub: i128, offset: i32) -> u32 {
        let sum = u128::from(t.wrapping_add(tf));
        let x = u128::from(clk) * sum;
        let cycles = ((x + 500_000) / 1_000_000).cast_signed();
        (cycles - sub + i128::from(offset)).rem_euclid(1 << 32) as u32
    }

    #[test]
    fn known_counts() {
        // 100 MHz input clock (Elkhart Lake PSE, navi): SS 4.0 us + 300 ns.
        assert_eq!(scl_hcnt(100_000, 4000, 300, 0), 427);
        assert_eq!(scl_lcnt(100_000, 4700, 300, 0), 499);
        assert_eq!(scl_hcnt(100_000, 600, 300, 0), 87);
        assert_eq!(scl_lcnt(100_000, 1300, 300, 0), 159);
        // 25 MHz (Medfield).
        assert_eq!(scl_hcnt(25_000, 4000, 300, 0), 105);
        assert_eq!(scl_lcnt(25_000, 4700, 300, 0), 124);
        // Underflow wraps as in C.
        assert_eq!(scl_hcnt(1, 1, 0, 0), u32::MAX - 2);
    }

    #[test]
    fn speeds() {
        assert_eq!(round_bus_speed(399_999), 100_000);
        assert_eq!(round_bus_speed(5_000_000), 3_400_000);
        assert_eq!(round_bus_speed(10), 0);
        assert_eq!(adjust_bus_speed(0, 0), 400_000);
        assert_eq!(adjust_bus_speed(1_000_000, 400_000), 400_000);
        assert_eq!(adjust_bus_speed(0, 1_000_000), 1_000_000);
        assert_eq!(adjust_bus_speed(100_000, 0), 100_000);
        assert_eq!(enable_settle_us(400_000), 25);
        assert_eq!(enable_settle_us(100_000), 100);
        assert_eq!(enable_settle_us(3_400_000), 3);
        let c = master_cfg(400_000, Con(1 << 11));
        assert_eq!(c.0, 0x65 | (1 << 11));
        assert_eq!(master_cfg(100_000, Con(0)).0, 0x63);
        assert_eq!(master_cfg(3_400_000, Con(0)).0, 0x67);
        assert_eq!(master_cfg(1_000_000, Con(0)).0, 0x65);
    }

    #[test]
    fn timings_follow_linux() {
        let base = TimingInputs {
            bus_freq_hz: 400_000,
            clk_khz: Some(100_000),
            sda_fall_ns: 0,
            scl_fall_ns: 0,
            bus_capacitance_pf: 100,
            clk_freq_optimized: false,
            preset: SclCounts::default(),
            current: SclCounts::default(),
            param1: CompParam1(2 << 2),
        };
        let t = set_timings_master(&base);
        assert_eq!(
            (
                t.counts.ss_hcnt,
                t.counts.ss_lcnt,
                t.counts.fs_hcnt,
                t.counts.fs_lcnt
            ),
            (427, 499, 87, 159)
        );
        assert_eq!(
            (t.counts.hs_hcnt, t.con_speed, t.hs_fallback),
            (0, 2, false)
        );
        // Fast plus without presets: 260/500 ns.
        let fp = set_timings_master(&TimingInputs {
            bus_freq_hz: 1_000_000,
            ..base
        });
        assert_eq!((fp.counts.fs_hcnt, fp.counts.fs_lcnt), (53, 79));
        // High speed on a fast-only controller falls back.
        let hs = set_timings_master(&TimingInputs {
            bus_freq_hz: 3_400_000,
            ..base
        });
        assert!(hs.hs_fallback);
        assert_eq!((hs.bus_freq_hz, hs.con_speed), (400_000, 2));
        let hs = set_timings_master(&TimingInputs {
            bus_freq_hz: 3_400_000,
            param1: CompParam1(3 << 2),
            ..base
        });
        assert_eq!((hs.counts.hs_hcnt, hs.counts.hs_lcnt), (33, 45));
        // No clock: the registers' current values.
        let cur = SclCounts {
            ss_hcnt: 0x190,
            ss_lcnt: 0x1d6,
            fs_hcnt: 0x3c,
            fs_lcnt: 0x82,
            ..SclCounts::default()
        };
        let nc = set_timings_master(&TimingInputs {
            clk_khz: None,
            current: cur,
            ..base
        });
        assert_eq!(nc.counts, cur);
        // Presets win (Baytrail's table).
        let byt = SclCounts {
            ss_hcnt: 0x200,
            fs_hcnt: 0x55,
            ss_lcnt: 0x200,
            fs_lcnt: 0x99,
            ..SclCounts::default()
        };
        let b = set_timings_master(&TimingInputs {
            clk_khz: None,
            preset: byt,
            ..base
        });
        assert_eq!(b.counts, byt);
    }

    #[test]
    fn sda_hold_rules() {
        assert_eq!(sda_hold(0x3230_312a, 0x1, 0).value, 0x0001_0001);
        assert_eq!(sda_hold(0x3230_312a, 0x1, 0x6).value, 0x0001_0006);
        assert_eq!(sda_hold(0x3230_312a, 0, 0x0002_0009).value, 0x0002_0009);
        assert_eq!(
            sda_hold(0x3130_312a, 7, 9),
            SdaHold {
                value: 0,
                too_old: true
            }
        );
        assert_eq!(sda_hold_from_ns(133_000, 42), 6);
        assert_eq!(sda_hold_from_ns(120_000, 230), 28);
    }

    /// `i2c_dw_xfer_msg`'s inner loop, counting the commands it queues.
    fn ref_budget(
        mut buf_len: usize,
        tx_room: u32,
        rx_room: u32,
        read: bool,
        mut out: u32,
        depth: u32,
        recv: Option<bool>,
    ) -> usize {
        let (mut tx, mut rx) = (i64::from(tx_room), i64::from(rx_room));
        let len = buf_len;
        let mut n = 0;
        while buf_len > 0 && tx > 0 && rx > 0 {
            if read {
                if out >= depth {
                    break;
                }
                // `buf_len < msgs[i].len`: something of it already queued.
                let queued_before = recv == Some(false) || buf_len < len;
                if recv.is_some() && queued_before {
                    break;
                }
                rx -= 1;
                out += 1;
            }
            tx -= 1;
            buf_len -= 1;
            n += 1;
        }
        n
    }

    proptest! {
        #[test]
        fn hcnt_lcnt_match_reference(clk: u32, t in 0u32..100_000, tf in 0u32..10_000, offset in -8i32..8) {
            prop_assert_eq!(scl_hcnt(clk, t, tf, offset), ref_cnt(clk, t, tf, 3, offset));
            prop_assert_eq!(scl_lcnt(clk, t, tf, offset), ref_cnt(clk, t, tf, 1, offset));
        }

        /// With a realistic clock (>= 1 MHz) the counts meet the period they
        /// were asked for: (cnt + 3) / clk >= t + tf, within half a cycle.
        #[test]
        fn counts_cover_the_period(clk in 1_000u32..1_000_000, t in 60u32..5_000, tf in 0u32..1_000) {
            // `scl_hcnt` wraps below 3 cycles as Linux does; undo it the same way.
            let h = u64::from(scl_hcnt(clk, t, tf, 0).wrapping_add(3));
            let want_x1e6 = u64::from(clk) * u64::from(t + tf);
            prop_assert!(h * 1_000_000 + 500_000 >= want_x1e6);
            prop_assert!(h * 1_000_000 <= want_x1e6 + 500_000);
        }

        #[test]
        fn budget_matches_linux_loop(
            buf_len in 0usize..80, tx_room in 0u32..70, rx_room in 0u32..70,
            read: bool, out in 0u32..70, depth in 1u32..65, recv in proptest::option::of(any::<bool>()),
        ) {
            let recv = if read { recv } else { None };
            // A RECV_LEN head means nothing of the message has been queued.
            let n = queue_budget(buf_len, tx_room, rx_room, read, out, depth, recv);
            let r = ref_budget(buf_len, tx_room, rx_room, read, out, depth, recv);
            prop_assert_eq!(n, r);
        }

        #[test]
        fn fifo_depths_in_range(raw: u32, preset in proptest::option::of((0u32..300, 0u32..300))) {
            let (tx, rx) = fifo_depths(CompParam1(raw), preset);
            let htx = (raw >> 16 & 0xff) + 1;
            let hrx = (raw >> 8 & 0xff) + 1;
            match preset {
                None | Some((0, _)) => prop_assert_eq!((tx, rx), (htx, hrx)),
                Some((p, q)) if htx >= 2 => prop_assert_eq!((tx, rx), (p.min(htx), q.min(hrx))),
                Some(pq) => prop_assert_eq!((tx, rx), pq),
            }
        }

        #[test]
        fn recv_len_bounds(raw: u8, pec: bool, out in 0u32..300) {
            let r = recv_len(raw, pec, out);
            prop_assert!((1..=32).contains(&r.count));
            prop_assert_eq!(r.len, usize::from(r.count) + 1 + usize::from(pec));
            prop_assert!(r.to_queue <= r.len);
            prop_assert_eq!(r.to_queue, r.len.saturating_sub(out as usize));
        }

        #[test]
        fn rx_threshold_bounded(out in 0u32..=256, depth in 1u32..=256, more: bool) {
            let tl = rx_threshold(out, depth, more);
            if more { prop_assert!(tl < (depth / 2).max(1) || out == 0); }
            prop_assert!(tl <= out.saturating_sub(1));
        }
    }
}
