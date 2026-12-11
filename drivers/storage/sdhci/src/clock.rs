//! Clock divider and timeout arithmetic, pure (`sdhci_calc_clk`,
//! `sdhci_calc_timeout`, `sdhci_target_timeout`, `sdhci_calc_sw_timeout`,
//! `mmc_set_data_timeout`).
//!
//! Every function here is a total function of its arguments so it can be
//! proved (`src/proofs.rs`) and property-tested against a model of the
//! Linux code it mirrors.

use core::time::Duration;

use crate::regs::{ClockControl, MAX_DIV_SPEC_200, MAX_DIV_SPEC_300, Preset, SPEC_300};
use crate::wire::Direction;

/// Saturate a `u64` into a `u32` (`min` is not `const` on stable).
#[inline]
#[must_use]
pub const fn sat_u32(v: u64) -> u32 {
    if v > u32::MAX as u64 {
        u32::MAX
    } else {
        v as u32
    }
}

/// The result of [`calc_clk`]: what to write and what the card will see.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ClockCalc {
    /// The `CLOCK_CONTROL` value before `INT_EN`/`CARD_EN` are added: the
    /// divider fields and `PROG_CLOCK_MODE`.
    pub ctrl: ClockControl,
    /// The frequency the card actually gets (`mmc->actual_clock`), 0 if
    /// the divider could not be derived.
    pub actual: u32,
    /// The real divider the frequency was computed with (`real_div`).
    pub real_div: u32,
}

/// The host clock parameters `sdhci_setup_host` derives from the
/// capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ClockInfo {
    /// `host->version` (`SPEC_*`).
    pub version: u8,
    /// `host->max_clk`: base clock in Hz.
    pub max_clk: u32,
    /// `host->clk_mul`: the programmable clock multiplier (0 = none; else
    /// the capability field plus one).
    pub clk_mul: u32,
    /// `SDHCI_QUIRK2_CLOCK_DIV_ZERO_BROKEN`.
    pub div_zero_broken: bool,
}

impl ClockInfo {
    /// `mmc->f_min`: the slowest clock the host can make
    /// (`max_clk / SDHCI_MAX_DIV_SPEC_300` on v3+, `/ 256` before).
    #[inline]
    #[must_use]
    pub const fn f_min(&self) -> u32 {
        if self.version >= SPEC_300 {
            self.max_clk / MAX_DIV_SPEC_300
        } else {
            self.max_clk / MAX_DIV_SPEC_200
        }
    }
    /// `mmc->f_max` default: `max_clk * clk_mul` on v3+ with a
    /// multiplier, else `max_clk`.
    #[inline]
    #[must_use]
    pub const fn f_max(&self) -> u32 {
        if self.version >= SPEC_300 && self.clk_mul != 0 {
            sat_u32(self.max_clk as u64 * self.clk_mul as u64)
        } else {
            self.max_clk
        }
    }
}

/// `sdhci_calc_clk`: the divider for `clock` Hz.
///
/// * v3.00 with a preset enabled: the divider and clock generator come
///   from `preset`; `cur` is the `CLOCK_CONTROL` value the register held
///   (Linux reads it; `sdhci_set_clock` zeroed it just before).
/// * v3.00 with a clock multiplier: programmable clock mode when a
///   divider in `1..=1024` reaches `clock`, else the base clock.
/// * v3.00: even dividers up to 2046 (`div >>= 1` is written).
/// * v2.00: powers of two up to 256.
///
/// `actual` uses 64-bit intermediate arithmetic where Linux's
/// `host->max_clk * host->clk_mul` can overflow `unsigned int`.
#[must_use]
pub fn calc_clk(
    info: &ClockInfo,
    clock: u32,
    preset: Option<Preset>,
    cur: ClockControl,
) -> ClockCalc {
    let mut div: u32;
    let mut real_div: u32;
    let mut clk_mul: u32 = 1;
    let mut clk = ClockControl(0);
    let mut switch_base_clk = false;

    if info.version >= SPEC_300 {
        if let Some(pre) = preset {
            clk = cur;
            div = u32::from(pre.get(Preset::SDCLK_FREQ));
            if info.clk_mul != 0 && pre.is_set(Preset::CLKGEN_SEL) {
                clk = ClockControl(0).with(ClockControl::PROG_CLOCK_MODE, 1);
                real_div = div + 1;
                clk_mul = info.clk_mul;
            } else {
                real_div = (div << 1).max(1);
            }
            return finish(clk, div, real_div, clk_mul, info.max_clk);
        }

        div = 0;
        real_div = 0;
        if info.clk_mul != 0 {
            let mult = u64::from(info.max_clk) * u64::from(info.clk_mul);
            let mut d = 1u32;
            while d <= 1024 {
                if mult / u64::from(d) <= u64::from(clock) {
                    break;
                }
                d += 1;
            }
            if mult / u64::from(d) <= u64::from(clock) {
                clk = ClockControl(0).with(ClockControl::PROG_CLOCK_MODE, 1);
                real_div = d;
                clk_mul = info.clk_mul;
                div = d - 1;
            } else {
                switch_base_clk = true;
            }
        }

        if info.clk_mul == 0 || switch_base_clk {
            // Version 3.00 divisors must be a multiple of 2.
            if info.max_clk <= clock {
                div = 1;
            } else {
                div = 2;
                while div < MAX_DIV_SPEC_300 {
                    if info.max_clk / div <= clock {
                        break;
                    }
                    div += 2;
                }
            }
            real_div = div;
            div >>= 1;
            if info.div_zero_broken && div == 0 && info.max_clk <= 25_000_000 {
                div = 1;
            }
            clk = ClockControl(0);
            clk_mul = 1;
        }
    } else {
        // Version 2.00 divisors must be a power of 2.
        div = 1;
        while div < MAX_DIV_SPEC_200 {
            if info.max_clk / div <= clock {
                break;
            }
            div *= 2;
        }
        real_div = div;
        div >>= 1;
    }
    finish(clk, div, real_div, clk_mul, info.max_clk)
}

fn finish(clk: ClockControl, div: u32, real_div: u32, clk_mul: u32, max_clk: u32) -> ClockCalc {
    let actual = if real_div != 0 {
        ((u64::from(max_clk) * u64::from(clk_mul)) / u64::from(real_div)).min(u64::from(u32::MAX))
            as u32
    } else {
        0
    };
    ClockCalc {
        ctrl: clk.with_divider((div & 0x3ff) as u16),
        actual,
        real_div,
    }
}

/// `sdhci_target_timeout`: the timeout a request needs, in microseconds.
/// For a data transfer: `timeout_ns` rounded up to µs plus `timeout_clks`
/// cycles at `clock` Hz (rounded up); for a busy command: `busy_timeout`
/// ms.
#[must_use]
pub const fn target_timeout_us(busy_timeout_ms: u32, data: Option<(u32, u32)>, clock: u32) -> u32 {
    match data {
        None => busy_timeout_ms.saturating_mul(1000),
        Some((timeout_ns, timeout_clks)) => {
            let mut t = timeout_ns.div_ceil(1000);
            if clock != 0 && timeout_clks != 0 {
                let val = 1_000_000u64 * timeout_clks as u64;
                let q = val / clock as u64;
                if !val.is_multiple_of(clock as u64) {
                    t = t.saturating_add(1);
                }
                t = t.saturating_add(sat_u32(q));
            }
            t
        }
    }
}

/// `sdhci_calc_timeout`: the `TIMEOUT_CONTROL` count (`2^(13 + count)`
/// timeout clocks) for `target_us`, bounded by `max_timeout_count`
/// (`host->max_timeout_count`, 0xE by default). Returns the count and
/// whether the target did not fit ("Too large timeout requested"); with
/// `broken_timeout_val` (`SDHCI_QUIRK_BROKEN_TIMEOUT_VAL`) or no target
/// the maximum is used. `timeout_clk` is in kHz.
#[must_use]
pub const fn calc_timeout(
    timeout_clk_khz: u32,
    max_timeout_count: u8,
    target_us: Option<u32>,
    broken_timeout_val: bool,
) -> (u8, bool) {
    if broken_timeout_val || timeout_clk_khz == 0 {
        return (max_timeout_count, false);
    }
    let Some(target) = target_us else {
        return (max_timeout_count, false);
    };
    if target == 0 {
        return (max_timeout_count, false);
    }
    // (1 << 13) * 1000 / timeout_clk: the minimum timeout in µs.
    let mut count: u8 = 0;
    let mut current: u64 = ((1u64 << 13) * 1000) / timeout_clk_khz as u64;
    while current < target as u64 {
        count += 1;
        current <<= 1;
        if count > max_timeout_count {
            return (max_timeout_count, true);
        }
    }
    (count, false)
}

/// `sdhci_calc_sw_timeout`: the software deadline for a request when the
/// hardware timeout is disabled (`SDHCI_QUIRK2_DISABLE_HW_TIMEOUT`):
/// per-block target timeout × blocks plus twice the raw transfer time,
/// plus `MMC_CMD_TRANSFER_TIME` (10 ms).
#[must_use]
pub fn sw_timeout(target_us: u32, data: Option<(u16, u16)>, bus_lines: u8, freq: u32) -> Duration {
    const MMC_CMD_TRANSFER_TIME_NS: u64 = 10_000_000;
    let target_ns = u64::from(target_us) * 1000;
    let total = match data {
        Some((blksz, blocks)) if freq != 0 => {
            let transfer = u64::from(blksz) * 1_000_000_000 * u64::from(8 / bus_lines.max(1))
                / u64::from(freq);
            u64::from(blocks) * target_ns + transfer * 2
        }
        _ => target_ns,
    };
    Duration::from_nanos(if total != 0 {
        total + MMC_CMD_TRANSFER_TIME_NS
    } else {
        0
    })
}

/// `sdhci_send_command`'s software timer: the computed data timeout if
/// any, else `busy_timeout + 1 s` when above 9 s, else 10 s.
#[must_use]
pub const fn request_deadline(
    sw_data_timeout: Duration,
    busy_timeout_ms: u32,
    has_data: bool,
) -> Duration {
    if !sw_data_timeout.is_zero() {
        sw_data_timeout
    } else if !has_data && busy_timeout_ms > 9000 {
        Duration::from_millis((busy_timeout_ms.div_ceil(1000) as u64 + 1) * 1000)
    } else {
        Duration::from_secs(10)
    }
}

/// The card's data timeout (`mmc_set_data_timeout`): `taac_ns`/`taac_clks`
/// scaled by the SD (×100) or MMC (×10) multiplier and the `r2w_factor`
/// for writes, with the SD upper limits (100 ms read, 3 s write) and the
/// "reasonably high" 600 ms read timeout of `MMC_QUIRK_LONG_READ_TIME`.
/// Returns `(timeout_ns, timeout_clks)`.
#[must_use]
pub const fn data_timeout(
    is_sd: bool,
    taac_ns: u32,
    taac_clks: u16,
    r2w_factor: u32,
    dir: Direction,
    clock: u32,
    long_read_time: bool,
) -> (u32, u32) {
    let mut mult: u32 = if is_sd { 100 } else { 10 };
    if matches!(dir, Direction::Write) {
        mult <<= r2w_factor;
    }
    let mut timeout_ns = taac_ns.saturating_mul(mult);
    let mut timeout_clks = (taac_clks as u32).saturating_mul(mult);
    if is_sd {
        // In u64: Linux's `timeout_clks * 1000` is `unsigned int` and wraps
        // for large `r2w_factor`s, which can drop a write timeout below the
        // cap it should get; the sum here is exact.
        let mut timeout_us = timeout_ns as u64 / 1000;
        if clock != 0 {
            let khz = if clock / 1000 == 0 { 1 } else { clock / 1000 };
            timeout_us += timeout_clks as u64 * 1000 / khz as u64;
        }
        let limit_us: u32 = if matches!(dir, Direction::Write) {
            3_000_000
        } else {
            100_000
        };
        if timeout_us > limit_us as u64 {
            timeout_ns = limit_us * 1000;
            timeout_clks = 0;
        }
        if timeout_us == 0 {
            timeout_ns = limit_us * 1000;
        }
    }
    if long_read_time && matches!(dir, Direction::Read) {
        timeout_ns = 600_000_000;
        timeout_clks = 0;
    }
    (timeout_ns, timeout_clks)
}

/// `mmc->max_busy_timeout`: `(1 << 27) / timeout_clk` ms (for a default
/// `max_timeout_count` of 0xE: `2^(13+14)` timeout clocks).
#[must_use]
pub const fn max_busy_timeout_ms(timeout_clk_khz: u32, max_timeout_count: u8) -> u32 {
    if timeout_clk_khz == 0 {
        return 0;
    }
    let clocks: u64 = 1u64 << (13 + max_timeout_count as u32);
    sat_u32(clocks / timeout_clk_khz as u64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn v3(max_clk: u32, clk_mul: u32) -> ClockInfo {
        ClockInfo {
            version: SPEC_300,
            max_clk,
            clk_mul,
            div_zero_broken: false,
        }
    }
    fn v2(max_clk: u32) -> ClockInfo {
        ClockInfo {
            version: crate::regs::SPEC_200,
            max_clk,
            clk_mul: 0,
            div_zero_broken: false,
        }
    }

    /// A transliteration of `sdhci_calc_clk` for the non-preset paths.
    fn linux(info: &ClockInfo, clock: u32) -> (u16, u32) {
        let (mut div, mut real_div, mut clk_mul, mut clk) = (0u32, 0u32, 1u32, 0u16);
        let mut switch_base = false;
        if info.version >= SPEC_300 {
            if info.clk_mul != 0 {
                let mut d = 1;
                while d <= 1024 {
                    if (u64::from(info.max_clk) * u64::from(info.clk_mul) / d) <= u64::from(clock) {
                        break;
                    }
                    d += 1;
                }
                if (u64::from(info.max_clk) * u64::from(info.clk_mul) / d) <= u64::from(clock) {
                    clk = 0x20;
                    real_div = d as u32;
                    clk_mul = info.clk_mul;
                    div = d as u32 - 1;
                } else {
                    switch_base = true;
                }
            }
            if info.clk_mul == 0 || switch_base {
                if info.max_clk <= clock {
                    div = 1;
                } else {
                    div = 2;
                    while div < 2046 {
                        if info.max_clk / div <= clock {
                            break;
                        }
                        div += 2;
                    }
                }
                real_div = div;
                div >>= 1;
                if info.div_zero_broken && div == 0 && info.max_clk <= 25_000_000 {
                    div = 1;
                }
                clk = 0;
                clk_mul = 1;
            }
        } else {
            div = 1;
            while div < 256 {
                if info.max_clk / div <= clock {
                    break;
                }
                div *= 2;
            }
            real_div = div;
            div >>= 1;
        }
        let actual = if real_div != 0 {
            (u64::from(info.max_clk) * u64::from(clk_mul) / u64::from(real_div)) as u32
        } else {
            0
        };
        let clk = clk | ((div & 0xff) << 8) as u16 | (((div & 0x300) >> 8) << 6) as u16;
        (clk, actual)
    }

    #[test]
    fn dividers() {
        // 52 MHz base, v3: 400 kHz init clock → div 130 → 400 kHz exactly
        let c = calc_clk(&v3(52_000_000, 0), 400_000, None, ClockControl(0));
        assert_eq!(c.real_div, 130);
        assert_eq!(c.actual, 400_000);
        assert_eq!(c.ctrl.divider(), 65);
        // 25 MHz: div 4 → 13 MHz? 52/2 = 26 > 25 so div 4 → 13 MHz
        let c = calc_clk(&v3(52_000_000, 0), 25_000_000, None, ClockControl(0));
        assert_eq!(c.real_div, 4);
        assert_eq!(c.actual, 13_000_000);
        // full speed
        let c = calc_clk(&v3(52_000_000, 0), 52_000_000, None, ClockControl(0));
        assert_eq!((c.real_div, c.ctrl.divider(), c.actual), (1, 0, 52_000_000));
        // v2: powers of two
        let c = calc_clk(&v2(52_000_000), 400_000, None, ClockControl(0));
        assert_eq!(c.real_div, 256);
        assert_eq!(c.actual, 203_125);
        assert_eq!(c.ctrl.divider(), 128);
        // programmable clock: 100 MHz base × 4 multiplier, want 208 MHz → div 2
        let c = calc_clk(&v3(100_000_000, 4), 208_000_000, None, ClockControl(0));
        assert!(c.ctrl.is_set(ClockControl::PROG_CLOCK_MODE));
        assert_eq!(c.real_div, 2);
        assert_eq!(c.actual, 200_000_000);
        assert_eq!(c.ctrl.divider(), 1);
        // multiplier cannot go slow enough → base clock
        let c = calc_clk(&v3(100_000_000, 4), 100_000, None, ClockControl(0));
        assert!(!c.ctrl.is_set(ClockControl::PROG_CLOCK_MODE));
        assert_eq!(c.real_div, 1000);
        // preset: divider 10 (even dividers) → real 20
        let pre = Preset(0).with(Preset::SDCLK_FREQ, 10);
        let c = calc_clk(&v3(100_000_000, 0), 0, Some(pre), ClockControl(0));
        assert_eq!(
            (c.real_div, c.actual, c.ctrl.divider()),
            (20, 5_000_000, 10)
        );
        let pre = Preset(0)
            .with(Preset::SDCLK_FREQ, 3)
            .with(Preset::CLKGEN_SEL, 1);
        let c = calc_clk(&v3(100_000_000, 4), 0, Some(pre), ClockControl(0));
        assert!(c.ctrl.is_set(ClockControl::PROG_CLOCK_MODE));
        assert_eq!((c.real_div, c.actual), (4, 100_000_000));
        // preset divider 0 → real_div max(1)
        let c = calc_clk(&v3(100_000_000, 0), 0, Some(Preset(0)), ClockControl(0));
        assert_eq!(c.real_div, 1);
        // div-zero quirk
        let mut i = v3(25_000_000, 0);
        i.div_zero_broken = true;
        let c = calc_clk(&i, 25_000_000, None, ClockControl(0));
        assert_eq!(c.ctrl.divider(), 1);
        assert_eq!(v3(52_000_000, 0).f_min(), 52_000_000 / 2046);
        assert_eq!(v2(52_000_000).f_min(), 52_000_000 / 256);
        assert_eq!(v3(100_000_000, 4).f_max(), 400_000_000);
        assert_eq!(v3(100_000_000, 0).f_max(), 100_000_000);
    }

    #[test]
    fn timeouts() {
        // 52 MHz timeout clock: min 2^13/52 MHz = 157 us; 100 ms needs 2^(13+n) >= 5.2M → n = 10
        assert_eq!(calc_timeout(52_000, 0xe, Some(100_000), false), (10, false));
        assert_eq!(
            calc_timeout(52_000, 0xe, Some(2_500_000), false),
            (14, false)
        );
        assert_eq!(
            calc_timeout(52_000, 0xe, Some(3_000_000), false),
            (14, true)
        );
        assert_eq!(calc_timeout(52_000, 0xe, None, false), (0xe, false));
        assert_eq!(calc_timeout(52_000, 0xe, Some(1), true), (0xe, false));
        assert_eq!(calc_timeout(1000, 0xe, Some(8192), false), (0, false));
        assert_eq!(target_timeout_us(250, None, 0), 250_000);
        assert_eq!(target_timeout_us(0, Some((100_000_000, 0)), 0), 100_000);
        // 64 clocks at 400 kHz = 160 us
        assert_eq!(target_timeout_us(0, Some((0, 64)), 400_000), 160);
        // rounding up: 64 clocks at 300 kHz = 213.33 → 214
        assert_eq!(target_timeout_us(0, Some((0, 64)), 300_000), 214);
        // SD read: taac 1 ms × 100 = 100 ms, capped at 100 ms; write capped at 3 s
        assert_eq!(
            data_timeout(true, 1_000_000, 0, 2, Direction::Read, 25_000_000, false),
            (100_000_000, 0)
        );
        assert_eq!(
            data_timeout(true, 1_000_000, 0, 2, Direction::Write, 25_000_000, false),
            (400_000_000, 0)
        );
        // SDHC fixed values: taac 0 → limit
        assert_eq!(
            data_timeout(true, 0, 0, 4, Direction::Read, 25_000_000, false),
            (100_000_000, 0)
        );
        assert_eq!(
            data_timeout(true, 0, 0, 4, Direction::Write, 25_000_000, false),
            (3_000_000_000, 0)
        );
        // MMC: ×10, clocks scale too
        assert_eq!(
            data_timeout(false, 1_000_000, 100, 2, Direction::Write, 0, false),
            (40_000_000, 4000)
        );
        assert_eq!(
            data_timeout(false, 1_000_000, 100, 2, Direction::Read, 0, true),
            (600_000_000, 0)
        );
        assert_eq!(max_busy_timeout_ms(52_000, 0xe), (1 << 27) / 52_000);
        assert_eq!(
            request_deadline(Duration::ZERO, 0, true),
            Duration::from_secs(10)
        );
        assert_eq!(
            request_deadline(Duration::ZERO, 12_000, false),
            Duration::from_secs(13)
        );
        assert_eq!(
            request_deadline(Duration::from_millis(5), 12_000, false),
            Duration::from_millis(5)
        );
        let sw = sw_timeout(100_000, Some((512, 8)), 4, 50_000_000);
        // 8 × 100 ms + 2 × (512 × 2 bits... 512 B × 8/4 / 50 MHz = 20.48 us) + 10 ms
        assert_eq!(
            sw,
            Duration::from_nanos(800_000_000 + 2 * 20_480 + 10_000_000)
        );
        assert_eq!(sw_timeout(0, None, 1, 0), Duration::ZERO);
    }

    proptest! {
        #[test]
        fn matches_linux(max_mhz in 1u32..=255, clk_mul in 0u32..=256, clock in 0u32..=1_100_000_000, v3 in any::<bool>(), dzb in any::<bool>()) {
            let info = ClockInfo { version: if v3 { SPEC_300 } else { crate::regs::SPEC_200 }, max_clk: max_mhz * 1_000_000, clk_mul, div_zero_broken: dzb };
            let c = calc_clk(&info, clock, None, ClockControl(0));
            let (clk, actual) = linux(&info, clock);
            prop_assert_eq!(c.ctrl.0, clk);
            prop_assert_eq!(c.actual, actual);
            prop_assert!(c.ctrl.divider() <= 0x3ff);
            // The card never runs faster than asked when the host can go that slow.
            if clock >= info.f_min() && clock != 0 {
                prop_assert!(c.actual <= clock || (v3 && dzb && c.ctrl.divider() == 1 && info.max_clk <= 25_000_000));
            }
        }
    }
}
