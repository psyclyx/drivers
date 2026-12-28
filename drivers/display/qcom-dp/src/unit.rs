//! Transfer unit and stream clock ratio.
//!
//! The link sends 32 to 64 symbols per unit, some of them pixels. When the
//! pixel share is not a whole number, two valid counts alternate. The
//! search follows dp_tu_calculate in dp_panel_tu.c for RGB without
//! compression, including its rounding: the controller must see the values
//! that the vendor driver would program.
use crate::Link;

/// Low bits treated as rounding noise. linux: DP_TU_FP_EDGE.
const EDGE: u32 = 0x4_0000;
/// Largest start delay. linux: _tu_valid_boundary_calc.
const DELAY_MAX: i64 = 1023;
/// Pixels per clock of the interface. linux: ppc_div_factor.
const PER_CLOCK: i64 = 2;

/// Signed 32.32 value with the precision of the kernel helpers.
/// linux: drm_fixed.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Fix(pub(crate) i64);
impl Fix {
    pub(crate) const ONE: Self = Self(1 << 32);
    pub(crate) const fn int(v: i64) -> Self {
        Self(v << 32)
    }
    /// linux: drm_fixp_from_fraction, rounded to nearest.
    pub(crate) const fn ratio(over: i64, under: i64) -> Self {
        let (n, d) = (over.unsigned_abs() as u128, under.unsigned_abs() as u128);
        if d == 0 {
            return Self(0);
        }
        let q = (((n << 33) / d + 1) >> 1) as i64;
        Self(if (over < 0) == (under < 0) { q } else { -q })
    }
    /// Highest bit that differs from the sign. linux: drm_fixp_msbset.
    const fn top(self) -> u32 {
        let v = (self.0 ^ (self.0 >> 63)) | 1;
        63 - v.leading_zeros()
    }
    /// linux: drm_fixp_mul.
    const fn mul(self, o: Self) -> Self {
        let shift = (self.top() + o.top()).saturating_sub(61);
        let a = self.0 >> ((shift >> 1) + (shift & 1));
        let v = a.wrapping_mul(o.0 >> (shift >> 1));
        Self(if shift > 32 {
            v << (shift - 32)
        } else {
            v >> (32 - shift)
        })
    }
    /// linux: drm_fixp_div. Division by zero gives zero.
    const fn div(self, o: Self) -> Self {
        let shift = 62 - self.top();
        let a = self.0 << shift;
        let b = if shift < 32 { o.0 >> (32 - shift) } else { o.0 };
        if b == 0 {
            return Self(0);
        }
        let v = a.wrapping_div(b);
        Self(if shift > 32 { v >> (shift - 32) } else { v })
    }
    /// linux: fixp_subtract. A negative result keeps fewer bits.
    const fn sub(self, o: Self) -> Self {
        if self.0 >= o.0 {
            Self(self.0 - o.0)
        } else {
            Self(o.0 - self.0).mul(Self::int(-1))
        }
    }
    pub(crate) const fn floor(self) -> i64 {
        self.0 >> 32
    }
    /// linux: fixp2int_ceil. A negative integer becomes the one below.
    pub(crate) const fn ceil(self) -> i64 {
        const ALMOST: i64 = 0xffff_ffff;
        match self.0 {
            0 => 0,
            1.. => (self.0 + ALMOST) >> 32,
            _ => (self.0 - ALMOST) >> 32,
        }
    }
    const fn fraction(self) -> u32 {
        self.0.cast_unsigned() as u32
    }
    /// Round up unless the fraction is noise.
    const fn count(self) -> i64 {
        if self.fraction() < EDGE {
            self.floor()
        } else {
            self.ceil()
        }
    }
}

/// Alternation between two valid symbol counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blend {
    /// Consecutive units with the full count.
    pub upper: u8,
    /// Consecutive units with one symbol less.
    pub lower: u8,
}
/// Division of the main link into transfer units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unit {
    /// Symbols per unit, 32 to 64.
    pub size: u8,
    /// Pixel symbols per unit.
    pub valid: u8,
    /// Link clocks from the start of a line to the first unit.
    pub delay: u16,
    /// Units with fewer pixel symbols.
    pub blend: Option<Blend>,
}
impl Unit {
    /// DP_TU, DP_VALID_BOUNDARY and DP_VALID_BOUNDARY_2.
    /// linux: dp_panel_config_tr_unit.
    #[must_use]
    pub const fn registers(self) -> [u32; 3] {
        let second = match self.blend {
            None => 0,
            Some(b) => {
                1 | (self.valid as u32 - 1) << 1 | (b.upper as u32) << 16 | (b.lower as u32) << 20
            }
        };
        [
            self.size as u32 - 1,
            self.valid as u32 | (self.delay as u32) << 16,
            second,
        ]
    }
    /// Find the best division for a line of `active` and `blank` pixels.
    #[must_use]
    pub fn calculate(
        link: Link,
        clock_khz: u32,
        active: u16,
        blank: u16,
        bits: u8,
    ) -> Option<Self> {
        if clock_khz == 0 || active == 0 || bits == 0 {
            return None;
        }
        Line::new(link, clock_khz, active.into(), blank.into(), bits.into()).search()
    }
}

/// One line in fixed point. Clocks are in MHz.
struct Line {
    lanes: i64,
    bits: i64,
    pixel: Fix,
    symbol: Fix,
    /// Pixel share of the link.
    share: Fix,
    /// The share used for the search, at most one.
    ratio: Fix,
    /// Pixel bytes per line.
    bytes: Fix,
    /// The same rounded up.
    symbols: i64,
    active: Fix,
    /// Blanking. linux subtracts a margin that its fixed-point type drops.
    porch: Fix,
    narrow: bool,
    fec: bool,
    /// Line time in link clocks.
    time: i64,
    /// Link clocks before the first unit.
    pipe: i64,
}
/// Best candidate so far.
struct Best {
    unit: Option<Unit>,
    error: Fix,
    /// Candidates are too coarse.
    coarse: bool,
}
/// What the first pass knows about the line.
struct Rough {
    /// Difference between the whole count and the exact share.
    gap: Fix,
    /// Units divide evenly between lanes.
    even: bool,
    /// The blanking cannot hide the start delay.
    late: bool,
}

impl Line {
    // linux: dp_tu_update_timings.
    fn new(link: Link, clock_khz: u32, active: i64, blank: i64, bits: i64) -> Self {
        let lanes = link.lanes as i64;
        let full = Fix::int(i64::from(link.rate.symbol_khz() / 1000));
        let pixel = Fix::ratio(clock_khz.into(), 1000);
        let symbol = if link.fec {
            full.mul(Fix::ratio(976, 1000))
        } else {
            full
        };
        let byte = Fix::ratio(bits, 8);
        let share = pixel.mul(byte).div(Fix::int(lanes)).div(symbol);
        let mut ratio = share;
        if active % lanes != 0 && ratio < Fix::ONE {
            ratio = ratio.mul(Fix::ratio(1001, 1000));
        }
        let bytes = Fix::int(active).mul(byte);
        let clocks = full.div(pixel);
        Self {
            lanes,
            bits,
            pixel,
            symbol,
            share,
            ratio: ratio.min(Fix::ONE),
            bytes,
            symbols: bytes.ceil(),
            active: Fix::int(active),
            porch: Fix::int(blank),
            narrow: blank < 160,
            fec: link.fec,
            time: clocks.mul(Fix::ratio(active + blank, PER_CLOCK)).floor(),
            // FIFO jitter, delay start and blanking end.
            pipe: clocks.ceil() + 9,
        }
    }
    /// Link clocks that a line takes with this start delay. `size` is the unit size,
    /// `whole` the units per lane and `rest` the symbols after them.
    fn used(&self, delay: Fix, size: i64, whole: i64, rest: i64) -> i64 {
        let last = Fix::ratio(rest, self.lanes).ceil();
        let start = delay.mul(self.symbol).ceil();
        let used = self.pipe + start + whole * size + last + 5;
        // Parity symbols of error correction.
        let parity = match (self.fec, self.lanes) {
            (false, _) => 0,
            (true, 1) => Fix::ratio(used, 500).ceil() * 12 + 1,
            (true, _) => Fix::ratio(used, 250).ceil() * 6 + 1,
        };
        used + parity
    }
    fn margin(&self, pixels: i64) -> i64 {
        Fix::int(pixels).mul(self.symbol.div(self.pixel)).ceil()
    }
    /// Smallest rounding error with one valid count.
    /// linux: dp_tu_calculate.
    fn single(&self) -> Option<(Unit, Rough)> {
        let mut best = (Fix::int(1000), 32, 0);
        for size in 32..=64 {
            let exact = self.ratio.mul(Fix::int(size));
            let valid = exact.ceil();
            let error = Fix::int(valid).sub(exact);
            if error < best.0 {
                best = (error, size, valid);
            }
        }
        let (_, size, valid) = best;
        if valid == 0 {
            return None;
        }
        let units = self.bytes.div(Fix::int(valid));
        let count = units.floor() + i64::from(units.fraction() > 0xffff_f000);
        let gap = Fix::int(valid).sub(self.share.mul(Fix::int(size)));
        let extra = if gap.fraction() <= EDGE {
            0
        } else {
            Fix::int(count + 1).mul(gap).ceil()
        };
        let pixels = Fix::int(extra).mul(Fix::ratio(8, self.bits)).ceil();
        let clocks = Fix::int(pixels).mul(self.symbol.div(self.pixel)).ceil();
        let delay = clocks + size - valid + self.symbol_margin();
        let time = Fix::int(delay).div(self.symbol);
        let mut late = self.porch.div(self.pixel) < time || self.active.div(self.pixel) < time;
        if self.narrow {
            let whole = units.floor() / self.lanes;
            // linux: tu_size is one past the end of its loop here.
            let used = self.used(time, 65, whole, self.symbols - valid * whole * self.lanes);
            late |= used + 1 >= self.time;
        }
        let exact = self.ratio.mul(Fix::int(size));
        let mut gap = Fix::int(valid).sub(exact);
        if gap.0 <= 0xffff {
            gap = Fix(0);
        }
        let unit = Unit {
            size: size.cast_unsigned() as u8,
            valid: valid.cast_unsigned() as u8,
            delay: u16::try_from(delay).ok()?,
            blend: None,
        };
        let even = count % self.lanes == 0;
        Some((unit, Rough { gap, even, late }))
    }
    /// Four pixel clocks in link clocks.
    fn symbol_margin(&self) -> i64 {
        Fix::int(4).mul(self.symbol).div(self.pixel).ceil()
    }
    /// linux: _dp_calc_boundary.
    fn search(&self) -> Option<Unit> {
        let (single, rough) = self.single()?;
        let mut best = Best {
            unit: None,
            error: Fix::int(1000),
            coarse: false,
        };
        if rough.gap.0 != 0 || rough.late {
            for extra in (1..=4).rev() {
                best.error = Fix::int(1000);
                let margin = self.margin(extra);
                for size in 32..=64 {
                    self.blends(size, margin, &rough, &mut best);
                }
                if best.unit.is_some() || !best.coarse {
                    break;
                }
            }
        }
        best.unit.or(Some(single))
    }
    /// linux: _tu_valid_boundary_calc.
    fn blends(&self, size: i64, margin: i64, rough: &Rough, best: &mut Best) {
        let whole = Fix::int(size);
        let exact = self.ratio.mul(whole);
        let wanted = self.share.mul(whole);
        let valid = exact.ceil();
        let missing = Fix::int(valid).sub(wanted);
        for upper in 1..=15 {
            for lower in 1..=15 {
                let sum = upper + lower;
                let group = upper * valid + lower * (valid - 1);
                let average = Fix::ratio(group, sum);
                let units = self.bytes.div(average);
                let count = units.floor() + i64::from(units.fraction() > 0xffff_f000);
                let rest = Fix(Fix::int(self.symbols).0 - Fix::int(count).mul(average).0)
                    .div(Fix::int(self.lanes));
                let each = count / self.lanes;
                let (paired, odd) = (each / sum, each % sum);
                let (high, low) = (odd.min(upper), (odd - upper).max(0));
                let total = Fix::int(paired * group + high * valid + low * (valid - 1));
                let effective = if rest.0 == 0 {
                    total.div(Fix::int(each))
                } else {
                    Fix(total.0 + rest.0).div(Fix(Fix::int(each).0 + rest.div(whole).0))
                };
                let error = effective.sub(exact);
                // Clocks lost to units that carry less than the average.
                let first = Fix::int(units.ceil()).mul(average.sub(wanted)).count();
                let second = Fix::int(upper * self.lanes).mul(missing).count();
                let pixels = Fix((first + second) * 8).div(Fix(self.bits)).ceil();
                let clocks = Fix::int(pixels).mul(self.symbol).div(self.pixel).count();
                let delay = clocks + size - valid + 1 + margin;
                let time = Fix::int(delay).div(self.symbol);
                let fits = if self.narrow {
                    let sent = total.floor() * self.lanes;
                    self.used(time, size, each, self.symbols - sent) < self.time
                } else {
                    self.porch.div(self.pixel) >= time
                };
                let close = error < rough.gap;
                let even = count % self.lanes == 0 || (best.unit.is_none() && !rough.even);
                if even
                    && average.sub(exact).0 >= 0
                    && error.0 >= 0
                    && error < best.error
                    && (close || rough.late)
                    && valid > 1
                    && fits
                    && delay <= DELAY_MAX
                {
                    best.error = error;
                    best.unit = Some(Unit {
                        size: size.cast_unsigned() as u8,
                        valid: valid.cast_unsigned() as u8,
                        delay: delay.cast_unsigned() as u16,
                        blend: Some(Blend {
                            upper: upper.cast_unsigned() as u8,
                            lower: lower.cast_unsigned() as u8,
                        }),
                    });
                } else {
                    best.coarse |= close;
                }
            }
        }
    }
}
/// M and N of the synchronous stream clock.
/// linux: dp_catalog_panel_config_msa_v420 and rational_best_approximation.
#[must_use]
pub fn clock_ratio(symbol_khz: u32, clock_khz: u32) -> Option<(u32, u32)> {
    const SCALE: u64 = 10;
    const FLOOR: i64 = 0x8000;
    let (n, m) = best_ratio(u64::from(symbol_khz) * SCALE, clock_khz.into());
    if m == 0 || n == 0 {
        return None;
    }
    let (m, n) = ((m * SCALE).cast_signed(), n.cast_signed());
    if n < FLOOR {
        let m = Fix::ratio(FLOOR, n).mul(Fix::int(m)).floor();
        Some((m.cast_unsigned() as u32, FLOOR.cast_unsigned() as u32))
    } else {
        Some((m.cast_unsigned() as u32, n.cast_unsigned() as u32))
    }
}
/// Continued fraction with both terms below 2^16.
/// linux: lib/math/rational.c rational_best_approximation.
fn best_ratio(mut n: u64, mut d: u64) -> (u64, u64) {
    const MAX: u64 = 0xffff;
    let (mut n0, mut d0, mut n1, mut d1) = (0, 1, 1, 0);
    while d != 0 {
        let term = n / d;
        let rest = n % d;
        let (n2, d2) = (n0 + term * n1, d0 + term * d1);
        if n2 > MAX || d2 > MAX {
            let limit = (MAX - d0).checked_div(d1).unwrap_or(MAX);
            let t = ((MAX - n0) / n1).min(limit);
            if d1 == 0 || 2 * t > term || (2 * t == term && d0 * d > d1 * rest) {
                (n1, d1) = (n0 + t * n1, d0 + t * d1);
            }
            break;
        }
        (n0, n1, d0, d1) = (n1, n2, d1, d2);
        (n, d) = (d, rest);
    }
    (n1, d1)
}
