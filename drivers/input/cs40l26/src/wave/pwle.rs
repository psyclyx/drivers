//! Type-12 piecewise linear envelopes. Based on the Android CS40L26
//! DspMemChunk encoder. The caller chooses actuator limits, waveform
//! shaping and startup allowance. The wire format uses integer units.
use super::{BAD, CALCULATED, FULL, MAX, Result, word};

hw::flags! {
    /// PWLE header features.
    pub struct Features(u8) {
        /// Low-frequency tracking.
        TRACK = 0, "PWLE_FTR_LF0T_BIT";
        /// Dynamic voltage limiting.
        DVL = 1, "PWLE_FTR_DVL_BIT";
        /// Dynamic resonant frequency.
        DYNAMIC = 4, "PWLE_FTR_DYNAMIC_F0_BIT";
        /// Buzz instead of click.
        BUZZ = 7, "PWLE_FTR_BUZZ_BIT";
    }
}

/// One endpoint. For a discontinuity place a zero-duration point before
/// a timed segment. Each segment consumes two words plus one for a target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Duration in quarter milliseconds.
    pub quarters: u16,
    /// Signed Q1.11 level, -2048 through 2047.
    pub amplitude: i16,
    /// Frequency in quarter Hz, 1 through 4095.
    pub frequency: u16,
    /// Sweep between frequencies.
    pub chirp: bool,
    /// Engage closed-loop active braking.
    pub brake: bool,
    /// Optional 24-bit back-EMF target for amplitude regulation.
    pub target: Option<u32>,
}
impl Point {
    /// Fixed-frequency endpoint without active braking or regulation.
    pub const fn level(quarters: u16, amplitude: i16, frequency: u16) -> Self {
        Self {
            quarters,
            amplitude,
            frequency,
            chirp: false,
            brake: false,
            target: None,
        }
    }
    /// A zero-level endpoint with active braking.
    pub const fn braking(quarters: u16, frequency: u16) -> Self {
        Self {
            brake: true,
            ..Self::level(quarters, 0, frequency)
        }
    }
    fn valid(self) -> bool {
        (-2048..=2047).contains(&self.amplitude)
            && (1..=4095).contains(&self.frequency)
            && self.target.is_none_or(|v| v <= 0x00ff_ffff)
    }
    // The 8-bit count straddles words four and five. Each subsequent
    // segment starts four bits into a word, even with a 24-bit target.
    fn pack(self, carry: u32) -> [u32; 2] {
        let flags = 1
            | (u32::from(self.target.is_some()) << 1)
            | (u32::from(self.brake) << 2)
            | (u32::from(self.chirp) << 3);
        let level = u32::from(self.amplitude.cast_unsigned()) & 4095;
        [
            (carry << 20) | (u32::from(self.quarters) << 4) | (level >> 8),
            ((level & 255) << 16) | (u32::from(self.frequency) << 4) | flags,
        ]
    }
    const fn unpack(a: u32, b: u32, target: Option<u32>) -> Self {
        let level = (((a & 15) << 8) | (b >> 16)) as i16;
        Self {
            quarters: (a >> 4) as u16,
            amplitude: (level << 4) >> 4,
            frequency: (b >> 4) as u16 & 4095,
            chirp: b & 8 != 0,
            brake: b & 4 != 0,
            target,
        }
    }
}
/// A finite, single-pass V6 PWLE. Braking metadata stored by firmware
/// is separate from these programmed segments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Program<'a> {
    /// Enabled header features.
    pub features: Features,
    /// Additional 8 kHz samples accounted for in the total length.
    pub startup: u32,
    /// One to 127 points, including all instantaneous transitions.
    pub points: &'a [Point],
}
impl<'a> Program<'a> {
    /// Validate all ranges and report the encoded byte count.
    pub fn size(self) -> Result<usize> {
        Ok(self.layout()?.0 * 4)
    }
    fn layout(self) -> Result<(usize, u32)> {
        if self.features.0 & !0x93 != 0
            || self.points.is_empty()
            || self.points.len() > 127
            || self.startup > MAX
        {
            return Err(BAD);
        }
        let mut words = 6;
        let mut samples = self.startup;
        for p in self.points {
            if !p.valid() {
                return Err(BAD);
            }
            words += 2 + usize::from(p.target.is_some());
            samples += 2 * u32::from(p.quarters);
        }
        if samples == 0 || samples > MAX {
            return Err(BAD);
        }
        Ok((words, samples))
    }
    /// Build a complete upload. No output changes on failure.
    pub fn write(self, out: &mut [u8]) -> Result<&[u8]> {
        let (words, samples) = self.layout()?;
        let data = out.get_mut(..words * 4).ok_or(FULL)?;
        let dst = data.as_chunks_mut::<4>().0;
        let count = self.points.len() as u32;
        let head = [
            (u32::from(self.features.0) << 16) | 0x0c,
            3,
            (words - 3) as u32,
            CALCULATED | samples,
            count >> 4,
        ];
        for (w, n) in dst.iter_mut().zip(head) {
            *w = n.to_be_bytes();
        }
        let mut i = 5;
        let mut carry = count & 15;
        for p in self.points {
            for n in p.pack(carry) {
                dst[i] = n.to_be_bytes();
                i += 1;
            }
            carry = 0;
            if let Some(v) = p.target {
                dst[i] = (v >> 4).to_be_bytes();
                i += 1;
                carry = v & 15;
            }
        }
        dst[i] = (carry << 20).to_be_bytes();
        Ok(data)
    }
    /// Strictly decode a single-pass envelope. The scratch slice can be
    /// partially overwritten on malformed input. Re-encoding the returned
    /// program reproduces the original bytes.
    pub fn parse(data: &[u8], scratch: &'a mut [Point]) -> Result<Self> {
        let header = word(data, 0)?;
        if header & 0xffff != 12
            || word(data, 1)? != 3
            || word(data, 2)? as usize * 4 + 12 != data.len()
        {
            return Err(BAD);
        }
        let length = word(data, 3)?;
        let high = word(data, 4)?;
        if length & !MAX != CALCULATED || high > 7 {
            return Err(BAD);
        }
        let count = ((high << 4) | (word(data, 5)? >> 20)) as usize;
        let points = scratch.get_mut(..count).ok_or(FULL)?;
        let mut i = 5;
        let mut carry_allowed = true;
        let mut duration = 0;
        for p in &mut *points {
            let a = word(data, i)?;
            let b = word(data, i + 1)?;
            if (!carry_allowed && a >> 20 != 0) || b & 1 == 0 {
                return Err(BAD);
            }
            i += 2;
            let target = if b & 2 != 0 {
                let upper = word(data, i)?;
                if upper >> 20 != 0 {
                    return Err(BAD);
                }
                i += 1;
                Some((upper << 4) | (word(data, i)? >> 20))
            } else {
                None
            };
            *p = Point::unpack(a, b, target);
            duration += 2 * u32::from(p.quarters);
            carry_allowed = target.is_some();
        }
        let tail = word(data, i)?;
        if tail & 0x000f_ffff != 0 || (!carry_allowed && tail != 0) || (i + 1) * 4 != data.len() {
            return Err(BAD);
        }
        let program = Self {
            features: Features((header >> 16) as u8),
            startup: (length & MAX).checked_sub(duration).ok_or(BAD)?,
            points,
        };
        program.layout()?;
        Ok(program)
    }
}
#[cfg(kani)]
#[kani::proof]
fn point() {
    let p = Point {
        quarters: kani::any(),
        amplitude: kani::any(),
        frequency: kani::any(),
        brake: kani::any(),
        chirp: kani::any(),
        target: if kani::any() { Some(kani::any()) } else { None },
    };
    let carry = kani::any::<u32>() & 15;
    if p.valid() {
        let [a, b] = p.pack(carry);
        assert_eq!(a >> 20, carry);
        assert!(b < 1 << 24 && b & 1 == 1);
        assert_eq!(b & 2 != 0, p.target.is_some());
        assert_eq!(Point::unpack(a, b, p.target), p);
    }
}
