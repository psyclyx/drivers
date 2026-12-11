//! Isochronous packet sizing (`sound/usb/endpoint.c`): how many frames go
//! in each packet so the stream runs at the sample rate, and how explicit
//! feedback from the device adjusts that.
//!
//! Two accumulators, as in Linux:
//!
//! * without a sync source (`next_packet_size`), packets carry
//!   `rate / pps` or one more frame, the extra frame whenever the
//!   remainder accumulated over packets reaches `pps` (packets per
//!   second), so every `pps` packets carry exactly `rate` frames;
//! * with a sync source (`synced_next_packet_size`), a Q16.16 frames-per-
//!   packet value `freqm` (nominally `freqn`, moved by feedback) is added
//!   to a 16-bit fractional phase and the integer part is sent.
//!
//! [`PacketSizer`] holds both, plus Linux's feedback-format detection
//! (`snd_usb_handle_sync_urb`'s `freqshift`).

use usb::wire::ch9::Speed;

use crate::wire::feedback::{full_speed_rate, high_speed_rate};

/// The highest sample rate the sizer accepts (Hz). Linux's Q16.16
/// conversions overflow above about 524 kHz at full speed; this bound keeps
/// every intermediate below 2^31.
pub const MAX_RATE: u32 = 400_000;
/// The largest frame (bytes) the sizer accepts.
pub const MAX_FRAME_BYTES: u32 = 1024;
/// The largest packet (bytes): three 1024-byte transactions per microframe.
pub const MAX_PACKET_BYTES: u32 = 3 * 1024;

/// Why sizing parameters were refused (`snd_usb_endpoint_set_params`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SizeError {
    /// A zero rate, zero-byte frame, or a value above [`MAX_RATE`],
    /// [`MAX_FRAME_BYTES`], [`MAX_PACKET_BYTES`], or a data interval above 3.
    OutOfRange,
    /// "Too small maxpacksize for rate": the nominal packet does not fit
    /// in wMaxPacketSize. (Linux compares the frame count with the byte
    /// count here; this compares bytes with bytes.)
    PacketTooSmall {
        /// Bytes the larger nominal packet needs.
        need: u32,
        /// wMaxPacketSize (payload per interval).
        have: u32,
    },
}

impl core::fmt::Display for SizeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::OutOfRange => f.write_str("parameters out of range"),
            Self::PacketTooSmall { need, have } => {
                write!(
                    f,
                    "nominal packet of {need} bytes exceeds wMaxPacketSize {have}"
                )
            }
        }
    }
}

/// How the endpoint is set up (`struct audioformat` + hw params, the part
/// `snd_usb_endpoint_set_params` reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SizerParams {
    /// Device speed (full speed counts frames, faster speeds microframes).
    pub speed: Speed,
    /// Frames per second.
    pub rate: u32,
    /// `fmt->datainterval` (0..=3): packets every `2^datainterval`
    /// (micro)frames.
    pub datainterval: u8,
    /// `fmt->maxpacksize`: payload bytes per interval.
    pub maxpacksize: u32,
    /// Bytes per frame (`cur_frame_bytes`, the stride).
    pub frame_bytes: u32,
    /// `UAC_EP_CS_ATTR_FILL_MAX`: every packet is `maxframesize` frames.
    pub fill_max: bool,
    /// The endpoint has a sync source (`ep->sync_source`).
    pub synced: bool,
}

/// One endpoint's sizing state (the sizing half of Linux's
/// `struct snd_usb_endpoint`). `Copy`, 60 bytes; every method is O(1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PacketSizer {
    /// Nominal frames per (micro)frame, Q16.16 (`ep->freqn`).
    pub freqn: u32,
    /// Current frames per (micro)frame, Q16.16 (`ep->freqm`).
    pub freqm: u32,
    /// Largest accepted feedback, Q16.16 (`ep->freqmax`).
    pub freqmax: u32,
    /// Fractional phase of the synced accumulator (`ep->phase`).
    pub phase: u32,
    /// Packets per second (`ep->pps`).
    pub pps: u32,
    /// Remainder accumulator (`ep->sample_accum`).
    pub sample_accum: u32,
    /// `rate % pps` (`ep->sample_rem`).
    pub sample_rem: u32,
    /// Frames in a short and a long packet (`ep->packsize[]`).
    pub packsize: [u32; 2],
    /// `ep->datainterval`.
    pub datainterval: u8,
    /// Frames that fit in wMaxPacketSize (`ep->maxframesize`).
    pub maxframesize: u32,
    /// Bytes of a capture packet / the largest playback packet
    /// (`ep->curpacksize`).
    pub curpacksize: u32,
    /// Bytes per frame.
    pub frame_bytes: u32,
    /// `ep->fill_max`.
    pub fill_max: bool,
    /// `ep->sync_source != NULL`.
    pub synced: bool,
    /// `ep->freqshift`; `None` is Linux's `INT_MIN` (not detected yet).
    pub freqshift: Option<i8>,
}

const fn umin(a: u32, b: u32) -> u32 {
    if a < b { a } else { b }
}

impl PacketSizer {
    /// `snd_usb_endpoint_set_params` + `data_ep_set_params` (the sizing
    /// part): nominal rates, packet sizes, the 50 % headroom for feedback
    /// (`freqmax`), clamped to wMaxPacketSize.
    pub const fn new(p: SizerParams) -> Result<Self, SizeError> {
        if p.rate == 0
            || p.rate > MAX_RATE
            || p.frame_bytes == 0
            || p.frame_bytes > MAX_FRAME_BYTES
            || p.maxpacksize > MAX_PACKET_BYTES
            || p.datainterval > 3
        {
            return Err(SizeError::OutOfRange);
        }
        let full = matches!(p.speed, Speed::Full | Speed::Low);
        let (freqn, pps) = if full {
            (full_speed_rate(p.rate), 1000 >> p.datainterval)
        } else {
            (high_speed_rate(p.rate), 8000 >> p.datainterval)
        };
        let sample_rem = p.rate % pps;
        let small = p.rate / pps;
        let large = p.rate.div_ceil(pps);
        if large * p.frame_bytes > p.maxpacksize {
            return Err(SizeError::PacketTooSmall {
                need: large * p.frame_bytes,
                have: p.maxpacksize,
            });
        }
        // data_ep_set_params: assume up to 50 % above nominal, rounded up
        // to whole frames per packet.
        let mut freqmax = freqn + (freqn >> 1);
        let mut maxsize = (((freqmax << p.datainterval) + 0xffff) >> 16) * p.frame_bytes;
        if p.maxpacksize < maxsize {
            maxsize = p.maxpacksize;
            freqmax = (p.maxpacksize / p.frame_bytes) << (16 - p.datainterval);
        }
        let curpacksize = if p.fill_max { p.maxpacksize } else { maxsize };
        let maxframesize = p.maxpacksize / p.frame_bytes;

        Ok(Self {
            freqn,
            freqm: freqn,
            freqmax,
            phase: 0,
            pps,
            sample_accum: 0,
            sample_rem,
            packsize: [umin(small, maxframesize), umin(large, maxframesize)],
            datainterval: p.datainterval,
            maxframesize,
            curpacksize,
            frame_bytes: p.frame_bytes,
            fill_max: p.fill_max,
            synced: p.synced,
            freqshift: None,
        })
    }

    /// `snd_usb_endpoint_next_packet_size` without a pre-computed size:
    /// the frames of the next packet, or `None` (Linux `-EAGAIN`) when
    /// that would exceed `avail` frames; the state advances only when a
    /// size is returned. `avail = u32::MAX` disables the check.
    #[inline]
    pub fn next_frames(&mut self, avail: u32) -> Option<u32> {
        if self.fill_max {
            return Some(self.maxframesize);
        }
        if self.synced {
            // synced_next_packet_size.
            let phase = (self.phase & 0xffff) + (self.freqm << self.datainterval);
            let ret = (phase >> 16).min(self.maxframesize);
            if ret > avail {
                return None;
            }
            self.phase = phase;
            Some(ret)
        } else {
            // next_packet_size.
            let mut acc = self.sample_accum + self.sample_rem;
            let ret = if acc >= self.pps {
                acc -= self.pps;
                self.packsize[1]
            } else {
                self.packsize[0]
            };
            if ret > avail {
                return None;
            }
            self.sample_accum = acc;
            Some(ret)
        }
    }

    /// The explicit-feedback half of `snd_usb_handle_sync_urb`: `f` is a
    /// decoded feedback value ([`crate::wire::feedback::decode`]). The
    /// first value fixes the format by shifting until it is within
    /// -25 %/+50 % of nominal; later values are shifted the same way and
    /// accepted into `freqm` when within -12.5 % of nominal and
    /// `freqmax`, else the detection restarts. Returns whether `freqm`
    /// changed to `f`.
    #[inline]
    pub fn feedback(&mut self, f: u32) -> bool {
        if f == 0 {
            return false;
        }
        let lo = self.freqn - self.freqn / 4;
        let hi = self.freqn + self.freqn / 2;
        let mut f = f;
        match self.freqshift {
            None => {
                let mut shift: i8 = 0;
                // Each step doubles or halves; 32 steps cover any u32.
                let mut n = 0;
                while f < lo && n < 32 {
                    f <<= 1;
                    shift += 1;
                    n += 1;
                }
                n = 0;
                while f > hi && n < 32 {
                    f >>= 1;
                    shift -= 1;
                    n += 1;
                }
                self.freqshift = Some(shift);
            }
            Some(s) if s >= 0 => f = f.checked_shl(s.unsigned_abs().into()).unwrap_or(0),
            Some(s) => f = f.checked_shr(s.unsigned_abs().into()).unwrap_or(0),
        }
        if f >= self.freqn - self.freqn / 8 && f <= self.freqmax {
            self.freqm = f;
            true
        } else {
            // "Out of range; maybe the shift value is wrong."
            self.freqshift = None;
            false
        }
    }

    /// Bytes of a packet of `frames` frames.
    #[inline]
    #[must_use]
    pub const fn bytes(&self, frames: u32) -> u32 {
        frames * self.frame_bytes
    }

    /// The current rate the feedback implies, in Hz (rounded down), for
    /// diagnostics.
    #[must_use]
    pub const fn current_rate(&self) -> u32 {
        let per_second = if self.pps << self.datainterval == 1000 {
            1000u64
        } else {
            8000u64
        };
        ((self.freqm as u64 * per_second) >> 16) as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::feedback::{decode, encode_full_speed, encode_high_speed};
    use proptest::prelude::*;

    fn params(speed: Speed, rate: u32, di: u8, maxp: u32, fb: u32, synced: bool) -> SizerParams {
        SizerParams {
            speed,
            rate,
            datainterval: di,
            maxpacksize: maxp,
            frame_bytes: fb,
            fill_max: false,
            synced,
        }
    }

    #[test]
    fn qemu_48k_stereo_full_speed() {
        let mut s = PacketSizer::new(params(Speed::Full, 48000, 0, 192, 4, false)).unwrap();
        assert_eq!(
            (s.pps, s.packsize, s.maxframesize, s.curpacksize),
            (1000, [48, 48], 48, 192)
        );
        for _ in 0..1000 {
            assert_eq!(s.next_frames(u32::MAX), Some(48));
        }
        assert_eq!(s.next_frames(47), None);
    }

    #[test]
    fn cd_rate_full_speed() {
        // 44.1 kHz: nine packets of 44 and one of 45 per 10 ms.
        let mut s = PacketSizer::new(params(Speed::Full, 44100, 0, 45 * 4, 4, false)).unwrap();
        let v: std::vec::Vec<u32> = (0..10).map(|_| s.next_frames(u32::MAX).unwrap()).collect();
        assert_eq!(v.iter().sum::<u32>(), 441);
        assert_eq!(v.iter().filter(|&&x| x == 45).count(), 1);
        // Too small an endpoint for the long packet.
        assert_eq!(
            PacketSizer::new(params(Speed::Full, 44100, 0, 44 * 4, 4, false)),
            Err(SizeError::PacketTooSmall {
                need: 180,
                have: 176
            })
        );
    }

    #[test]
    fn feedback_formats_detected() {
        // High speed, 48 kHz: nominal 6.0 per microframe.
        let mut s = PacketSizer::new(params(Speed::High, 48000, 0, 64, 8, true)).unwrap();
        // A correct 16.16 value for 48.048 kHz.
        let f = decode(encode_high_speed(48_048_000), 4).unwrap();
        assert!(s.feedback(f));
        assert_eq!(s.freqshift, Some(0));
        assert_eq!(s.current_rate(), 48047);
        // A full-speed-style 10.14 value for 48 kHz from a high-speed device
        // (samples per frame, the common mistake): shifted into place.
        let mut s = PacketSizer::new(params(Speed::High, 48000, 0, 64, 8, true)).unwrap();
        let mut b = [0u8; 4];
        b[..3].copy_from_slice(&encode_full_speed(48_000_000));
        assert!(s.feedback(decode(b, 3).unwrap()));
        assert_eq!(s.freqm, s.freqn);
        assert_eq!(s.freqshift, Some(-1));
        // Way off: refused, detection restarts.
        assert!(!s.feedback(s.freqn * 3));
        assert_eq!(s.freqshift, None);
        // Synced packets follow freqm.
        let mut s = PacketSizer::new(params(Speed::High, 48000, 0, 64, 8, true)).unwrap();
        s.freqm = s.freqn + s.freqn / 16; // 6.375 per microframe
        let total: u32 = (0..8).map(|_| s.next_frames(u32::MAX).unwrap()).sum();
        assert_eq!(total, 51);
    }

    proptest! {
        /// Without a sync source the packet sizes sum to `rate * n / pps`
        /// rounded down, within one frame, after any number of packets;
        /// and over a full second they are exactly `rate`.
        #[test]
        fn unsynced_tracks_rate(rate in 1000u32..200_000, hs: bool, di in 0u8..4, n in 1u32..3000) {
            let speed = if hs { Speed::High } else { Speed::Full };
            let di = if hs { di } else { 0 };
            let pps = if hs { 8000 >> di } else { 1000 };
            let fb = 4;
            let maxp = rate.div_ceil(pps) * fb;
            prop_assume!(maxp <= MAX_PACKET_BYTES);
            let mut s = PacketSizer::new(params(speed, rate, di, maxp, fb, false)).unwrap();
            let mut sum = 0u64;
            for _ in 0..n {
                let f = s.next_frames(u32::MAX).unwrap();
                prop_assert!(f * fb <= maxp);
                sum += u64::from(f);
            }
            let ideal = u64::from(rate) * u64::from(n) / u64::from(pps);
            prop_assert!(sum.abs_diff(ideal) <= 1, "sum {} ideal {}", sum, ideal);
            if n == pps { prop_assert_eq!(sum, u64::from(rate)); }
        }

        /// With a sync source and nominal feedback, the sizes track
        /// `freqn * n` (Q16.16) within one frame, and never exceed
        /// wMaxPacketSize whatever feedback is accepted.
        #[test]
        fn synced_tracks_freqm(rate in 8000u32..200_000, hs: bool, di in 0u8..4, n in 1u32..2000, fbv: u32, flen in 0u32..6) {
            let speed = if hs { Speed::High } else { Speed::Full };
            let di = if hs { di } else { 0 };
            let pps = if hs { 8000 >> di } else { 1000 };
            let fb = 6;
            let maxp = (rate.div_ceil(pps) * 3 / 2 + 1) * fb;
            prop_assume!(maxp <= MAX_PACKET_BYTES);
            let mut s = PacketSizer::new(params(speed, rate, di, maxp, fb, true)).unwrap();
            let mut sum = 0u64;
            for _ in 0..n { sum += u64::from(s.next_frames(u32::MAX).unwrap()); }
            let ideal = ((u64::from(s.freqn) << di) * u64::from(n)) >> 16;
            prop_assert!(sum.abs_diff(ideal) <= 1);
            if let Some(f) = decode(fbv.to_le_bytes(), flen) { s.feedback(f); }
            prop_assert!(s.freqm >= s.freqn - s.freqn / 8 && s.freqm <= s.freqmax);
            for _ in 0..64 { prop_assert!(s.next_frames(u32::MAX).unwrap() * fb <= maxp); }
        }

        /// A device reporting its true rate `r` in either format (and
        /// either mistake) moves `freqm` to within 0.1 % of `r`, when `r`
        /// is within -12.5 %/+50 % of nominal.
        #[test]
        fn feedback_converges(rate in 8000u32..192_000, ppm in -100_000i32..200_000, hs: bool, three: bool) {
            let speed = if hs { Speed::High } else { Speed::Full };
            let fb = 4;
            let pps = if hs { 8000 } else { 1000 };
            let maxp = (rate.div_ceil(pps) * 2) * fb;
            prop_assume!(maxp <= MAX_PACKET_BYTES);
            let mut s = PacketSizer::new(params(speed, rate, 0, maxp, fb, true)).unwrap();
            let actual_mhz = (i64::from(rate) * 1000 * (1_000_000 + i64::from(ppm)) / 1_000_000).cast_unsigned();
            let f = if three {
                let mut b = [0u8; 4];
                b[..3].copy_from_slice(&encode_full_speed(actual_mhz));
                decode(b, 3)
            } else {
                decode(encode_high_speed(actual_mhz), 4)
            };
            let Some(f) = f else { return Ok(()); };
            let accepted = s.feedback(f);
            let want = (actual_mhz << 16) / if hs { 8_000_000 } else { 1_000_000 };
            if accepted {
                prop_assert!(u64::from(s.freqm).abs_diff(want) * 1000 <= want + 1000);
            } else {
                // Refused only when outside the accepted window.
                prop_assert!(want < u64::from(s.freqn - s.freqn / 8) + 2 || want + 2 > u64::from(s.freqmax));
            }
        }
    }
}
