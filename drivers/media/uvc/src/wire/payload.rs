//! The payload header every video payload starts with (UVC 1.5 2.4.3.3):
//! `bHeaderLength`, `bmHeaderInfo`, then the PTS and SCR the flags
//! announce.
//!
//! [`decode`] applies `uvc_video_decode_start`'s sanity check (a header
//! of at least 2 bytes that fits in the payload) and extracts the
//! timestamps as `uvc_video_clock_decode` does (only when the payload is
//! long enough for them).

/// `bmHeaderInfo` bits (`UVC_STREAM_*`).
pub mod bfh {
    /// `UVC_STREAM_EOH`: end of header.
    pub const EOH: u8 = 1 << 7;
    /// `UVC_STREAM_ERR`: the device reports an error in this payload.
    pub const ERR: u8 = 1 << 6;
    /// `UVC_STREAM_STI`: still image.
    pub const STI: u8 = 1 << 5;
    /// `UVC_STREAM_RES`: reserved.
    pub const RES: u8 = 1 << 4;
    /// `UVC_STREAM_SCR`: an SCR follows.
    pub const SCR: u8 = 1 << 3;
    /// `UVC_STREAM_PTS`: a PTS follows.
    pub const PTS: u8 = 1 << 2;
    /// `UVC_STREAM_EOF`: end of frame.
    pub const EOF: u8 = 1 << 1;
    /// `UVC_STREAM_FID`: frame id, toggling per frame.
    pub const FID: u8 = 1 << 0;
}

/// The largest standard payload header (2 + PTS 4 + SCR 6).
pub const MAX_HEADER: usize = 12;

/// The source clock reference: the device's STC and the 11-bit USB SOF
/// counter it was sampled at (`dwSourceClock`, `wSofCounter`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Scr {
    /// The source time clock.
    pub stc: u32,
    /// The SOF counter word as sent (Linux masks it with 2047).
    pub sof: u16,
}

/// A decoded payload header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Header {
    /// `bHeaderLength`: payload data starts here.
    pub len: u8,
    /// `bmHeaderInfo`.
    pub flags: u8,
    /// Presentation time stamp, when present and the payload holds it.
    pub pts: Option<u32>,
    /// Source clock reference, when present and the payload holds it.
    pub scr: Option<Scr>,
}

impl Header {
    /// The frame id bit.
    #[inline]
    #[must_use]
    pub const fn fid(&self) -> u8 {
        self.flags & bfh::FID
    }
    /// End of frame.
    #[inline]
    #[must_use]
    pub const fn eof(&self) -> bool {
        self.flags & bfh::EOF != 0
    }
    /// The device flagged an error.
    #[inline]
    #[must_use]
    pub const fn err(&self) -> bool {
        self.flags & bfh::ERR != 0
    }
}

/// The header size the PTS and SCR flags imply (`uvc_video_clock_decode`).
#[inline]
#[must_use]
pub const fn timestamps_size(flags: u8) -> usize {
    match flags & (bfh::PTS | bfh::SCR) {
        x if x == bfh::PTS | bfh::SCR => 12,
        bfh::PTS => 6,
        bfh::SCR => 8,
        _ => 2,
    }
}

/// Decode the header at the start of a `len`-byte payload whose first
/// bytes are `b` (at least `min(len, 12)` of them). `None` for an invalid
/// header (`len < 2`, `bHeaderLength < 2` or `bHeaderLength > len`):
/// Linux drops such a payload. Timestamps are read only when both the
/// payload and `bHeaderLength` cover them.
#[inline]
#[must_use]
pub fn decode(b: &[u8], len: usize) -> Option<Header> {
    if len < 2 || b.len() < 2 {
        return None;
    }
    let hl = b[0];
    if hl < 2 || usize::from(hl) > len {
        return None;
    }
    let flags = b[1];
    let size = timestamps_size(flags);
    let fits = len >= size && usize::from(hl) >= size && b.len() >= size;
    let le32 = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let pts = (fits && flags & bfh::PTS != 0).then(|| le32(2));
    let scr = (fits && flags & bfh::SCR != 0).then(|| Scr {
        stc: le32(size - 6),
        sof: u16::from_le_bytes([b[size - 2], b[size - 1]]),
    });
    Some(Header {
        len: hl,
        flags,
        pts,
        scr,
    })
}

/// Encode a header (what a device writes; for models and tests): length
/// `2 + 4·PTS + 6·SCR` with `EOH` set.
#[must_use]
pub fn encode(flags: u8, pts: Option<u32>, scr: Option<Scr>, out: &mut [u8; MAX_HEADER]) -> usize {
    let mut f = (flags & !(bfh::PTS | bfh::SCR)) | bfh::EOH;
    let mut n = 2;
    if let Some(p) = pts {
        f |= bfh::PTS;
        out[n..n + 4].copy_from_slice(&p.to_le_bytes());
        n += 4;
    }
    if let Some(s) = scr {
        f |= bfh::SCR;
        out[n..n + 4].copy_from_slice(&s.stc.to_le_bytes());
        out[n + 4..n + 6].copy_from_slice(&s.sof.to_le_bytes());
        n += 6;
    }
    out[0] = n as u8;
    out[1] = f;
    n
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_sanity() {
        assert_eq!(
            decode(&[2, 0x83], 2).map(|h| (h.len, h.fid(), h.eof())),
            Some((2, 1, true))
        );
        assert_eq!(decode(&[2, 0], 1), None);
        assert_eq!(decode(&[1, 0], 10), None);
        assert_eq!(decode(&[12, 0x8c], 11), None);
        // PTS announced but the header is too short for it: no timestamp.
        let h = decode(&[2, 0x84, 1, 2, 3, 4], 6).unwrap();
        assert_eq!(h.pts, None);
        let h = decode(&[6, 0x84, 1, 0, 0, 0], 6).unwrap();
        assert_eq!(h.pts, Some(1));
    }

    proptest! {
        /// Decoding is total and inverts encoding.
        #[test]
        fn roundtrip(flags: u8, pts: Option<u32>, scr: Option<(u32, u16)>, extra in 0usize..64) {
            let scr = scr.map(|(stc, sof)| Scr { stc, sof });
            let mut b = [0u8; MAX_HEADER];
            let n = encode(flags, pts, scr, &mut b);
            let h = decode(&b[..n], n + extra).unwrap();
            prop_assert_eq!(h.len as usize, n);
            prop_assert_eq!((h.pts, h.scr), (pts, scr));
            prop_assert_eq!(h.flags & 0x73, flags & 0x73);
        }

        #[test]
        fn total(b in proptest::collection::vec(any::<u8>(), 0..16), len in 0usize..64) {
            if let Some(h) = decode(&b, len) {
                prop_assert!(h.len >= 2 && usize::from(h.len) <= len);
            }
        }
    }
}
