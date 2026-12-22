//! The pure decisions of stream negotiation and start-up, each a
//! transcription of the Linux function named on it: choosing a format,
//! a frame size and an interval (`uvc_v4l2_try_format`,
//! `uvc_try_frame_interval`, `uvc_ioctl_s_parm`), repairing what the
//! device answers (`uvc_fixup_video_ctrl` and its bandwidth estimate),
//! choosing the altsetting (`uvc_video_start_transfer`), and sizing the
//! transfers (`uvc_alloc_urb_buffers`, `uvc_init_video_isoc`,
//! `uvc_init_video_bulk`).

use usb::wire::ch9::Speed;

use crate::quirks::UvcQuirks;
use crate::streaming::{AltSetting, Format, Frame, Streaming};
use crate::wire::FourCc;
use crate::wire::probe::{HINT_FRAME_INTERVAL, StreamingControl};

/// `UVC_URBS`: transfers Linux keeps in flight per stream.
pub const UVC_URBS: usize = 5;
/// `UVC_MAX_PACKETS`: packets per isochronous URB (and the bulk URB size
/// in max packets).
pub const UVC_MAX_PACKETS: u32 = 32;

/// `uvc_try_frame_interval`: the frame's interval nearest `interval`
/// (discrete: the first of the closest; continuous: `min + k·step`
/// rounded to nearest and capped at `max`, in Linux's wrapping 32-bit
/// arithmetic).
#[must_use]
pub fn try_frame_interval(f: &Frame, interval: u32) -> u32 {
    let iv = f.intervals();
    if iv.is_empty() {
        return interval;
    }
    if f.interval_type != 0 {
        let n = usize::from(f.interval_type).min(iv.len());
        let mut best = u32::MAX;
        let mut i = 0;
        while i < n {
            let dist = interval.abs_diff(iv[i]);
            if dist > best {
                break;
            }
            best = dist;
            i += 1;
        }
        iv[i.max(1) - 1]
    } else {
        let min = iv[0];
        let max = iv.get(1).copied().unwrap_or(min);
        let step = iv.get(2).copied().unwrap_or(1).max(1);
        let v = min.wrapping_add(
            interval
                .wrapping_sub(min)
                .wrapping_add(step / 2)
                .wrapping_div(step)
                .wrapping_mul(step),
        );
        if v > max { max } else { v }
    }
}

/// The area that only one of two sizes covers, laid corner on corner:
/// of each, the strip beside the overlap and the one below it.
pub(crate) fn size_distance(a: (u16, u16), b: (u16, u16)) -> u64 {
    let (w, h) = (a.0.min(b.0), a.1.min(b.1));
    let area = |w: u16, h: u16| u64::from(w) * u64::from(h);
    let outside = |s: (u16, u16)| area(s.0 - w, s.1) + area(w, s.1 - h);
    outside(a) + outside(b)
}

/// `uvc_v4l2_try_format`'s nearest size: the frame whose area differs
/// least from `width × height` (the non-overlapping regions), the first
/// of equals; stops at an exact match. `None` for no frames.
#[must_use]
pub fn closest_frame(frames: &[Frame], width: u16, height: u16) -> Option<usize> {
    let mut best: Option<(usize, u64)> = None;
    for (i, f) in frames.iter().enumerate() {
        let d = size_distance((f.width, f.height), (width, height));
        if best.is_none_or(|(_, b)| d < b) {
            best = Some((i, d));
        }
        if d == 0 {
            break;
        }
    }
    best.map(|(i, _)| i)
}

/// `uvc_v4l2_get_bytesperline`.
#[must_use]
pub const fn bytes_per_line(fourcc: FourCc, bpp: u8, width: u16) -> u32 {
    match fourcc {
        FourCc::NV12 | FourCc::YVU420 | FourCc::YUV420 | FourCc::M420 => width as u32,
        FourCc::P010 => width as u32 * 2,
        _ => bpp as u32 * width as u32 / 8,
    }
}

/// `UVC_QUIRK_FIX_BANDWIDTH`'s estimate for an uncompressed frame: frame
/// bytes × frames per second, per USB frame (or microframe at high speed
/// and above), plus a 12-byte header, at least 1024 bytes. The interval
/// is the control's when above 10 ms (100000), else the frame's first.
#[must_use]
pub const fn estimate_bandwidth(
    width: u16,
    height: u16,
    bpp: u8,
    ctrl_interval: u32,
    first_interval: u32,
    speed: Speed,
) -> u32 {
    let interval = if ctrl_interval > 100_000 {
        ctrl_interval
    } else {
        first_interval
    };
    let interval = if interval == 0 { 1 } else { interval };
    let mut bw = (width as u32 * height as u32 / 8).wrapping_mul(bpp as u32);
    bw = bw.wrapping_mul(10_000_000 / interval + 1);
    bw /= 1000;
    if matches!(speed, Speed::High | Speed::Super | Speed::SuperPlus) {
        bw /= 8;
    }
    bw = bw.wrapping_add(12);
    if bw < 1024 { 1024 } else { bw }
}

/// `uvc_fixup_video_ctrl`: repair a probe or commit reply.
///
/// * Elgato Cam Link 4K (`elgato`): a `bmHint` above 255 carries
///   `bFormatIndex` in its high byte.
/// * Uncompressed formats, or a UVC 1.0 device that left it zero, get
///   `dwMaxVideoFrameSize` from the frame descriptor.
/// * A `dwMaxPayloadTransferSize` whose high 16 bits are all ones was
///   sign-extended from 16 bits (Chicony 04f2:b50b): clear them.
/// * `FIX_BANDWIDTH` on an isochronous interface: estimate the bandwidth
///   of an uncompressed format ([`estimate_bandwidth`]).
/// * An isochronous interface's payload size is capped at the largest
///   altsetting's (`maxpsize`).
pub fn fixup_video_ctrl<const F: usize>(
    s: &Streaming<F>,
    ctrl: &mut StreamingControl,
    quirks: UvcQuirks,
    elgato: bool,
) {
    if elgato && ctrl.hint > 255 {
        ctrl.format_index = (ctrl.hint >> 8) as u8;
        ctrl.hint = 1;
    }
    let Some(fi) = s.format_by_index(ctrl.format_index) else {
        return;
    };
    let fmt: Format = s.formats()[fi];
    let Some(fr) = s.frame_by_index(fi, ctrl.frame_index) else {
        return;
    };
    let frame = s.frames_of(fi)[fr];
    if !fmt.compressed || (ctrl.max_video_frame_size == 0 && s.uvc_version < 0x0110) {
        ctrl.max_video_frame_size = frame.max_buffer_size;
    }
    if ctrl.max_payload_transfer_size & 0xffff_0000 == 0xffff_0000 {
        ctrl.max_payload_transfer_size &= !0xffff_0000;
    }
    if !fmt.compressed && quirks.contains(UvcQuirks::FIX_BANDWIDTH) && s.num_altsettings > 1 {
        ctrl.max_payload_transfer_size = estimate_bandwidth(
            frame.width,
            frame.height,
            fmt.bpp,
            ctrl.frame_interval,
            frame.intervals().first().copied().unwrap_or(1),
            s.speed,
        );
    }
    if s.num_altsettings > 1 && ctrl.max_payload_transfer_size > s.maxpsize {
        ctrl.max_payload_transfer_size = s.maxpsize;
    }
}

/// `uvc_video_start_transfer`'s altsetting choice: the altsetting whose
/// payload per service interval is the smallest that is at least
/// `bandwidth` (`dwMaxPayloadTransferSize`; 0 means "the lowest", 1).
/// `None`: "No fast enough alt setting for requested bandwidth".
#[must_use]
pub fn select_altsetting(alts: &[AltSetting], bandwidth: u32) -> Option<AltSetting> {
    let bandwidth = bandwidth.max(1);
    let mut best: Option<AltSetting> = None;
    for a in alts {
        if a.psize >= bandwidth && best.is_none_or(|b| a.psize < b.psize) {
            best = Some(*a);
        }
    }
    best
}

/// `uvc_alloc_urb_buffers`' packet count: `ceil(size / psize)`, at most
/// [`UVC_MAX_PACKETS`]; 0 (Linux fails the start with `-ENOMEM`) when
/// `size` or `psize` is 0.
#[must_use]
pub const fn packets_per_urb(size: u32, psize: u32) -> u32 {
    if psize == 0 {
        return 0;
    }
    let n = size.div_ceil(psize);
    if n > UVC_MAX_PACKETS {
        UVC_MAX_PACKETS
    } else {
        n
    }
}

/// How a started stream moves data, with Linux's sizes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Transport {
    /// An isochronous altsetting (`uvc_init_video_isoc`): one packet of
    /// up to `packet` bytes per service interval; Linux groups
    /// `packets_per_urb` of them per URB, [`UVC_URBS`] URBs.
    Isoch {
        /// The altsetting selected.
        alt: u8,
        /// `psize`: bytes per packet slot.
        packet: u32,
        /// Packets per URB (`ceil(dwMaxVideoFrameSize / psize)`, ≤ 32).
        packets_per_urb: u32,
    },
    /// A bulk endpoint (`uvc_init_video_bulk`): transfers of `transfer`
    /// bytes; a payload of up to `max_payload` spans several.
    Bulk {
        /// `wMaxPacketSize`.
        max_packet: u16,
        /// `dwMaxPayloadTransferSize` (`stream->bulk.max_payload_size`).
        max_payload: u32,
        /// The URB size: `max_packet × ceil(max_payload / max_packet)`, ≤ 32
        /// packets.
        transfer: u32,
    },
}

impl Transport {
    /// Bytes per transfer slot: one isochronous packet, or one bulk URB.
    #[must_use]
    pub const fn slot_bytes(&self) -> u32 {
        match *self {
            Self::Isoch { packet, .. } => packet,
            Self::Bulk { transfer, .. } => transfer,
        }
    }
    /// Transfer slots Linux keeps in flight: `UVC_URBS × packets_per_urb`
    /// packets, or `UVC_URBS` bulk URBs.
    #[must_use]
    pub const fn linux_slots(&self) -> u32 {
        match *self {
            Self::Isoch {
                packets_per_urb, ..
            } => UVC_URBS as u32 * packets_per_urb,
            Self::Bulk { .. } => UVC_URBS as u32,
        }
    }
}

/// What the caller asks a stream for (a V4L2 `S_FMT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FormatRequest {
    /// The pixel format (the default format when the stream has none).
    pub fourcc: FourCc,
    /// Width wanted.
    pub width: u16,
    /// Height wanted.
    pub height: u16,
}

/// The first half of `uvc_v4l2_try_format`: the format (by fourcc, else
/// the default), the closest frame, and the probe to send (`bmHint`
/// "frame interval fixed", the default interval, and under
/// `PROBE_EXTRAFIELDS` the current `dwMaxVideoFrameSize`).
#[must_use]
pub fn probe_for<const F: usize>(
    s: &Streaming<F>,
    req: &FormatRequest,
    quirks: UvcQuirks,
) -> Option<(usize, usize, StreamingControl)> {
    let fi = s
        .formats()
        .iter()
        .position(|f| f.fourcc == req.fourcc)
        .unwrap_or(s.def_format);
    let frames = s.frames_of(fi);
    let fr = closest_frame(frames, req.width, req.height)?;
    let frame = frames[fr];
    let mut probe = StreamingControl {
        hint: HINT_FRAME_INTERVAL,
        format_index: s.formats()[fi].index,
        frame_index: frame.index,
        frame_interval: try_frame_interval(&frame, frame.default_interval),
        ..StreamingControl::default()
    };
    if quirks.contains(UvcQuirks::PROBE_EXTRAFIELDS) {
        probe.max_video_frame_size = s.ctrl.max_video_frame_size;
    }
    Some((fi, fr, probe))
}

/// `uvc_ioctl_s_parm`'s choice: the current frame's nearest interval,
/// then any other frame of the same size and format that gets closer.
/// Returns the frame index (into the format's frames) and the interval.
#[must_use]
pub fn interval_for<const F: usize>(s: &Streaming<F>, interval: u32) -> Option<(usize, u32)> {
    let frames = s.frames_of(s.cur_format);
    let cur = *frames.get(s.cur_frame)?;
    let mut best = (s.cur_frame, try_frame_interval(&cur, interval));
    let mut maxd = best.1.abs_diff(interval);
    for (i, f) in frames.iter().enumerate() {
        if maxd == 0 {
            break;
        }
        if i == s.cur_frame || f.width != cur.width || f.height != cur.height {
            continue;
        }
        let ival = try_frame_interval(f, interval);
        let d = ival.abs_diff(interval);
        if d >= maxd {
            continue;
        }
        best = (i, ival);
        maxd = d;
    }
    Some(best)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn intervals() {
        let d = Frame::new(1, 640, 480, 3, &[333_333, 666_666, 1_000_000]);
        assert_eq!(try_frame_interval(&d, 0), 333_333);
        assert_eq!(try_frame_interval(&d, 499_999), 333_333);
        assert_eq!(try_frame_interval(&d, 500_001), 666_666);
        assert_eq!(try_frame_interval(&d, u32::MAX), 1_000_000);
        let c = Frame::new(1, 640, 480, 0, &[333_333, 1_000_000, 100_000]);
        assert_eq!(try_frame_interval(&c, 400_000), 433_333);
        assert_eq!(try_frame_interval(&c, 2_000_000), 1_000_000);
    }

    #[test]
    fn sizes_and_bandwidth() {
        let fr = [
            Frame::new(1, 640, 480, 1, &[1]),
            Frame::new(2, 320, 240, 1, &[1]),
            Frame::new(3, 1280, 720, 1, &[1]),
        ];
        assert_eq!(closest_frame(&fr, 320, 240), Some(1));
        assert_eq!(closest_frame(&fr, 1920, 1080), Some(2));
        assert_eq!(closest_frame(&fr, 600, 400), Some(0));
        assert_eq!(closest_frame(&[], 1, 1), None);
        // 640x480 YUYV at 30 fps over high speed: 614400 * 31 / 1000 / 8 + 12.
        assert_eq!(
            estimate_bandwidth(640, 480, 16, 333_333, 333_333, Speed::High),
            2392
        );
        assert_eq!(
            estimate_bandwidth(160, 120, 16, 0, 1_000_000, Speed::Full),
            1024
        );
        assert_eq!(packets_per_urb(614_400, 3072), 32);
        assert_eq!(packets_per_urb(10_000, 3072), 4);
        assert_eq!(packets_per_urb(0, 3072), 0);
        assert_eq!(bytes_per_line(FourCc::YUYV, 16, 640), 1280);
        assert_eq!(bytes_per_line(FourCc::NV12, 12, 640), 640);
    }

    fn alt(alt: u8, psize: u32) -> AltSetting {
        AltSetting {
            alt,
            endpoint: usb::wire::ch9::EndpointDescriptor::default(),
            companion: None,
            psize,
        }
    }

    proptest! {
        /// Discrete: the result is one of the intervals and no other is
        /// strictly closer before it; continuous: within [min, max] when
        /// the request is.
        #[test]
        fn try_interval_sound(ivs in proptest::collection::vec(1u32..5_000_000, 1..8), want: u32) {
            let f = Frame::new(1, 1, 1, ivs.len() as u8, &ivs);
            let got = try_frame_interval(&f, want);
            prop_assert!(ivs.contains(&got));
            let min_d = ivs.iter().map(|i| i.abs_diff(want)).min().unwrap();
            // Linux stops at the first increase, so on unsorted lists it
            // may miss a later minimum; on sorted lists it finds it.
            let mut sorted = ivs.clone();
            sorted.sort_unstable();
            let fs = Frame::new(1, 1, 1, sorted.len() as u8, &sorted);
            prop_assert_eq!(try_frame_interval(&fs, want).abs_diff(want), min_d);
        }

        /// The distance is what Linux computes: `w*h + rw*rh - 2*d`.
        #[test]
        fn size_distance_is_linux_s(a: (u16, u16), b: (u16, u16)) {
            let area = |w: u16, h: u16| u64::from(w) * u64::from(h);
            let d = area(a.0.min(b.0), a.1.min(b.1));
            prop_assert_eq!(size_distance(a, b), area(a.0, a.1) + area(b.0, b.1) - 2 * d);
        }

        #[test]
        fn continuous_in_range(min in 1u32..1_000_000, span in 0u32..1_000_000, step in 1u32..100_000, k in 0u32..2_000_000) {
            let max = min + span;
            let want = min + k.min(span);
            let f = Frame::new(1, 1, 1, 0, &[min, max, step]);
            let got = try_frame_interval(&f, want);
            prop_assert!(got >= min && got <= max);
            prop_assert!(got == max || (got - min).is_multiple_of(step));
        }

        /// The altsetting chosen is the smallest sufficient one.
        #[test]
        fn altsetting_smallest_sufficient(ps in proptest::collection::vec(0u32..5000, 0..8), bw in 0u32..6000) {
            let alts: std::vec::Vec<AltSetting> = ps.iter().enumerate().map(|(i, &p)| alt(i as u8, p)).collect();
            let got = select_altsetting(&alts, bw);
            let need = bw.max(1);
            match got {
                Some(a) => {
                    prop_assert!(a.psize >= need);
                    prop_assert!(ps.iter().all(|&p| p < need || p >= a.psize));
                }
                None => prop_assert!(ps.iter().all(|&p| p < need)),
            }
        }
    }
}
