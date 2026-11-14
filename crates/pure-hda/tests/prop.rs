//! Property tests of the pure functions against shadow models: the stream
//! format word against Linux's `rate_bits[]` arithmetic, BDL construction
//! against a byte-level model of `setup_bdle`, the CORB/RIRB bookkeeping
//! against a FIFO model.

use proptest::prelude::*;
use pure_hda::cmd::{CommandIo, RB_BYTES};
use pure_hda::stream::{BdlOptions, PeriodGeometry, build_bdl};
use pure_hda::wire::format::RATE_TABLE;
use pure_hda::wire::{BdlEntry, Response, StreamFormat, Verb};
use pure_hda::{Invalid, Segment};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal};

/// What Linux's `setup_bdle` would write, as a list of `(addr, len, ioc)`.
fn model_bdl(
    segments: &[Segment],
    buffer: u32,
    period: u32,
    pos_adj: u32,
    align_4k: bool,
    no_wakeup: bool,
) -> Vec<BdlEntry> {
    let mut out = Vec::new();
    let mut ofs: u64 = 0;
    let addr_at = |ofs: u64| -> (u64, u64) {
        // (address, bytes left in the segment)
        let mut o = ofs;
        for s in segments {
            if o < u64::from(s.len) {
                return (s.addr.0 + o, u64::from(s.len) - o);
            }
            o -= u64::from(s.len);
        }
        (0, 0)
    };
    let mut emit = |ofs: &mut u64, mut size: u64, with_ioc: bool| {
        while size > 0 {
            let (addr, left) = addr_at(*ofs);
            let mut chunk = size.min(left);
            if align_4k {
                let remain = 0x1000 - (*ofs & 0xfff);
                chunk = chunk.min(remain);
            }
            size -= chunk;
            out.push(BdlEntry::new(addr, chunk as u32, size == 0 && with_ioc));
            *ofs += chunk;
        }
    };
    let pos_adj = if no_wakeup || pos_adj >= period {
        0
    } else {
        pos_adj
    };
    if pos_adj > 0 {
        emit(&mut ofs, u64::from(pos_adj), true);
    }
    let periods = buffer / period;
    for i in 0..periods {
        if i == periods - 1 && pos_adj > 0 {
            emit(&mut ofs, u64::from(period - pos_adj), false);
        } else {
            emit(&mut ofs, u64::from(period), !no_wakeup);
        }
    }
    out
}

fn read_bdl(buf: &HostDma<Vec<u8>>, n: u16) -> Vec<BdlEntry> {
    (0..usize::from(n))
        .map(|i| {
            let mut b = [0u8; 16];
            b.copy_from_slice(&buf.bytes()[i * 16..i * 16 + 16]);
            BdlEntry::from_le_bytes(b)
        })
        .collect()
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 256, failure_persistence: None, ..ProptestConfig::default() })]

    /// `StreamFormat::pcm` agrees with `snd_hdac_stream_format` for every
    /// input, and the decoders invert it.
    #[test]
    fn format_matches_linux(ch in 0u8..20, bits in 0u8..40, idx in 0usize..14, non_audio: bool) {
        let rate = RATE_TABLE.get(idx).map_or(12_345 + idx as u32, |e| e.hz);
        let f = StreamFormat::pcm(ch, bits, rate);
        let linux: Option<u16> = (|| {
            let e = RATE_TABLE.iter().find(|e| e.hz == rate)?;
            if ch == 0 || ch > 16 { return None; }
            let b = match bits { 8 => 0, 16 => 1, 20 => 2, 24 => 3, 32 => 4, _ => return None } << 4;
            Some(e.fmt | u16::from(ch - 1) | b)
        })();
        prop_assert_eq!(f.map(|f| f.0), linux);
        if let Some(f) = f {
            prop_assert_eq!(f.channels(), ch);
            prop_assert_eq!(f.bits(), Some(bits));
            prop_assert_eq!(f.rate(), rate);
            let s = StreamFormat::spdif(ch, bits, rate, non_audio).unwrap();
            prop_assert_eq!(s.is_non_pcm(), non_audio);
            prop_assert_eq!(s.0 & 0x7fff, f.0);
            prop_assert_eq!(f.bytes_per_second(), f.frame_bytes().map(|fb| fb * rate));
        }
    }

    /// `build_bdl` writes exactly what the `setup_bdle` model writes, for
    /// random segment splits, period counts, position adjustments and the
    /// 4 KiB rule, and rejects what the model cannot lay out.
    #[test]
    fn bdl_matches_setup_bdle_model(
        periods in 2u32..9,
        period_k in 1u32..9,
        splits in prop::collection::vec(1u32..16, 0..4),
        pos_adj_frames in 0u32..3,
        align_4k: bool,
        no_wakeup: bool,
    ) {
        let period = period_k * 512;
        let buffer = periods * period;
        // Segments: split the buffer at random 128-byte multiples.
        let mut cuts: Vec<u32> = splits.iter().map(|s| (s * 128) % buffer).filter(|c| *c != 0).collect();
        cuts.sort_unstable();
        cuts.dedup();
        let mut segs = Vec::new();
        let mut start = 0u32;
        let mut base = 0x10_0000u64;
        for c in cuts.iter().chain(core::iter::once(&buffer)) {
            let len = c - start;
            if len > 0 {
                segs.push(Segment::new(BusAddr(base), len));
                base += 0x100_0000;
                start = *c;
            }
        }
        let pos_adj = pos_adj_frames * 4;
        let mut bdl = HostDma::new(vec![0u8; 4096], BusAddr(0x2000));
        let geom = PeriodGeometry { buffer_bytes: buffer, period_bytes: period };
        let opts = BdlOptions { pos_adj_bytes: pos_adj, align_4k, no_period_wakeup: no_wakeup };
        let model = model_bdl(&segs, buffer, period, pos_adj, align_4k, no_wakeup);
        let r = build_bdl(&mut bdl, &segs, geom, opts);
        if model.len() > 256 {
            prop_assert_eq!(r, Err(pure_hda::Error::Invalid(Invalid::TooManyBdlEntries)));
        } else {
            let n = r.unwrap();
            prop_assert_eq!(usize::from(n), model.len());
            prop_assert_eq!(read_bdl(&bdl, n), model.clone());
            // Lengths sum to the buffer; exactly `periods` IOC entries unless no_wakeup.
            let total: u64 = model.iter().map(|e| u64::from(e.len)).sum();
            prop_assert_eq!(total, u64::from(buffer));
            let iocs = model.iter().filter(|e| e.ioc).count() as u32;
            prop_assert_eq!(iocs, if no_wakeup { 0 } else { periods });
        }
    }

    /// `CommandIo` matches a FIFO model of outstanding verbs per codec and
    /// of RIRB consumption, for random interleavings of sends and device
    /// writes with wrapping pointers.
    #[test]
    fn command_io_matches_fifo_model(ops in prop::collection::vec((0u8..3, 0u8..4), 1..300)) {
        let hal = NopHal::<ArrayMmio<0x60>, HostDma<Vec<u8>>>::new();
        let mmio = ArrayMmio::<0x60>::new();
        let mut io = CommandIo::new(HostDma::new(vec![0u8; RB_BYTES], BusAddr(0x10_0000))).unwrap();
        let mut pending: Vec<std::collections::VecDeque<u32>> = vec![std::collections::VecDeque::default(); 4];
        let mut last: Vec<Option<u32>> = vec![None; 4];
        let mut dev_rp: u32 = 0;   // CORB read pointer as the device would advance it
        let mut rirb_wp: u32 = 0;
        let mut unsol = 0u32;
        for (op, cad) in ops {
            match op {
                0 => {
                    // host sends a verb; the device fetches it immediately
                    let verb = Verb::get_parameter(cad, 0, cad).unwrap();
                    let wp = (u32::from(io.corb_wp()) + 1) % 256;
                    let r = io.send(&hal, &mmio, verb);
                    if wp == dev_rp { prop_assert_eq!(r, Err(pure_hda::cmd::SendError::Full)); continue; }
                    prop_assert_eq!(r, Ok(()));
                    prop_assert_eq!(mmio.word(0x48) & 0xffff, wp);
                    dev_rp = wp;
                    mmio.set_word(0x48, wp | (dev_rp << 16));
                    pending[usize::from(cad)].push_back(verb.0);
                }
                1 => {
                    // device answers the oldest outstanding verb of `cad`, or sends an unsolicited one
                    rirb_wp = (rirb_wp + 1) % 256;
                    let off = pure_hda::cmd::RIRB_OFFSET + rirb_wp as usize * 8;
                    if let Some(v) = pending[usize::from(cad)].pop_front() {
                        io.buffer_mut().write_bytes(off, &Response::solicited(cad, v ^ 0xffff).to_le_bytes());
                        last[usize::from(cad)] = Some(v ^ 0xffff);
                    } else {
                        io.buffer_mut().write_bytes(off, &Response::unsolicited(cad, 0xabc0 | u32::from(cad)).to_le_bytes());
                        unsol += 1;
                    }
                    mmio.set_word(0x58, rirb_wp);
                }
                _ => {
                    let u = io.update_rirb(&hal, &mmio).unwrap();
                    prop_assert_eq!(u.spurious, 0);
                }
            }
            // invariants after every step (after the host has caught up)
            let _ = io.update_rirb(&hal, &mmio).unwrap();
            for c in 0..4u8 {
                prop_assert_eq!(usize::from(io.pending(c)), pending[usize::from(c)].len());
                if pending[usize::from(c)].is_empty() {
                    prop_assert_eq!(io.response(c), Some(last[usize::from(c)].unwrap_or(0)));
                } else {
                    prop_assert_eq!(io.response(c), None);
                }
            }
            prop_assert_eq!(io.rirb_rp() as u32, rirb_wp);
        }
        let mut n = 0;
        while io.unsol().pop().is_some() { n += 1; }
        prop_assert_eq!(n + io.unsol().dropped(), unsol);
    }
}
