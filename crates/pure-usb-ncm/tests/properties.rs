//! Properties:
//!
//! * the rx parser against a direct transcription of Linux's
//!   `cdc_ncm_rx_fixup` over byte slices, on structured NTBs with random
//!   damage and on arbitrary bytes;
//! * the tx aggregator into the rx parser for random device parameters:
//!   every frame queued comes back in order, every NTB respects
//!   `tx_max`, alignment and the short-packet rule;
//! * random frame sequences through tx → the model (loopback) → rx.

mod common;

use common::*;
use proptest::prelude::*;
use pure_hw::BusAddr;
use pure_hw::dma::HostDma;
use pure_usb::wire::ch9::Speed;
use pure_usb_model::ncm::NcmModelConfig;
use pure_usb_ncm::wire::ntb::{NDP16_NOCRC_SIGN, NDP32_NOCRC_SIGN, NTH16_SIGN, NTH32_SIGN};
use pure_usb_ncm::{Limits, NcmFlags, NtbFormat, Push, RxParser, TxAggregator, TxParams};

fn rd16(b: &[u8], at: usize) -> u32 {
    u32::from(u16::from_le_bytes([b[at], b[at + 1]]))
}
fn rd32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// `cdc_ncm_rx_fixup` transcribed over a slice: `None` for "return 0"
/// before any frame, else the frames and whether it ended in error.
fn linux_rx(b: &[u8], ntb16: bool, rx_max: u32) -> (Vec<(u32, u32)>, bool) {
    let len = b.len();
    let (nth_sz, ndp_sz, dpe_sz, min_len) = if ntb16 {
        (12, 8, 4, 16)
    } else {
        (16, 16, 8, 32)
    };
    let mut out = Vec::new();
    if len < nth_sz + ndp_sz {
        return (out, true);
    }
    let sig = rd32(b, 0);
    if sig != if ntb16 { NTH16_SIGN } else { NTH32_SIGN } {
        return (out, true);
    }
    let block = if ntb16 { rd16(b, 8) } else { rd32(b, 8) };
    if block > rx_max {
        return (out, true);
    }
    let mut ndpoffset: u64 = u64::from(if ntb16 { rd16(b, 10) } else { rd32(b, 12) });
    let mut loopcount: i32 = 50;
    loop {
        // verify_ndp
        if ndpoffset + ndp_sz as u64 > len as u64 {
            return (out, true);
        }
        let o = ndpoffset as usize;
        let wlen = rd16(b, o + 4) as usize;
        if wlen < min_len {
            return (out, true);
        }
        let nframes = (wlen - ndp_sz) / dpe_sz - 1;
        if o + ndp_sz + nframes * dpe_sz > len {
            return (out, true);
        }
        let next = u64::from(if ntb16 {
            rd16(b, o + 6)
        } else {
            rd32(b, o + 8)
        });
        let nsig = rd32(b, o);
        if nsig
            == if ntb16 {
                NDP16_NOCRC_SIGN
            } else {
                NDP32_NOCRC_SIGN
            }
        {
            for x in 0..nframes {
                let e = o + ndp_sz + x * dpe_sz;
                let (off, l) = if ntb16 {
                    (rd16(b, e), rd16(b, e + 2))
                } else {
                    (rd32(b, e), rd32(b, e + 4))
                };
                if off == 0 || l == 0 {
                    break;
                }
                if off as usize > len || l as usize > len - off as usize || l > rx_max || l < 14 {
                    break;
                }
                out.push((off, l));
            }
        }
        ndpoffset = next;
        let go = ndpoffset != 0 && loopcount != 0;
        loopcount -= 1;
        if !go {
            return (out, false);
        }
    }
}

fn parse(b: &[u8], f: NtbFormat, rx_max: u32) -> (Vec<(u32, u32)>, bool) {
    let mut p = RxParser::new(f, rx_max, 50);
    match p.parse(b, b.len()) {
        Err(_) => (Vec::new(), true),
        Ok(mut it) => {
            let v: Vec<_> = it.by_ref().map(|d| (d.offset, d.len)).collect();
            (v, it.error().is_some())
        }
    }
}

/// A plausible NTB: header, a chain of up to 3 NDPs, datagrams; then
/// random bytes overwritten.
fn arb_ntb() -> impl Strategy<Value = (bool, Vec<u8>)> {
    (
        any::<bool>(),
        proptest::collection::vec(
            proptest::collection::vec((0u32..400, 0u32..200), 0..6),
            1..4,
        ),
        200usize..600,
        proptest::collection::vec((any::<usize>(), any::<u8>()), 0..6),
    )
        .prop_map(|(ntb16, tables, total, damage)| {
            let (nth, ndp, dpe) = if ntb16 { (12, 8, 4) } else { (16, 16, 8) };
            let mut b = vec![0u8; total];
            let w16 = |b: &mut Vec<u8>, at: usize, v: u32| {
                if at + 2 <= b.len() {
                    b[at..at + 2].copy_from_slice(&(v as u16).to_le_bytes());
                }
            };
            let w32 = |b: &mut Vec<u8>, at: usize, v: u32| {
                if at + 4 <= b.len() {
                    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
                }
            };
            w32(&mut b, 0, if ntb16 { NTH16_SIGN } else { NTH32_SIGN });
            w16(&mut b, 4, nth as u32);
            if ntb16 {
                w16(&mut b, 8, total as u32);
            } else {
                w32(&mut b, 8, total as u32);
            }
            let mut at = nth;
            let first = at;
            for (ti, t) in tables.iter().enumerate() {
                let size = ndp + (t.len() + 1) * dpe;
                w32(
                    &mut b,
                    at,
                    if ntb16 {
                        NDP16_NOCRC_SIGN
                    } else {
                        NDP32_NOCRC_SIGN
                    },
                );
                w16(&mut b, at + 4, size as u32);
                let next = if ti + 1 < tables.len() { at + size } else { 0 };
                if ntb16 {
                    w16(&mut b, at + 6, next as u32);
                } else {
                    w32(&mut b, at + 8, next as u32);
                }
                for (i, &(o, l)) in t.iter().enumerate() {
                    let e = at + ndp + i * dpe;
                    if ntb16 {
                        w16(&mut b, e, o);
                        w16(&mut b, e + 2, l);
                    } else {
                        w32(&mut b, e, o);
                        w32(&mut b, e + 4, l);
                    }
                }
                at += size;
            }
            if ntb16 {
                w16(&mut b, 10, first as u32);
            } else {
                w32(&mut b, 12, first as u32);
            }
            for (i, v) in damage {
                let i = i % total;
                b[i] = v;
            }
            (ntb16, b)
        })
}

fn arb_params() -> impl Strategy<Value = TxParams> {
    (
        any::<bool>(),
        2048u32..20_000,
        1u16..=40,
        2u32..7,
        0u16..64,
        2u32..7,
        prop_oneof![Just(64u16), Just(512), Just(1024)],
        any::<bool>(),
        any::<bool>(),
    )
        .prop_map(|(ntb16, tx_max, n, dshift, rem, ashift, mp, end, zlp)| {
            let format = if ntb16 {
                NtbFormat::Ntb16
            } else {
                NtbFormat::Ntb32
            };
            let modulus = 1u16 << dshift;
            TxParams {
                format,
                tx_max,
                max_datagrams: n,
                modulus,
                remainder: rem % modulus,
                ndp_modulus: 1u16 << ashift,
                max_ndp_size: format.ndp_length(usize::from(n)) as u32,
                min_tx_pkt: tx_max
                    .saturating_sub(3 * u32::from(mp))
                    .max(512)
                    .min(tx_max),
                maxpacket: mp,
                ndp_to_end: end,
                send_zlp: zlp,
            }
        })
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    #[test]
    fn rx_matches_linux_on_structured_ntbs((ntb16, b) in arb_ntb(), rx_max in 14u32..2000) {
        let f = if ntb16 { NtbFormat::Ntb16 } else { NtbFormat::Ntb32 };
        prop_assert_eq!(parse(&b, f, rx_max), linux_rx(&b, ntb16, rx_max));
    }

    #[test]
    fn rx_matches_linux_on_bytes(b in proptest::collection::vec(any::<u8>(), 0..300), ntb16: bool) {
        let f = if ntb16 { NtbFormat::Ntb16 } else { NtbFormat::Ntb32 };
        prop_assert_eq!(parse(&b, f, 16384), linux_rx(&b, ntb16, 16384));
    }

    #[test]
    fn tx_into_rx_round_trip(p in arb_params(), lens in proptest::collection::vec(0usize..3000, 1..60)) {
        let lim = Limits::LINUX;
        let mut tx = TxAggregator::new(p, &lim).unwrap();
        let mut buf = HostDma::new(vec![0xa5u8; p.tx_max as usize], BusAddr(0x4000));
        let mut sent: Vec<Vec<u8>> = Vec::new();
        let mut got: Vec<Vec<u8>> = Vec::new();
        let check = |buf: &HostDma<Vec<u8>>, ntb: pure_usb_ncm::Ntb, got: &mut Vec<Vec<u8>>| -> Result<(), TestCaseError> {
            let len = ntb.segment.len;
            prop_assert!(len <= p.tx_max);
            // Short-packet rule: a full-size NTB or one not on a packet boundary,
            // or a ZLP flagged.
            if len < p.tx_max && len.is_multiple_of(u32::from(p.maxpacket)) {
                prop_assert!(false, "NTB of {} ends on a packet boundary", len);
            }
            prop_assert_eq!(ntb.zlp, p.send_zlp && len.is_multiple_of(u32::from(p.maxpacket)));
            let mut rx = RxParser::new(p.format, 65536, 50);
            let it = rx.parse(&buf.bytes()[..len as usize], len as usize).unwrap();
            for d in it {
                // Each payload starts on the divisor/remainder boundary
                // (unless capped at tx_max, which the room check prevents).
                prop_assert_eq!(d.offset % u32::from(p.modulus), u32::from(p.remainder));
                got.push(buf.bytes()[d.offset as usize..][..d.len as usize].to_vec());
            }
            prop_assert_eq!(rx.stats().errors, 0);
            Ok(())
        };
        for (i, &l) in lens.iter().enumerate() {
            let f: Vec<u8> = (0..l).map(|k| (k as u8) ^ (i as u8)).collect();
            loop {
                match tx.push(&mut buf, &f) {
                    Push::Queued { ready } => {
                        // Frames shorter than an Ethernet header are sent
                        // but the receiver drops them (and ends that table).
                        sent.push(f.clone());
                        if ready {
                            let ntb = tx.finish(&mut buf).unwrap();
                            check(&buf, ntb, &mut got)?;
                        }
                        break;
                    }
                    Push::Full => {
                        let ntb = tx.finish(&mut buf).unwrap();
                        check(&buf, ntb, &mut got)?;
                    }
                    Push::Dropped => break,
                    Push::BufferTooSmall => prop_assert!(false),
                }
            }
        }
        if let Some(ntb) = tx.finish(&mut buf) {
            check(&buf, ntb, &mut got)?;
        }
        // What comes back is what went in, except that a runt ends its
        // table (Linux's receive rule), dropping it and its successors in
        // that NTB: compare only when there were none.
        if sent.iter().all(|f| f.len() >= 14) {
            prop_assert_eq!(got, sent);
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    #[test]
    fn frames_through_the_model(lens in proptest::collection::vec(14usize..1515, 1..80),
                                ntb32: bool, ndp_end: bool, divisor in 2u32..6, rem in 0u16..32) {
        let mut mc = NcmModelConfig::default();
        mc.params.out_divisor = 1 << divisor;
        mc.params.out_remainder = rem % (1 << divisor);
        mc.params.in_divisor = 1 << divisor;
        let mut flags = NcmFlags::NONE;
        if ntb32 { flags |= NcmFlags::PREFER_NTB32; }
        if ndp_end { flags |= NcmFlags::NDP_TO_END; }
        let mut n = net_with(mc, Speed::High, |c| c.flags = flags);
        n.model(|m| m.loopback = true);
        let frames: Vec<_> = lens.iter().enumerate().map(|(i, &l)| frame(l, i as u8)).collect();
        n.send(&frames);
        let (received, errors) = n.model(|m| (m.received.clone(), m.out_errors.clone()));
        prop_assert!(errors.is_empty(), "{:?}", errors);
        prop_assert_eq!(&received, &frames);
        prop_assert_eq!(n.recv_all(), frames);
    }
}
