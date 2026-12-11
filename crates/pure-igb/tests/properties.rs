//! Property tests: the pure functions against executable models, and the
//! ring state machines against a reference queue under random operation
//! sequences (`NopHal` + `ArrayMmio` + `HostDma`, no device).

use std::collections::VecDeque;

use proptest::prelude::*;
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, NopHal, Segment};
use pure_igb::irq::{self, LatencyRange};
use pure_igb::mac::{self, FcMode};
use pure_igb::nvm::{self, mac_from_rar};
use pure_igb::phy::{self, adv};
use pure_igb::quirks::{IvarScheme, MacType};
use pure_igb::regs::{self, Ctrl, Eecd};
use pure_igb::rx::{Rx, RxOptions, RxQueue, bsizepkt};
use pure_igb::tx::{TxFlags, TxQueue, data_descriptors_needed};
use pure_igb::wire::DESC_SIZE;
use pure_igb::wire::rx::{RxStatErr, RxWriteback};
use pure_igb::wire::tx::{STAT_DD, STATUS_OFFSET};

type H = NopHal<ArrayMmio<0x4000>, HostDma<Vec<u8>>>;

fn tx_queue(count: u32) -> TxQueue<H> {
    let buf = HostDma::new(vec![0u8; count as usize * DESC_SIZE], BusAddr(0x10_0000));
    TxQueue::new(buf, ArrayMmio::new(), 0, count).unwrap()
}

fn rx_queue(count: u32) -> RxQueue<H> {
    let buf = HostDma::new(vec![0u8; count as usize * DESC_SIZE], BusAddr(0x20_0000));
    RxQueue::new(buf, ArrayMmio::new(), 0, count, RxOptions::default()).unwrap()
}

#[derive(Debug, Clone)]
enum TxOp {
    /// Transmit a frame of these segment lengths.
    Send(Vec<u32>),
    /// The device completes the oldest outstanding frame.
    Complete,
    /// Reclaim the oldest handle.
    Reclaim,
}

fn tx_op() -> impl Strategy<Value = TxOp> {
    prop_oneof![
        3 => proptest::collection::vec(1u32..70_000, 1..4).prop_map(TxOp::Send),
        2 => Just(TxOp::Complete),
        2 => Just(TxOp::Reclaim),
    ]
}

proptest! {
    /// The Tx ring against a reference FIFO: free/in-flight accounting,
    /// the three-slot gap, in-order reclaim, the tail register.
    #[test]
    fn tx_ring_matches_a_fifo(ops in proptest::collection::vec(tx_op(), 1..200)) {
        let hal = H::new();
        let count = 64;
        let mut tx = tx_queue(count);
        let max = tx.limits().max_per_txd;
        let mut outstanding: VecDeque<(pure_igb::tx::TxHandle, bool)> = VecDeque::new();
        let mut used = 0u32;
        for op in ops {
            match op {
                TxOp::Send(lens) => {
                    let segs: Vec<Segment> = lens.iter().map(|&l| Segment::new(BusAddr(0x40_0000), l)).collect();
                    let need = data_descriptors_needed(segs.iter().copied(), max);
                    let r = tx.transmit(&hal, segs.iter().copied(), TxFlags::default());
                    if count - 1 - used >= need + 3 {
                        let h = r.unwrap();
                        prop_assert_eq!(h.count, need);
                        used += need;
                        outstanding.push_back((h, false));
                    } else {
                        let is_full = matches!(r, Err(pure_igb::tx::TxError::RingFull { .. }));
                        prop_assert!(is_full);
                    }
                }
                TxOp::Complete => {
                    if let Some((h, done)) = outstanding.iter_mut().find(|(_, d)| !*d) {
                        let off = h.last.offset(DESC_SIZE) + STATUS_OFFSET;
                        tx.buffer_mut().bytes_mut()[off..off + 4].copy_from_slice(&STAT_DD.to_le_bytes());
                        *done = true;
                    }
                }
                TxOp::Reclaim => {
                    if let Some((h, done)) = outstanding.front().copied() {
                        prop_assert_eq!(tx.reclaim(&hal, &h), done);
                        if done {
                            used -= h.count;
                            outstanding.pop_front();
                        }
                    }
                }
            }
            prop_assert_eq!(tx.in_flight(), used);
            prop_assert_eq!(tx.free(), count - 1 - used);
            prop_assert_eq!(tx.mmio().word(regs::tdt(0).offset), tx.tail().0);
        }
    }

    /// The Rx ring against a reference FIFO of posted buffers: each
    /// completion returns the buffer posted in that slot, in order.
    #[test]
    fn rx_ring_matches_a_fifo(ops in proptest::collection::vec(0u8..3, 1..300), lens in proptest::collection::vec(60u16..2048, 300)) {
        let hal = H::new();
        let count = 64;
        let mut rx = rx_queue(count);
        let mut posted: VecDeque<(u32, u64)> = VecDeque::new();
        let mut hw_done = 0usize;
        let mut next_addr = 0x100_0000u64;
        for (i, op) in ops.into_iter().enumerate() {
            match op {
                0 => {
                    let slot = rx.tail().0;
                    let ok = rx.post(BusAddr(next_addr));
                    prop_assert_eq!(ok, posted.len() < count as usize - 1);
                    if ok {
                        posted.push_back((slot, next_addr));
                        next_addr += 2048;
                    }
                    rx.ring_doorbell(&hal);
                    prop_assert_eq!(rx.mmio().word(regs::rdt(0).offset), rx.tail().0);
                }
                1 => {
                    // The device writes back the next posted, not yet done descriptor.
                    if hw_done < posted.len() {
                        let (slot, _) = posted[hw_done];
                        let wb = RxWriteback {
                            status_error: RxStatErr(0).with(RxStatErr::DD, 1).with(RxStatErr::EOP, 1),
                            length: lens[i],
                            ..RxWriteback::default()
                        };
                        let off = slot as usize * DESC_SIZE;
                        rx.buffer_mut().bytes_mut()[off..off + DESC_SIZE].copy_from_slice(&wb.encode());
                        hw_done += 1;
                    }
                }
                _ => {
                    let got = rx.receive(&hal);
                    if hw_done > 0 {
                        let (slot, _) = posted.pop_front().unwrap();
                        hw_done -= 1;
                        match got {
                            Some(Rx::Frame(f)) => {
                                prop_assert_eq!(f.slot.0, slot);
                                prop_assert!(f.eop);
                            }
                            other => prop_assert!(false, "{:?}", other),
                        }
                    } else {
                        prop_assert!(got.is_none());
                    }
                }
            }
            prop_assert_eq!(rx.posted() as usize, posted.len());
        }
    }

    /// `TXD_USE_COUNT`: the model is `Σ ceil(len / max)`.
    #[test]
    fn descriptors_needed_model(lens in proptest::collection::vec(0u32..200_000, 0..6), max in 1u32..=32768) {
        let segs = lens.iter().map(|&l| Segment::new(BusAddr(0), l));
        let want: u32 = lens.iter().map(|&l| l.div_ceil(max)).sum();
        prop_assert_eq!(data_descriptors_needed(segs, max), want);
    }

    /// `RAL`/`RAH` round-trip any address.
    #[test]
    fn rar_roundtrip(a: [u8; 6]) {
        let (lo, hi) = mac::rar_words(&a);
        prop_assert_eq!(mac_from_rar(lo, hi.0), a);
    }

    /// The `MTA` bit Linux sets is the hash's bit `hash % 32` of register
    /// `hash / 32`, for every filter type.
    #[test]
    fn mc_hash_matches_linux_formula(a: [u8; 6], ty in 0u32..4) {
        let shift = [4u32, 5, 6, 8][ty as usize];
        let want = ((u32::from(a[4]) >> (8 - shift)) | (u32::from(a[5]) << shift)) & 0xFFF;
        prop_assert_eq!(mac::mc_hash(&a, ty), want);
    }

    /// Watermarks never exceed the buffer and keep 16-byte granularity.
    #[test]
    fn fc_thresholds_model(pba in 0u32..=128, mtu in 68u32..=9216) {
        let mfs = mtu + 26;
        let (hi, lo) = mac::fc_thresholds(pba, mfs);
        let want = (pba << 10).saturating_sub(mfs + 0x2600) & !0xF;
        prop_assert_eq!(hi, want);
        prop_assert_eq!(lo, want.saturating_sub(16));
    }

    /// The NVM size is `1 << min(SIZE_EX + 6, 15)`.
    #[test]
    fn nvm_word_size_model(eecd: u32) {
        let ex = (eecd >> 11) & 0xF;
        prop_assert_eq!(u32::from(nvm::word_size_from_eecd(Eecd(eecd))), 1 << (ex + 6).min(15));
    }

    /// `SRRCTL.BSIZEPKT` takes exactly the KiB multiples up to 127 KiB.
    #[test]
    fn bsizepkt_model(len in 0u32..200_000) {
        let ok = len != 0 && len % 1024 == 0 && len <= 127 * 1024;
        prop_assert_eq!(bsizepkt(len), ok.then_some(len / 1024));
    }

    /// IVAR placement: column-major on the 82576 (`queue & 7`, `(queue & 8) << 1`),
    /// row-major after (`queue >> 1`, `(queue & 1) << 4`), Tx 8 bits above Rx.
    #[test]
    fn ivar_placement_model(q in 0u8..16, tx: bool) {
        let t = if tx { 8 } else { 0 };
        let e = irq::ivar_entry(IvarScheme::ColumnMajor, q, tx).unwrap();
        prop_assert_eq!(e.reg, regs::ivar(usize::from(q & 7)));
        prop_assert_eq!(e.shift, ((q & 8) << 1) + t);
        let e = irq::ivar_entry(IvarScheme::RowMajor, q, tx).unwrap();
        prop_assert_eq!(e.reg, regs::ivar(usize::from(q >> 1)));
        prop_assert_eq!(e.shift, ((q & 1) << 4) + t);
    }

    /// `igb_update_ring_itr()` against a direct transcription.
    #[test]
    fn update_ring_itr_model(rp: u16, rb: u32, tp: u16, tb: u32, cons: bool, link: bool) {
        let (rp, tp) = (u32::from(rp), u32::from(tp));
        let avg = rb.checked_div(rp).unwrap_or(0).max(tb.checked_div(tp).unwrap_or(0));
        let want = if link {
            (avg != 0).then(|| {
                let avg = avg.saturating_add(24).min(3000);
                let v = if avg > 300 && avg < 1200 { avg / 3 } else { avg / 2 };
                if v < irq::ITR_20K && cons { irq::ITR_20K } else { v }
            })
        } else {
            Some(irq::ITR_4K)
        };
        prop_assert_eq!(irq::update_ring_itr(link, rp, rb, tp, tb, cons), want);
    }

    /// `igb_set_itr()` lands on the rate of the slower container.
    #[test]
    fn set_itr_model(cur in 0u32..0x7FFC, r in 0u8..3, t in 0u8..3, cons: bool) {
        let ranges = [LatencyRange::Lowest, LatencyRange::Low, LatencyRange::Bulk];
        let mut m = r.max(t);
        if m == 0 && cons { m = 1; }
        let want = [irq::ITR_70K, irq::ITR_20K, irq::ITR_4K][m as usize];
        prop_assert_eq!(irq::set_itr(cur, ranges[r as usize], ranges[t as usize], true, cons), want);
    }

    /// Forced speed/duplex: `CTRL` and `BMCR` agree, autoneg is off.
    #[test]
    fn force_speed_duplex_model(c: u32, b: u16, which in 0usize..4) {
        let forced = [adv::ADVERTISE_10_HALF, adv::ADVERTISE_10_FULL, adv::ADVERTISE_100_HALF, adv::ADVERTISE_100_FULL][which];
        let (c, b) = phy::force_speed_duplex_regs(Ctrl(c), b, forced);
        let full = which % 2 == 1;
        let s100 = which >= 2;
        prop_assert_eq!(c.is_set(Ctrl::FD), full);
        prop_assert_eq!(b & 0x0100 != 0, full);
        prop_assert_eq!(c.get(Ctrl::SPD_SEL), u32::from(s100));
        prop_assert_eq!(b & 0x2000 != 0, s100);
        prop_assert_eq!(b & 0x1040, 0);
    }

    /// Pause resolution never grants symmetric pause without both ends.
    #[test]
    fn resolve_fc_full_needs_both(req in 0u8..4, strict: bool, a: u16, l: u16) {
        let req = [FcMode::None, FcMode::RxPause, FcMode::TxPause, FcMode::Full][req as usize];
        let r = mac::resolve_fc(req, strict, a, l);
        if r == FcMode::Full {
            prop_assert!(a & 0x400 != 0 && l & 0x400 != 0 && req == FcMode::Full);
        }
    }

    /// The `EITR` value keeps the interval and the mode bits per MAC.
    #[test]
    fn eitr_model(itr: u32, m in 0usize..3) {
        let mac = [MacType::I82575, MacType::I82576, MacType::I350][m];
        let v = (itr & 0x7FFC).max(4);
        let want = if mac == MacType::I82575 { v | (v << 16) } else { v | 0x8000_0000 };
        prop_assert_eq!(irq::eitr_value(mac, itr), want);
    }
}
