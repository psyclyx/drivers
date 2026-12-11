//! Property tests: the data-path rings against reference FIFOs, the
//! descriptor fill against `igc_tx_map()`'s invariants, and the pure
//! decisions against independent transcriptions of the Linux code.

use std::collections::VecDeque;

use eth::pause::{FcMode, resolve as resolve_fc};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment, Slot};
use igc::eee::ltr_values;
use igc::phy::{AutonegRegs, advertise, autoneg_regs};
use igc::regs::{rdt, tdt};
use igc::rx::{Rx, RxOptions, RxQueue};
use igc::stats::{HwStats, UPDATE};
use igc::tx::{GAP, MAX_DATA_PER_TXD, Offload, TxError, TxFlags, TxQueue, data_descriptors_needed};
use igc::wire::rx::{RxStatErr, RxWriteback};
use igc::wire::tx::{L4Type, TxCmd, TxData, TxDescKind, tx_desc_kind, tx_desc_set_done};
use proptest::prelude::*;

fn mc_hash(a: [u8; 6], ty: u32) -> u32 {
    intel_eth::filters::mc_hash(&a, ty, 128)
}

type H = NopHal<ArrayMmio<0x4000>, HostDma<Vec<u8>>>;

fn txq(count: u32) -> TxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>> {
    TxQueue::new(
        HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x10_0000)),
        ArrayMmio::new(),
        0,
        count,
    )
    .unwrap()
}

fn rxq(count: u32) -> RxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>> {
    RxQueue::new(
        HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x20_0000)),
        ArrayMmio::new(),
        0,
        count,
        RxOptions::default(),
    )
    .unwrap()
}

#[derive(Debug, Clone)]
enum TxOp {
    Send(Vec<u32>, bool),
    Complete,
    Reclaim,
}

fn tx_ops() -> impl Strategy<Value = Vec<TxOp>> {
    prop::collection::vec(
        prop_oneof![
            3 => (prop::collection::vec(17u32..70_000, 1..4), any::<bool>()).prop_map(|(s, c)| TxOp::Send(s, c)),
            2 => Just(TxOp::Complete),
            2 => Just(TxOp::Reclaim),
        ],
        0..120,
    )
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// The Tx ring against a FIFO of handles: free/in-flight accounting,
    /// the five-descriptor reserve, in-order reclaim, `TDT` = tail.
    #[test]
    fn tx_ring_matches_fifo(ops in tx_ops()) {
        let hal = H::new();
        let mut q = txq(64);
        let mut fifo = VecDeque::new();
        let mut completed = 0usize;
        let mut used = 0u32;
        for op in ops {
            match op {
                TxOp::Send(lens, csum) => {
                    let segs: Vec<Segment> = lens.iter().enumerate().map(|(i, l)| Segment::new(BusAddr(0x100_0000 * (i as u64 + 1)), *l)).collect();
                    let flags = TxFlags {
                        offload: if csum { Offload::Checksum { l3_offset: 14, l4_offset: 34, l4: L4Type::Tcp } } else { Offload::None },
                        ..TxFlags::default()
                    };
                    let need = data_descriptors_needed(segs.iter().copied());
                    let free = q.free();
                    match q.transmit(&hal, segs.iter().copied(), flags) {
                        Ok(h) => {
                            prop_assert!(free >= need + GAP);
                            prop_assert_eq!(h.count, need + u32::from(csum));
                            used += h.count;
                            fifo.push_back(h);
                        }
                        Err(TxError::RingFull { need: n, free: f }) => {
                            prop_assert_eq!(n, need + GAP);
                            prop_assert!(f < n);
                        }
                        Err(TxError::Invalid(_)) => prop_assert!(lens.iter().map(|l| u64::from(*l)).sum::<u64>() >= 1 << 18),
                    }
                }
                TxOp::Complete => {
                    if let Some(h) = fifo.get(completed) {
                        let off = h.last.offset(16);
                        let mut d = [0u8; 16];
                        d.copy_from_slice(&q.buffer().bytes()[off..off + 16]);
                        tx_desc_set_done(&mut d);
                        q.buffer_mut().bytes_mut()[off..off + 16].copy_from_slice(&d);
                        completed += 1;
                    }
                }
                TxOp::Reclaim => {
                    if let Some(h) = fifo.front().copied() {
                        let done = completed > 0;
                        prop_assert_eq!(q.reclaim(&hal, &h), done);
                        if done {
                            fifo.pop_front();
                            completed -= 1;
                            used -= h.count;
                        }
                        // A handle behind the head never reclaims.
                        if let Some(next) = fifo.get(1) {
                            prop_assert!(!q.reclaim(&hal, next) || fifo.front().is_none());
                        }
                    }
                }
            }
            prop_assert_eq!(q.in_flight(), used);
            prop_assert_eq!(q.free(), 63 - used);
            prop_assert_eq!(q.mmio().word(tdt(0).offset), q.tail().0);
        }
    }

    /// `igc_tx_map()`'s shape: data descriptors cover every byte in order
    /// in ≤ 32 KiB chunks, `PAYLEN`/`POPTS` only on the first, `EOP | RS`
    /// only on the last, `DEXT | IFCS` everywhere.
    #[test]
    fn descriptor_fill_invariants(lens in prop::collection::vec(1u32..100_000, 1..5), vlan in proptest::option::of(any::<u16>())) {
        let hal = H::new();
        let mut q = txq(256);
        let total: u32 = lens.iter().sum();
        prop_assume!((17..1 << 18).contains(&total));
        let segs: Vec<Segment> = lens.iter().enumerate().map(|(i, l)| Segment::new(BusAddr(0x1000_0000 * (i as u64 + 1)), *l)).collect();
        let h = q.transmit(&hal, segs.iter().copied(), TxFlags { vlan, ..TxFlags::default() }).unwrap();
        let mut slot = h.first.0;
        if vlan.is_some() {
            let mut d = [0u8; 16];
            d.copy_from_slice(&q.buffer().bytes()[slot as usize * 16..slot as usize * 16 + 16]);
            prop_assert_eq!(tx_desc_kind(&d), TxDescKind::Context);
            slot += 1;
        }
        let mut covered = Vec::new();
        let mut first = true;
        loop {
            let mut d = [0u8; 16];
            d.copy_from_slice(&q.buffer().bytes()[slot as usize * 16..slot as usize * 16 + 16]);
            let x = TxData::decode(&d);
            prop_assert_eq!(tx_desc_kind(&d), TxDescKind::Data);
            prop_assert!(x.len > 0 && u32::from(x.len) <= MAX_DATA_PER_TXD);
            prop_assert!(x.cmd.is_set(TxCmd::DEXT) && x.cmd.is_set(TxCmd::IFCS));
            prop_assert_eq!(x.cmd.is_set(TxCmd::VLE), vlan.is_some());
            prop_assert_eq!(x.paylen, if first { total } else { 0 });
            covered.push((x.addr, u32::from(x.len)));
            let last = slot == h.last.0;
            prop_assert_eq!(x.cmd.is_set(TxCmd::EOP), last);
            prop_assert_eq!(x.cmd.is_set(TxCmd::RS), last);
            first = false;
            if last { break; }
            slot += 1;
        }
        let mut want = Vec::new();
        for s in &segs {
            let mut off = 0;
            while off < s.len {
                let n = (s.len - off).min(MAX_DATA_PER_TXD);
                want.push((s.addr.0 + u64::from(off), n));
                off += n;
            }
        }
        prop_assert_eq!(covered, want);
    }

    /// The Rx ring delivers posted slots in order, only once written back
    /// (by length), and `RDT` follows the tail.
    #[test]
    fn rx_ring_delivers_in_order(ops in prop::collection::vec(0u8..3, 0..200)) {
        let hal = H::new();
        let mut q = rxq(64);
        let mut posted = VecDeque::new();
        let mut written = VecDeque::new();
        let mut next_addr = 0x4000_0000u64;
        for op in ops {
            match op {
                0 => {
                    let t = q.tail();
                    if q.post(BusAddr(next_addr)) {
                        posted.push_back(t);
                        next_addr += 2048;
                    } else {
                        prop_assert_eq!(q.free(), 0);
                    }
                    q.ring_doorbell(&hal);
                    prop_assert_eq!(q.mmio().word(rdt(0).offset), q.tail().0);
                }
                1 => {
                    if let Some(s) = posted.pop_front() {
                        let wb = RxWriteback { status_error: RxStatErr(0x3), length: 64, ..RxWriteback::default() };
                        let off = Slot::offset(s, 16);
                        q.buffer_mut().bytes_mut()[off..off + 16].copy_from_slice(&wb.encode());
                        written.push_back(s);
                    }
                }
                _ => {
                    match q.receive(&hal) {
                        Some(Rx::Frame(f)) => prop_assert_eq!(Some(f.slot), written.pop_front()),
                        Some(Rx::Dropped { .. }) => prop_assert!(false),
                        None => prop_assert!(written.is_empty()),
                    }
                }
            }
            prop_assert_eq!(q.posted() as usize, posted.len() + written.len());
        }
    }

    /// `igc_config_fc_after_link_up()`'s resolution against the IEEE
    /// 802.3 Annex 28B table as Linux comments it.
    #[test]
    fn pause_resolution_follows_the_table(req in 0u8..4, strict: bool, ap: bool, aa: bool, lp: bool, la: bool) {
        let requested = [FcMode::None, FcMode::RxPause, FcMode::TxPause, FcMode::Full][usize::from(req)];
        let adv = if ap { 0x400 } else { 0 } | if aa { 0x800 } else { 0 };
        let lpa = if lp { 0x400 } else { 0 } | if la { 0x800 } else { 0 };
        let want = match (ap, aa, lp, la) {
            (true, _, true, _) => if requested == FcMode::Full { FcMode::Full } else { FcMode::RxPause },
            (false, true, true, true) => FcMode::TxPause,
            (true, true, false, true) => FcMode::RxPause,
            _ => if matches!(requested, FcMode::None | FcMode::TxPause) || strict { FcMode::None } else { FcMode::RxPause },
        };
        prop_assert_eq!(resolve_fc(requested, strict, adv, lpa), want);
    }

    /// `igc_phy_setup_autoneg()`: bits outside the speed and pause fields
    /// survive; the speed bits are exactly the request.
    #[test]
    fn autoneg_regs_keep_foreign_bits(adv: u16, c1000: u16, mg: u16, want in 0u16..256, fc in 0u8..4) {
        let fc = [FcMode::None, FcMode::RxPause, FcMode::TxPause, FcMode::Full][usize::from(fc)];
        let w = autoneg_regs(AutonegRegs { adv, ctrl_1000t: c1000, multigbt: mg }, want, fc);
        let speed4 = 0x01E0u16;
        prop_assert_eq!(w.adv & !(speed4 | 0x0C00), adv & !(speed4 | 0x0C00));
        prop_assert_eq!(w.ctrl_1000t & !0x0300, c1000 & !0x0300);
        prop_assert_eq!(w.multigbt & !eth::mmd::MDIO_AN_10GBT_CTRL_ADV2_5G, mg & !eth::mmd::MDIO_AN_10GBT_CTRL_ADV2_5G);
        prop_assert_eq!(w.ctrl_1000t & 0x0300 != 0, want & advertise::FULL_1000 != 0);
        prop_assert_eq!(w.multigbt & eth::mmd::MDIO_AN_10GBT_CTRL_ADV2_5G != 0, want & advertise::FULL_2500 != 0);
        prop_assert_eq!(w.adv & eth::mii::ADVERTISE_10HALF != 0, want & advertise::HALF_10 != 0);
        prop_assert_eq!(w.adv & eth::mii::ADVERTISE_100FULL != 0, want & advertise::FULL_100 != 0);
    }

    /// `igc_hash_mc_addr()` transcribed with Linux's shift search.
    #[test]
    fn mc_hash_matches_linux(addr: [u8; 6], ty in 0u32..4) {
        let hash_mask = 128u32 * 32 - 1;
        let mut bit_shift = 0;
        while hash_mask >> bit_shift != 0xFF { bit_shift += 1; }
        bit_shift += [0, 1, 2, 4][ty as usize];
        let want = hash_mask & ((u32::from(addr[4]) >> (8 - bit_shift)) | (u32::from(addr[5]) << bit_shift));
        prop_assert_eq!(mc_hash(addr, ty), want);
    }

    /// `igc_set_ltr_i225()` transcribed (64-bit to rule out overflow) over
    /// every speed and buffer size Linux can program.
    #[test]
    fn ltr_matches_linux(speed_i in 0usize..4, rxpbs in 1u32..64, tw in 0u32..(255 * 500)) {
        let speed = [10u64, 100, 1000, 2500][speed_i];
        let size = u64::from(rxpbs) * 1024 * 8;
        let ltr_min = 1000 * size / speed;
        let ltr_max = ltr_min + u64::from(tw);
        let sc = |v: u64| if v / 1024 < 1024 { (2, 1024) } else { (3, 32768) };
        let (smin, dmin) = sc(ltr_min);
        let (smax, dmax) = sc(ltr_max);
        let v = ltr_values(speed as u32, rxpbs, tw);
        prop_assert_eq!(u64::from(v.min), (ltr_min / dmin).saturating_sub(1));
        prop_assert_eq!(u64::from(v.max), (ltr_max / dmax).saturating_sub(1));
        prop_assert_eq!((u64::from(v.min_scale), u64::from(v.max_scale)), (smin, smax));
    }

    /// Accumulating twice is accumulating the sum.
    #[test]
    fn stats_accumulate_additively(a in prop::collection::vec(any::<u16>(), 64), b in prop::collection::vec(any::<u16>(), 64)) {
        let read = |v: &Vec<u16>| { let v = v.clone(); move |o: usize| u32::from(v[(o / 4) % 64]) };
        let mut two = HwStats::default();
        two.accumulate(UPDATE, read(&a));
        two.accumulate(UPDATE, read(&b));
        let sum: Vec<u32> = a.iter().zip(&b).map(|(x, y)| u32::from(*x) + u32::from(*y)).collect();
        let mut one = HwStats::default();
        one.accumulate(UPDATE, move |o| sum[(o / 4) % 64]);
        prop_assert_eq!(one, two);
    }
}
