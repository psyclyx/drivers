//! Entries and messages against words worked out by hand from the headers.
use ath12k::desc::*;
use ath12k::htt::{self, Interrupt, PeerEvent, Ring, RingId};
use ath12k::reo::{self, Update};
use ath12k::rx::{self, Decap, MpduStart, MsduEnd, RxError, Seal, encrypt};
use ath12k::wmi;
use proptest::prelude::*;

const MAC: [u8; 6] = [2, 0, 0, 0, 0, 1];

fn put(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

#[test]
fn a_frame_for_the_classifier() {
    let mut c = TclDataCmd {
        buffer: BufferAddr {
            addr: 0x12_3456_7000,
            manager: rbm::TX[0],
            cookie: 9,
        },
        len: 1514,
        vdev: 1,
        tid: 6,
        checksum: true,
        search_index: 0x1a,
        cache_set: 0xa,
        index_override: false,
    };
    let words = [
        0x3456_7000,
        0x0000_9512,
        0,
        0x0009_0000,
        0x001f_05ea,
        0x0100_0061,
        0x00a0_001a,
        0,
    ];
    assert_eq!(c.encode(), words);
    c.index_override = true;
    assert_eq!(c.encode()[6], 0x01a0_001a);
    assert_eq!(bank_config(), 0x4a04);
}

#[test]
fn a_frame_that_went_and_one_that_did_not() {
    let ack = [0x1000, 7 << 12, 0, 3 << 24, 0xc5, 0x34_0321, 0, 2];
    let c = TxCompletion::decode(ack);
    assert_eq!((c.buffer.cookie, c.source, c.status), (7, Source::Tqm, 0));
    assert_eq!((c.transmit_count, c.ack_rssi, c.peer), (3, -59, 2));
    let dropped = [0x1000, 7 << 12, 3 | 2 << 13, 0, 0, 0, 0, 0];
    let c = TxCompletion::decode(dropped);
    assert_eq!((c.source, c.status), (Source::Firmware, 2));
}

#[test]
fn frames_from_the_reorder_engine() {
    let d = ReoDest::decode([0x2000, 5 << 12, 1 << 10, 0, 1 << 2, 0, 0, 1 << 1]);
    assert!(d.routed() && d.ampdu && d.msdu.continues() && !d.is_link);
    let d = ReoDest::decode([0x2000, 5 << 12, 0, 0, 0, 0, 0, 1]);
    assert!(d.no_queue() && d.is_link && !d.routed());
    let d = ReoDest::decode([0x2000, 5 << 12, 1 << 8, 0, 0, 0, 0, 1]);
    assert!(!d.no_queue());
    let w = WbmRelease::decode([0x2000, 5 << 12, 2, 0, 0, 1 << 2, 0, 0]);
    assert!(w.no_queue() && w.msdu.continues());
    assert!(!WbmRelease::decode([0x2000, 5 << 12, 2 | 1 << 26, 0, 0, 0, 0, 0]).no_queue());
}

#[test]
fn a_link_descriptor_ends_at_its_first_empty_place() {
    let mut mem = [0u8; 256];
    for (i, cookie) in [3u32, 4].into_iter().enumerate() {
        put(&mut mem, 128 + 32 + i * 16, 0x8000);
        put(&mut mem, 128 + 32 + i * 16 + 4, cookie << 12);
    }
    let found: Vec<_> = msdu_link(&mem[..], 128).map(|(b, _)| b.cookie).collect();
    assert_eq!(found, [3, 4]);
    assert_eq!(msdu_link(&mem[..], 160).count(), 0);
    let link = BufferAddr {
        addr: 0x8000,
        manager: rbm::WBM_IDLE_DESC_LIST,
        cookie: link_cookie(2, 1),
    };
    assert_eq!(link.cookie, 0x2_0011);
    assert_eq!(release_link(link)[2], 0x44);
}

#[test]
fn what_stands_before_a_frame() {
    let mut mem = vec![0u8; rx::SIZE];
    // rx_msdu_end, after its tag.
    put(
        &mut mem,
        4 + 40,
        (1 << 13 | 1 << 12 | 2 << 10 | 5 << 3) << 16,
    );
    put(&mut mem, 4 + 72, 1514);
    put(&mut mem, 4 + 76, 2 << 8);
    put(&mut mem, 4 + 88, 0xc4);
    put(&mut mem, 4 + 120, 1 << 29 | 1 << 2 | 1 << 30);
    put(&mut mem, 4 + 124, 1 << 31);
    // rx_mpdu_start, whose first words are not in the order of QCN9274.
    let s = rx::MPDU_START + 4;
    put(&mut mem, s + 4, u32::from(encrypt::CCMP_128) << 2);
    put(&mut mem, s + 16, 0x0403_0201);
    put(&mut mem, s + 20, 0x0605);
    put(&mut mem, s + 32, 0x123 << 20 | 1 << 18 | 1 << 9 | 1 << 6);
    put(&mut mem, s + 40, 77 << 16);
    put(&mut mem, s + 48, 1);
    put(&mut mem, s + 52, 1 << 14);
    let end = MsduEnd::read(&mem[..], 0).unwrap();
    assert_eq!((end.len, end.tid, end.rssi), (1514, 5, -60));
    assert!(end.done && end.first && end.last && end.multicast);
    assert_eq!((end.decap, end.errors), (Decap::Ethernet, RxError::DECRYPT));
    assert_eq!(rx::l3_padding(&mem[..], 0), Some(2));
    let start = MpduStart::read(&mem[..], 0).unwrap();
    let seal = Seal {
        cipher: encrypt::CCMP_128,
        pn: [1, 2, 3, 4, 5, 6],
        key: 1,
    };
    assert_eq!((start.peer, start.seal), (77, Some(seal)));
    assert_eq!((start.sequence, start.first), (Some(0x123), true));
    assert_eq!(MpduStart::read(&mem[..], 1), None);
    assert_eq!(MsduEnd::read(&mem[..], usize::MAX), None);
}

#[test]
fn reorder_queues_and_their_commands() {
    let q = reo::queue(0, 64);
    assert_eq!(q[..3], [0xddbe_ef84, 0, 0x0801_f803]);
    assert_eq!(
        [q[32], q[64], q[96]],
        [0xadbe_ef94, 0xbdbe_ef94, 0xcdbe_ef94]
    );
    let q = reo::queue(reo::NON_QOS_TID, 0);
    assert_eq!((q[2], q[32]), (0x0800_0103, 0));
    // Frames with a priority have two places at least.
    assert_eq!(reo::queue(5, 1)[2] >> 11 & 0x3ff, 1);
    let window = Update::Window {
        size: 64,
        ssn: Some(3),
    };
    let words = window.encode(0x1_0000_0080, 7);
    assert_eq!(words[..6], [0x92a6, 0x1_0007, 0x80, 0x0404_0001, 0, 0x603f]);
    let words = Update::PnCheck.encode(0x80, 1);
    assert_eq!(words[3..6], [0x6288_0000, 1 << 27, 0x401]);
}

#[test]
fn what_the_firmware_hears_about_rings() {
    let ring = Ring {
        base: 0x1_0000_1000,
        size: 4096,
        entry: 2,
        head: 0x2000,
        tail: 0x2040,
    };
    let irq = Interrupt {
        timer_us: 200,
        low_threshold: 256,
        ..Interrupt::default()
    };
    let m = htt::srng_setup(RingId::RxDmaHostBuf { mac: 1 }, ring, irq);
    let words = [
        0x0100_020b,
        0x1000,
        1,
        0x0202_1000,
        0x2000,
        0,
        0x2040,
        0,
        0,
        0,
        0,
        25 << 16,
        256,
    ];
    assert_eq!(m, words);
    let m = htt::srng_setup(RingId::HostToFwRxBuf, ring, irq);
    assert_eq!((m[0], m[3]), (0x0205_000b, 0x2_1000));
    let m = htt::rx_ring_selection(0, 2048);
    assert_eq!(m[0], 0x1400_010c);
    assert_eq!(
        m[4..10],
        [1 << 24, 0x0124_0000, 0xd, 0x0108_0188, 0x008c_0000, 0]
    );
    assert_eq!(htt::ppdu_stats(1, htt::PPDU_STATS_DEFAULT), [0x0e67_0411]);
}

#[test]
fn peers_come_and_go() {
    let map = [0x2b, 1, 9, 0, 2, 0, 0, 0, 0, 1, 0, 0, 0x1a, 0, 0x1b, 0];
    let peer = PeerEvent::Map {
        vdev: 1,
        mac: MAC,
        id: 9,
        ast_index: 0x1a,
        ast_hash: 0x1b,
    };
    assert_eq!(PeerEvent::parse(&map), Some(peer));
    assert_eq!(PeerEvent::parse(&map[..15]), None);
    let gone = PeerEvent::Unmap { id: 9 };
    assert_eq!(PeerEvent::parse(&[0x1f, 1, 9, 0]), Some(gone));
    assert_eq!(PeerEvent::parse(&[0x55; 16]), None);
}

/// A command with one TLV of `words` zeros, and room behind it.
fn older(words: usize) -> ([u8; 256], usize) {
    let mut out = [0; 256];
    out[0] = 1;
    put(&mut out, 4, (0x44 << 16) | (words as u32 * 4));
    (out, 8 + words * 4)
}
#[test]
fn older_commands_get_their_new_words() {
    let (mut out, n) = older(6);
    let n = wmi::vdev_create(&mut out, n).unwrap();
    assert_eq!(n, 8 + 12 * 4 + 4 + 2 * 16);
    assert_eq!(out[4..8], ((0x44 << 16) | 0x30u32).to_le_bytes());
    assert_eq!(out[8 + 24..8 + 28], 2u32.to_le_bytes());
    assert_eq!(out[56..64], [32, 0, 0x12, 0, 12, 0, 0x9b, 1]);
    // What stood behind the first TLV moves with its end.
    let (mut out, n) = older(8);
    put(&mut out, n, 0x5a5a_5a5a);
    let m = wmi::vdev_start(&mut out, n + 4).unwrap();
    assert_eq!((m, out[24]), (n + 4 + 40, 8));
    assert_eq!(out[m - 4..m], [0x5a; 4]);
    let (mut out, n) = older(8);
    let m = wmi::peer_assoc(&mut out, n, true).unwrap();
    assert_eq!((m, out[30]), (n + 16, 0x20));
    assert_eq!(out[n..n + 4], [0, 0, 0x12, 0]);
}
#[test]
fn whole_commands() {
    let mut out = [0; 64];
    let n = wmi::set_hw_mode_dbs(&mut out).unwrap();
    assert_eq!(
        out[..n],
        [
            0x1e, 0x40, 0, 0, 12, 0, 3, 2, 255, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0
        ]
    );
    let n = wmi::peer_default_routing(&mut out, 1, MAC).unwrap();
    assert_eq!((n, out[12], out[17], out[20], out[24]), (28, 2, 1, 0x13, 3));
    assert_eq!(
        wmi::peer_reorder_queue_setup(&mut out, 0, MAC, 0, 0x80, 64),
        Ok(44)
    );
}

proptest! {
    /// Neither a short buffer nor a wrong length makes a command function
    /// fail other than with an error, and it never says more than there is.
    #[test]
    fn bad_commands_are_refused(
        mut out in proptest::collection::vec(any::<u8>(), 0..160),
        n in 0usize..200,
        which in 0..5,
    ) {
        let have = out.len();
        let r = match which {
            0 => wmi::vdev_create(&mut out, n),
            1 => wmi::vdev_start(&mut out, n),
            2 => wmi::scan_chan_list(&mut out, n),
            3 => wmi::peer_create(&mut out, n),
            _ => wmi::peer_assoc(&mut out, n, true),
        };
        prop_assert!(r.is_err() || r.is_ok_and(|m| m <= have && m > n));
    }
}
