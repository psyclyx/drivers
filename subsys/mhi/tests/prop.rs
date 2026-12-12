//! Property: any sequence of uplink messages (any lengths, any batching)
//! comes back through the loopback firmware intact and in order, with the
//! rings wrapping many times and the host never releasing an element
//! twice.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use mhi::TreFlags;
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]
    #[test]
    fn loopback_preserves_every_message(batches in proptest::collection::vec(proptest::collection::vec(1usize..64, 1..6), 1..12)) {
        let (sim, mut host) = world(model_config());
        let mut fw = Fw::load(&sim);
        bring_up(&sim, &mut host, &mut fw);
        let (mut ul, mut dl, mut rx) = ipcr(&sim, &mut host, 7);
        let mut sent = Vec::new();
        let mut got = Vec::new();
        let mut serial = 0u8;
        for batch in batches {
            let mut txs = Vec::new();
            for len in batch {
                if ul.is_full() { break; }
                let mut tx = sim.alloc(64, 64);
                let msg: Vec<u8> = (0..len).map(|i| serial.wrapping_add(i as u8)).collect();
                serial = serial.wrapping_add(1);
                tx.write_bytes(0, &msg);
                tx.sync_for_device(0, len);
                host.queue(&sim, &mut ul, Segment::new(tx.bus_addr(), len as u32), TreFlags::EOT).unwrap();
                sent.push(msg);
                txs.push(tx);
            }
            // Drain until the device has nothing more for us.
            for _ in 0..4 {
                let done = drain(&sim, &mut host, &mut ul, &mut dl);
                for (ch, slot, len) in done {
                    if ch == 21 {
                        let b = &rx[slot as usize];
                        b.sync_for_cpu(0, len as usize);
                        let mut v = vec![0; len as usize];
                        b.read_bytes(0, &mut v);
                        got.push(v);
                        // Repost a fresh buffer in the same slot's place.
                        let nb = sim.alloc(64, 64);
                        let s = host.queue(&sim, &mut dl, Segment::new(nb.bus_addr(), 64), TreFlags::EOT).unwrap();
                        if rx.len() <= s.0 as usize { rx.resize_with(s.0 as usize + 1, || sim.alloc(64, 64)); }
                        rx[s.0 as usize] = nb;
                    }
                }
            }
            prop_assert_eq!(ul.in_flight(), 0);
        }
        prop_assert_eq!(got, sent);
    }
}
