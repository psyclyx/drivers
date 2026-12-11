//! Property tests over the whole stack: random block I/O through the
//! Bulk-Only transport matches a shadow disk, and random keyboard report
//! sequences replay to the last report's key set.

mod common;

use core::time::Duration;

use common::*;
use proptest::prelude::*;
use pure_hw::{DmaBuffer, Segment};
use pure_usb::class::hid::{BootInterface, Keyboard};
use pure_usb::class::storage::{BulkOnly, Data};
use pure_usb::wire::bot::CswStatus;
use pure_usb::wire::ch9::Speed;
use pure_usb_model::VirtualDevice;

const BLOCKS: usize = 32;

#[derive(Debug, Clone)]
enum Op {
    Read { lba: u32, n: u16 },
    Write { lba: u32, n: u16, fill: u8 },
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        (0u32..40, 0u16..5).prop_map(|(lba, n)| Op::Read { lba, n }),
        (0u32..40, 1u16..5, any::<u8>()).prop_map(|(lba, n, fill)| Op::Write { lba, n, fill }),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    #[test]
    fn block_io_matches_a_shadow_disk(ops in proptest::collection::vec(op(), 1..12)) {
        let mut w = world();
        w.attach(1, hs_storage(BLOCKS));
        w.bring_up().unwrap();
        let (dev, cfg) = w.devices[0].clone();
        let mut bo = BulkOnly::probe(&cfg).unwrap();
        let mut iobuf = w.alloc(BulkOnly::IOBUF_SIZE);
        let mut data = w.alloc(4 * 512);
        let mut shadow: Vec<u8> = (0..BLOCKS).flat_map(|i| core::iter::repeat_n(i as u8, 512)).collect();
        let sim = w.sim.clone();
        for op in ops {
            let (lba, n, out) = match op {
                Op::Read { lba, n } => (lba, n, None),
                Op::Write { lba, n, fill } => (lba, n, Some(fill)),
            };
            let len = u32::from(n) * 512;
            let l = lba.to_be_bytes();
            let c = n.to_be_bytes();
            let opcode = if out.is_some() { 0x2a } else { 0x28 };
            let cdb = [opcode, 0, l[0], l[1], l[2], l[3], 0, c[0], c[1], 0];
            let seg = Segment::new(data.bus_addr(), len);
            if let Some(fill) = out {
                data.write_bytes(0, &vec![fill; len as usize]);
            }
            let dir = if len == 0 { Data::None } else if out.is_some() { Data::Out(seg) } else { Data::In(seg) };
            let s = sim.run(bo.command(&mut w.host, &sim, &w.cfg, &dev, &mut iobuf, 0, &cdb, dir)).unwrap();
            let in_range = lba as usize + n as usize <= BLOCKS;
            if !in_range {
                prop_assert_eq!(s.status, CswStatus::Failed);
                prop_assert_eq!(s.residue, len);
                continue;
            }
            prop_assert_eq!(s.status, CswStatus::Passed);
            prop_assert_eq!(s.residue, 0);
            let range = lba as usize * 512..(lba as usize + n as usize) * 512;
            if let Some(fill) = out {
                shadow[range].fill(fill);
            } else {
                prop_assert_eq!(bytes(&data, len as usize), shadow[range].to_vec());
            }
        }
    }

    #[test]
    fn keyboard_events_replay_to_the_last_report(
        reports in proptest::collection::vec((any::<u8>(), proptest::array::uniform6(0u8..16)), 1..10)
    ) {
        let mut w = world();
        w.attach(1, VirtualDevice::keyboard(Speed::Full));
        w.bring_up().unwrap();
        let (dev, cfg) = w.devices[0].clone();
        let k = BootInterface::probe(&cfg, 0).unwrap();
        let sim = w.sim.clone();
        sim.run(k.start(&mut w.host, &sim, &w.cfg, &dev)).unwrap();
        let buf = w.alloc(8);
        let seg = Segment::new(buf.bus_addr(), 8);
        let mut kb = Keyboard::new();
        let mut held = [false; 256];
        for (token, (m, keys)) in reports.iter().enumerate() {
            w.host.with(|mm, _| {
                let h = mm.device_mut(1).unwrap().as_hid_mut().unwrap();
                let mut r = vec![*m, 0];
                r.extend_from_slice(keys);
                h.reports.push_back(r);
            });
            k.submit(&mut w.host, &sim, &dev, seg, token as u32).unwrap();
            let c = w.wait_completion(&dev, 0x81, Duration::from_millis(10)).unwrap();
            for e in kb.report(&bytes(&buf, c.transferred as usize)[..]).as_slice() {
                prop_assert_ne!(held[usize::from(e.usage)], e.pressed);
                held[usize::from(e.usage)] = e.pressed;
            }
        }
        let (m, keys) = reports.last().unwrap();
        for i in 0..8 {
            prop_assert_eq!(held[224 + i], m & (1 << i) != 0);
        }
        for (u, &h) in held.iter().enumerate().take(224).skip(4) {
            prop_assert_eq!(h, keys.contains(&(u as u8)));
        }
    }
}
