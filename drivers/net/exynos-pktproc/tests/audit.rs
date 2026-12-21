//! Shared-memory ownership ordering, including the AP cursor itself.
mod common;
use common::*;
use cpif::pktproc::{Address, End, FORE, REAR, RxFormat};
use hw::Fence;
use probe::{DmaOp, Record, audit};
#[test]
fn every_cursor_transfer_has_a_fence_and_sync() {
    for mode in [RxFormat::Socket, RxFormat::Ring] {
        let mut cfg = config();
        if mode == RxFormat::Ring {
            cfg.address = Address::Bits32;
            cfg.base = 0x4000_0000;
            let rx = cfg.rx.as_mut().unwrap();
            rx.format = mode;
            rx.front = 0;
        }
        let (s, mut c) = up_with(cfg, End::Host(3.try_into().unwrap()));
        let down = c.layout().rx(1).unwrap().info as usize;
        let up = c.layout().tx(1).unwrap().info as usize;
        let (ap, cp) = if mode == RxFormat::Ring {
            (REAR, FORE)
        } else {
            (FORE, REAR)
        };
        for _ in 0..3 {
            deliver(&s, 1, &[5; 128]);
            assert_eq!(c.receive(&s, 1, |v| v.copy(&mut [0; 128])), Ok(Some(128)));
            assert!(c.send(&s, CHANNEL, &[0x75; 97]).unwrap());
            s.with_device(|m, cx| m.collect(cx, 1)).unwrap();
        }
        c.stop(&s);
        let trace = s.records();
        assert_eq!(audit::sync(&trace, &[]).next(), None);
        assert_eq!(audit::fences(&trace, &[]).next(), None);
        let mut reads = 0;
        let mut writes = 0;
        for (i, event) in trace.iter().enumerate() {
            let Record::Dma(d) = event.record else {
                continue;
            };
            if d.len != 4 {
                continue;
            }
            if d.op == DmaOp::Write && [down + ap, up + FORE].contains(&d.offset) {
                assert_eq!(trace[i - 1].record, Record::Fence(Fence::DmaWrite));
                assert!(
                    matches!(trace[i+1].record,Record::Dma(sync) if sync.offset==d.offset && sync.len==4 && sync.op==DmaOp::SyncForDevice)
                );
                assert_eq!(trace[i + 2].record, Record::Fence(Fence::Full));
                writes += 1;
            }
            if d.op == DmaOp::Read && [down + cp, up + REAR].contains(&d.offset) {
                assert!(
                    matches!(trace[i-1].record,Record::Dma(sync) if sync.offset==d.offset && sync.len==4 && sync.op==DmaOp::SyncForCpu)
                );
                assert_eq!(trace[i + 1].record, Record::Fence(Fence::DmaRead));
                reads += 1;
            }
        }
        assert_eq!(reads, 6);
        assert_eq!(writes, 6 + usize::from(mode == RxFormat::Socket));
    }
}
