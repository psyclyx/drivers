//! xHCI DMA descriptors, publication barriers and removal at every queue operation.
mod common;
use aoc_usb::{Controller, Direction, Error, Result, Ring, wire::MAX_COMMAND};
use aoc_usb_model::{Model, ModelConfig};
use common::*;
use hw::{BusAddr, Fence, time::ms};
use probe::{DmaOp, audit};
use sim::Access;
use xhci::{Dcbaa, Quirks, TRBS_PER_SEGMENT, TransferRing};

async fn lifecycle(s: &S, m: &mut Model, addr: BusAddr, ring: Ring) -> Result<()> {
    let mut bytes = [0; MAX_COMMAND];
    let mut c = Controller::new(m, &mut bytes, config());
    c.start(s, Some(addr)).await?;
    c.notify(s, DEVICE, true).await?;
    c.offload(s, true).await?;
    c.ring(s, Direction::Capture, ring).await?;
    c.notify(s, DEVICE, false).await?;
    c.stop(s).await
}

#[test]
fn real_xhci_dcbaa_and_segmented_ring() {
    let (s, mut m) = world();
    let dcbaa = Dcbaa::new(s.alloc(2048, 64), 255).unwrap();
    let ring =
        TransferRing::<_, 4>::new(s.alloc(8192, 4096), TRBS_PER_SEGMENT, Quirks::NONE, 0x110)
            .unwrap();
    let trbs = ring.ring();
    let handoff = Ring {
        first: trbs.addr_of(0),
        segments: trbs.index().segments(),
        per_segment: trbs.index().per_segment(),
        max_packet: 192,
        cycle: trbs.cycle(),
        free: trbs.free(),
    };
    assert_eq!(ring.in_flight(), 0);
    s.run(lifecycle(&s, &mut m, dcbaa.bus_addr(), handoff))
        .unwrap();
    assert!(!m.host && !m.offloading);
    assert_eq!(
        &m.requests()[5][20..24],
        &(handoff.first.0 as u32).to_le_bytes()
    );
    let records = s.records();
    let ranges = records
        .iter()
        .filter_map(|r| r.record.dma())
        .filter(|d| d.op == DmaOp::SyncForDevice)
        .map(|d| (d.addr(), d.end()))
        .collect::<Vec<_>>();
    for (a, n) in [(dcbaa.bus_addr().0, 2048), (handoff.first.0, 8192)] {
        assert_eq!(audit::first_gap_in(a, a + n, &ranges), None);
    }
    let w = Access::Fence(Fence::DmaWrite);
    let r = Access::Fence(Fence::DmaRead);
    assert_eq!(s.trace(), [w.clone(), w.clone(), w, r.clone(), r]);
}

#[test]
fn removal_at_every_queue_operation() {
    let run = |remove_at| {
        let (s, mut m) = world_with(ModelConfig {
            remove_at,
            latency: 1,
            tx_full: 2,
        });
        let result = s
            .run_within(ms(1), lifecycle(&s, &mut m, BusAddr(1 << 40), RING))
            .unwrap();
        (result, m.operations())
    };
    let (r, n) = run(None);
    r.unwrap();
    for k in 0..n {
        assert_eq!(run(Some(k)), (Err(Error::Gone), k + 1));
    }
}
