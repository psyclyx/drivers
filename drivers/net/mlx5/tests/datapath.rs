//! One Ethernet queue pair against the model: sends, receives, events,
//! ring wrap with NOP padding, a send error and its recovery.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use mlx5::tx::{TxDone, TxError, TxFlags};
use mlx5::wire::Event;
use mlx5::wire::cqe::syndrome;
use mlx5::wire::ifc::sqc;
use mlx5_model::{Fault as MFault, ModelConfig};

fn completions(sim: &S, eth: &mut Eth) -> Vec<u32> {
    let mut cqs = Vec::new();
    eth.eq.drain(sim, |e| {
        if let Event::Completion { cqn } = e {
            cqs.push(cqn);
        }
    });
    cqs
}

#[test]
fn a_frame_out_and_a_frame_in() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    assert_eq!(eth.rx.missing(), 0);

    let data = frame(60, 1);
    let (_b, seg) = tx_buf(&sim, &data);
    let h = eth
        .tx
        .transmit(&sim, &[seg], TxFlags { csum: true })
        .unwrap();
    assert_eq!((h.counter, h.wqebbs), (0, 1));
    sim.tick();
    assert!(sim.asserted_vectors().contains(&1));
    assert_eq!(completions(&sim, &mut eth), [eth.tx.cqn().unwrap()]);
    eth.tx.note_event();
    assert_eq!(eth.tx.reap(&sim), Some(Ok(TxDone::Sent { counter: 0 })));
    assert_eq!(eth.tx.reap(&sim), None);
    eth.tx.rearm(&sim);
    assert!(!eth.tx.has_pending());
    sim.with_device(|m, _| assert_eq!(m.take_tx_frames(), core::slice::from_ref(&data)));

    let inbound = frame(1514, 9);
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &inbound)));
    assert_eq!(completions(&sim, &mut eth), [eth.rx.cqn().unwrap()]);
    eth.rx.note_event();
    let r = eth.rx.receive(&sim).unwrap().unwrap();
    assert_eq!(
        (r.slot, r.len, r.csum_ok, r.error, r.vlan),
        (0, 1514, true, None, None)
    );
    let b = &eth.bufs[usize::from(r.slot)];
    b.sync_for_cpu(0, r.len as usize);
    let mut got = vec![0u8; r.len as usize];
    b.read_bytes(0, &mut got);
    assert_eq!(got, inbound);
    assert!(eth.rx.receive(&sim).is_none());
    eth.rx.rearm(&sim);
    assert_eq!(eth.rx.missing(), 1);

    eth.close(&sim, &mut ctrl);
    sim.run(ctrl.teardown(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.objects(), [0; 10]);
        assert_eq!((m.bad_wqes, m.bad_doorbells), (0, 0));
    });
}

#[test]
fn loopback_through_ring_wraps_with_nop_padding() {
    let (sim, mut ctrl) = world(ModelConfig {
        loopback: true,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    let mut sent = Vec::new();
    let mut got = Vec::new();
    for i in 0..100u8 {
        // 1..=5 buffers: three or more take two blocks, so the ring end
        // is padded with NOPs now and then
        let nsegs = usize::from(i % 5) + 1;
        let data = frame(64 + usize::from(i), i);
        let mut bufs = Vec::new();
        let mut segs = Vec::new();
        for c in data.chunks(data.len().div_ceil(nsegs)) {
            let (b, s) = tx_buf(&sim, c);
            bufs.push(b);
            segs.push(s);
        }
        eth.tx
            .transmit(&sim, &segs, TxFlags::default())
            .expect("room");
        sent.push(data);
        sim.tick();
        for cqn in completions(&sim, &mut eth) {
            if Some(cqn) == eth.tx.cqn() {
                eth.tx.note_event();
                while let Some(d) = eth.tx.reap(&sim) {
                    assert!(matches!(d, Ok(TxDone::Sent { .. })));
                }
                eth.tx.rearm(&sim);
            } else {
                eth.rx.note_event();
                while let Some(r) = eth.rx.receive(&sim) {
                    let r = r.unwrap();
                    let b = &eth.bufs[usize::from(r.slot)];
                    b.sync_for_cpu(0, r.len as usize);
                    let mut v = vec![0u8; r.len as usize];
                    b.read_bytes(0, &mut v);
                    got.push(v);
                }
                eth.fill_rx(&sim);
                eth.rx.rearm(&sim);
            }
        }
        assert!(!eth.tx.has_pending(), "frame {i} not completed");
    }
    assert_eq!(got, sent);
    sim.with_device(|m, _| assert_eq!((m.bad_wqes, m.rx_dropped), (0, 0)));
}

#[test]
fn a_full_ring_refuses_and_too_many_buffers_are_refused() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    let (_b, seg) = tx_buf(&sim, &frame(60, 0));
    for _ in 0..1 << LOG_Q {
        eth.tx.post(&[seg], TxFlags::default()).unwrap();
    }
    assert_eq!(eth.tx.post(&[seg], TxFlags::default()), Err(TxError::Full));
    assert_eq!(eth.tx.post(&[], TxFlags::default()), Err(TxError::Segments));
    let many = [seg; 63];
    assert_eq!(
        eth.tx.post(&many, TxFlags::default()),
        Err(TxError::Segments)
    );
    eth.tx.ring(&sim);
}

#[test]
fn a_send_error_is_recovered_like_mlx5e_tx_err_cqe_work() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(MFault::SendError));
    let (_b, seg) = tx_buf(&sim, &frame(60, 3));
    eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
    sim.tick();
    let d = eth.tx.reap(&sim).unwrap().unwrap();
    assert!(
        matches!(d, TxDone::Error { counter: 0, syndrome: s, .. } if s == syndrome::LOCAL_LENGTH_ERR),
        "{d:?}"
    );
    let sqn = eth.tx.sqn().unwrap();
    sim.with_device(|m, _| assert_eq!(m.sq_state(sqn), Some(sqc::STATE_ERR)));
    sim.run(ctrl.recover_tx_queue(&sim, &mut eth.tx)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.sq_state(sqn), Some(sqc::STATE_RDY)));
    eth.tx.rearm(&sim);
    let h = eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
    assert_eq!(h.counter, 0);
    sim.tick();
    assert_eq!(eth.tx.reap(&sim), Some(Ok(TxDone::Sent { counter: 0 })));
    sim.with_device(|m, _| assert_eq!(m.tx_frames().len(), 1));
}

#[test]
fn an_oversized_frame_is_a_receive_error() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    let small = sim.alloc(64, 64);
    eth.rx.post(Segment::new(small.bus_addr(), 64)).unwrap();
    eth.rx.ring(&sim);
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &frame(100, 0))));
    let r = eth.rx.receive(&sim).unwrap().unwrap();
    assert_eq!(r.error, Some(syndrome::LOCAL_LENGTH_ERR));
    // nothing posted: dropped
    assert!(!sim.with_device(|m, cx| m.inject_frame(cx, &frame(60, 0))));
}

#[test]
fn queues_and_eqs_can_be_rebuilt() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let eth = open_eth(&sim, &mut ctrl);
    eth.close(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    let (_b, seg) = tx_buf(&sim, &frame(60, 7));
    eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
    sim.tick();
    assert_eq!(eth.tx.reap(&sim), Some(Ok(TxDone::Sent { counter: 0 })));
}

#[test]
fn a_queue_moves_between_contexts_as_buffers_ids_and_indices() {
    use mlx5::tx::TxQueue;
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    let (_b, seg) = tx_buf(&sim, &frame(60, 2));
    for _ in 0..3 {
        eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
    }
    let (ids, st) = (eth.tx.ids().unwrap(), eth.tx.state());
    assert_eq!((st.pc, st.cc, st.rung), (3, 0, 3));
    let (sq, cq) = eth.tx.into_buffers();
    let mut moved = TxQueue::from_parts(sq, cq, ctrl.mmio_handle(), LOG_Q, ids, st).unwrap();
    sim.tick();
    let mut last = None;
    while let Some(d) = moved.reap(&sim) {
        last = Some(d.unwrap());
    }
    assert_eq!(last, Some(TxDone::Sent { counter: 2 }));
    assert!(!moved.has_pending());
    moved.transmit(&sim, &[seg], TxFlags::default()).unwrap();
    sim.tick();
    assert_eq!(moved.reap(&sim), Some(Ok(TxDone::Sent { counter: 3 })));
    // impossible indices are refused
    let (sq, cq) = moved.into_buffers();
    let bad = mlx5::tx::TxState {
        pc: 40,
        cc: 0,
        ..st
    };
    assert!(TxQueue::from_parts(sq, cq, ctrl.mmio_handle(), LOG_Q, ids, bad).is_err());
}

#[test]
fn an_lso_send_leaves_as_mss_segments() {
    use eth::addr::MacAddr;
    use eth::ip::{IPPROTO_TCP, Ipv4Addrs, checksum, l4_checksum, tcp_frame};
    let (sim, mut ctrl) = world(ModelConfig {
        loopback: true,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    // Ethernet + IPv4 + TCP headers of the whole send, then 2500 bytes in two buffers
    let a = Ipv4Addrs {
        dst_mac: mac(),
        src_mac: MacAddr([0x02, 0, 0, 0, 0, 7]),
        src: [10, 1, 0, 1],
        dst: [10, 1, 0, 2],
    };
    let mut hdr = [0u8; 54];
    assert_eq!(tcp_frame(&mut hdr, a, 4000, 443, &[]), Some(54));
    let payload = frame(2500, 0x3c);
    let (_b1, s1) = tx_buf(&sim, &payload[..1200]);
    let (_b2, s2) = tx_buf(&sim, &payload[1200..]);
    // refused: a header too short to inline, an MSS of zero, more than 64 KiB
    assert_eq!(eth.tx.post_lso(&hdr[..1], &[s1], 1000), Err(TxError::Lso));
    assert_eq!(eth.tx.post_lso(&hdr, &[s1], 0), Err(TxError::Lso));
    let huge = Segment::new(s1.addr, 70_000);
    assert_eq!(eth.tx.post_lso(&hdr, &[huge], 1000), Err(TxError::Lso));
    // 2 + ceil(52 / 16) + 2 units: two blocks
    let h = eth.tx.post_lso(&hdr, &[s1, s2], 1000).unwrap();
    assert_eq!((h.counter, h.wqebbs), (0, 2));
    eth.tx.ring(&sim);
    sim.tick();
    assert_eq!(eth.tx.reap(&sim), Some(Ok(TxDone::Sent { counter: 0 })));
    let sent = sim.with_device(|m, _| m.take_tx_frames());
    assert_eq!(
        sent.iter().map(Vec::len).collect::<Vec<_>>(),
        [1054, 1054, 554]
    );
    let mut joined = Vec::new();
    for (k, f) in sent.iter().enumerate() {
        assert_eq!(&f[..14], &hdr[..14]);
        assert_eq!(checksum(&f[14..34]), 0, "IPv4 header checksum");
        assert_eq!(
            l4_checksum([10, 1, 0, 1], [10, 1, 0, 2], IPPROTO_TCP, &f[34..]),
            0,
            "TCP checksum"
        );
        let seq = u32::from_be_bytes([f[38], f[39], f[40], f[41]]);
        assert_eq!(seq, 1 + 1000 * k as u32);
        joined.extend_from_slice(&f[54..]);
    }
    assert_eq!(joined, payload);
    // over the loopback wire each segment is a frame of its own
    eth.rx.note_event();
    let got: Vec<u32> = core::iter::from_fn(|| eth.rx.receive(&sim))
        .map(|r| r.unwrap().len)
        .collect();
    assert_eq!(got, [1054, 1054, 554]);
    eth.close(&sim, &mut ctrl);
}
