//! Receive steering against the model, which delivers only what the
//! installed flow rules accept: the L2 table (own address, broadcast,
//! multicast list, allmulti), the traffic-type classifier, RSS over an
//! RQT by the Toeplitz hash, and undoing a build that failed.

mod common;

use common::*;
use eth::addr::MacAddr;
use eth::ip::{Ipv4Addrs, tcp_frame, udp_frame};
use eth::rss::{MS_KEY, indir_default, toeplitz};
use hw::{DmaBuffer, Segment};
use mlx5::rx::RxQueue;
use mlx5::steering::{RssTirs, TtcDests};
use mlx5::wire::ifc::opcode as op;
use mlx5::{Error, Fault};
use mlx5_model::{Fault as MFault, ModelConfig};

/// One receive queue on the pair's EQ, with its buffers posted.
struct Rq {
    rx: RxQueue<M, D>,
    bufs: Vec<D>,
}

impl Rq {
    fn open(sim: &S, ctrl: &mut Ctrl, eth: &Eth) -> Self {
        let mut rx = RxQueue::new(
            sim.alloc(RxQueue::<M, D>::rq_bytes(LOG_Q), 4096),
            sim.alloc(RxQueue::<M, D>::cq_bytes(LOG_Q), 4096),
            ctrl.mmio_handle(),
            LOG_Q,
        )
        .unwrap();
        sim.run(ctrl.create_rx_queue(sim, &mut rx, &eth.res, eth.eqn))
            .expect("rx queue");
        let bufs: Vec<D> = (0..1usize << LOG_Q).map(|_| sim.alloc(BUF, 64)).collect();
        for b in &bufs {
            rx.post(Segment::new(b.bus_addr(), BUF as u32)).unwrap();
        }
        rx.ring(sim);
        Self { rx, bufs }
    }

    /// The frames this queue received since the last look, with their hash.
    fn take(&mut self, sim: &S) -> Vec<(Vec<u8>, u32)> {
        let mut got = Vec::new();
        while let Some(r) = self.rx.receive(sim) {
            let r = r.unwrap();
            let b = &self.bufs[usize::from(r.slot)];
            b.sync_for_cpu(0, r.len as usize);
            let mut v = vec![0u8; r.len as usize];
            b.read_bytes(0, &mut v);
            got.push((v, r.rss_hash));
        }
        // hand the CQEs back and re-post into the slots just freed
        self.rx.rearm(sim);
        while self.rx.missing() > 0 {
            let slot = (self.rx.state().pc as usize) & ((1 << LOG_Q) - 1);
            self.rx
                .post(Segment::new(self.bufs[slot].bus_addr(), BUF as u32))
                .unwrap();
        }
        self.rx.ring(sim);
        got
    }
}

fn addrs(dst_mac: MacAddr, src: [u8; 4], dst: [u8; 4]) -> Ipv4Addrs {
    Ipv4Addrs {
        dst_mac,
        src_mac: MacAddr([0x02, 0, 0, 0, 0, 0x99]),
        src,
        dst,
    }
}

fn tcp(src: [u8; 4], sport: u16, dport: u16) -> Vec<u8> {
    let mut f = vec![0u8; 128];
    let n = tcp_frame(
        &mut f,
        addrs(mac(), src, [10, 0, 0, 1]),
        sport,
        dport,
        &[0xab; 20],
    )
    .unwrap();
    f.truncate(n);
    f
}

fn udp(src: [u8; 4], sport: u16, dport: u16) -> Vec<u8> {
    let mut f = vec![0u8; 128];
    let n = udp_frame(
        &mut f,
        addrs(mac(), src, [10, 0, 0, 1]),
        sport,
        dport,
        &[0xcd; 20],
    )
    .unwrap();
    f.truncate(n);
    f
}

fn with_dmac(d: [u8; 6]) -> Vec<u8> {
    let mut f = frame(64, 3);
    f[..6].copy_from_slice(&d);
    f
}

fn deliver(sim: &S, f: &[u8]) -> bool {
    sim.with_device(|m, cx| m.inject_frame(cx, f))
}

#[test]
fn without_flow_rules_nothing_arrives() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    assert!(deliver(&sim, &frame(64, 1)));
    // a TIR alone receives nothing: what the device does without a root
    sim.run(ctrl.destroy_rx_steering(&sim, eth.steer)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.steering_objects(), [0; 4]);
        assert_eq!(m.root_table(), None);
    });
    assert!(!deliver(&sim, &frame(64, 2)));
    assert_eq!(sim.with_device(|m, _| m.rx_unsteered), 1);
    eth.steer = sim
        .run(ctrl.create_rx_steering(&sim, mac(), &TtcDests::direct(eth.tir)))
        .unwrap();
    assert!(deliver(&sim, &frame(64, 3)));
    eth.close(&sim, &mut ctrl);
}

#[test]
fn the_l2_table_accepts_own_broadcast_and_listed_addresses() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    let s = &mut eth.steer;
    assert_eq!((s.addresses(), s.allmulti()), (2, false));
    sim.with_device(|m, _| {
        // L2 table and classifier; 2 + 3 groups; 2 + 7 entries; no RQT
        assert_eq!(m.steering_objects(), [2, 5, 9, 0]);
        assert_eq!(m.root_table(), Some(s.l2.id));
    });
    let mc = [0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb];
    let mut cases = vec![
        (mac().0, true),
        ([0xff; 6], true),
        ([0x02, 0, 0, 0, 0, 0x42], false),
        (mc, false),
    ];
    let check = |sim: &S, cases: &[([u8; 6], bool)]| {
        for (d, want) in cases {
            assert_eq!(deliver(sim, &with_dmac(*d)), *want, "dmac {d:02x?}");
        }
    };
    check(&sim, &cases);
    let ix = sim.run(ctrl.add_l2_address(&sim, s, MacAddr(mc))).unwrap();
    assert_eq!(ix, 2);
    cases[3].1 = true;
    check(&sim, &cases);
    sim.run(ctrl.remove_l2_address(&sim, s, ix)).unwrap();
    cases[3].1 = false;
    check(&sim, &cases);
    assert!(matches!(
        sim.run(ctrl.remove_l2_address(&sim, s, ix)),
        Err(Error::Invalid(_))
    ));
    // allmulti: every group address, still no foreign unicast
    sim.run(ctrl.set_allmulti(&sim, s, true)).unwrap();
    cases[3].1 = true;
    check(&sim, &cases);
    assert!(deliver(&sim, &with_dmac([0x33, 0x33, 0, 0, 0, 1])));
    sim.run(ctrl.set_allmulti(&sim, s, false)).unwrap();
    cases[3].1 = false;
    check(&sim, &cases);
    // drain what arrived so the ring does not run dry
    eth.rx.note_event();
    let n = core::iter::from_fn(|| eth.rx.receive(&sim)).count();
    assert_eq!(n, 13);
    // the L2 group holds 32 addresses
    let s = &mut eth.steer;
    for k in 2..32u8 {
        sim.run(ctrl.add_l2_address(&sim, s, MacAddr([0x01, 0, 0, 0, 1, k])))
            .unwrap();
    }
    assert!(matches!(
        sim.run(ctrl.add_l2_address(&sim, s, MacAddr([0x01, 0, 0, 0, 2, 0]))),
        Err(Error::Invalid(mlx5::Invalid::TableFull { entries: 32 }))
    ));
    eth.close(&sim, &mut ctrl);
    sim.with_device(|m, _| assert_eq!(m.steering_objects(), [0; 4]));
}

#[test]
fn steering_is_built_and_torn_down_in_linux_order() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let eth = open_eth(&sim, &mut ctrl);
    let flow = |ops: Vec<u16>| -> Vec<u16> {
        ops.into_iter()
            .filter(|o| (op::SET_FLOW_TABLE_ROOT..=op::DELETE_FLOW_TABLE_ENTRY).contains(o))
            .collect()
    };
    let built = sim.with_device(|m, _| flow(m.opcodes()));
    let mut want = vec![op::CREATE_FLOW_TABLE];
    want.extend([op::CREATE_FLOW_GROUP; 3]);
    want.extend([op::SET_FLOW_TABLE_ENTRY; 7]);
    want.push(op::CREATE_FLOW_TABLE);
    want.extend([op::CREATE_FLOW_GROUP; 2]);
    want.extend([op::SET_FLOW_TABLE_ENTRY; 2]);
    want.push(op::SET_FLOW_TABLE_ROOT);
    assert_eq!(built, want);
    eth.close(&sim, &mut ctrl);
    let all = sim.with_device(|m, _| flow(m.opcodes()));
    let mut down = vec![op::SET_FLOW_TABLE_ROOT];
    down.extend([op::DELETE_FLOW_TABLE_ENTRY; 2]);
    down.extend([op::DESTROY_FLOW_GROUP; 2]);
    down.push(op::DESTROY_FLOW_TABLE);
    down.extend([op::DELETE_FLOW_TABLE_ENTRY; 7]);
    down.extend([op::DESTROY_FLOW_GROUP; 3]);
    down.push(op::DESTROY_FLOW_TABLE);
    assert_eq!(&all[want.len()..], &down[..]);
    sim.with_device(|m, _| {
        assert!(m.executed().iter().all(|e| e.status == 0));
        assert_eq!(m.steering_objects(), [0; 4]);
    });
}

#[test]
fn a_failed_build_leaves_nothing_behind() {
    for failing in [
        op::SET_FLOW_TABLE_ROOT,
        op::CREATE_FLOW_GROUP,
        op::SET_FLOW_TABLE_ENTRY,
    ] {
        let (sim, mut ctrl) = world(ModelConfig::default());
        bring_up(&sim, &mut ctrl);
        let mut eth = open_eth(&sim, &mut ctrl);
        sim.run(ctrl.destroy_rx_steering(&sim, eth.steer)).unwrap();
        sim.with_device(|m, _| {
            m.inject(MFault::CmdStatus {
                opcode: failing,
                status: 0x0f,
                syndrome: 0x77,
            });
        });
        let e = sim
            .run(ctrl.create_rx_steering(&sim, mac(), &TtcDests::direct(eth.tir)))
            .unwrap_err();
        assert!(
            matches!(e, Error::Device(Fault::Command { opcode, syndrome: 0x77, .. }) if opcode == failing),
            "{e:?}"
        );
        sim.with_device(|m, _| {
            assert_eq!(m.steering_objects(), [0; 4], "after {failing:#x}");
            assert_eq!(m.root_table(), None);
        });
        eth.steer = sim
            .run(ctrl.create_rx_steering(&sim, mac(), &TtcDests::direct(eth.tir)))
            .unwrap();
        eth.close(&sim, &mut ctrl);
    }
}

#[test]
fn rss_spreads_flows_over_queues_by_the_toeplitz_hash() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    sim.run(ctrl.destroy_rx_steering(&sim, eth.steer)).unwrap();
    // channel 0 is the pair's RQ; three more
    let mut rqs: Vec<Rq> = (0..3).map(|_| Rq::open(&sim, &mut ctrl, &eth)).collect();
    let mut rqns = vec![eth.rx.rqn().unwrap()];
    rqns.extend(rqs.iter().map(|q| q.rx.rqn().unwrap()));
    let rqt = sim.run(ctrl.create_rqt(&sim, &rqns, 3)).unwrap();
    let tirs: RssTirs = sim
        .run(ctrl.create_rss_tirs(&sim, &eth.res, rqt, &MS_KEY))
        .unwrap();
    eth.steer = sim
        .run(ctrl.create_rx_steering(&sim, mac(), &TtcDests::rss(&tirs, eth.tir)))
        .unwrap();
    sim.with_device(|m, _| assert_eq!(m.steering_objects()[3], 1));

    // which queue (0 = the pair's) took the frame, and its hash
    let look = |sim: &S, eth: &mut Eth, rqs: &mut [Rq]| -> (usize, Vec<u8>, u32) {
        let mut hits = Vec::new();
        eth.rx.note_event();
        while let Some(r) = eth.rx.receive(sim) {
            let r = r.unwrap();
            let b = &eth.bufs[usize::from(r.slot)];
            b.sync_for_cpu(0, r.len as usize);
            let mut v = vec![0u8; r.len as usize];
            b.read_bytes(0, &mut v);
            hits.push((0, v, r.rss_hash));
        }
        eth.rx.rearm(sim);
        eth.fill_rx(sim);
        for (k, q) in rqs.iter_mut().enumerate() {
            for (v, h) in q.take(sim) {
                hits.push((k + 1, v, h));
            }
        }
        assert_eq!(hits.len(), 1, "one frame, one queue");
        hits.pop().unwrap()
    };
    let expect = |hash: u32| -> usize {
        // the RQT is round robin over the four queues
        indir_default(hash % 8, 4) as usize
    };
    let mut seen = [0usize; 4];
    for sport in 1000..1040u16 {
        let src = [192, 168, 1, (sport % 7) as u8];
        let f = tcp(src, sport, 80);
        assert!(deliver(&sim, &f));
        let (q, got, hash) = look(&sim, &mut eth, &mut rqs);
        let mut input = Vec::new();
        input.extend_from_slice(&src);
        input.extend_from_slice(&[10, 0, 0, 1]);
        input.extend_from_slice(&sport.to_be_bytes());
        input.extend_from_slice(&80u16.to_be_bytes());
        assert_eq!(hash, toeplitz(&MS_KEY, &input), "TCP 4-tuple hash");
        assert_eq!(q, expect(hash));
        assert_eq!(got, f);
        seen[q] += 1;
        // UDP hashes the same 4-tuple through its own TIR
        assert!(deliver(&sim, &udp(src, sport, 53)));
        let (q, _, h) = look(&sim, &mut eth, &mut rqs);
        input[10..12].copy_from_slice(&53u16.to_be_bytes());
        assert_eq!((h, q), (toeplitz(&MS_KEY, &input), expect(h)));
    }
    assert!(
        seen.iter().all(|&n| n > 0),
        "every queue got flows: {seen:?}"
    );
    // other IPv4 traffic hashes the addresses only
    let mut icmp = tcp([172, 16, 0, 9], 1, 1);
    icmp[23] = 1; // IPPROTO_ICMP
    assert!(deliver(&sim, &icmp));
    let (q, _, h) = look(&sim, &mut eth, &mut rqs);
    let ip_only = toeplitz(&MS_KEY, &[172, 16, 0, 9, 10, 0, 0, 1]);
    assert_eq!((h, q), (ip_only, expect(ip_only)));
    // anything else goes to channel 0's direct TIR, unhashed
    let mut arp = frame(60, 0);
    arp[12..14].copy_from_slice(&0x0806u16.to_be_bytes());
    assert!(deliver(&sim, &arp));
    assert_eq!(look(&sim, &mut eth, &mut rqs).0, 0);

    // teardown: steering, RSS TIRs, RQT, then queues
    sim.run(ctrl.destroy_rx_steering(&sim, eth.steer)).unwrap();
    sim.run(ctrl.destroy_rss_tirs(&sim, tirs)).unwrap();
    sim.run(ctrl.destroy_rqt(&sim, rqt)).unwrap();
    for mut q in rqs {
        sim.run(ctrl.destroy_rx_queue(&sim, &mut q.rx)).unwrap();
    }
    eth.steer = sim
        .run(ctrl.create_rx_steering(&sim, mac(), &TtcDests::direct(eth.tir)))
        .unwrap();
    eth.close(&sim, &mut ctrl);
    sim.run(ctrl.teardown(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.objects(), [0; 10]);
        assert_eq!(m.steering_objects(), [0; 4]);
    });
}

#[test]
fn an_rqt_needs_queues() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let eth = open_eth(&sim, &mut ctrl);
    let rqn = eth.rx.rqn().unwrap();
    for (rqns, log) in [(&[][..], 3), (&[rqn, rqn, rqn][..], 1), (&[rqn][..], 9)] {
        assert!(matches!(
            sim.run(ctrl.create_rqt(&sim, rqns, log)),
            Err(Error::Invalid(mlx5::Invalid::Rqt { .. }))
        ));
    }
    eth.close(&sim, &mut ctrl);
}
