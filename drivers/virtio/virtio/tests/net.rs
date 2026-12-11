//! virtio-net against the model: probe policy, transmit, receive in the
//! three buffer modes with mergeable reassembly across many buffers,
//! control queue commands, multiqueue, link status and announce.

mod common;

use common::*;
use hw::{DmaBuffer, DmaBytes, Segment};
use virtio::Error;
use virtio::features::Features;
use virtio::net::rx::{Reassembler, RxDrop, RxMode, RxStep};
use virtio::net::wire::{self, NetHdr};
use virtio::net::{self, Duplex, NetDevice, NetFeatures, ctrl};
use virtio::ring::Virtqueue;
use virtio_model::{Backend, Fault, ModelConfig};

#[test]
fn probe_derives_virtnet_probe_state() {
    let (sim, mut ctrl) = world(ModelConfig::net());
    bring_up(&sim, &mut ctrl, Backend::Net);
    let dev = NetDevice::identify(&ctrl).unwrap();
    assert_eq!(dev.hdr_len(), 12);
    assert!(dev.mergeable());
    assert_eq!(dev.rx_mode(), RxMode::Mergeable);
    assert!(dev.any_header_sg());
    assert!(dev.has_ctrl_queue());
    assert_eq!(dev.max_queue_pairs(), 2);
    assert_eq!(dev.curr_queue_pairs(), 2);
    assert_eq!(dev.ctrl_queue(), Some(4));
    assert_eq!(dev.num_queues(), 5);
    assert_eq!(dev.mtu(), 1500);
    assert_eq!(dev.mac(), Some([0x52, 0x54, 0, 0x12, 0x34, 0x56]));
    assert!(dev.link_up());
    assert_eq!(dev.speed(), 1000);
    assert_eq!(dev.duplex(), Duplex::Full);
    assert!(
        !dev.features().contains(NetFeatures::RSS),
        "RSS offered but not wanted"
    );
    assert_eq!(dev.rx_buf_len(256), 1536);
    // Without MRG_RXBUF and with guest TSO: big packets.
    let mut cfg = ModelConfig::net();
    cfg.device_features = cfg.device_features.without(NetFeatures::MRG_RXBUF.into());
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Net);
    let dev = NetDevice::identify(&ctrl).unwrap();
    assert_eq!(dev.rx_mode(), RxMode::Big { pages: 16 });
    assert_eq!(dev.hdr_len(), 12, "VERSION_1 keeps the 12-byte header");
    assert_eq!(dev.rx_buf_len(256), 12 + 16 * 4096);
    // Neither: small.
    let mut cfg = ModelConfig::net();
    cfg.device_features = Features::from(NetFeatures::MAC | NetFeatures::STATUS | NetFeatures::MTU)
        | ModelConfig::TRANSPORT_FEATURES;
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Net);
    let dev = NetDevice::identify(&ctrl).unwrap();
    assert_eq!(dev.rx_mode(), RxMode::Small);
    assert_eq!(dev.rx_buf_len(256), 12 + 1518);
    assert!(!dev.has_ctrl_queue());
    assert_eq!(dev.max_queue_pairs(), 1, "no CTRL_VQ: one pair");
    assert_eq!(dev.num_queues(), 2);
    // Legacy: 10-byte header without MRG_RXBUF.
    let mut cfg = ModelConfig::net().legacy();
    cfg.device_features = cfg.device_features.without(NetFeatures::MRG_RXBUF.into());
    let (sim, mut ctrl) = legacy_world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Net);
    let dev = NetDevice::identify(&ctrl).unwrap();
    assert_eq!(dev.hdr_len(), 10);
    assert!(dev.any_header_sg(), "ANY_LAYOUT negotiated on legacy");
}

#[test]
fn transmit_prepends_header_and_device_sees_frame() {
    let mut w = NetWorld::new(ModelConfig::net(), 64, 8);
    let f = test_frame(300);
    let token = w.transmit(&f);
    w.sim.tick();
    let sent = w
        .sim
        .with_device(|m, _| m.take_transmitted())
        .expect("device got the frame");
    assert_eq!(sent, f);
    let u = w.tx.poll_used(&w.sim).expect("tx used");
    assert_eq!(u.token, token);
    assert_eq!(u.len, 0, "tx chains have no in-buffers");
    // A checksum offload header.
    let hdr = net::tx::tx_header(net::tx::TxOffload::Csum {
        start: 34,
        offset: 16,
    });
    assert_eq!(hdr.flags, wire::HDR_F_NEEDS_CSUM);
    assert_eq!(hdr.num_buffers, 0);
}

#[test]
fn receive_mergeable_single_buffer() {
    let mut w = NetWorld::new(ModelConfig::net(), 64, 8);
    let f = test_frame(1000);
    assert!(w.inject(&f));
    let mut re = Reassembler::<u32, 8>::new(w.dev.hdr_len(), true);
    let u = w.rx.poll_used(&w.sim).expect("rx used");
    assert_eq!(u.len, 12 + 1000);
    let hdr_len = w.dev.hdr_len() as usize;
    let got = {
        let bufs = &w.rx_bufs;
        let step = re.used(u.token, u.len, || {
            NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), hdr_len)
        });
        match step {
            RxStep::Packet(p) => {
                assert_eq!(p.hdr.num_buffers, 1);
                assert_eq!(p.len, 1012);
                w.packet_bytes(&p)
            }
            other => panic!("{other:?}"),
        }
    };
    assert_eq!(got, f);
    w.repost(u.token);
    w.rx.kick(&w.sim);
}

#[test]
fn receive_mergeable_across_many_buffers() {
    // 256-byte buffers: a 9000-byte frame plus header spans 36 buffers.
    let mut w = NetWorld::with_buf_len(ModelConfig::net(), 64, 48, Some(256));
    let f = test_frame(9000);
    assert!(w.inject(&f));
    let mut re = Reassembler::<u32, 64>::new(w.dev.hdr_len(), true);
    let hdr_len = w.dev.hdr_len() as usize;
    let mut steps = 0;
    let mut got = None;
    let mut tokens = Vec::new();
    while let Some(u) = w.rx.poll_used(&w.sim) {
        steps += 1;
        tokens.push(u.token);
        let bufs = &w.rx_bufs;
        match re.used(u.token, u.len, || {
            NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), hdr_len)
        }) {
            RxStep::Partial => {}
            RxStep::Packet(p) => {
                assert_eq!(p.hdr.num_buffers as usize, steps);
                assert_eq!(p.len as usize, 12 + 9000);
                assert_eq!(p.bufs.len(), 36);
                got = Some(w.packet_bytes(&p));
            }
            RxStep::Dropped { reason, .. } => panic!("{reason:?}"),
        }
    }
    assert_eq!(steps, 36);
    assert_eq!(got.unwrap(), f);
    for t in tokens {
        w.repost(t);
    }
    // The device still holds unconsumed buffers, so it asked for no kick.
    assert!(!w.rx.kick(&w.sim));
    // A second frame still fits.
    assert!(w.inject(&test_frame(100)));
    // A small reassembler takes the one-buffer frame as a packet.
    let mut small = Reassembler::<u32, 4>::new(12, true);
    let (mut packets, mut dropped) = (0, 0);
    let mut used_tokens = Vec::new();
    while let Some(u) = w.rx.poll_used(&w.sim) {
        used_tokens.push(u.token);
        let bufs = &w.rx_bufs;
        match small.used(u.token, u.len, || {
            NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), hdr_len)
        }) {
            RxStep::Packet(_) => packets += 1,
            RxStep::Dropped { .. } => dropped += 1,
            RxStep::Partial => {}
        }
    }
    assert_eq!(
        (packets, dropped),
        (1, 0),
        "100-byte frame fits one 256-byte buffer: a packet"
    );
    for t in used_tokens {
        w.repost(t);
    }
    w.rx.kick(&w.sim);
    // A 9000-byte frame needs 36 > 4 buffers: the first is dropped, the
    // rest discarded as they arrive.
    assert!(w.inject(&test_frame(9000)));
    let (mut packets, mut dropped, mut discarded) = (0, 0, 0);
    while let Some(u) = w.rx.poll_used(&w.sim) {
        let bufs = &w.rx_bufs;
        match small.used(u.token, u.len, || {
            NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), hdr_len)
        }) {
            RxStep::Packet(_) => packets += 1,
            RxStep::Dropped {
                reason: RxDrop::TooManyBuffers { num_buffers: 36 },
                ..
            } => dropped += 1,
            RxStep::Dropped {
                reason: RxDrop::Discarded,
                ..
            } => discarded += 1,
            other => panic!("{other:?}"),
        }
    }
    assert_eq!((packets, dropped, discarded), (0, 1, 35));
    assert_eq!(small.discarding(), 0);
    // Not enough buffers: the device drops.
    assert!(!w.inject(&test_frame(60_000)));
    assert_eq!(w.sim.with_device(|m, _| m.dropped_rx()), 1);
}

#[test]
fn receive_small_and_big_modes() {
    let mut cfg = ModelConfig::net();
    cfg.device_features =
        Features::from(NetFeatures::MAC | NetFeatures::STATUS) | ModelConfig::TRANSPORT_FEATURES;
    let mut nw = NetWorld::new(cfg, 64, 4);
    assert_eq!(nw.dev.rx_mode(), RxMode::Small);
    assert_eq!(nw.rx_buf_len, 12 + 1518);
    let frame = test_frame(1514);
    assert!(nw.inject(&frame));
    let used = nw.rx.poll_used(&nw.sim).unwrap();
    let mut re = Reassembler::<u32, 2>::new(12, false);
    let bufs = &nw.rx_bufs;
    let step = re.used(used.token, used.len, || {
        NetHdr::decode(&DmaBytes(&bufs[used.token as usize]), 12)
    });
    let RxStep::Packet(p) = step else {
        panic!("{step:?}")
    };
    assert_eq!(nw.packet_bytes(&p), frame);
    // Too big for small mode: dropped by the device.
    assert!(!nw.inject(&test_frame(2000)));
    // Big mode: a chain of header + 16 pages per packet.
    let mut cfg = ModelConfig::net();
    cfg.device_features = cfg.device_features.without(NetFeatures::MRG_RXBUF.into());
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Net);
    let dev = NetDevice::identify(&ctrl).unwrap();
    let RxMode::Big { pages } = dev.rx_mode() else {
        panic!()
    };
    let mut rx = split_queue(&sim, &ctrl, 0, 64);
    let tx = split_queue(&sim, &ctrl, 1, 64);
    let cvq = split_queue(&sim, &ctrl, dev.ctrl_queue().unwrap(), 16);
    setup(&sim, &mut ctrl, &rx).unwrap();
    setup(&sim, &mut ctrl, &tx).unwrap();
    setup(&sim, &mut ctrl, &cvq).unwrap();
    go_live(&sim, &mut ctrl, &[0, 1, 4]);
    // One chain: header buffer then `pages` page buffers (add_recvbuf_big).
    let hdr = sim.alloc(12, 16);
    let pagebufs: Vec<Dma> = (0..pages).map(|_| sim.alloc(4096, 4096)).collect();
    let mut segs = vec![Segment::new(hdr.bus_addr(), 12)];
    segs.extend(pagebufs.iter().map(|p| Segment::new(p.bus_addr(), 4096)));
    rx.add(&sim, &[], &segs, 1).unwrap();
    rx.kick(&sim);
    let f = test_frame(9000);
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &f)));
    let u = rx.poll_used(&sim).unwrap();
    assert_eq!(u.len, 12 + 9000);
    let h = NetHdr::decode(&DmaBytes(&hdr), 12);
    assert_eq!(h.num_buffers, 1, "the model writes 1 for a single chain");
    let mut got = vec![0u8; 9000];
    pagebufs[0].read_bytes(0, &mut got[..4096]);
    pagebufs[1].read_bytes(0, &mut got[4096..8192]);
    pagebufs[2].read_bytes(0, &mut got[8192..]);
    assert_eq!(got, f);
}

#[test]
fn control_queue_commands() {
    let mut w = NetWorld::new(ModelConfig::net(), 64, 4);
    let (p, class, cmd) = ctrl::rx_mode(wire::CTRL_RX_PROMISC, true);
    w.command(class, cmd, &p).unwrap();
    assert!(w.sim.with_device(|m, _| m.net().promisc));
    let (p, class, cmd) = ctrl::rx_mode(wire::CTRL_RX_ALLMULTI, true);
    w.command(class, cmd, &p).unwrap();
    assert!(w.sim.with_device(|m, _| m.net().allmulti));
    let mut buf = [0u8; 64];
    let (n, class, cmd) = ctrl::mac_table_set(&[[1; 6]], &[[2; 6], [3; 6]], &mut buf).unwrap();
    w.command(class, cmd, &buf[..n]).unwrap();
    assert_eq!(w.sim.with_device(|m, _| m.net().uc_table.clone()), [[1; 6]]);
    assert_eq!(
        w.sim.with_device(|m, _| m.net().mc_table.clone()),
        [[2; 6], [3; 6]]
    );
    let (p, class, cmd) = ctrl::mac_addr_set([9, 8, 7, 6, 5, 4]);
    w.command(class, cmd, &p).unwrap();
    assert_eq!(w.sim.with_device(|m, _| m.mac()), [9, 8, 7, 6, 5, 4]);
    let (p, class, cmd) = ctrl::vlan(100, true);
    w.command(class, cmd, &p).unwrap();
    assert!(w.sim.with_device(|m, _| m.net().vlans.contains(&100)));
    let (p, class, cmd) = ctrl::vlan(100, false);
    w.command(class, cmd, &p).unwrap();
    assert!(!w.sim.with_device(|m, _| m.net().vlans.contains(&100)));
    let (p, class, cmd) = ctrl::guest_offloads_set(NetFeatures::GUEST_CSUM.0);
    w.command(class, cmd, &p).unwrap();
    assert_eq!(
        w.sim.with_device(|m, _| m.net().guest_offloads),
        NetFeatures::GUEST_CSUM.0
    );
    // MQ: set 1 pair, then back to 2; 0 and 3 are refused by the device.
    let (p, class, cmd) = ctrl::mq_vq_pairs_set(1);
    w.command(class, cmd, &p).unwrap();
    w.dev.set_curr_queue_pairs(1);
    assert_eq!(w.sim.with_device(|m, _| m.net().queue_pairs), 1);
    assert_eq!(w.dev.curr_queue_pairs(), 1);
    let (p, class, cmd) = ctrl::mq_vq_pairs_set(3);
    assert_eq!(
        w.command(class, cmd, &p),
        Err(Error::Device(virtio::error::Fault::CtrlRejected {
            class: wire::CTRL_MQ,
            cmd: 0
        }))
    );
    // Device-side rejection fault.
    w.sim.with_device(|m, _| m.inject(Fault::CtrlReject));
    let (p, class, cmd) = ctrl::mq_vq_pairs_set(2);
    assert_eq!(
        w.command(class, cmd, &p),
        Err(Error::Device(virtio::error::Fault::CtrlRejected {
            class,
            cmd
        }))
    );
    w.command(class, cmd, &p).unwrap();
    assert_eq!(w.sim.with_device(|m, _| m.net().commands), 11);
    // Every command used exactly its two or three descriptors.
    assert_eq!(w.cvq.as_ref().unwrap().free(), 16);
}

#[test]
fn control_command_timeout() {
    let mut cfg = ModelConfig::net();
    cfg.process_latency = ms(500);
    let c = fast_config(&cfg);
    let (sim, mut ctrl) = world_with(cfg, c);
    bring_up(&sim, &mut ctrl, Backend::Net);
    let dev = NetDevice::identify(&ctrl).unwrap();
    let mut cvq = split_queue(&sim, &ctrl, dev.ctrl_queue().unwrap(), 16);
    setup(&sim, &mut ctrl, &cvq).unwrap();
    go_live(&sim, &mut ctrl, &[4]);
    let mut buf = sim.alloc(64, 64);
    let (p, class, cmd) = ctrl::announce_ack();
    let c = ctrl::Command::new(class, cmd, &p);
    let t0 = sim.now();
    let r = sim.run(ctrl::exec(
        &sim,
        &mut cvq,
        &mut buf,
        &c,
        1u32,
        ctrl.timeouts(),
    ));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: virtio::error::Wait::CtrlCommand,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now() - t0 >= fast().ctrl_cmd.limit);
}

#[test]
fn multiqueue_pairs_are_independent() {
    let (sim, mut ctrl) = world(ModelConfig::net());
    bring_up(&sim, &mut ctrl, Backend::Net);
    let dev = NetDevice::identify(&ctrl).unwrap();
    assert_eq!(dev.max_queue_pairs(), 2);
    let mut rx: Vec<SplitQ> = (0..2)
        .map(|p| split_queue(&sim, &ctrl, NetDevice::rx_queue(p), 16))
        .collect();
    let mut tx: Vec<SplitQ> = (0..2)
        .map(|p| split_queue(&sim, &ctrl, NetDevice::tx_queue(p), 16))
        .collect();
    let cvq = split_queue(&sim, &ctrl, 4, 16);
    for q in rx.iter().chain(tx.iter()) {
        setup(&sim, &mut ctrl, q).unwrap();
    }
    setup(&sim, &mut ctrl, &cvq).unwrap();
    for i in 0..5 {
        ctrl.set_queue_vector(i, Some(i)).unwrap();
    }
    go_live(&sim, &mut ctrl, &[0, 1, 2, 3, 4]);
    let bufs: Vec<Dma> = (0..4).map(|_| sim.alloc(2048, 64)).collect();
    for (p, q) in rx.iter_mut().enumerate() {
        for k in 0..2 {
            let b = &bufs[p * 2 + k];
            q.add(
                &sim,
                &[],
                &[Segment::new(b.bus_addr(), 2048)],
                (p * 2 + k) as u32,
            )
            .unwrap();
        }
        q.kick(&sim);
    }
    // A frame on pair 1 lands only in rx[1] and raises vector 2.
    let f = test_frame(200);
    assert!(sim.with_device(|m, bus| m.inject_frame_on(bus, 1, &f)));
    assert!(rx[0].poll_used(&sim).is_none());
    let u = rx[1].poll_used(&sim).unwrap();
    assert_eq!(u.token, 2);
    assert_eq!(sim.asserted_vectors(), [2]);
    sim.with_device(|m, _| m.clear_vectors());
    // Transmit on pair 0 raises vector 1.
    let hdr = sim.alloc(12, 16);
    let fb = sim.alloc(64, 64);
    net::tx::transmit(
        &mut tx[0],
        &sim,
        Segment::new(hdr.bus_addr(), 12),
        &[Segment::new(fb.bus_addr(), 60)],
        7,
    )
    .unwrap();
    tx[0].kick(&sim);
    assert_eq!(sim.asserted_vectors(), [1]);
    assert_eq!(tx[0].poll_used(&sim).unwrap().token, 7);
    assert!(tx[1].poll_used(&sim).is_none());
}

#[test]
fn link_status_and_announce() {
    let mut w = NetWorld::new(ModelConfig::net(), 16, 2);
    assert!(w.dev.link_up());
    w.ctrl.set_config_vector(Some(0)).unwrap();
    w.sim.with_device(|m, _| m.set_link(false));
    assert_eq!(w.sim.asserted_vectors(), [0]);
    let ev = w.dev.config_changed(&w.ctrl).unwrap();
    assert_eq!(
        ev,
        net::LinkEvent {
            changed: true,
            up: false,
            announce: false
        }
    );
    assert!(!w.dev.link_up());
    let ev = w.dev.config_changed(&w.ctrl).unwrap();
    assert!(!ev.changed);
    w.sim.with_device(|m, _| m.set_link(true));
    w.sim.with_device(|m, _| m.announce());
    let ev = w.dev.config_changed(&w.ctrl).unwrap();
    assert_eq!(
        ev,
        net::LinkEvent {
            changed: true,
            up: true,
            announce: true
        }
    );
    assert_eq!(w.dev.speed(), 1000);
    let (p, class, cmd) = ctrl::announce_ack();
    w.command(class, cmd, &p).unwrap();
    assert!(!w.sim.with_device(|m, _| m.net().announce));
    let ev = w.dev.config_changed(&w.ctrl).unwrap();
    assert!(!ev.announce);
    // Without F_STATUS nothing is read.
    let mut cfg = ModelConfig::net();
    cfg.device_features = cfg.device_features.without(NetFeatures::STATUS.into());
    cfg.link_up = false;
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Net);
    let mut dev = NetDevice::identify(&ctrl).unwrap();
    assert!(dev.link_up(), "assumed up without F_STATUS");
    assert_eq!(
        dev.config_changed(&ctrl).unwrap(),
        net::LinkEvent::default()
    );
}

#[test]
fn loopback_round_trip() {
    let mut cfg = ModelConfig::net();
    cfg.loopback = true;
    let mut w = NetWorld::new(cfg, 64, 8);
    let f = test_frame(777);
    w.transmit(&f);
    w.sim.tick();
    let u = w.rx.poll_used(&w.sim).expect("looped back");
    let mut re = Reassembler::<u32, 8>::new(12, true);
    let bufs = &w.rx_bufs;
    let RxStep::Packet(p) = re.used(u.token, u.len, || {
        NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), 12)
    }) else {
        panic!()
    };
    assert_eq!(w.packet_bytes(&p), f);
    assert_eq!(re.discarding(), 0);
    let _ = RxDrop::Discarded;
}

/// `probe`'s auditors over virtio-net bring-up (rx, tx and control
/// queues), transmits, mergeable receives with reposting, and control
/// commands: every publish fenced before its notify, every used read
/// fenced after the index, every buffer synced (the frames by the test,
/// as a network stack would).
#[test]
fn net_bring_up_and_traffic_pass_the_fence_and_sync_audits() {
    let mut cfg = ModelConfig::net();
    cfg.loopback = true;
    let mut w = NetWorld::new(cfg, 8, 8);
    let hdr_len = w.dev.hdr_len() as usize;
    for i in 0..12 {
        w.transmit(&test_frame(100 + i * 50));
        w.sim.tick();
        while w.tx.poll_used(&w.sim).is_some() {}
        let mut re = Reassembler::<u32, 8>::new(w.dev.hdr_len(), true);
        while let Some(u) = w.rx.poll_used(&w.sim) {
            let bufs = &w.rx_bufs;
            let step = re.used(u.token, u.len, || {
                bufs[u.token as usize].sync_for_cpu(0, hdr_len);
                NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), hdr_len)
            });
            if let RxStep::Packet(p) = step {
                assert_eq!(w.packet_bytes(&p), test_frame(100 + i * 50));
            }
            w.repost(u.token);
        }
        w.rx.kick(&w.sim);
    }
    let (p, class, cmd) = ctrl::rx_mode(wire::CTRL_RX_PROMISC, true);
    w.command(class, cmd, &p).unwrap();
    let (p, class, cmd) = ctrl::mac_addr_set([9, 8, 7, 6, 5, 4]);
    w.command(class, cmd, &p).unwrap();
    assert_audits_clean(&w.sim, modern_map(&w.sim));
}
