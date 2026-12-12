//! RSS: the key, table and hash enables through whichever interface the
//! MAC has (`i40e_pf_config_rss()`, `i40e_config_rss_aq()` on X722,
//! `i40e_config_rss_reg()` and the Rx-control commands on XL710), and the
//! model steering frames by them.

mod common;

use common::*;
use i40e::adminq::Indirect;
use i40e::ctrl::{DEFAULT_RSS_KEY, Lut};
use i40e::rx::{Rx, RxQueue};
use i40e::wire::aq::{AqRc, opc};
use i40e::wire::cmd::FwVersion;
use i40e::wire::rss::{self, DEFAULT_RSS_HASHCFG, DEFAULT_RSS_HASHCFG_EXPANDED};
use i40e::{Error, Invalid};
use i40e_model::{Fault as MFault, ModelConfig, RSS_TABLE_SIZE};
use sim::DmaBuffer;

fn commands(sim: &S, opcode: u16) -> u32 {
    sim.with_device(|m, _| m.commands.get(&opcode).copied().unwrap_or(0))
}

fn brought_up(cfg: ModelConfig) -> (S, Ix) {
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    (sim, ctrl)
}

/// A UDP/IPv4 frame to us from `src`:`sport`.
fn udp(src: [u8; 4], sport: u16) -> Vec<u8> {
    let mut ip = vec![0x45, 0, 0, 28, 0, 0, 0, 0, 64, 17, 0, 0];
    ip.extend_from_slice(&src);
    ip.extend_from_slice(&[10, 0, 0, 1]);
    ip.extend_from_slice(&sport.to_be_bytes());
    ip.extend_from_slice(&5000u16.to_be_bytes());
    ip.extend_from_slice(&[0, 8, 0, 0]);
    frame(MAC, PEER, 0x0800, &ip)
}

fn input(src: [u8; 4], sport: u16) -> Vec<u8> {
    let mut v = src.to_vec();
    v.extend_from_slice(&[10, 0, 0, 1]);
    v.extend_from_slice(&sport.to_be_bytes());
    v.extend_from_slice(&5000u16.to_be_bytes());
    v
}

/// Up with `n` queue pairs, a ring each.
fn live_n(cfg: ModelConfig, n: u16) -> (S, Ix, Vec<RxQ>, Vec<Dma>) {
    let mut c = config(&cfg);
    c.queue_pairs = n;
    let (sim, mut ctrl) = world_with(cfg, c);
    bring_up(&sim, &mut ctrl);
    let mut rxs = Vec::new();
    let mut keep = Vec::new();
    for q in 0..n {
        let (tx, rx) = rings_on(&sim, &ctrl, q, RING);
        ctrl.configure_tx_ring(&sim, &tx).expect("tx");
        ctrl.configure_rx_ring(&sim, &rx).expect("rx");
        let bufs = rx_buffers(&sim, 40);
        let mut rx: RxQueue<Mm, Dma> = rx;
        rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
        rx.ring_doorbell(&sim);
        keep.extend(bufs);
        rxs.push(rx);
    }
    sim.run(ctrl.up(&sim)).expect("up");
    while !ctrl.link().up() {
        assert!(wait_link(&sim, &mut ctrl).expect("service").is_some());
    }
    (sim, ctrl, rxs, keep)
}

#[test]
fn xl710_programs_rss_in_registers_through_rx_ctl_commands() {
    let (sim, ctrl) = brought_up(ModelConfig::default());
    assert!(!ctrl.rss_by_aq());
    assert_eq!(ctrl.rss_sizes(), (1, 512));
    sim.with_device(|m, _| {
        assert_eq!(m.rss_key().as_deref(), Some(&DEFAULT_RSS_KEY[..]));
        let lut = m.rss_lut().expect("lut");
        assert_eq!(lut.len(), 512, "PFQF_CTL_0.HASHLUTSIZE set");
        assert!(lut.iter().all(|e| *e == 0));
        assert_eq!(m.hena(), DEFAULT_RSS_HASHCFG);
    });
    // API 1.9: HENA and CTL_0 go through firmware (two reads, two writes
    // each side of the table size); key and table do not.
    assert_eq!(commands(&sim, opc::RX_CTL_REG_READ), 3);
    assert_eq!(commands(&sim, opc::RX_CTL_REG_WRITE), 3);
    assert_eq!(commands(&sim, opc::SET_RSS_KEY), 0);
    assert_eq!(commands(&sim, opc::SET_RSS_LUT), 0);
}

#[test]
fn x722_programs_rss_through_the_admin_queue() {
    let (sim, ctrl) = brought_up(ModelConfig::x722());
    assert!(ctrl.rss_by_aq());
    sim.with_device(|m, _| {
        assert_eq!(m.rss_key().as_deref(), Some(&DEFAULT_RSS_KEY[..]));
        assert_eq!(m.rss_lut().map(|l| l.len()), Some(RSS_TABLE_SIZE));
        assert_eq!(m.hena(), DEFAULT_RSS_HASHCFG_EXPANDED);
    });
    assert_eq!(commands(&sim, opc::SET_RSS_KEY), 1);
    assert_eq!(commands(&sim, opc::SET_RSS_LUT), 1);
    // X722's Rx-control registers are written directly.
    assert_eq!(commands(&sim, opc::RX_CTL_REG_WRITE), 0);
}

#[test]
fn old_firmware_has_no_rx_ctl_commands() {
    let mut cfg = ModelConfig::default();
    cfg.fw = FwVersion {
        api_minor: 4,
        ..cfg.fw
    };
    let (sim, _ctrl) = brought_up(cfg);
    assert_eq!(commands(&sim, opc::RX_CTL_REG_WRITE), 0);
    sim.with_device(|m, _| assert_eq!(m.hena(), DEFAULT_RSS_HASHCFG));
}

#[test]
fn firmware_busy_with_rx_ctl_is_retried_then_bypassed() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| {
        m.inject(MFault::AdminError {
            opcode: opc::RX_CTL_REG_WRITE,
            rc: AqRc::Eagain,
        });
    });
    bring_up(&sim, &mut ctrl);
    // Each of the three writes retried for the window, then the register.
    assert!(commands(&sim, opc::RX_CTL_REG_WRITE) >= 3 * 5);
    sim.with_device(|m, _| assert_eq!(m.hena(), DEFAULT_RSS_HASHCFG));
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("RxCtl") && e.contains("timed out"))
    );
}

#[test]
fn xl710_firmware_refuses_the_x722_commands() {
    let (sim, mut ctrl) = brought_up(ModelConfig::default());
    let c = sim
        .run(ctrl.admin(&sim, rss::set_rss_key(3), Indirect::Send(&DEFAULT_RSS_KEY)))
        .expect("answered");
    assert_eq!(c.rc(), AqRc::Esrch);
    let (sim, mut ctrl) = brought_up(ModelConfig::x722());
    let c = sim
        .run(ctrl.admin(&sim, rss::rx_ctl_reg_read(0x0024_5900), Indirect::None))
        .expect("answered");
    assert_eq!(c.rc(), AqRc::Esrch);
}

fn steering(cfg: ModelConfig) {
    let (sim, ctrl, mut rxs, _bufs) = live_n(cfg, 4);
    assert_eq!(ctrl.rss_sizes().0, 4);
    let lut = sim.with_device(|m, _| m.rss_lut()).expect("lut");
    assert!(
        lut.iter()
            .enumerate()
            .all(|(i, e)| usize::from(*e) == i % 4)
    );
    let mut seen = [0u32; 4];
    for k in 0..32u16 {
        let src = (u32::from(k).wrapping_mul(0x9E37_79B1) | 0x0A00_0000).to_be_bytes();
        assert!(sim.with_device(|m, cx| m.inject_frame(cx, &udp(src, 1000 + k))));
        let h = eth::rss::toeplitz(&DEFAULT_RSS_KEY, &input(src, 1000 + k));
        let q = usize::from(lut[h as usize % lut.len()]);
        let Some(Rx::Frame(f)) = rxs[q].receive(&sim) else {
            panic!("frame {k} not on queue {q}");
        };
        assert_eq!(f.rss, Some(h));
        seen[q] += 1;
    }
    assert!(
        seen.iter().all(|n| *n > 0),
        "spread over every queue: {seen:?}"
    );
}

#[test]
fn xl710_spreads_by_the_register_table() {
    steering(ModelConfig::default());
}

#[test]
fn x722_spreads_by_the_admin_queue_table() {
    steering(ModelConfig::x722());
}

#[test]
fn a_caller_table_and_key_replace_the_defaults() {
    for cfg in [ModelConfig::default(), ModelConfig::x722()] {
        let (sim, mut ctrl, mut rxs, _bufs) = live_n(cfg, 4);
        let table = [2u8; 512];
        let key = [0x5Au8; 52];
        sim.run(ctrl.set_rss(&sim, Some(&key), Some(Lut::Table(&table))))
            .expect("set");
        sim.with_device(|m, _| {
            assert_eq!(m.rss_key().as_deref(), Some(&key[..]));
            assert_eq!(m.rss_lut().as_deref(), Some(&table[..]));
        });
        let src = [10, 1, 2, 3];
        assert!(sim.with_device(|m, cx| m.inject_frame(cx, &udp(src, 7))));
        let Some(Rx::Frame(f)) = rxs[2].receive(&sim) else {
            panic!("not on queue 2")
        };
        assert_eq!(f.rss, Some(eth::rss::toeplitz(&key, &input(src, 7))));
        // Only the table this time; the key stays.
        sim.run(ctrl.set_rss(&sim, None, Some(Lut::Spread(2))))
            .expect("spread");
        sim.with_device(|m, _| assert_eq!(m.rss_key().as_deref(), Some(&key[..])));
    }
}

#[test]
fn bad_tables_are_refused_before_the_device_sees_them() {
    let (sim, mut ctrl, _rxs, _bufs) = live_n(ModelConfig::default(), 2);
    let e = sim
        .run(ctrl.set_rss(&sim, None, Some(Lut::Table(&[0u8; 128]))))
        .unwrap_err();
    assert_eq!(
        e,
        Error::Invalid(Invalid::RssLut {
            len: 128,
            want: 512
        })
    );
    let e = sim
        .run(ctrl.set_rss(&sim, None, Some(Lut::Spread(0))))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::RssQueues(0)));
    let e = sim
        .run(ctrl.set_rss(&sim, None, Some(Lut::Spread(3))))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::RssQueues(3)));
    let e = sim
        .run(ctrl.set_rss(&sim, None, Some(Lut::Table(&[5u8; 512]))))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::RssQueues(2)));
}

#[test]
fn an_rss_failure_does_not_stop_the_bring_up() {
    let (sim, mut ctrl) = world(ModelConfig::x722());
    sim.with_device(|m, _| {
        m.inject(MFault::AdminError {
            opcode: opc::SET_RSS_LUT,
            rc: AqRc::Einval,
        });
    });
    bring_up(&sim, &mut ctrl);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("ignored RssConfig") && e.contains("0x0b03")),
        "{:?}",
        sim.events()
    );
}
