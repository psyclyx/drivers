//! Jumbo frames: the jumbo producer ring of extended BDs on the 57765-plus
//! and pre-5705 parts (`TG3_FLAG_JUMBO_RING_ENABLE`), and the 5780 class's
//! jumbo-sized standard buffers.

mod common;

use common::*;
use hw::DmaBuffer;
use proptest::prelude::*;
use tg3::regs::{self, bdinfo};
use tg3::wire::rx::{EXT_RXD_SIZE, RX_JMB_MAP_SZ};
use tg3::{Error, Invalid, Rx, RxRing, RxVerdict};
use tg3_model::Chip;

/// An IPv4/UDP frame to us carrying `payload` bytes.
fn big(payload: usize) -> Vec<u8> {
    udp_frame(payload)
}

#[test]
fn a_jumbo_mtu_needs_the_jumbo_ring() {
    let sim = sim::Sim::new(
        tg3_model::Tg3Model::new(model(Chip::Bcm5720)),
        sim::DMA_BASE,
    );
    let mut config = config_for(&sim);
    config.mtu = 9000;
    let ctrl = world_with(&sim, config);
    assert!(ctrl.jumbo_ring());
    let r = ctrl.chip().rings;
    let e = ctrl
        .rx_queue(
            sim.alloc(RxQ::std_bytes(r.std), 64),
            sim.alloc(RxQ::ret_bytes(r.ret), 64),
        )
        .err();
    assert_eq!(e, Some(Error::Invalid(Invalid::JumboRing)));
    // A chip that cannot do jumbo frames refuses the MTU at attach.
    let sim = sim::Sim::new(
        tg3_model::Tg3Model::new(model(Chip::Bcm5761)),
        sim::DMA_BASE,
    );
    let mut config = config_for(&sim);
    config.mtu = 9000;
    assert!(matches!(
        tg3::Controller::new(bar0(&sim), None, config).err(),
        Some(Error::Invalid(Invalid::Mtu(9000)))
    ));
}

#[test]
fn jumbo_frames_arrive_on_the_jumbo_ring() {
    for chip in [Chip::Bcm5720, Chip::Bcm5704, Chip::Bcm5701] {
        let mut l = live_mtu(
            tg3_model::ModelConfig {
                pcix_mode: chip != Chip::Bcm5701,
                ..model(chip)
            },
            9000,
        );
        assert_eq!(l.rx.jumbo_posted(), JUMBO_PENDING, "{chip:?}");
        // The ring control block: extended BDs, the chip's ring size.
        let (flags, prod) = l.sim.with_device(|m, _| {
            (
                m.reg(regs::RCVDBDI_JUMBO_BD.offset + 8),
                m.reg(regs::TG3_RX_JMB_PROD_IDX_REG.offset),
            )
        });
        assert_ne!(flags & bdinfo::FLAGS_USE_EXT_RECV, 0, "{chip:?}");
        assert_eq!(flags >> 16, l.ctrl.chip().rings.jumbo, "{chip:?}");
        assert_eq!(prod, JUMBO_PENDING, "{chip:?}");
        for (i, payload) in [8000, 100, 4000, 1400, 8900].into_iter().enumerate() {
            let f = big(payload);
            let r = l.inject(&f).expect("received");
            let Rx::Frame { ring, .. } = r else {
                panic!("{chip:?}: {r:?}");
            };
            let want = if f.len() + 4 > 1536 {
                RxRing::Jumbo
            } else {
                RxRing::Std
            };
            assert_eq!(ring, want, "{chip:?} frame {i}");
            assert_eq!(l.rx_bytes(&r), f, "{chip:?} frame {i}");
            l.repost(&r);
        }
        // Reposted jumbo buffers reach the chip's mailbox.
        let prod = l
            .sim
            .with_device(|m, _| m.reg(regs::TG3_RX_JMB_PROD_IDX_REG.offset));
        assert_eq!(prod, JUMBO_PENDING + 3, "{chip:?}");
        assert_eq!(l.rx.jumbo_posted(), JUMBO_PENDING, "{chip:?}");
    }
}

#[test]
fn the_5780_class_receives_jumbo_frames_in_standard_buffers() {
    let mut l = live_mtu(model(Chip::Bcm5714S), 9000);
    assert!(!l.ctrl.jumbo_ring());
    assert_eq!(l.ctrl.rx_std_map_size(), RX_JMB_MAP_SZ);
    assert_eq!(l.rx.std_dma_size(), 9046);
    let f = big(8500);
    let r = l.inject(&f).expect("received");
    assert!(matches!(
        r,
        Rx::Frame {
            ring: RxRing::Std,
            ..
        }
    ));
    assert_eq!(l.rx_bytes(&r), f);
}

#[test]
fn frames_past_the_mtu_are_dropped_by_the_mac() {
    let mut l = live_mtu(model(Chip::Bcm5720), 4000);
    let dropped = l.sim.with_device(|m, _| m.rx_dropped());
    let ok = l.sim.with_device(|m, cx| m.inject_frame(cx, &big(6000)));
    assert!(!ok);
    assert_eq!(l.sim.with_device(|m, _| m.rx_dropped()), dropped + 1);
    let r = l.inject(&big(3900)).expect("within the MTU");
    assert!(matches!(
        r,
        Rx::Frame {
            ring: RxRing::Jumbo,
            verdict: RxVerdict::Deliver { .. },
            ..
        }
    ));
}

#[test]
fn the_jumbo_watermarks_follow_the_mtu() {
    let l = live_mtu(model(Chip::Bcm5720), 9000);
    let b = l.ctrl.chip().info.bufmgr;
    let (hi, thresh, lwm) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::BUFMGR_MB_HIGH_WATER.offset),
            m.reg(regs::RCVBDI_JUMBO_THRESH.offset),
            m.reg(regs::JMB_REPLENISH_LWM.offset),
        )
    });
    assert_eq!(hi, b.high_jumbo);
    // min(64 / 2, max(16 / 8, 1))
    assert_eq!(thresh, 2);
    assert_eq!(lwm, 64);
}

#[test]
fn recovery_refills_the_jumbo_ring() {
    let mut l = live_mtu(model(Chip::Bcm5720), 9000);
    let r = l.inject(&big(7000)).expect("received");
    l.repost(&r);
    l.rx.reset();
    l.rx.fill(l.bufs.iter().map(DmaBuffer::bus_addr));
    l.rx.fill_jumbo(l.jbufs.iter().map(DmaBuffer::bus_addr));
    let pci = tg3_model::ConfigSpace(&l.sim);
    l.sim
        .run(
            l.ctrl
                .recover(&l.sim, &pci, &mut l.sb, &mut l.tx, &mut l.rx),
        )
        .expect("recover");
    l.wait_link().expect("link");
    let f = big(8000);
    let r = l.inject(&f).expect("received after recovery");
    assert_eq!(l.rx_bytes(&r), f);
    assert_eq!(EXT_RXD_SIZE, 64);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(16))]

    /// Any mix of sizes lands each frame on the right ring, intact, and
    /// every buffer comes back to be reposted.
    #[test]
    fn mixed_sizes_land_on_the_right_ring(sizes in proptest::collection::vec(18usize..8900, 1..40)) {
        let mut l = live_mtu(model(Chip::Bcm5720), 9000);
        for payload in sizes {
            let f = big(payload);
            let r = l.inject(&f).expect("received");
            let Rx::Frame { ring, .. } = r else { panic!("{r:?}") };
            prop_assert_eq!(ring == RxRing::Jumbo, f.len() + 4 > 1536);
            prop_assert_eq!(l.rx_bytes(&r), f);
            l.repost(&r);
        }
        prop_assert_eq!(l.rx.jumbo_posted(), JUMBO_PENDING);
        prop_assert_eq!(l.rx.posted(), PENDING);
    }
}
