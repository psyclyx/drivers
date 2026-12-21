//! DBM and GSI bridge mapping, ownership and teardown.
mod common;
use common::*;
use dwc3_msm::{
    Error, Fault, Invalid, Unsupported, Wait,
    dbm::{Dbm, Flags, Pipe},
    gsi::{self, Gsi},
    regs as r,
};
use dwc3_msm_model::Fault as Inject;
use hw::{ArrayMmio, BusAddr, DmaBuffer, Mmio, Segment, time::us};

fn pipe(channel: u8) -> Pipe {
    Pipe {
        channel,
        endpoint: channel + 2,
        fifo: Segment::new(BusAddr(0x5_0010_0000 + (u64::from(channel) << 16)), 0x2000),
        flags: Flags::DISABLE_WB | Flags::INTERNAL,
        ioc: channel < 4,
    }
}

#[test]
fn dbm_maps_eight_endpoints_and_emits_tagged_trbs() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, GADGET);
    let m = s.mmio();
    let events = Segment::new(BusAddr(0xa_0000_1000), 0x400);
    let mut dbm = Dbm::new(&m, events, fast()).unwrap();
    for index in 0..8 {
        let assignment = pipe(index);
        dbm.bind(&s, assignment).unwrap();
        assert_eq!(dbm.bind(&s, assignment), Err(Invalid::Busy.into()));
        assert_eq!(m.read(r::DBM_GEVNTADR_MSB), 10);
        assert_eq!(m.read(r::DBM_GEVNTSIZ), 0x400);
        let i = usize::from(index);
        assert_eq!(m.read(r::EP_CFG.at(i, 4)), assignment.encode().unwrap());
        assert_eq!(m.read(r::DATA_FIFO_MSB.at(i, 8)), 5);
        let mut ring = s.alloc(32, 16);
        let addr = dbm.prepare(&s, index, &mut ring, 0x9000, true).unwrap();
        assert_eq!(addr, ring.bus_addr());
        ring.sync_for_cpu(0, 32);
        let tag = 0xa000_0000_0000_0000 | (u64::from(assignment.endpoint) << 56);
        assert_eq!(ring.read_u64_le(0), tag);
        assert_eq!(ring.read_u32_le(8), 0x9000);
        assert_eq!(
            ring.read_u32_le(12),
            if index & 1 == 0 { 0x1d } else { 0x15 }
        );
        assert_eq!(ring.read_u64_le(16), addr.0 | tag);
        assert_eq!(ring.read_u32_le(28), 0x81);
    }
    assert_eq!(m.read(r::DBG_CNFG) & 15, 15);
    let begin = s.now();
    s.run(dbm.reset_endpoint(&s, 0)).unwrap();
    assert_eq!(s.now().since(begin), us(1000));
    assert_eq!(
        s.run(dbm.reset_endpoint(&s, 7)),
        Err(Unsupported::LowChannels.into())
    );
    for i in (1..8).rev() {
        dbm.unbind(i).unwrap();
    }
    let begin = s.now();
    s.run(dbm.reset_endpoint(&s, 0)).unwrap();
    assert_eq!(s.now().since(begin), us(10));
    dbm.unbind(0).unwrap();
    assert_eq!(m.read(r::DISABLE_UPDXFER), 255);
    assert_eq!(m.read(r::DBM_GEVNTSIZ), 0);
    clean(&s, &mut c);
}

#[test]
fn dbm_refuses_unsupported_assignments_and_short_transfers() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, GADGET);
    let mut dbm = Dbm::new(s.mmio(), Segment::new(BusAddr(0x8000), 64), fast()).unwrap();
    assert_eq!(
        dbm.bind(
            &s,
            Pipe {
                flags: Flags::PRODUCER,
                ..pipe(7)
            }
        ),
        Err(Unsupported::Producer.into())
    );
    assert_eq!(
        dbm.bind(
            &s,
            Pipe {
                ioc: true,
                ..pipe(5)
            }
        ),
        Err(Unsupported::LowChannels.into())
    );
    assert_eq!(
        dbm.bind(
            &s,
            Pipe {
                endpoint: 0,
                ..pipe(0)
            }
        ),
        Err(Invalid::Channel.into())
    );
    assert_eq!(
        dbm.bind(
            &s,
            Pipe {
                fifo: Segment::new(BusAddr(2), 64),
                ..pipe(0)
            }
        ),
        Err(Invalid::Dma.into())
    );
    dbm.bind(&s, pipe(0)).unwrap();
    assert_eq!(
        dbm.prepare(&s, 0, &mut s.alloc(32, 16), 8191, false),
        Err(Invalid::Channel.into())
    );
    assert_eq!(
        dbm.prepare(&s, 0, &mut s.alloc(16, 16), 8192, false),
        Err(Invalid::Dma.into())
    );
    dbm.unbind(0).unwrap();
    clean(&s, &mut c);
}

#[test]
fn bidirectional_gsi_uses_reserved_slots_and_a_rolling_spare() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, GADGET);
    let m = s.mmio();
    let mut g = Gsi::new(&m, gsi_cfg(), [buffers(&s), buffers(&s)]).unwrap();
    g.setup(&s).unwrap();
    assert_eq!(m.read(r::GEVNTADRHI) & 0xffff_0000, 0xc1_0000);
    assert_eq!(m.read(r::GEVNTSIZ.at(1, 16)), 0x8000_0040);
    let rx = g.configure(&s, channel(1)).unwrap();
    let tx = g.configure(&s, channel(2)).unwrap();
    assert_eq!(g.configure(&s, channel(1)), Err(Invalid::Busy.into()));
    assert_eq!(rx.len, 96);
    assert_eq!(tx.len, 160);
    assert_eq!(rx.start >> 48, 0xa1);
    assert_eq!(tx.start >> 48, 0xa2);
    assert_eq!(tx.depcmd, gsi_cfg().core.offset(0xc83c));
    assert_eq!(rx.count, gsi_cfg().core.offset(0xc41c));
    g.connect(&s, 1, BusAddr(0x1_000f_0008)).unwrap();
    assert_eq!(g.enable(&s), Err(Invalid::Channel.into()));
    g.connect(&s, 2, BusAddr(0x1_000f_0010)).unwrap();
    g.enable(&s).unwrap();
    g.arm_out(&s, 1).unwrap();
    assert_eq!(g.arm_out(&s, 1), Err(Invalid::Busy.into()));
    assert_eq!(g.arm_out(&s, 2), Err(Invalid::Channel.into()));
    let doorbell = ArrayMmio::<2>::new();
    g.ring(&s, 2, &doorbell).unwrap();
    assert_eq!(
        u64::from(doorbell.read(gsi::DB_LO)) | (u64::from(doorbell.read(gsi::DB_HI)) << 32),
        tx.last.0
    );
    s.with_device(|m, _| m.post(2, 12));
    assert_eq!(m.read(r::GEVNTCOUNT.at(1, 16)), 12);
    s.run(g.suspend(&s)).unwrap();
    g.clear_events().unwrap();
    assert_eq!(m.read(r::GEVNTCOUNT.at(1, 16)), 0);
    g.resume(&s).unwrap();
    s.run(g.stop(&s)).unwrap();
    assert_eq!(m.read(r::GEVNTSIZ), 0x8000_0000);
    let [out, input] = g.into_buffers();
    let out_trbs = out.trbs;
    assert_eq!(out_trbs.read_u64_le(0), rx.ring.0 + 16);
    assert_eq!(out_trbs.read_u32_le(12), 0x81);
    for j in 1..5 {
        assert_eq!(
            out_trbs.read_u64_le(j * 16),
            rx.channel.payload.addr.0 + (j as u64 - 1) * 2048
        );
        assert_eq!(out_trbs.read_u32_le(j * 16 + 8), 2048);
        assert_eq!(out_trbs.read_u32_le(j * 16 + 12), 0xc18 | u32::from(j < 4));
    }
    assert_eq!(out_trbs.read_u64_le(80), rx.start);
    let in_trbs = input.trbs;
    for j in 0..9 {
        let addr = if j < 5 {
            0
        } else {
            tx.channel.payload.addr.0 + (j as u64 - 5) * 2048
        };
        assert_eq!(in_trbs.read_u64_le(j * 16), addr);
        assert_eq!(in_trbs.read_u32_le(j * 16 + 8), 0);
        assert_eq!(in_trbs.read_u32_le(j * 16 + 12), 0x810);
    }
    assert_eq!(in_trbs.read_u64_le(144), tx.start);
    assert_eq!(in_trbs.read_u32_le(156), 0x81);
    clean(&s, &mut c);
}

#[test]
fn gsi_drain_timeout_keeps_all_mappings_for_retry() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, GADGET);
    let mut g = Gsi::new(s.mmio(), gsi_cfg(), [buffers(&s)]).unwrap();
    g.setup(&s).unwrap();
    g.configure(&s, channel(1)).unwrap();
    g.connect(&s, 1, BusAddr(0x1000)).unwrap();
    g.enable(&s).unwrap();
    s.with_device(|m, _| m.inject(Inject::GsiBusy(true)));
    assert!(matches!(
        s.run(g.suspend(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::GsiIdle,
            ..
        })
    ));
    assert_eq!(g.clear_events(), Err(Invalid::State.into()));
    g.resume(&s).unwrap();
    assert!(matches!(
        s.run(g.stop(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::GsiIdle,
            ..
        })
    ));
    assert_eq!(g.resume(&s), Err(Invalid::State.into()));
    assert_ne!(s.mmio().read(r::GEVNTADRLO), 0);
    s.with_device(|m, _| m.inject(Inject::GsiBusy(false)));
    s.run(g.stop(&s)).unwrap();
    assert_eq!(s.mmio().read(r::GEVNTADRLO), 0);
    clean(&s, &mut c);
}

#[test]
fn address_checks_and_a_lost_event_mapping_prevent_dma_start() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, GADGET);
    let bad = gsi::Layout {
        ring_lo: LAYOUT.ring_hi,
        ..LAYOUT
    };
    let cfg = gsi::Config {
        layout: bad,
        ..gsi_cfg()
    };
    assert!(matches!(
        Gsi::new(s.mmio(), cfg, [buffers(&s)]),
        Err(Error::Invalid(Invalid::Layout))
    ));
    let slot = buffers(&s);
    let alias = gsi::Config {
        dummy: slot.trbs.bus_addr(),
        ..gsi_cfg()
    };
    assert!(matches!(
        Gsi::new(s.mmio(), alias, [slot]),
        Err(Error::Invalid(Invalid::Dma))
    ));
    let mut g = Gsi::new(s.mmio(), gsi_cfg(), [buffers(&s)]).unwrap();
    s.with_device(|m, _| m.inject(Inject::DropWrite(r::GEVNTADRHI.offset)));
    assert!(matches!(
        g.setup(&s),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(g.enable(&s), Err(Invalid::State.into()));
    s.run(g.stop(&s)).unwrap();
    g.setup(&s).unwrap();
    let request = gsi::Channel {
        payload: Segment::new(BusAddr(u64::MAX - 3), 8192),
        ..channel(1)
    };
    assert_eq!(g.configure(&s, request), Err(Invalid::Dma.into()));
    assert_eq!(g.configure(&s, channel(2)), Err(Invalid::Channel.into()));
    s.run(g.stop(&s)).unwrap();
    clean(&s, &mut c);
}

#[test]
fn interrupted_dbm_channel_reset_keeps_its_duration_mapping_and_shared_bit() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, GADGET);
    let mut dbm = Dbm::new(s.mmio(), Segment::new(BusAddr(0x8000), 64), fast()).unwrap();
    dbm.bind(&s, pipe(0)).unwrap();
    dbm.bind(&s, pipe(1)).unwrap();
    let mut ring = s.alloc(32, 16);
    s.clear_trace();
    let start = s.now();
    for delay in [us(2), us(300), us(500)] {
        assert!(s.run_within(delay, dbm.reset_endpoint(&s, 1)).is_none());
        assert_eq!(dbm.resetting(), Some(1));
        assert_eq!(dbm.bind(&s, pipe(2)), Err(Invalid::Busy.into()));
        assert_eq!(dbm.unbind(0), Err(Invalid::Busy.into()));
        assert_eq!(dbm.unbind(1), Err(Invalid::Busy.into()));
        assert_eq!(s.run(dbm.reset_endpoint(&s, 0)), Err(Invalid::Busy.into()));
        assert_eq!(
            dbm.prepare(&s, 1, &mut ring, 0x2000, true),
            Err(Invalid::Busy.into())
        );
    }
    let asserted = s
        .trace()
        .iter()
        .filter(|io| {
            matches!(io,
        sim::Access::Write { offset, value: 2, .. } if *offset == r::SOFT_RESET.offset)
        })
        .count();
    assert_eq!(asserted, 1);
    s.with_device(|m, _| m.inject(Inject::DropWrite(r::SOFT_RESET.offset)));
    assert!(matches!(
        s.run(dbm.reset_endpoint(&s, 1)),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(dbm.resetting(), Some(1));
    assert_eq!(s.now() - start, us(1_000));
    s.run(dbm.reset_endpoint(&s, 1)).unwrap();
    assert_eq!(dbm.resetting(), None);
    assert_eq!(s.now() - start, us(1_000));
    dbm.unbind(1).unwrap();
    let start = s.now();
    assert!(s.run_within(us(2), dbm.reset_endpoint(&s, 0)).is_none());
    s.run(dbm.reset_endpoint(&s, 0)).unwrap();
    assert_eq!(s.now() - start, us(10));
    dbm.unbind(0).unwrap();
    clean(&s, &mut c);
}

#[test]
fn dbm_partial_enable_and_disable_never_publish_descriptors() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, GADGET);
    let mut dbm = Dbm::new(s.mmio(), Segment::new(BusAddr(0x8000), 64), fast()).unwrap();
    let mut ring = s.alloc(32, 16);
    s.mmio().write(r::DISABLE_UPDXFER, 1);
    s.with_device(|m, _| m.inject(Inject::DropWrite(r::DISABLE_UPDXFER.offset)));
    assert!(matches!(
        dbm.bind(&s, pipe(0)),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(dbm.endpoint(0), Some(pipe(0).endpoint));
    assert_eq!(
        dbm.prepare(&s, 0, &mut ring, 0x2000, true),
        Err(Invalid::State.into())
    );
    dbm.unbind(0).unwrap();
    dbm.bind(&s, pipe(0)).unwrap();
    s.with_device(|m, _| m.inject(Inject::DropWrite(r::DISABLE_UPDXFER.offset)));
    assert!(matches!(
        dbm.disable_updates(0),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(
        dbm.prepare(&s, 0, &mut ring, 0x2000, true),
        Err(Invalid::State.into())
    );
    dbm.unbind(0).unwrap();
    dbm.bind(&s, pipe(0)).unwrap();
    dbm.prepare(&s, 0, &mut ring, 0x2000, true).unwrap();
    dbm.unbind(0).unwrap();
    clean(&s, &mut c);
}
