//! WDI2 and CE5 with a live HTT v3 session.
#[path = "wdi/audit.rs"]
mod audit;
mod common;
#[path = "wdi/ipa.rs"]
mod ipa;
#[path = "wdi/mapping.rs"]
mod mapping;
use ath10k::{
    Error, Invalid, Result, Rx, Unsupported, Wait, htt, regs,
    target::FRAME,
    wdi::{self, Offload, Request as R, Response as A, State, wire::tx_header},
};
use ath10k_model::Fault;
use common::*;
use eth::{
    MacAddr,
    frame::{ETH_P_IP, ETH_P_IPV6, Header},
};
use hw::{BusAddr, ByteSource, DmaBuffer};
use proptest::prelude::*;

const HEADER: Header = Header {
    dst: MacAddr([2, 7, 8, 9, 0, 1]),
    src: MacAddr([2, 1, 2, 3, 4, 5]),
    ethertype: ETH_P_IP,
};
fn ignore(msg: Rx<'_>) -> Result<()> {
    if let Rx::Htt(bytes) = msg {
        htt::Event::parse(bytes)?;
    }
    Ok(())
}
fn world() -> (S, C, Plane, Offload<D>) {
    let (sim, mut c, data) = data_world(SETTINGS);
    let mut offload = prepared(&sim, &data);
    sim.run(offload.bind(&mut c, &sim, &data, BELLS, &mut [0; FRAME], ignore))
        .unwrap();
    assert_clean(&sim);
    (sim, c, data, offload)
}
fn pending(f: impl Future) {
    let mut f = core::pin::pin!(f);
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    assert!(f.as_mut().poll(&mut cx).is_pending());
}

#[test]
fn linux_layout_and_tag_collisions() {
    let cfg = wdi::Config::LINUX;
    let data = htt::Config::LINUX;
    let l = cfg.layout(data).unwrap();
    assert_eq!(
        (l.tx, l.ce, l.rx, l.returns, l.pool),
        (4096, 32768, 32768, 16384, 511 * 2048)
    );
    let cfg = wdi::Config {
        tx_entries: 8,
        partition: SETTINGS.tx,
        ..WDI
    };
    assert!(cfg.layout(SETTINGS).is_ok());
    for bad in [
        wdi::Config {
            tx_entries: 0,
            ..cfg
        },
        wdi::Config {
            tx_entries: 3,
            ..cfg
        },
        wdi::Config {
            ce_entries: 1,
            ..cfg
        },
        wdi::Config {
            ce_entries: 4096,
            ..cfg
        },
        wdi::Config {
            partition: SETTINGS.tx - 1,
            ..cfg
        },
        wdi::Config {
            partition: u16::MAX - 2,
            ..cfg
        },
        wdi::Config {
            moderation: 32,
            ..cfg
        },
    ] {
        assert_eq!(bad.layout(SETTINGS), Err(Invalid::Ring.into()));
    }
    let mut settings = SETTINGS;
    settings.rx.reorder = htt::Reorder::Host;
    assert!(cfg.layout(settings).is_err());
    settings.rx.reorder = htt::Reorder::Firmware;
    settings.rx.fill = 7;
    assert_eq!(cfg.layout(settings).unwrap().rx, 128);
}

#[test]
fn mappings_and_iommu_aliases() {
    let (sim, _, data, offload) = world();
    let r = offload.resources();
    assert_eq!(r.receive.len, 16384);
    assert_eq!(data.receive_slots(), r.receive);
    let base = BusAddr(0x4_0080_0000);
    let common = r.shared(base.offset(wdi::CE_DOORBELL as u64));
    let p = r.peers(common, 42).unwrap();
    assert_eq!(p.tx.write_index, base.offset(0x24_503c));
    assert_eq!(p.tx.events, r.ce);
    assert_eq!(p.rx.rx.unwrap().read_index, r.indices.addr.offset(64));
    assert_eq!(p.rx.write_index, r.indices.addr.offset(128));
    let mut a = common;
    a.tx = base;
    a.ce = base.offset(0x1000);
    a.rx = base.offset(0x2000);
    a.returns = base.offset(0x3000);
    a.indices = base.offset(0x4000);
    let mapped = r.peers(a, 43).unwrap();
    assert_eq!(mapped.tx.transfers.addr, base);
    assert_eq!(mapped.rx.rx.unwrap().mux, 43);
    assert_eq!(mapped.rx.write_index, base.offset(0x4080));
    for bad in [
        wdi::Aliases { indices: a.tx, ..a },
        wdi::Aliases {
            ce: r.receive.addr,
            ..a
        },
        wdi::Aliases {
            rx: r.pool.addr,
            ..a
        },
        wdi::Aliases {
            returns: base.offset(8),
            ..a
        },
        wdi::Aliases {
            ce_doorbell: a.indices.offset(80),
            ..a
        },
        wdi::Aliases {
            ce_doorbell: BusAddr(u64::MAX - 3),
            ..a
        },
        wdi::Aliases {
            indices: BusAddr(u64::MAX - 3),
            ..a
        },
    ] {
        assert_eq!(r.peers(bad, 0), Err(Invalid::Memory.into()));
    }
    sim.with_device(|m, _| {
        let v = m.wdi().unwrap();
        assert_eq!(v.rings, [r.tx.addr, r.ce.addr, r.rx.addr, r.returns.addr]);
        assert_eq!(v.bells, [BELLS.tx, BELLS.rx]);
        assert_eq!(
            v.indices,
            [
                r.indices.addr,
                r.indices.addr.offset(64),
                r.indices.addr.offset(128)
            ]
        );
    });
}

#[test]
fn rejected_bind_retains_idle_memory() {
    let (sim, mut c, data) = data_world(SETTINGS);
    let mut bytes_buf = wdi_buffers(&sim);
    bytes_buf.ce = sim.alloc(127, 128);
    assert_eq!(bytes_buf.validate(WDI, &data), Err(Invalid::Memory.into()));
    let mut offload = prepared(&sim, &data);
    let mut scratch = [0; FRAME];
    for bad in [
        wdi::Doorbells {
            tx: BELLS.rx,
            ..BELLS
        },
        wdi::Doorbells {
            tx: offload.resources().rx.addr,
            ..BELLS
        },
        wdi::Doorbells {
            tx: BusAddr(1 << 35),
            ..BELLS
        },
        wdi::Doorbells {
            tx: BusAddr(2),
            ..BELLS
        },
    ] {
        assert_eq!(
            sim.run(offload.bind(&mut c, &sim, &data, bad, &mut scratch, ignore)),
            Err(Invalid::Memory.into())
        );
        assert_eq!(offload.state(), State::Prepared);
    }
    sim.run(offload.bind(&mut c, &sim, &data, BELLS, &mut scratch, ignore))
        .unwrap();
    let mut other = prepared(&sim, &data);
    assert_eq!(
        sim.run(other.bind(&mut c, &sim, &data, BELLS, &mut scratch, ignore)),
        Err(Invalid::State.into())
    );
    assert_clean(&sim);
}

#[test]
fn interrupted_bind_keeps_the_ce_reservation() {
    let (sim, mut ctl, data) = data_world(SETTINGS);
    let mut w = prepared(&sim, &data);
    sim.with_device(|m, _| m.inject(Fault::Pause));
    for _ in 0..3 {
        ctl.send(&sim, ath10k::Service::Htt, &[5, 8, 4, 0]).unwrap();
    }
    let mut scratch = [0; FRAME];
    pending(w.bind(&mut ctl, &sim, &data, BELLS, &mut scratch, ignore));
    assert_eq!(w.state(), State::Binding);
    let other = wdi::Doorbells {
        tx: BELLS.tx.offset(4),
        ..BELLS
    };
    assert_eq!(
        sim.run(w.bind(&mut ctl, &sim, &data, other, &mut scratch, ignore)),
        Err(Invalid::State.into())
    );
    sim.with_device(|m, cx| {
        m.inject(Fault::None);
        m.service(cx);
    });
    sim.run(w.bind(&mut ctl, &sim, &data, BELLS, &mut scratch, ignore))
        .unwrap();
    assert_eq!(w.state(), State::Configured);
    let reg = regs::SR_SIZE.at(wdi::ENGINE, regs::STRIDE);
    assert_eq!(sim::trace::writes(&sim.trace(), reg.offset).len(), 1);
    assert_clean(&sim);
}

#[test]
fn stale_ce5_and_recovery() {
    let (sim, mut c, data) = data_world(SETTINGS);
    let mut offload = prepared(&sim, &data);
    sim.with_device(|m, _| m.set(wdi::CE_DOORBELL, 1));
    assert_eq!(
        sim.run(offload.bind(&mut c, &sim, &data, BELLS, &mut [0; FRAME], ignore)),
        Err(ath10k::Fault::Pending(5).into())
    );
    assert_eq!(offload.state(), State::Failed);
    c.quiesce(&sim).unwrap();
    sim.with_device(|m, _| m.reset());
    c.after_reset(&sim);
    offload.after_reset(&sim);
    assert_eq!(offload.state(), State::Stopped);
    offload.prepare(&sim).unwrap();
    assert_eq!(offload.state(), State::Prepared);
}

#[test]
fn revision_gates() {
    for minor in [16, 17, 31, 32] {
        let (sim, mut c) = world_with(firmware(), &config());
        bring_up(&sim, &mut c);
        sim.with_device(|m, _| m.inject(Fault::Minor(minor)));
        let mut d = data(&sim, SETTINGS);
        let mut bytes_buf = [0; FRAME];
        sim.run(c.start_htt(&sim, &mut d, &mut bytes_buf, ignore))
            .unwrap();
        let mut offload = prepared(&sim, &d);
        let result = sim.run(offload.bind(&mut c, &sim, &d, BELLS, &mut bytes_buf, ignore));
        if minor < 17 {
            assert_eq!(result, Err(Unsupported::Version.into()));
            continue;
        }
        result.unwrap();
        sim.run(offload.enable(&mut c, &sim, &mut bytes_buf, ignore))
            .unwrap();
        let result = sim.run(offload.issue(&mut c, &sim, R::Quota(900), &mut bytes_buf, ignore));
        if minor < 32 {
            assert_eq!(result, Err(Unsupported::Version.into()));
        } else {
            assert_eq!(result, Ok(A::Quota(true, 0)));
        }
        assert_clean(&sim);
    }
}

#[test]
fn enable_pause_and_resume_cancelled_acknowledgements() {
    let (sim, mut c, _data, mut offload) = world();
    let mut bytes_buf = [0; FRAME];
    assert_eq!(
        offload.submit(&mut c, &sim, R::ResumeRx),
        Err(Invalid::State.into())
    );
    sim.with_device(|m, _| m.inject(Fault::WdiHold(3)));
    pending(offload.enable(&mut c, &sim, &mut bytes_buf, ignore));
    assert_eq!(offload.state(), State::Transmit);
    assert_eq!(offload.pending(), Some(R::ResumeRx));
    assert_eq!(
        offload.submit(&mut c, &sim, R::Stats),
        Err(Invalid::Pending.into())
    );
    assert!(offload.observe(&mut c, &sim, A::Ack(R::SuspendRx)).is_err());
    assert!(!offload.observe(&mut c, &sim, A::Reached(34)).unwrap());
    assert_eq!(offload.pending(), Some(R::ResumeRx));
    assert!(matches!(
        sim.run(offload.finish(&mut c, &sim, &mut bytes_buf, ignore)),
        Err(Error::Timeout {
            waiting_for: Wait::Offload(3),
            ..
        })
    ));
    sim.with_device(|m, cx| {
        assert!(m.release_wdi(cx));
        m.inject(Fault::WdiHold(2));
    });
    sim.run(offload.enable(&mut c, &sim, &mut bytes_buf, ignore))
        .unwrap();
    assert_eq!(offload.state(), State::Running);
    pending(offload.pause(&mut c, &sim, &mut bytes_buf, ignore));
    assert_eq!(offload.pending(), Some(R::SuspendRx));
    sim.with_device(|m, cx| assert!(m.release_wdi(cx)));
    sim.run(offload.pause(&mut c, &sim, &mut bytes_buf, ignore))
        .unwrap();
    assert_eq!(offload.state(), State::Configured);
    assert_eq!(offload.pending(), None);
    sim.with_device(|m, _| assert_eq!(m.wdi().unwrap().operations, [1, 3, 2, 0]));
    assert_clean(&sim);
}

#[test]
fn external_poller_and_reset_after_surprise_removal() {
    let (sim, mut c, _data, mut offload) = world();
    let mut bytes_buf = [0; FRAME];
    offload.submit(&mut c, &sim, R::ResumeTx).unwrap();
    let Rx::Htt(v) = c.poll(&sim, &mut bytes_buf).unwrap().unwrap() else {
        panic!()
    };
    let htt::Event::Offload(ack) = htt::Event::parse(v).unwrap() else {
        panic!()
    };
    assert!(offload.observe(&mut c, &sim, ack).unwrap());
    assert!(offload.observe(&mut c, &sim, ack).is_err());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        sim.run(offload.enable(&mut c, &sim, &mut bytes_buf, ignore)),
        Err(Error::Gone)
    );
    c.after_reset(&sim);
    offload.after_reset(&sim);
    let r = offload.resources();
    let bufs = offload.into_buffers();
    assert_eq!(bufs.pool.bus_addr(), r.pool.addr);
    assert_eq!(bufs.ce.bus_addr(), r.ce.addr);
}

#[test]
fn wrap_both_paths_preserving_templates_and_host_ids() {
    let (sim, mut c, data, mut offload) = world();
    let mut bytes_buf = [0; FRAME];
    let header = tx_header(1, HEADER).unwrap();
    assert_eq!(header[10], 1);
    assert_eq!(&header[14..], &HEADER.encode());
    assert_eq!(header[..10], [0; 10]);
    let r = offload.resources();
    sim.run(offload.enable(&mut c, &sim, &mut bytes_buf, ignore))
        .unwrap();
    let head = data.tail();
    for i in 0..19u8 {
        let payload = [i; 30];
        let out = sim
            .with_device(|m, cx| m.wdi_tx(cx, &header, &payload))
            .unwrap();
        assert_eq!(out[..14], HEADER.encode());
        assert_eq!(out[14..], payload);
        assert_eq!(sim.with_device(|m, cx| m.wdi_rx(cx, 1, &out)).unwrap(), out);
    }
    sim.with_device(|m, cx| {
        assert_eq!(m.reg(wdi::CE_DOORBELL), 3);
        assert_eq!(m.reg(regs::CURRENT_SRRI.at(5, regs::STRIDE).offset), 3);
        for addr in m.wdi().unwrap().indices {
            assert_eq!(cx.read_u32_le(addr), 3);
        }
        let p = BusAddr(cx.read_u64_le(r.rx.addr.offset(32)));
        assert_eq!(cx.read_u64_le(r.returns.addr.offset(16)), p.0);
        assert_eq!(cx.read_u32_le(r.rx.addr.offset(40)), 1);
        assert_eq!(cx.read_u32_le(r.rx.addr.offset(44)), 44);
        assert!(p.0 >= r.receive.addr.0 && p.0 + 44 <= r.receive.end());
    });
    assert_eq!(head, data.tail());
    assert_eq!(data.pending(), 0);
    let A::Stats(stats) = sim
        .run(offload.issue(&mut c, &sim, R::Stats, &mut bytes_buf, ignore))
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(stats.tx(), (19, 19));
    assert_eq!(stats.rx(), (19, 19));
    assert_eq!(stats.drops(), (0, 0));
    assert_eq!(stats.suspended(), (false, false));
    sim.run(offload.pause(&mut c, &sim, &mut bytes_buf, ignore))
        .unwrap();
    sim.with_device(|m, cx| assert!(m.wdi_tx(cx, &header, &[4; 30]).is_none()));
    let A::Stats(stats) = sim
        .run(offload.issue(&mut c, &sim, R::Stats, &mut bytes_buf, ignore))
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(stats.suspended(), (true, true));
    assert_clean(&sim);
}

#[test]
fn quota_indication_demux_and_sharing_clear() {
    let (sim, mut c, _data, mut offload) = world();
    let mut bytes_buf = [0; FRAME];
    sim.run(offload.enable(&mut c, &sim, &mut bytes_buf, ignore))
        .unwrap();
    assert_eq!(
        sim.run(offload.issue(&mut c, &sim, R::Quota(100), &mut bytes_buf, ignore)),
        Ok(A::Quota(true, 0))
    );
    let header = tx_header(
        0,
        Header {
            ethertype: ETH_P_IPV6,
            ..HEADER
        },
    )
    .unwrap();
    sim.with_device(|m, cx| {
        assert_eq!(m.wdi_tx(cx, &header, &[0; 66]).unwrap().len(), 80);
        let mut rx = [0; 45];
        rx[12..14].copy_from_slice(&ETH_P_IP.to_be_bytes());
        assert!(m.wdi_rx(cx, 1, &rx).is_some());
    });
    let mut notices = vec![];
    let response = sim
        .run(
            offload.issue(&mut c, &sim, R::Sharing(true), &mut bytes_buf, |msg| {
                if let Rx::Htt(bytes_buf) = msg {
                    notices.push(A::parse(bytes_buf)?);
                }
                Ok(())
            }),
        )
        .unwrap();
    assert_eq!(notices, [A::Reached(125)]);
    let A::Sharing(counts) = response else {
        panic!()
    };
    assert_eq!((counts.rx4.packets, counts.rx4.bytes), (1, 45));
    assert_eq!((counts.tx6.packets, counts.tx6.bytes), (1, 80));
    assert_eq!((counts.rx6.packets, counts.tx4.packets), (0, 0));
    let A::Sharing(counts) = sim
        .run(offload.issue(&mut c, &sim, R::Sharing(false), &mut bytes_buf, ignore))
        .unwrap()
    else {
        panic!()
    };
    assert_eq!((counts.rx4.packets, counts.tx6.packets), (0, 0));
    assert_eq!(
        sim.run(offload.issue(&mut c, &sim, R::Quota(70), &mut bytes_buf, ignore)),
        Ok(A::Quota(false, 125))
    );
    assert_eq!(
        sim.run(offload.issue(&mut c, &sim, R::Quota(0), &mut bytes_buf, ignore)),
        Ok(A::Quota(true, 125))
    );
    assert_clean(&sim);
}

proptest! {
    #[test]
    fn response_length_framing(op in 0u16..10,payload in proptest::collection::vec(any::<u8>(),0..99),n in 0u16..100){
        let mut bytes_buf=vec![0x14,0];
        bytes_buf.extend_from_slice(&op.to_le_bytes());
        bytes_buf.extend_from_slice(&n.to_le_bytes());
        bytes_buf.extend_from_slice(&[0,0]);
        bytes_buf.extend_from_slice(&payload);
        if let Ok(response)=A::parse(&bytes_buf){
            prop_assert_eq!(response.opcode(),op);
            prop_assert_eq!(bytes_buf.len(),8+usize::from(n));
            prop_assert!(matches!((op,n),(0..=3,0)|(4,92)|(5,64)|(6,12)|(7,8)));
        }
    }
    #[test]
    fn quota_preserves_all_bits(bytes in any::<u64>()){
        let mut bytes_buf=[0xff;16];
        prop_assert_eq!(R::Quota(bytes).encode(&mut bytes_buf),16);
        prop_assert_eq!(bytes_buf.u32_at(0),0x0006_0009);
        prop_assert_eq!(bytes_buf.u32_at(4),u32::from(bytes!=0));
        prop_assert_eq!(bytes_buf.u64_at(8),bytes);
    }
}
