//! WCN3990 SNOC ownership and protocol scenarios.
mod common;
use ath10k::{
    Config, Controller, Engine as E, Error, Escalation, Fault, Invalid, Profile, Rx, Service,
    State, Wait,
    ce::{Pipe, Transfer},
    htc::Phase,
    regs as r,
    target::{self, FRAME},
};
use ath10k_model::{Fault as Inject, ModelConfig};
use common::*;
use hw::{BusAddr, DmaBuffer, Mmio, Segment, time::us};
use qca_fw::htc::{self, svc};

#[test]
fn power_and_indices() {
    let (s, mut c) = world();
    // Startup may follow an empty but nonzero pair of hardware indices.
    s.with_device(|m, _| {
        m.set(r::CURRENT_SRRI.offset, 2);
        m.set(r::SR_WR_INDEX.offset, 2);
        m.set(r::DR_BASE_ADDR_HI.at(2, r::STRIDE).offset, 0x700);
    });
    bring_up(&s, &mut c);
    assert_eq!(c.state(), State::Configured);
    assert_eq!(c.htc().phase(), Phase::Started);
    assert_eq!(c.htc().eid(Service::Htt), Some(1));
    assert_eq!(c.htc().eid(Service::Wmi), Some(2));
    assert_eq!(c.htc().endpoint(2).unwrap().credits, 1);
    assert_eq!(c.htc().ready().unwrap().credit_count, 8);
    assert_eq!(c.reclaim(&s, E::Control), Ok(3));
    assert_eq!(s.asserted_vectors(), [0, 2]);
    let irq = c.irq_handle();
    assert_eq!(irq.pending(), Ok(5));
    assert_eq!(
        c.on_irq(&s, irq.take_irq(E::Control).unwrap()),
        Escalation::Service(E::Control)
    );
    assert_eq!(irq.pending(), Ok(4));
    assert_eq!(irq.take_irq(E::Event).unwrap().host, 1);
    assert_eq!(irq.pending(), Ok(0));
    s.with_device(|m, _| {
        assert!(m.started());
        assert_eq!(m.reg(r::DR_BASE_ADDR_HI.at(2, r::STRIDE).offset), 0x707);
        assert_eq!(m.reg(r::CE_RRI_HIGH.offset), 7);
        assert_eq!(m.reg(r::HOST_IE.at(4, r::STRIDE).offset), 0);
        assert_eq!(m.reg(r::SR_WR_INDEX.offset), 1);
        assert_eq!(m.reg(r::SR_SIZE.offset), 4);
        for i in 5..=8 {
            assert_eq!(m.reg(r::CTRL1.at(i, r::STRIDE).offset), 0);
        }
    });
    c.quiesce(&s).unwrap();
    assert_eq!(c.state(), State::Quiesced);
    assert_eq!(
        c.poll(&s, &mut [0; FRAME]),
        Err(Error::Invalid(Invalid::State))
    );
    c.after_reset(&s);
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| m.reset());
    bring_up(&s, &mut c);
    assert_clean(&s);
}

#[test]
fn frozen_submit_and_returned_credits() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut rx = [0u8; FRAME];
    c.send(&s, Service::Wmi, b"one").unwrap();
    assert_eq!(c.htc().endpoint(2).unwrap().credits, 0);
    assert_eq!(
        c.send(&s, Service::Wmi, b"two"),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(c.poll(&s, &mut [0; 8]), Err(Error::Invalid(Invalid::Space)));
    let mut seen = 0;
    s.run(c.send_wait(&s, Service::Wmi, b"two", &mut rx, |r| {
        assert_eq!(r, Rx::Wmi(b"one"));
        seen += 1;
        Ok(())
    }))
    .unwrap();
    assert_eq!(seen, 1);
    assert_eq!(c.poll(&s, &mut rx), Ok(Some(Rx::Wmi(b"two"))));
    let ep = c.htc().endpoint(2).unwrap();
    assert_eq!((ep.credits, ep.sequence), (1, 2));
    s.with_device(|m, _| m.inject(Inject::NoCredit));
    c.send(&s, Service::Wmi, b"three").unwrap();
    let e = s
        .run(c.send_wait(&s, Service::Wmi, b"four", &mut rx, |_| Ok(())))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Submit(svc::WMI_CONTROL),
            ..
        }
    ));
    assert_eq!(c.htc().endpoint(2).unwrap().sequence, 3);
    assert_clean(&s);
}

#[test]
fn fair_poll_and_backpressure() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, cx| {
        for n in 0..8 {
            m.message(cx, E::Data2, 1, &[n], None);
        }
        m.message(cx, E::Data3, 1, &[99], None);
        m.inject(Inject::Pause);
    });
    let mut rx = [0; FRAME];
    for n in [0, 99, 1, 2, 3, 4, 5, 6, 7] {
        assert_eq!(c.poll(&s, &mut rx), Ok(Some(Rx::Htt(&[n]))));
    }
    assert_eq!(c.poll(&s, &mut rx), Ok(None));
    for n in 0..3 {
        c.send(&s, Service::Htt, &[n]).unwrap();
    }
    assert_eq!(
        c.send(&s, Service::Htt, b"x"),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert!(matches!(
        s.run(c.drain(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Drain,
            ..
        })
    ));
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.service(cx);
    });
    s.run(c.drain(&s)).unwrap();
    assert_eq!(c.htc().endpoint(1).unwrap().sequence, 3);
    for n in 0..3 {
        assert_eq!(c.poll(&s, &mut rx), Ok(Some(Rx::Htt(&[n]))));
    }
    assert_clean(&s);
}

#[test]
fn tx_reclaims_from_ddr_and_rejects_regressing_index() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut dst = [0; FRAME];
    for n in 0..20u8 {
        c.send(&s, Service::Htt, &[n]).unwrap();
        assert_eq!(
            c.poll_engine(&s, E::Data, &mut dst),
            Ok(Some(Rx::Htt(&[n])))
        );
    }
    // No CE may consult this register on a completion.
    s.with_device(|m, _| {
        m.set(r::CURRENT_SRRI.at(4, r::STRIDE).offset, 0xffff);
    });
    let table = |index| {
        s.with_device(|m, cx| {
            let [low, high] = [r::CE_RRI_LOW, r::CE_RRI_HIGH].map(|r| m.reg(r.offset));
            let table = BusAddr(u64::from(high) << 32 | u64::from(low));
            cx.write_u32_le(table.offset(3 * 4), index);
        });
    };
    assert_eq!(c.reclaim(&s, E::Transmit), Ok(2));
    c.send(&s, Service::Wmi, &[12]).unwrap();
    table(3);
    assert_eq!(
        c.reclaim(&s, E::Command),
        Err(Error::Device(Fault::Index(3, 3)))
    );
    table(1);
    assert_eq!(c.reclaim(&s, E::Command), Ok(1));
    assert_clean(&s);
}

#[test]
fn a_sleeping_target_is_only_touched_in_its_interrupts() {
    let sleeps = Config {
        sleeps: true,
        ..config()
    };
    let (s, mut c) = profile_world(ModelConfig::default(), &sleeps, Profile::ADRASTEA);
    bring_up(&s, &mut c);
    let irq = c.irq_handle();
    let acknowledge = || {
        for id in s.asserted_vectors() {
            let id = E::ALL.into_iter().find(|e| *e as u16 == id).unwrap();
            assert_eq!(irq.take_irq(id).unwrap().host & 1, 1);
        }
    };
    acknowledge();
    s.with_device(|m, _| m.rest());
    let mut dst = [0; FRAME];
    for n in 0..20u8 {
        let mut seen = 0;
        // Waits for the credit of the one before.
        let word = [n];
        let send = c.send_wait(&s, Service::Wmi, &word, &mut dst, |_| {
            seen += 1;
            Ok(())
        });
        s.run(send).unwrap();
        c.send(&s, Service::Htt, &[n]).unwrap();
        assert_eq!(seen, u32::from(n > 0));
        acknowledge();
        assert_eq!(
            c.poll_engine(&s, E::Data, &mut dst),
            Ok(Some(Rx::Htt(&[n])))
        );
    }
    assert_eq!(c.poll(&s, &mut dst), Ok(Some(Rx::Wmi(&[19]))));
    s.run(c.drain(&s)).unwrap();
    acknowledge();
    c.quiesce(&s).unwrap();
    assert_clean(&s);
    // The model does notice.
    let _ = irq.pending();
    s.with_device(|m, _| assert_eq!(m.violations(), ["touched while asleep"]));
}

#[test]
fn descriptor_rejection_is_transactional() {
    let (s, c) = world();
    let mut pipe = Pipe::new(s.alloc(DEPTHS.bytes(E::Transmit), 8), E::Transmit, 4).unwrap();
    let state = pipe.state();
    let mut tx = Transfer {
        metadata: 0,
        header: &[1; 8],
        body: &[7; 8],
        prefetch: Some(Segment::new(BusAddr(0x7_ffff_fffe), 4)),
    };
    assert_eq!(
        pipe.submit(&s.mmio(), &s, tx),
        Err(Error::Invalid(Invalid::Frame))
    );
    tx.prefetch = None;
    tx.metadata = 4096;
    assert!(pipe.submit(&s.mmio(), &s, tx).is_err());
    assert_eq!(pipe.state(), state);
    let pipe = Pipe::from_parts(pipe.into_buffer(), state).unwrap();
    let buf = pipe.into_buffer();
    let mut bytes = [0xff; 16];
    buf.read_bytes(0, &mut bytes);
    assert_eq!(bytes, [0; 16]);
    let mut bad = state;
    bad.head = 4;
    assert!(Pipe::from_parts(buf, bad).is_err());
    c.into_buffers().validate(DEPTHS).unwrap();
}

#[test]
fn independent_log_channel() {
    let mut cfg = config();
    cfg.log = true;
    let (s, mut c) = world_with(ModelConfig::default(), &cfg);
    bring_up(&s, &mut c);
    assert_eq!(c.htc().eid(Service::Log), Some(3));
    s.with_device(|m, cx| m.message(cx, E::Log, 3, b"ok", None));
    assert_eq!(c.poll(&s, &mut [0; FRAME]), Ok(Some(Rx::Log(b"ok"))));
    assert_eq!(
        c.send(&s, Service::Log, b"x"),
        Err(Error::Invalid(Invalid::Route))
    );
    assert_clean(&s);
}

#[test]
fn corrupt_credits_do_not_partially_apply() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, _| m.inject(Inject::NoCredit));
    c.send(&s, Service::Wmi, b"request").unwrap();
    let mut out = [0; FRAME];
    assert_eq!(c.poll(&s, &mut out), Ok(Some(Rx::Wmi(b"request"))));
    let h = htc::Header {
        eid: 2,
        flags: 2,
        payload_len: 12,
        ctrl0: 12,
        ctrl1: 0,
    };
    let mut malformed = h.encode().to_vec();
    malformed.extend_from_slice(&[1, 8, 0, 0, 2, 1, 0, 0, 2, 1, 0, 0]);
    s.with_device(|m, cx| m.deliver(cx, E::Event, &malformed));
    assert_eq!(c.poll(&s, &mut out), Err(Error::Device(Fault::Credits)));
    assert_eq!(c.htc().endpoint(2).unwrap().credits, 0);
    s.with_device(|m, cx| m.message(cx, E::Event, 2, &[], Some(2)));
    assert_eq!(c.poll(&s, &mut out), Ok(Some(Rx::Credits)));
    assert_eq!(c.htc().endpoint(2).unwrap().credits, 1);
}

#[test]
fn never_accept_unconnected_or_misrouted_traffic() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, cx| {
        m.message(cx, E::Event, 8, b"a", None);
        m.message(cx, E::Event, 1, b"b", None);
        m.deliver(cx, E::Event, &[1, 2, 3]);
    });
    let mut out = [0; FRAME];
    for _ in 0..2 {
        assert_eq!(c.poll(&s, &mut out), Err(Error::Device(Fault::Protocol)));
    }
    assert!(matches!(
        c.poll(&s, &mut out),
        Err(Error::Device(Fault::Htc(_)))
    ));
}

#[test]
fn failures_are_bounded() {
    for fault in [
        Inject::Silent,
        Inject::Lost,
        Inject::Reject(svc::WMI_CONTROL),
        Inject::Endpoint,
        Inject::Length,
    ] {
        let (s, mut c) = world();
        s.with_device(|m, _| m.inject(fault));
        c.configure(&s).unwrap();
        let e = s
            .run_within(us(500), c.start_htc(&s, &mut [0; FRAME]))
            .unwrap()
            .unwrap_err();
        assert_eq!(c.state(), State::Failed);
        assert_eq!(C::escalation(e), Escalation::Restart);
        match fault {
            Inject::Silent => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Ready,
                    ..
                }
            )),
            Inject::Lost => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Connect(svc::HTT_DATA_MSG),
                    ..
                }
            )),
            Inject::Reject(id) => assert_eq!(e, Error::Device(Fault::Connection(id, 1))),
            Inject::Endpoint => assert_eq!(e, Error::Device(Fault::Protocol)),
            Inject::Length => assert_eq!(e, Error::Device(Fault::Transfer(2, 65535))),
            _ => unreachable!(),
        }
        c.quiesce(&s).unwrap();
        c.after_reset(&s);
        assert_clean(&s);
    }
}

#[test]
fn irq_errors_and_removal() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, _| m.raise(E::Data, 0x19, 0x1e0));
    let h = c.irq_handle();
    let irq = h.take_irq(E::Data).unwrap();
    assert_eq!((irq.engine, irq.host, irq.misc), (E::Data, 0x19, 0x1e0));
    assert_eq!(h.take_irq(E::Data).unwrap().misc, 0);
    assert_eq!(c.on_irq(&s, irq), Escalation::Restart);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.fault(), Some(Fault::Engine(1, 0x1e0)));
    s.with_device(|m, _| m.vanish());
    assert_eq!(h.take_irq(E::Command), Err(Error::Gone));
    assert_eq!(c.quiesce(&s), Err(Error::Gone));
    c.after_reset(&s);
    assert_eq!(c.fault(), None);
    assert_eq!(C::escalation(Error::Gone), Escalation::Isolate);
}

#[test]
fn bad_or_aliased_storage_rejected_before_io() {
    let (s, _) = world();
    let mut b = alloc(&s, DEPTHS);
    b.indices = s.alloc(target::INDEX_BYTES - 1, 4);
    let result = Controller::new(s.mmio(), b, config());
    assert!(matches!(result, Err(Error::Invalid(Invalid::Memory))));
    let mut depths = DEPTHS;
    depths.0[0] = 3;
    assert!(matches!(
        alloc(&s, DEPTHS).validate(depths),
        Err(Error::Invalid(Invalid::Ring))
    ));
    let b = ath10k::ce::Buffers {
        pipes: core::array::from_fn(|_| {
            hw::dma::HostDma::new(vec![0u8; 8192 + 64], BusAddr(0x1000))
        }),
        indices: hw::dma::HostDma::new(vec![0; 48], BusAddr(0x2000)),
    };
    assert_eq!(b.validate(DEPTHS), Err(Error::Invalid(Invalid::Memory)));
    assert_eq!(s.records().len(), 0);
}

#[test]
fn refuse_live_engine() {
    let (s, mut c) = world();
    s.mmio().write(r::SR_SIZE, 4);
    s.with_device(|m, _| m.set(r::CURRENT_SRRI.offset, 1));
    assert_eq!(c.configure(&s), Err(Error::Device(Fault::Pending(0))));
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn ce3_staging_waits_for_target_credit_or_isolation() {
    for isolated in [false, true] {
        let s = sim::Sim::new(ath10k_model::Model::new(ModelConfig::default()), BASE);
        let b = alloc(&s, DEPTHS);
        let first = b.pipes[E::Command.index()]
            .bus_addr_at(usize::from(DEPTHS.entries(E::Command)) * 16 + 8);
        let mut c = Controller::new(s.mmio(), b, config()).unwrap();
        bring_up(&s, &mut c);
        if isolated {
            s.with_device(|m, _| m.inject(Inject::NoCredit));
        }
        c.send(&s, Service::Wmi, &[7; 4]).unwrap();
        assert_eq!(c.reclaim(&s, E::Command), Ok(1));
        let staged = || s.with_device(|_, cx| cx.read_u32_le(first));
        assert_eq!(staged(), 0x0707_0707);
        assert!(matches!(c.poll(&s, &mut [0; FRAME]), Ok(Some(Rx::Wmi(_)))));
        if isolated {
            assert_eq!(staged(), 0x0707_0707);
            s.with_device(|m, _| m.reset());
            c.after_reset(&s);
        }
        assert_eq!(staged(), 0);
        assert_clean(&s);
    }
}
