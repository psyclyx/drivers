//! End-to-end negotiation, failure handling and cancellation.
use charger::{
    Error, Fault, Invalid, Mode, Point, Source, Unsupported, Wait,
    pd::{Arbitration, Event, Interrupt, Port, Pps, Report, State, Tx},
};
use charger_model::{ADVERTISEMENT, Model, Partner, Reaction, config, frame};
use hw::{
    Bound,
    time::{ms, s, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};
use usb_pd::{
    Completion, Message, Reset, Revision,
    caps::Caps,
    control, data,
    power::{Draw, Request},
    status,
};

fn world() -> (Sim<FlatRegs>, Port, Model) {
    let hal = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut phy = Model::source(Partner::default());
    let mut p = Port::new(config()).unwrap();
    hal.run(
        p.worker(&mut phy, &mut (), &hal)
            .attach(false, false, false),
    )
    .unwrap();
    hal.run(p.worker(&mut phy, &mut (), &hal).discover(false))
        .unwrap();
    (hal, p, phy)
}
const PPS: Point = Point {
    uv: 9_000_000,
    ua: 1_800_000,
};
fn negotiated() -> (Sim<FlatRegs>, Port, Model, Request) {
    let (h, mut p, mut phy) = world();
    let r = p.best_fixed(20_000_000).unwrap();
    let c = h.run(p.worker(&mut phy, &mut (), &h).request(r)).unwrap();
    assert_eq!(
        c.point(),
        Some(Point {
            uv: 9_000_000,
            ua: 2_000_000
        })
    );
    assert!(r.mismatch);
    (h, p, phy, r)
}

#[test]
fn negotiate_program_refresh_and_fallback() {
    let (h, mut p, mut phy, fixed) = negotiated();
    assert_eq!(phy.partner.as_ref().unwrap().granted, Some(fixed));
    assert_eq!(p.refresh_at(), None);
    assert_eq!(phy.arbitration, []);
    let mut src = Pps::new(&mut p, &mut phy, 3, fixed).unwrap();
    assert_eq!(
        h.run(src.set(&mut (), &h, Mode::Programmable(PPS))),
        Ok(PPS)
    );
    for _ in 0..10 {
        h.advance(s(9));
        assert_eq!(h.run(src.check(&mut (), &h)), Ok(PPS));
    }
    let point = h.run(src.set(&mut (), &h, Mode::Fixed)).unwrap();
    assert_eq!(point.ua, 2_000_000);
    assert_eq!(p.refresh_at(), None);
    assert_eq!(phy.arbitration, [Arbitration::Sink; 12]);
    for (i, tx) in phy.sent.into_iter().enumerate() {
        let Tx::Message(f) = tx else {
            panic!("unexpected signal")
        };
        assert_eq!(usize::from(f.message.header().id), i % 8);
    }
}
#[test]
fn limited_apdo_needs_pdp_and_grid() {
    let (h, mut p, mut phy) = world();
    let mut words = ADVERTISEMENT;
    words[2] |= 1 << 27;
    let peer = phy.partner.as_mut().unwrap();
    peer.caps = Caps::new(&words).unwrap();
    peer.watts = 18;
    h.run(p.worker(&mut phy, &mut (), &h).discover(true))
        .unwrap();
    assert_eq!(p.envelope(3), Err(Error::Unsupported(Unsupported::Power)));
    let m = h
        .run(
            p.worker(&mut phy, &mut (), &h)
                .query(control::GET_SOURCE_CAP_EXT),
        )
        .unwrap();
    assert_eq!(status::Source::parse(&m).unwrap().watts, 18);
    assert_eq!(p.envelope(3).unwrap().limits.max_uw, 18_000_000);
    assert!(p.programmable(3, PPS).is_ok());
    for point in [
        Point {
            ua: 2_050_000,
            ..PPS
        },
        Point {
            uv: PPS.uv + 1,
            ..PPS
        },
        Point {
            ua: PPS.ua + 1,
            ..PPS
        },
    ] {
        assert_eq!(
            p.programmable(3, point),
            Err(Error::Invalid(Invalid::Limits))
        );
    }
    let mut r = p.programmable(3, PPS).unwrap();
    r.draw = Draw::Pps(9000, 2050);
    assert_eq!(p.validate(r), Err(Error::Invalid(Invalid::Limits)));
}
#[test]
fn lower_revision_disables_pps_and_arbitration() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Port::new(config()).unwrap();
    let mut source = Partner::default();
    source.roles.revision = Revision::R2;
    let mut phy = Model::source(source);
    h.run(p.worker(&mut phy, &mut (), &h).attach(false, false, false))
        .unwrap();
    let event = h.run(p.worker(&mut phy, &mut (), &h).poll()).unwrap();
    assert!(matches!(event, Some(Event::Offers(_))));
    assert_eq!(p.roles().revision, Revision::R2);
    assert_eq!(phy.roles.len(), 2);
    let r = p.best_fixed(0).unwrap();
    for _ in 0..2 {
        h.run(p.worker(&mut phy, &mut (), &h).request(r)).unwrap();
    }
    assert!(p.programmable(3, PPS).is_err());
    assert_eq!(phy.arbitration, []);
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).query(control::GET_STATUS)),
        Err(Error::Unsupported(Unsupported::Revision))
    );
}
#[test]
fn wait_and_reject_preserve_old_agreement() {
    let (h, mut p, mut phy, fixed) = negotiated();
    let r = p.programmable(3, PPS).unwrap();
    phy.partner.as_mut().unwrap().script.extend([
        Reaction::Wait,
        Reaction::Reject,
        Reaction::Grant,
    ]);
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).request(r)),
        Err(Error::Device(Fault::Wait))
    );
    let n = phy.sent.len();
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).request(r)),
        Err(Error::Invalid(Invalid::Retry))
    );
    assert_eq!(phy.sent.len(), n);
    h.advance_to(p.retry_at());
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).request(r)),
        Err(Error::Device(Fault::Reject))
    );
    assert_eq!(p.contract(h.now()).unwrap().request, fixed);
    h.run(p.worker(&mut phy, &mut (), &h).request(r)).unwrap();
    assert_eq!(p.refresh_at(), Some(h.now() + s(9)));
    h.advance(s(10));
    assert_eq!(p.contract(h.now()), None);
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).maintain()),
        Err(Error::Device(Fault::Expired))
    );
    assert_eq!(p.state(), State::Failed);
}
#[test]
fn timeout_requires_recovery_and_reset() {
    for (reaction, label) in [
        (Reaction::Stall, Wait::Power),
        (Reaction::Silence, Wait::Response),
    ] {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut cfg = config();
        cfg.timeouts.source = us(50);
        cfg.timeouts.power = Bound::new(ms(2), us(200));
        cfg.timeouts.response = Bound::new(ms(1), us(200));
        let mut p = Port::new(cfg).unwrap();
        let mut phy = Model::source(Partner::default());
        phy.partner.as_mut().unwrap().script.push_back(reaction);
        h.run(p.worker(&mut phy, &mut (), &h).attach(false, false, false))
            .unwrap();
        h.run(p.worker(&mut phy, &mut (), &h).discover(false))
            .unwrap();
        let r = p.best_fixed(0).unwrap();
        let out = h
            .run_within(ms(4), p.worker(&mut phy, &mut (), &h).request(r))
            .unwrap();
        assert!(matches!(out,Err(Error::Timeout{waiting_for,..}) if waiting_for==label));
        assert_eq!(p.state(), State::Failed);
        assert_eq!(p.contract(h.now()), None);
        h.run(p.worker(&mut phy, &mut (), &h).reset(Reset::Hard))
            .unwrap();
        assert_eq!(p.state(), State::Reset);
        assert_eq!(p.offers(), None);
        h.run(p.worker(&mut phy, &mut (), &h).attach(false, false, false))
            .unwrap();
        assert_eq!(p.state(), State::Ready);
    }
}
#[test]
fn cancellation_after_accept_hides_previous_contract() {
    let (h, mut p, mut phy, r) = negotiated();
    phy.partner
        .as_mut()
        .unwrap()
        .script
        .push_back(Reaction::Stall);
    assert!(
        h.run_within(us(300), p.worker(&mut phy, &mut (), &h).request(r))
            .is_none()
    );
    assert_eq!(p.state(), State::Busy);
    assert_eq!(p.contract(h.now()), None);
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).poll()),
        Err(Error::Invalid(Invalid::State))
    );
    h.run(p.worker(&mut phy, &mut (), &h).reset(Reset::Hard))
        .unwrap();
    assert_eq!(p.state(), State::Reset);
}
#[test]
fn simultaneous_status_duplicate_and_collision() {
    let (h, mut p, mut phy, fixed) = negotiated();
    let peer = phy.partner.as_mut().unwrap();
    let header = peer.header(data::ALERT);
    let alert = frame(Message::data(header, &[1 << 26]).unwrap());
    phy.simultaneous(Completion::Discarded, Some(alert));
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).request(fixed)),
        Err(Error::Device(Fault::Discard))
    );
    assert!(p.pending());
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).request(fixed)),
        Err(Error::Invalid(Invalid::Pending))
    );
    assert!(
        matches!(h.run(p.worker(&mut phy,&mut (),&h).poll()),Ok(Some(Event::Alert(a))) if a.fault())
    );
    phy.inject(alert);
    assert_eq!(h.run(p.worker(&mut phy, &mut (), &h).poll()), Ok(None));
    phy.simultaneous(Completion::Failed, None);
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).request(fixed)),
        Err(Error::Device(Fault::Failed))
    );
    h.run(p.worker(&mut phy, &mut (), &h).request(fixed))
        .unwrap();
    assert_eq!(phy.sent[1], phy.sent[2]);
    assert_eq!(phy.sent[2], phy.sent[3]);
}
#[test]
fn arbitration_and_asynchronous_events() {
    let (h, mut p, mut phy, fixed) = negotiated();
    phy.defer = 2;
    let start = h.now();
    let m = h
        .run(
            p.worker(&mut phy, &mut (), &h)
                .query(control::GET_PPS_STATUS),
        )
        .unwrap();
    assert!(h.now().since(start) >= us(200));
    assert_eq!(status::Pps::parse(&m).unwrap().ma(), Some(1800));
    phy.partner.as_mut().unwrap().control(control::GET_SINK_CAP);
    phy.defer = 1;
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).request(fixed)),
        Err(Error::Device(Fault::Preempted))
    );
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).poll()),
        Ok(Some(Event::Responded(control::GET_SINK_CAP)))
    );
    let Some(Tx::Message(f)) = phy.sent.last() else {
        panic!("no sink caps")
    };
    assert_eq!(f.message.count(), 3);
    assert_eq!(f.message.header().kind, data::SINK_CAP);
    phy.partner.as_mut().unwrap().advertise();
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).maintain()),
        Err(Error::Device(Fault::Preempted))
    );
    assert!(matches!(
        h.run(p.worker(&mut phy, &mut (), &h).poll()),
        Ok(Some(Event::Offers(_)))
    ));
    assert!(!p.pending());
}
#[test]
fn soft_reset_retains_power_and_resynchronizes() {
    let (h, mut p, mut phy, r) = negotiated();
    h.run(p.worker(&mut phy, &mut (), &h).soft_reset()).unwrap();
    assert_eq!(p.contract(h.now()).unwrap().request, r);
    h.run(p.worker(&mut phy, &mut (), &h).request(r)).unwrap();
    let Tx::Message(f) = phy.sent[2] else {
        panic!("packet")
    };
    assert_eq!(f.message.header().id, 1);
    phy.partner.as_mut().unwrap().control(control::SOFT_RESET);
    h.run(p.worker(&mut phy, &mut (), &h).poll()).unwrap();
    let Tx::Message(f) = phy.sent[3] else {
        panic!("packet")
    };
    assert!(f.message.is_control(control::ACCEPT));
    assert_eq!(f.message.header().id, 0);
}
#[test]
fn faults_preempt_transmit_status() {
    for (interrupt, state) in [
        (Interrupt::Hard, State::Reset),
        (Interrupt::Loss, State::Failed),
        (Interrupt::Detach, State::Detached),
    ] {
        let (h, mut p, mut phy, r) = negotiated();
        phy.completions.push_back(Report {
            tx: Some(Completion::Sent),
            interrupt: Some(interrupt),
            rx: None,
        });
        assert!(h.run(p.worker(&mut phy, &mut (), &h).request(r)).is_err());
        assert_eq!(p.state(), state);
        assert_eq!(p.contract(h.now()), None);
    }
}
#[test]
fn invalid_supply_and_timers() {
    let mut cfg = config();
    cfg.limits.max_ua = 2_000_000;
    assert!(matches!(
        Port::new(cfg),
        Err(Error::Invalid(Invalid::Limits))
    ));
    cfg.source = None;
    assert!(Port::new(cfg).is_ok());
    cfg.timeouts.refresh = cfg.timeouts.expiry;
    assert!(Port::new(cfg).is_err());
    cfg.timeouts.refresh = s(5);
    cfg.timeouts.expiry = s(11);
    assert!(Port::new(cfg).is_err());
}
fn exercise(remove: Option<usize>) -> (usize, charger::Result<()>, State) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::source(Partner::default());
    phy.remove_at = remove;
    let out = h
        .run_within(ms(5), async {
            p.worker(&mut phy, &mut (), &h)
                .attach(false, false, false)
                .await?;
            p.worker(&mut phy, &mut (), &h).discover(false).await?;
            let req = p.best_fixed(0)?;
            p.worker(&mut phy, &mut (), &h).request(req).await?;
            let mut supply = Pps::new(&mut p, &mut phy, 3, req)?;
            supply.set(&mut (), &h, Mode::Programmable(PPS)).await?;
            supply.check(&mut (), &h).await?;
            supply.set(&mut (), &h, Mode::Fixed).await?;
            Ok(())
        })
        .unwrap();
    (phy.accesses, out, p.state())
}
#[test]
fn surprise_removal_at_every_phy_access() {
    let (count, result, _) = exercise(None);
    result.unwrap();
    println!("PHY operations {count}");
    assert!(count >= 12);
    for i in 1..=count {
        let (n, result, state) = exercise(Some(i));
        assert_eq!((n, result, state), (i, Err(Error::Gone), State::Failed));
    }
}
