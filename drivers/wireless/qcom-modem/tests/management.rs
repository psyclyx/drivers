//! Device management, publication boundaries and failure recovery.
mod common;
use common::{LIMITS, call, pair, step};
use hw::Kind;
use proptest::prelude::*;
use qcom_modem::{Controller, Error, Fault, Invalid, Management, Reply, State, Step, address};
use qcom_modem_model::{Management as Radio, Mode, Order};
use qmi::{
    Builder, Header, Status,
    dms::modem as d,
    radio::{Empty, Method},
};

#[test]
fn capability_power_and_identity_queries() {
    let (s, mut c, mut p) = pair::<Radio>();
    assert_eq!(address::<Management>(1, 3).unwrap().id, qmi::dms::SERVICE);
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.device().supports(8), None);
    let limits = call(&s, &mut p, &mut c, d::GetCapabilities, Empty).limits;
    assert_eq!(limits.interfaces.0, &[8, 12]);
    assert_eq!(c.device().supports(8), Some(true));
    assert_eq!(c.device().supports(255), Some(false));
    assert_eq!(
        call(&s, &mut p, &mut c, d::GetManufacturer, Empty).value,
        b"simulated"
    );
    let power = call(&s, &mut p, &mut c, d::GetPower, Empty).power;
    assert_eq!(c.device().report().power, Some(power));
    call(
        &s,
        &mut p,
        &mut c,
        d::SetTime,
        d::Clock {
            value: 42,
            reference: None,
        },
    );
    assert_eq!(call(&s, &mut p, &mut c, d::GetTime, Empty).user, Some(42));
    call(&s, &mut p, &mut c, d::Reset, Empty);
    assert_eq!(c.device().report().power, None);
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(c.begin(&s, d::GetCard, Empty).is_err());
    c.rebind(&s).unwrap();
    assert_eq!(c.state(), State::Attached);
}

#[test]
fn report_selection_and_event_delivery() {
    let (s, mut c, mut p) = pair::<Radio>();
    let select = d::Selection {
        mode: Some(true),
        power: Some(true),
        limits: Some(d::Levels { low: 8, high: 80 }),
        ..Default::default()
    };
    call(&s, &mut p, &mut c, d::Configure, select);
    p.order = Order::Early;
    let mut count = 0;
    let mut notify = |e| {
        if let qcom_modem::management::Event::Report(r) = e {
            assert_eq!(r.mode, Some(d::LOW_POWER));
            count += 1;
        }
    };
    s.run(c.execute(
        &mut p,
        &s,
        d::SetMode,
        d::Mode { mode: d::LOW_POWER },
        &mut notify,
    ))
    .unwrap();
    assert_eq!(count, 1);
    assert_eq!(c.device().report().mode, Some(d::LOW_POWER));
    let bad = d::Selection {
        limits: Some(d::Levels { low: 90, high: 70 }),
        ..Default::default()
    };
    assert_eq!(
        c.begin(&s, d::Configure, bad),
        Err(Error::Invalid(Invalid::Config))
    );
    assert!(c.pending().is_none());
    assert_eq!(p.peer.history.len(), 2);
}

#[test]
fn response_cannot_replace_a_newer_event() {
    let (s, mut c, mut p) = pair::<Radio>();
    p.post(
        d::Changed,
        d::Report {
            mode: Some(d::OFFLINE),
            card: Some(2),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(call(&s, &mut p, &mut c, d::GetMode, Empty).mode, d::ONLINE);
    assert_eq!(c.device().report().mode, Some(d::OFFLINE));
    assert_eq!(c.device().report().card, Some(2));
    p.peer.next = Mode::Reject(52);
    let reply = s
        .run(c.execute(&mut p, &s, d::SetMode, d::Mode { mode: 1 }, &mut |_| {}))
        .unwrap();
    assert!(matches!(reply,Reply::Rejected(f) if f.status.error==52));
    assert_eq!(p.state().mode, d::ONLINE);
    assert_eq!(c.device().report().mode, Some(d::OFFLINE));
}

#[test]
fn publication_and_secret_buffer_lifetime() {
    let (s, mut c, mut p) = pair::<Radio>();
    p.peer.busy = 1;
    c.begin(&s, d::SetMode, d::Mode { mode: 1 }).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Blocked);
    c.cancel_unsent(&s).unwrap();
    assert_eq!(p.peer.history.len(), 0);
    c.begin(&s, d::GetManufacturer, Empty).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    assert!(c.published());
    assert!(c.cancel_unsent(&s).is_err());
    assert!(c.stop(&s).is_err());
    assert_eq!(step(&s, &mut p, &mut c), Step::Reply);
    assert!(c.complete(&s, d::GetModel).is_err());
    assert_eq!(c.pending().unwrap().id, d::GetManufacturer::ID);
    c.complete(&s, d::GetManufacturer).unwrap();
    c.clear().unwrap();
    let (tx, rx) = c.into_buffers();
    assert!(tx.into_iter().all(|v| v == 0));
    assert!(rx.into_iter().all(|v| v == 0));
    let mut small = Controller::new(Management::default(), [0; 7], [0; 48], LIMITS).unwrap();
    assert_eq!(
        small.begin(&s, d::SetMode, d::Mode { mode: 3 }),
        Err(Error::Invalid(Invalid::Storage))
    );
}

#[test]
fn late_reply_after_timeout_resumes_without_publication() {
    let (s, mut c, mut p) = pair::<Radio>();
    p.peer.next = Mode::Stale;
    let result = s.run(c.execute(
        &mut p,
        &s,
        d::SetMode,
        d::Mode { mode: d::LOW_POWER },
        &mut |_| {},
    ));
    assert!(matches!(result, Err(Error::Timeout { .. })));
    let key = c.pending().unwrap();
    let mut wire = vec![0; 14];
    let n = d::SetMode.success(&mut wire, key, Empty).unwrap();
    wire.truncate(n);
    p.peer.incoming.push_back(wire);
    assert!(matches!(
        s.run(c.finish(&mut p, &s, d::SetMode, &mut |_| {})),
        Ok(Reply::Success(_))
    ));
    assert_eq!(p.peer.history, [key]);
    assert_eq!(c.device().report().mode, Some(d::LOW_POWER));
}

#[test]
fn malformed_notice_keeps_request_but_malformed_reply_requires_rebind() {
    let (s, mut c, mut p) = pair::<Radio>();
    let mut raw = vec![0; 40];
    let mut builder = Builder::new(&mut raw, Header::indication(1)).unwrap();
    builder.u32(0x14, 0).unwrap();
    let n = builder.finish().unwrap();
    raw.truncate(n);
    p.peer.incoming.push_back(raw);
    let key = c.begin(&s, d::GetMode, Empty).unwrap();
    assert!(matches!(
        s.run(c.finish(&mut p, &s, d::GetMode, &mut |_| {})),
        Err(Error::Device(Fault::Frame(_)))
    ));
    assert_eq!(c.pending(), Some(key));
    s.run(c.finish(&mut p, &s, d::GetMode, &mut |_| {}))
        .unwrap();
    p.peer.next = Mode::Drop;
    let key = c.begin(&s, d::GetMode, Empty).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    let mut wire = vec![0; 14];
    qmi::respond(&mut wire, key, Status::OK).unwrap();
    p.peer.incoming.push_back(wire);
    assert!(matches!(
        s.run(c.finish(&mut p, &s, d::GetMode, &mut |_| {})),
        Err(Error::Device(Fault::Frame(_)))
    ));
    assert_eq!(c.state(), State::Uncertain);
    assert!(c.rebind(&s).is_err());
    c.lost(&s);
    c.rebind(&s).unwrap();
    p.peer.fault = Some(Kind::Gone);
    assert!(matches!(
        s.run(c.execute(&mut p, &s, d::GetPower, Empty, &mut |_| {})),
        Err(Error::Gone)
    ));
    assert_eq!(c.state(), State::Failed);
}

proptest! {
#[test]
fn latest_status_fields_survive_partial_updates(mode in any::<u8>(),card in any::<u8>()){
let (s,mut c,mut p)=pair::<Radio>();
p.post(d::Changed,d::Report{mode:Some(mode),..Default::default()}).unwrap();
p.post(d::Changed,d::Report{card:Some(card),..Default::default()}).unwrap();
for _ in 0..2{prop_assert_eq!(step(&s,&mut p,&mut c),Step::Notice);}
prop_assert_eq!(c.device().report().mode,Some(mode));
prop_assert_eq!(c.device().report().card,Some(card));
}
}

#[test]
fn support_maps_reflect_the_typed_dispatch_table() {
    let (s, mut c, mut p) = pair::<Radio>();
    let methods = call(&s, &mut p, &mut c, d::GetSupported, Empty);
    assert_eq!(methods.supports(d::GetSupported::ID), Some(true));
    assert_eq!(methods.supports(d::GetIccid::ID), Some(true));
    assert_eq!(methods.supports(0xfe), Some(false));
    assert_eq!(
        call(&s, &mut p, &mut c, d::GetIccid, Empty).value,
        b"synthetic-card"
    );
    assert_eq!(
        call(&s, &mut p, &mut c, d::GetImsi, Empty).value,
        b"synthetic-subscriber"
    );
    assert_eq!(
        call(&s, &mut p, &mut c, d::GetNumber, Empty).value,
        b"synthetic-number"
    );
    let (s, mut c, mut p) = pair::<qcom_modem_model::Network>();
    let methods = call(&s, &mut p, &mut c, qmi::nas::GetSupported, Empty);
    assert_eq!(methods.supports(qmi::nas::GetEndc::ID), Some(true));
    assert_eq!(
        methods.supports(qmi::nas::subscription::SetReporting::ID),
        Some(true)
    );
}

#[test]
fn lease_change_discards_power_state_on_an_idle_drain() {
    let (s, mut c, mut p) = pair::<Radio>();
    let power = call(&s, &mut p, &mut c, d::GetPower, Empty).power;
    assert_eq!(c.device().report().power, Some(power));
    let mut next = ipc_model::Boot::new(pair::<Radio>().2, 5);
    next.port
        .post(
            d::Changed,
            d::Report {
                mode: Some(d::OFFLINE),
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(
        s.run(c.drain(&mut next, &s, &mut |_| panic!())),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.device().report().power, None);
    assert!(c.device().report().mode.is_none());
    assert_eq!(next.port.peer.accesses, 0);
    c.rebind(&s).unwrap();
    assert_eq!(c.step(&mut next, &s, &mut |_| {}), Ok(Step::Notice));
    assert_eq!(c.device().report().mode, Some(d::OFFLINE));
}

#[test]
fn lease_change_rejects_a_saved_power_reply() {
    use ipc::qmi::Interrupted;
    let (s, mut c, mut p) = pair::<Radio>();
    let key = c.begin(&s, d::GetPower, Empty).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    assert_eq!(step(&s, &mut p, &mut c), Step::Reply);
    let mut next = ipc_model::Boot::new(pair::<Radio>().2, 0);
    assert_eq!(c.step(&mut next, &s, &mut |_| panic!()), Err(Error::Gone));
    assert_eq!(c.interruption().primary, Some(Interrupted::Replied(key)));
    assert_eq!(next.port.peer.accesses, 0);
    assert_eq!(c.device().report().power, None);
    assert!(c.complete(&s, d::GetPower).is_err());
}

#[test]
fn lease_change_disallows_cached_status_and_preserves_the_unconsumed_command() {
    use ipc::qmi::Interrupted;
    let (s, mut c, mut p) = pair::<Radio>();
    let power = call(&s, &mut p, &mut c, d::GetPower, Empty).power;
    assert_eq!(c.checked(&p, &s).unwrap().report().power, Some(power));
    let key = c.begin(&s, d::GetMode, Empty).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    assert_eq!(step(&s, &mut p, &mut c), Step::Reply);
    let next = ipc_model::Boot::new(pair::<Radio>().2, 0);
    assert!(matches!(c.checked(&next, &s), Err(Error::Gone)));
    assert!(c.complete(&s, d::GetMode).is_err());
    assert_eq!(c.interruption().primary, Some(Interrupted::Replied(key)));
    assert_eq!(next.port.peer.accesses, 0);
    assert_eq!(c.device().report().power, None);
}
