//! IMS policy, service status and data context control over four services.
mod common;
use common::{call, client, host, pair, step};
use qcom_modem::{
    Contexts, Error, Fault, Reply, State, Step,
    ims::{ContextEvent, Event, RegistrationEvent},
};
use qcom_modem_model::{Contexts as Manager, Ims, Mode, Model, Order, Presence, Registration};
use qmi::{
    ims, imsa, imsdcm as dcm, imsp,
    radio::{Bind, Bound, Empty, Method, Octets},
};
fn activate(sequence: u32, instance: u32) -> dcm::Request<'static> {
    dcm::Request {
        connection: dcm::Connection {
            apn: Octets(b"sample"),
            kind: 0,
            radio: 1,
            family: dcm::IPV6,
            profile: 1,
        },
        sequence: Some(sequence),
        subscription: Some(1),
        slot: None,
        instance: Some(instance),
    }
}
fn notice(sequence: u32, instance: u32) -> dcm::Context<'static> {
    dcm::Context {
        id: 1,
        sequence: Some(sequence),
        instance: Some(instance),
        address: None,
    }
}

#[test]
fn policy_and_partial_service_writes_preserve_unrelated_fields() {
    let (s, mut c, mut p) = pair::<Ims>();
    call(
        &s,
        &mut p,
        &mut c,
        ims::BindSubscription,
        Bind { subscription: 3 },
    );
    assert_eq!(c.device().binding(), Some(3));
    let apns = ims::Apns([Octets(b"test"); 6]);
    let policy = ims::Policy {
        acs: Some(1),
        services: Some(1 << 63),
        apns: Some(apns),
        ..Default::default()
    };
    p.order = Order::Early;
    let mut got = false;
    s.run(c.execute(&mut p, &s, ims::SetPolicy, policy, &mut |event| {
        if let Event::Policy(v) = event {
            got = v.apns == Some(apns);
        }
    }))
    .unwrap();
    assert!(got);
    assert_eq!(c.device().policy().services, Some(1 << 63));
    let result = call(&s, &mut p, &mut c, ims::GetPolicy, Empty);
    assert!(result.apns == Some(apns));
    call(
        &s,
        &mut p,
        &mut c,
        ims::SetServices,
        ims::Settings {
            wifi: Some(true),
            mode: Some(2),
            ..Default::default()
        },
    );
    call(
        &s,
        &mut p,
        &mut c,
        ims::SetServices,
        ims::Settings {
            voice: Some(true),
            ..Default::default()
        },
    );
    call(&s, &mut p, &mut c, ims::GetServices, Empty);
    assert_eq!(
        c.device().settings(),
        ims::Settings {
            wifi: Some(true),
            mode: Some(2),
            voice: Some(true),
            ..Default::default()
        }
    );
    call(
        &s,
        &mut p,
        &mut c,
        ims::BindSubscription,
        Bind { subscription: 1 },
    );
    assert_eq!(c.device().settings(), ims::Settings::default());
}

#[test]
fn late_responses_merge_only_fields_untouched_by_notifications() {
    let (s, mut c, mut p) = pair::<Ims>();
    p.state_mut().policy.nv = Some(4);
    p.state_mut().policy.pco = Some(1);
    p.post(
        ims::PolicyChanged,
        ims::Policy {
            pco: Some(3),
            ..Default::default()
        },
    )
    .unwrap();
    call(&s, &mut p, &mut c, ims::GetPolicy, Empty);
    assert_eq!(c.device().policy().nv, Some(4));
    assert_eq!(c.device().policy().pco, Some(3));
    p.state_mut().settings.voice = Some(false);
    p.state_mut().settings.video = Some(false);
    p.post(
        ims::ServicesChanged,
        ims::Settings {
            video: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    p.post(
        ims::ServicesChanged,
        ims::Settings {
            registration: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    call(&s, &mut p, &mut c, ims::GetServices, Empty);
    let actual = c.device().settings();
    assert_eq!(actual.voice, Some(false));
    assert_eq!(actual.video, Some(true));
    assert_eq!(actual.registration, Some(true));
}

#[test]
fn setting_specific_failure_is_visible_and_keeps_cached_priorities() {
    let (s, mut c, mut p) = pair::<Ims>();
    p.state_mut().policy.isim = Some(2);
    call(&s, &mut p, &mut c, ims::GetPolicy, Empty);
    p.state_mut().error = Some(5);
    let error = call(
        &s,
        &mut p,
        &mut c,
        ims::SetPolicy,
        ims::Policy {
            isim: Some(3),
            ..Default::default()
        },
    );
    assert_eq!(error.error, Some(5));
    assert_eq!(c.device().error(), Some(5));
    assert_eq!(c.device().policy().isim, Some(2));
    assert_eq!(step(&s, &mut p, &mut c), Step::Idle);
}

#[test]
fn application_requires_registration_and_voice_availability() {
    let (s, mut c, mut p) = pair::<Registration>();
    call(
        &s,
        &mut p,
        &mut c,
        imsa::BindSubscription,
        Bound {
            subscription: Some(2),
        },
    );
    call(
        &s,
        &mut p,
        &mut c,
        imsa::Register,
        imsa::Indications {
            registration: Some(true),
            services: Some(true),
        },
    );
    assert_eq!(c.device().subscriptions().services, Some(true));
    assert_eq!(
        call(&s, &mut p, &mut c, imsa::GetSubscription, Empty).subscription,
        Some(2)
    );
    assert_eq!(c.device().voice_available(), None);
    p.state_mut().status.status = Some(0);
    p.post(
        imsa::RegistrationChanged,
        imsa::Update {
            status: Some(imsa::REGISTERED),
            technology: Some(0),
            ..Default::default()
        },
    )
    .unwrap();
    call(&s, &mut p, &mut c, imsa::GetRegistration, Empty);
    assert_eq!(c.device().status().status, Some(imsa::REGISTERED));
    assert_eq!(c.device().voice_available(), None);
    p.state_mut().services.voice = Some(0);
    p.state_mut().services.sms = Some(1);
    p.post(
        imsa::ServicesChanged,
        imsa::Services {
            voice: Some(imsa::AVAILABLE),
            voice_rat: Some(1),
            ..Default::default()
        },
    )
    .unwrap();
    call(&s, &mut p, &mut c, imsa::GetServices, Empty);
    assert_eq!(c.device().voice_available(), Some(true));
    assert_eq!(c.device().services().sms, Some(1));
    p.post(
        imsa::RegistrationChanged,
        imsa::Update {
            status: Some(3),
            error: Some(8),
            detail: Some(b"synthetic"),
            technology: None,
        },
    )
    .unwrap();
    let mut got = false;
    c.step(&mut p, &s, &mut |e| {
        if let RegistrationEvent::Registration(v) = e {
            got = v.detail == Some(&b"synthetic"[..]);
        }
    })
    .unwrap();
    assert!(got);
    assert_eq!(c.device().voice_available(), Some(false));
    assert_eq!(c.device().status().error, Some(8));
    c.lost(&s);
    assert_eq!(c.device().binding(), None);
    assert_eq!(c.device().voice_available(), None);
}

#[test]
fn presence_is_independent_of_registration() {
    let (s, mut c, mut p) = pair::<Presence>();
    p.state_mut().0 = Some(4);
    call(&s, &mut p, &mut c, imsp::GetPresence, Empty);
    assert_eq!(c.device().status(), Some(4));
    p.state_mut().0 = None;
    call(&s, &mut p, &mut c, imsp::GetPresence, Empty);
    assert_eq!(c.device().status(), None);
}

#[test]
fn early_address_remains_provisional_until_the_reply() {
    let (s, mut c, mut p) = pair::<Manager>();
    p.order = Order::Early;
    p.state_mut().address = Some(b"2001:db8::1".to_vec());
    p.state_mut().omit_identity = true;
    c.begin(&s, dcm::Activate, activate(99, 1)).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    let mut got = false;
    c.step(&mut p, &s, &mut |e| {
        if let ContextEvent::Activated(v) = e {
            got = v.address.unwrap().address.0 == b"2001:db8::1";
        }
    })
    .unwrap();
    assert!(got);
    assert!(c.device().pending().unwrap().notified);
    assert_eq!(c.device().active().count(), 0);
    s.run(c.finish(&mut p, &s, dcm::Activate, &mut |_| {}))
        .unwrap();
    let context = c.device().active().next().unwrap();
    assert_eq!(context.sequence, Some(99));
    assert_eq!(context.instance, Some(1));
    assert_eq!(context.id, 1);
    assert!(c.stop(&s).is_err());
    call(&s, &mut p, &mut c, dcm::Deactivate, context.close());
    assert_eq!(p.state().active.len(), 0);
    c.stop(&s).unwrap();
}

#[test]
fn same_identifier_has_independent_lifetimes_in_each_instance() {
    let s = host();
    let mut c = client(Contexts::<2>::default());
    let mut p = Model::<Manager>::default();
    for instance in [1, 2] {
        call(
            &s,
            &mut p,
            &mut c,
            dcm::Activate,
            activate(instance, instance),
        );
        assert!(c.device().pending().unwrap().accepted);
        s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    }
    assert!(c.begin(&s, dcm::Activate, activate(3, 1)).is_err());
    assert_eq!(
        c.device().active().map(|v| v.id).collect::<Vec<_>>(),
        [1, 1]
    );
    assert!(
        c.begin(
            &s,
            dcm::Deactivate,
            dcm::Close {
                id: 1,
                instance: None
            }
        )
        .is_err()
    );
    let first = c.device().active().next().unwrap();
    p.peer.next = Mode::Reject(qmi::code::NETWORK_NOT_READY);
    assert!(matches!(
        s.run(c.execute(&mut p, &s, dcm::Deactivate, first.close(), &mut |_| {})),
        Ok(Reply::Rejected(_))
    ));
    assert_eq!(c.device().active().count(), 2);
    call(&s, &mut p, &mut c, dcm::Deactivate, first.close());
    let other = c.device().active().next().unwrap();
    assert_ne!(first.instance, other.instance);
    call(&s, &mut p, &mut c, dcm::Deactivate, other.close());
    c.stop(&s).unwrap();
}

#[test]
fn activation_stale_and_invalid_indications_preserve_pending_state() {
    let (s, mut c, mut p) = pair::<Manager>();
    p.order = Order::Hold;
    call(&s, &mut p, &mut c, dcm::Activate, activate(51, 1));
    let waiting = c.device().pending();
    let mut stale = 0;
    for v in [
        notice(50, 1),
        notice(51, 2),
        dcm::Context {
            id: 8,
            ..notice(51, 1)
        },
    ] {
        p.post(dcm::Activated, v).unwrap();
        c.step(&mut p, &s, &mut |e| {
            if matches!(e, ContextEvent::Stale(_)) {
                stale += 1;
            }
        })
        .unwrap();
        assert_eq!(c.device().pending(), waiting);
    }
    assert_eq!(stale, 3);
    p.post(
        dcm::Activated,
        dcm::Context {
            address: Some(dcm::Address {
                family: dcm::IPV4,
                address: Octets(b"sample"),
            }),
            ..notice(51, 1)
        },
    )
    .unwrap();
    assert!(c.step(&mut p, &s, &mut |_| {}).is_err());
    assert_eq!(c.device().pending(), waiting);
    assert!(matches!(
        s.run(c.drain(&mut p, &s, &mut |_| {})),
        Err(Error::Timeout { .. })
    ));
    assert!(c.begin(&s, dcm::Activate, activate(52, 1)).is_err());
    p.release();
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(c.device().active().count(), 1);
    assert_eq!(p.peer.history.len(), 1);
    p.post(dcm::Activated, notice(51, 1)).unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().active().count(), 1);
    c.lost(&s);
    assert_eq!(c.device().active().count(), 0);
}

#[test]
fn contradictory_response_does_not_publish_the_wrong_context() {
    let (s, mut c, mut p) = pair::<Manager>();
    p.order = Order::Early;
    let key = c.begin(&s, dcm::Activate, activate(6, 1)).unwrap();
    step(&s, &mut p, &mut c);
    step(&s, &mut p, &mut c);
    let reply = p.peer.incoming.front_mut().unwrap();
    let n = dcm::Activate
        .success(
            reply,
            key,
            dcm::Pending {
                id: Some(8),
                sequence: Some(6),
                instance: Some(1),
            },
        )
        .unwrap();
    reply.truncate(n);
    assert!(matches!(
        s.run(c.finish(&mut p, &s, dcm::Activate, &mut |_| {})),
        Err(Error::Device(Fault::Conflict))
    ));
    assert_eq!(c.state(), State::Uncertain);
    assert_eq!(c.device().active().count(), 0);
}

#[test]
fn unpublished_activation_and_failed_submission_leave_no_active_context() {
    let (s, mut c, mut p) = pair::<Manager>();
    let mut bad = activate(1, 2);
    bad.connection.family = 8;
    assert!(c.begin(&s, dcm::Activate, bad).is_err());
    c.begin(&s, dcm::Activate, activate(1, 2)).unwrap();
    c.cancel_unsent(&s).unwrap();
    p.peer.next = Mode::Reject(qmi::code::INVALID_ID);
    assert!(matches!(
        s.run(c.execute(&mut p, &s, dcm::Activate, activate(2, 2), &mut |_| {})),
        Ok(Reply::Rejected(_))
    ));
    assert_eq!(c.device().pending(), None);
    assert_eq!(c.device().active().count(), 0);
    c.stop(&s).unwrap();
}
