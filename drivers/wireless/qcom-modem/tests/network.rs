//! Network access, scan lifetime and subscription-specific operations.
mod common;
use common::{call, pair, step};
use proptest::prelude::*;
use qcom_modem::{
    Error, Invalid, Reply, State, Step,
    network::{Event, Scan},
};
use qcom_modem_model::{Network as Radio, Order};
use qmi::{
    Status,
    nas::{self, selection as sel, signal, subscription as sub, system},
    packed::Sequence,
    radio::{Empty, Method, Wide},
};

#[test]
fn registration_and_attachment_require_observations() {
    let (s, mut c, mut p) = pair::<Radio>();
    call(
        &s,
        &mut p,
        &mut c,
        nas::Register,
        nas::Indications {
            serving: Some(true),
            ..Default::default()
        },
    );
    let input = sel::Registration {
        action: sel::AUTOMATIC,
        target: None,
        duration: None,
        three: None,
    };
    call(&s, &mut p, &mut c, nas::RegisterNetwork, input);
    assert_eq!(c.device().serving(), None);
    assert_eq!(step(&s, &mut p, &mut c), Step::Notice);
    let serving = c.device().serving().unwrap();
    assert!(serving.registered());
    assert!(serving.uses(nas::LTE) && serving.uses(nas::NR));
    assert!(!serving.packet_service());
    p.order = Order::Early;
    call(
        &s,
        &mut p,
        &mut c,
        nas::Attach,
        sel::Attach { action: Some(1) },
    );
    assert!(c.device().serving().unwrap().packet_service());
    call(&s, &mut p, &mut c, nas::GetSystem, Empty);
    assert_eq!(c.device().services().lte.unwrap().status, 1);
}

#[test]
fn serving_response_race_and_rejection() {
    let (s, mut c, mut p) = pair::<Radio>();
    p.state_mut().registered = true;
    let change = p.state().update();
    p.state_mut().registered = false;
    p.post(nas::ServingChanged, change).unwrap();
    let result = call(&s, &mut p, &mut c, nas::GetServing, Empty);
    assert_eq!(result.status.registration, 0);
    assert!(c.device().serving().unwrap().registered());
    let rejection = nas::Rejection {
        radio: 8,
        domain: 2,
        cause: 5,
        network: None,
        group: None,
    };
    p.post(nas::Rejected, rejection).unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().rejection().unwrap().cause, 5);
    p.post(nas::ServingChanged, change).unwrap();
    step(&s, &mut p, &mut c);
    assert!(c.device().rejection().is_none());
}

#[test]
fn standby_binding_and_service_preferences() {
    let (s, mut c, mut p) = pair::<Radio>();
    call(
        &s,
        &mut p,
        &mut c,
        sub::Bind,
        sub::Binding { subscription: 1 },
    );
    assert_eq!(c.device().binding(), Some(1));
    call(
        &s,
        &mut p,
        &mut c,
        sub::SetStandby,
        sub::Preference {
            mode: Some(2),
            data: Some(0),
            voice: Some(1),
            ..Default::default()
        },
    );
    call(&s, &mut p, &mut c, sub::GetStandby, Empty);
    assert_eq!(c.device().standby().voice, Some(1));
    p.post(
        sub::RolesChanged,
        sub::Roles {
            priority: Some(1),
            active: Some(1),
            data: Some(false),
            voice: None,
        },
    )
    .unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().roles().priority, Some(true));
    call(&s, &mut p, &mut c, sub::GetIms, Empty);
    assert_eq!(c.device().ims().unwrap().services, 3);
    let ims = sub::Access {
        radio: 12,
        services: 1,
    };
    p.post(sub::ImsChanged, sub::ImsEvent { preference: ims })
        .unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().ims(), Some(ims));
    call(
        &s,
        &mut p,
        &mut c,
        sub::Bind,
        sub::Binding { subscription: 0 },
    );
    assert_eq!(c.device().ims(), None);
}

#[test]
fn direct_and_incremental_scans() {
    for order in [Order::Early, Order::Normal] {
        let (s, mut c, mut p) = pair::<Radio>();
        let list = call(&s, &mut p, &mut c, nas::Scan, sel::Scan::default());
        assert_eq!(list.listed.unwrap().0.len(), 1);
        assert_eq!(c.device().scan(), Scan::Finished(Some(0)));
        p.order = order;
        let mut seen = Vec::new();
        let mut record = |v: Event<'_>| {
            if let Event::Scan(data) = v {
                seen.push((data.status, data.entries.map_or(0, |e| e.0.len())));
            }
        };
        s.run(c.execute(
            &mut p,
            &s,
            nas::IncrementalScan,
            sel::Scan::default(),
            &mut record,
        ))
        .unwrap();
        if order == Order::Normal {
            assert!(matches!(c.device().scan(), Scan::Incremental(_)));
            assert_eq!(
                c.begin(&s, nas::Scan, sel::Scan::default()),
                Err(Error::Invalid(Invalid::State))
            );
            assert!(c.stop(&s).is_err());
        }
        s.run(c.drain(&mut p, &s, &mut record)).unwrap();
        assert_eq!(seen, [(sel::PARTIAL, 1), (sel::COMPLETE, 0)]);
        assert_eq!(c.device().scan(), Scan::Terminal(sel::COMPLETE));
        c.stop(&s).unwrap();
    }
}

#[test]
fn scan_cancellation_is_an_independent_transaction() {
    let (s, mut c, mut p) = pair::<Radio>();
    p.state_mut().hold_scan = true;
    let key = c.begin(&s, nas::Scan, sel::Scan::default()).unwrap();
    assert!(c.abort_scan(&mut p, &s).is_err());
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    assert_eq!(c.device().scan(), Scan::Direct(key));
    p.peer.busy = 1;
    assert_eq!(c.abort_scan(&mut p, &s), Ok(None));
    let side = c.abort_scan(&mut p, &s).unwrap().unwrap();
    assert_eq!(side.id, nas::Abort::ID);
    assert_ne!(key.transaction, side.transaction);
    let mut result = None;
    let response = s
        .run(c.finish(&mut p, &s, nas::Scan, &mut |event| {
            if let Event::Abort(status) = event {
                result = Some(status);
            }
        }))
        .unwrap();
    assert!(matches!(response,Reply::Rejected(f) if f.status.error==4));
    assert_eq!(result, Some(Status::OK));
    assert_eq!(c.device().scan(), Scan::Rejected(Status::failure(4)));
    assert_eq!(c.state(), State::Ready);
    assert_eq!(p.peer.history, [key, side]);
}

#[test]
fn control_timeout_and_scan_deadline_are_independent() {
    let (s, mut c, mut p) = pair::<Radio>();
    p.order = Order::Hold;
    call(
        &s,
        &mut p,
        &mut c,
        nas::IncrementalScan,
        sel::Scan::default(),
    );
    assert!(matches!(
        s.run(c.drain(&mut p, &s, &mut |_| {})),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(p.peer.history.len(), 1);
    p.release();
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(p.peer.history.len(), 1);
    assert_eq!(c.device().scan(), Scan::Terminal(0));
}

#[test]
fn partial_signal_reports_merge_per_radio() {
    let (s, mut c, mut p) = pair::<Radio>();
    let lte = signal::Lte {
        rssi: -92,
        rsrq: -12,
        rsrp: -93,
        snr: 120,
    };
    let nr = signal::Nr { rsrp: -88, snr: 75 };
    p.state_mut().signal.lte = Some(lte);
    call(&s, &mut p, &mut c, nas::GetSignal, Empty);
    p.post(
        nas::SignalChanged,
        signal::Info {
            nr: Some(nr),
            ..Default::default()
        },
    )
    .unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().signal().lte, Some(lte));
    assert_eq!(c.device().signal().nr, Some(nr));
    p.post(
        nas::SystemChanged,
        system::Update {
            tac_nr: Some([1, 2, 3]),
            ..Default::default()
        },
    )
    .unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().services().tac_nr, Some([1, 2, 3]));
}

#[test]
fn selected_network_validation_precedes_io() {
    let (s, mut c, p) = pair::<Radio>();
    let plmn = nas::Plmn { mcc: 1, mnc: 222 };
    let target = sel::Target {
        plmn,
        radio: nas::NR,
    };
    let request = sel::Registration {
        action: sel::MANUAL,
        target: Some(target),
        duration: None,
        three: Some(false),
    };
    assert!(c.begin(&s, nas::RegisterNetwork, request).is_err());
    let choices = [sel::Entry {
        plmn,
        technologies: 0x40,
    }];
    let preferred = sel::Preferences {
        preferred: Some(Wide(Sequence::new(&choices))),
        digits: Some(Sequence::new(&[])),
        clear: None,
    };
    assert!(c.begin(&s, nas::SetPreferred, preferred).is_err());
    let order = [nas::NR, nas::LTE, nas::NR];
    let invalid = sel::Set {
        priority: Some(Sequence::new(&order)),
        ..Default::default()
    };
    assert!(c.begin(&s, nas::SetSelection, invalid).is_err());
    assert!(c.pending().is_none());
    assert_eq!(p.peer.accesses, 0);
}
proptest! {
#[test]
fn public_network_digit_width(country in 0..1200u16,code in 0..1200u16,wide in any::<bool>()){
let (s,mut c,p)=pair::<Radio>();
let target=sel::Target{plmn:nas::Plmn{mcc:country,mnc:code},radio:8};
let req=sel::Registration{target:Some(target),action:sel::MANUAL,duration:None,three:Some(wide)};
prop_assert_eq!(c.begin(&s,nas::RegisterNetwork,req).is_ok(),country<1000&&code<1000&&(wide||code<100));
prop_assert_eq!(p.peer.accesses,0);
}
}

#[test]
fn legacy_and_nr_preferences_round_trip_through_the_service() {
    let (s, mut c, mut p) = pair::<Radio>();
    let technology = sel::Legacy {
        technologies: 0x21,
        duration: 1,
    };
    call(
        &s,
        &mut p,
        &mut c,
        nas::SetTechnology,
        sel::Technology {
            current: technology,
        },
    );
    assert_eq!(
        call(&s, &mut p, &mut c, nas::GetTechnology, Empty).active,
        technology
    );
    let home = call(&s, &mut p, &mut c, nas::GetHome, Empty).network.plmn;
    let entries = [sel::Entry {
        plmn: home,
        technologies: 0x42,
    }];
    let digits = [nas::Digits {
        plmn: home,
        three: false,
    }];
    let preferred = sel::Preferences {
        preferred: Some(Wide(Sequence::new(&entries))),
        digits: Some(Sequence::new(&digits)),
        clear: Some(true),
    };
    call(&s, &mut p, &mut c, nas::SetPreferred, preferred);
    let record = call(&s, &mut p, &mut c, nas::GetPreferred, Empty);
    assert_eq!(record.preferred.unwrap().0.iter().next(), Some(entries[0]));
    assert_eq!(record.digits.unwrap().iter().next(), Some(digits[0]));
    let mut standalone = [0; 64];
    standalone[63] = 0x80;
    let priority = [nas::NR, nas::LTE];
    let set = sel::Set {
        modes: Some(17),
        standalone: Some(standalone),
        priority: Some(Sequence::new(&priority)),
        selection: Some(sel::Choice {
            mode: 1,
            plmn: home,
        }),
        three: Some(false),
        ..Default::default()
    };
    call(&s, &mut p, &mut c, nas::SetSelection, set);
    call(
        &s,
        &mut p,
        &mut c,
        nas::SetSelection,
        sel::Set {
            domain: Some(1),
            ..Default::default()
        },
    );
    let result = call(&s, &mut p, &mut c, nas::GetSelection, Empty);
    assert_eq!(result.manual, Some(digits[0]));
    assert_eq!(result.domain, Some(1));
    assert!(sel::contains(&result.standalone.unwrap(), 512));
    assert_eq!(
        result.priority.unwrap().iter().collect::<Vec<_>>(),
        priority
    );
    assert_eq!(
        call(&s, &mut p, &mut c, sub::GetModes, Empty).primary,
        Some(17)
    );
}

#[test]
fn status_reads_and_threshold_selection_use_independent_messages() {
    let (s, mut c, mut p) = pair::<Radio>();
    let level = signal::Lte {
        rssi: -52,
        rsrq: -9,
        rsrp: -71,
        snr: 12,
    };
    p.state_mut().signal.lte = Some(level);
    p.state_mut().cell = Some(17);
    p.state_mut().drx = Some(4);
    p.state_mut().bands.push(signal::Band {
        radio: nas::LTE,
        band: 122,
        channel: 42,
    });
    call(
        &s,
        &mut p,
        &mut c,
        nas::SetSignal,
        signal::Thresholds {
            rssi: Some(Sequence::new(&[-95, -60])),
            ..Default::default()
        },
    );
    call(
        &s,
        &mut p,
        &mut c,
        nas::SetSignalV2,
        signal::ThresholdsV2 {
            cdma_rssi_delta: Some(4),
            ..Default::default()
        },
    );
    assert_eq!(p.state().thresholds.len(), 2);
    let strength = call(
        &s,
        &mut p,
        &mut c,
        nas::GetStrength,
        signal::Request { mask: None },
    );
    assert_eq!(strength.strength.value, level.rssi);
    assert_eq!(strength.rsrp, Some(level.rsrp));
    assert_eq!(
        call(&s, &mut p, &mut c, nas::GetBands, Empty)
            .bands
            .iter()
            .next()
            .unwrap()
            .channel,
        42
    );
    assert_eq!(
        call(&s, &mut p, &mut c, nas::GetCells, Empty).cell,
        Some(17)
    );
    assert_eq!(call(&s, &mut p, &mut c, nas::GetDrx, Empty).info, Some(4));
    assert_eq!(
        call(&s, &mut p, &mut c, nas::GetEndc, Empty).enabled,
        Some(false)
    );
    assert_eq!(
        call(&s, &mut p, &mut c, nas::GetOperator, Empty).operator,
        Some(&b"sample"[..])
    );
}

#[test]
fn ims_registration_reaches_subscription_service() {
    let (s, mut c, mut p) = pair::<Radio>();
    call(
        &s,
        &mut p,
        &mut c,
        sub::SetReporting,
        sub::Report { all: true },
    );
    let states = [
        sub::Registration {
            kind: 0,
            registered: false,
        },
        sub::Registration {
            kind: 1,
            registered: true,
        },
    ];
    call(
        &s,
        &mut p,
        &mut c,
        sub::UpdateIms,
        sub::Registrations {
            radio: 8,
            states: Sequence::new(&states),
        },
    );
    call(&s, &mut p, &mut c, sub::GetIms, Empty);
    assert_eq!(c.device().ims().unwrap().services, 2);
    assert!(p.state().all_names);
}
