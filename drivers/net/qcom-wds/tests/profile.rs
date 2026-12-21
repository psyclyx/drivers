//! Profile persistence, event subscription and counter selection.
mod common;
use common::{ignore, online, pair, world};
use qcom_wds::{Event, Reply, State};
use qmi::{
    packed::Sequence,
    radio::Empty,
    wds::{self, profile, runtime},
};

#[test]
fn profile_create_patch_select_and_remove() {
    let s = world();
    let (mut c, mut port) = pair();
    let settings = profile::Settings {
        name: Some(b"test"),
        apn: Some(b"sample"),
        pdp: Some(3),
        ..Default::default()
    };
    let input = profile::Create { key: 0, settings };
    let Reply::Success(key) = s
        .run(c.execute(&mut port, &s, wds::CreateProfile, input, &mut ignore))
        .unwrap()
    else {
        panic!()
    };
    let edit = profile::Edit {
        key: key.id,
        settings: profile::Settings {
            apn: Some(b"next"),
            ..Default::default()
        },
    };
    s.run(c.execute(&mut port, &s, wds::EditProfile, edit, &mut ignore))
        .unwrap();
    let Reply::Success(v) = s
        .run(c.execute(&mut port, &s, wds::GetProfile, key, &mut ignore))
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(v.name, Some(&b"test"[..]));
    assert_eq!(v.apn, Some(&b"next"[..]));
    assert_eq!(v.pdp, Some(3));
    let Reply::Success(list) = s
        .run(c.execute(
            &mut port,
            &s,
            wds::ListProfiles,
            profile::Filter::default(),
            &mut ignore,
        ))
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(list.entries.iter().next().unwrap().id, key.id);
    let selector = profile::Selector { kind: 0, family: 0 };
    let choice = profile::DefaultIndex {
        selection: profile::Selection {
            selector,
            index: key.id.index,
        },
    };
    s.run(c.execute(&mut port, &s, wds::SetDefaultIndex, choice, &mut ignore))
        .unwrap();
    let index = profile::DefaultKey { selector };
    let reply = s
        .run(c.execute(&mut port, &s, wds::GetDefaultIndex, index, &mut ignore))
        .unwrap();
    assert!(matches!(reply,Reply::Success(r) if r.index==key.id.index));
    let reply = s
        .run(c.execute(
            &mut port,
            &s,
            wds::GetDefaults,
            profile::Class { kind: 0 },
            &mut ignore,
        ))
        .unwrap();
    assert!(matches!(reply,Reply::Success(r) if r.apn==Some(&b"next"[..])));
    s.run(c.execute(&mut port, &s, wds::DeleteProfile, key, &mut ignore))
        .unwrap();
    let reply = s
        .run(c.execute(&mut port, &s, wds::GetProfile, key, &mut ignore))
        .unwrap();
    assert!(matches!(reply,Reply::Rejected(f) if f.status.error==10));
    assert_eq!(c.state(), State::Attached);
}
#[test]
fn attach_profile_selection_and_notice() {
    let s = world();
    let (mut c, mut port) = pair();
    let input = profile::SetAttach {
        profiles: Sequence::new(&[4, 7]),
        action: Some(1),
    };
    s.run(c.execute(&mut port, &s, wds::SetAttachList, input, &mut ignore))
        .unwrap();
    let mut attach = None;
    port.post(wds::AttachDone, profile::Attached { result: 2 })
        .unwrap();
    let reply = s
        .run(
            c.execute(&mut port, &s, wds::GetAttachList, Empty, &mut |event| {
                if let Event::Attach(v) = event {
                    attach = Some(v.result);
                }
            }),
        )
        .unwrap();
    assert_eq!(attach, Some(2));
    assert!(matches!(reply,Reply::Success(v) if v.current.unwrap().iter().eq([4,7])));
    let ids = [profile::Id { kind: 0, index: 7 }];
    let watch = profile::Watch {
        profiles: Some(Sequence::new(&ids)),
    };
    s.run(c.execute(&mut port, &s, wds::WatchProfiles, watch, &mut ignore))
        .unwrap();
    assert_eq!(port.service.profiles.watch, ids);
}
#[test]
fn selected_reports_and_counter_reset() {
    let s = world();
    let (mut c, mut port) = online(&s);
    let options = wds::Indications {
        settings: Some(true),
        profiles: Some(true),
    };
    s.run(c.execute(&mut port, &s, wds::Register, options, &mut ignore))
        .unwrap();
    assert_eq!(port.service.indications.settings, Some(true));
    let selection = wds::events::Selection {
        dormancy: Some(true),
        bearer: Some(true),
        ..Default::default()
    };
    s.run(c.execute(&mut port, &s, wds::Configure, selection, &mut ignore))
        .unwrap();
    assert_eq!(port.service.events.bearer, Some(true));
    let report = wds::events::Report {
        tx_bytes: Some(1 << 33),
        dormancy: Some(1),
        ..Default::default()
    };
    port.post(wds::Event, report).unwrap();
    port.service.counters.rx_packets = Some(43);
    let mut sent = None;
    let counters = runtime::Counters {
        mask: runtime::ALL_COUNTERS,
    };
    let reply = s
        .run(
            c.execute(&mut port, &s, wds::GetStatistics, counters, &mut |event| {
                if let Event::Report(v) = event {
                    sent = v.tx_bytes;
                }
            }),
        )
        .unwrap();
    assert_eq!(sent, Some(1 << 33));
    assert!(matches!(reply,Reply::Success(v) if v.rx_packets==Some(43)));
    s.run(c.execute(&mut port, &s, wds::ResetStatistics, Empty, &mut ignore))
        .unwrap();
    assert_eq!(port.service.counters.rx_packets, None);
    s.run(c.execute(&mut port, &s, wds::Dormant, Empty, &mut ignore))
        .unwrap();
    assert_eq!(port.service.dormancy, 1);
    s.run(c.execute(&mut port, &s, wds::Active, Empty, &mut ignore))
        .unwrap();
    assert_eq!(port.service.dormancy, 2);
}
#[test]
fn command_list_and_reset() {
    let s = world();
    let (mut c, mut port) = pair();
    s.run(c.configure(&mut port, &s, &mut ignore)).unwrap();
    let reply = s
        .run(c.execute(&mut port, &s, wds::GetSupported, Empty, &mut ignore))
        .unwrap();
    assert!(matches!(reply,Reply::Success(v) if v.supports(0xa2)==Some(true)));
    s.run(c.execute(&mut port, &s, wds::Reset, Empty, &mut ignore))
        .unwrap();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(port.service.family, None);
    s.run(c.configure(&mut port, &s, &mut ignore)).unwrap();
    assert_eq!(c.state(), State::Ready);
}
