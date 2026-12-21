//! Host-managed roaming, threshold reports and history.
use super::{Error, Event, Fault, Inject, Invalid, Owner, PEER, R, STA, primary};
use ath10k::{
    Rx, Unsupported, Wait,
    htt::Format,
    wmi::roam::{
        Adjustment, Btm, Cache, Filter, Mode, Monitor, Neighbor, Operation as Op, Period, Plan,
        Profile, Security, Threshold,
    },
};
use ath10k_model::ModelConfig;
use eth::MacAddr;
use proptest::prelude::*;
use qca_fw::wmi::Writer;

fn owner() -> Owner {
    Owner::with(ModelConfig {
        roaming: true,
        ..ModelConfig::firmware()
    })
    .join()
}
fn plan(mode: Mode) -> R<'static> {
    R::Roam(
        1,
        Op::Plan(Plan {
            confirm: true,
            ..Plan::passive(mode)
        }),
    )
}
fn filter() -> Filter<'static> {
    Filter {
        avoid: &[MacAddr([2, 7, 7, 7, 7, 7])],
        allow: &[b"test", b"other"],
        prefer: &[(PEER.mac, 66)],
        delta: 7,
    }
}
fn profile() -> Profile<'static> {
    Profile {
        ssid: b"test",
        security: Some(Security {
            method: 11,
            unicast: 4,
            multicast: 4,
            management: 6,
            h2e: false,
        }),
        improvement: 7,
        background: 8,
        minimum: 12,
    }
}
fn threshold() -> Threshold {
    Threshold {
        low: 17,
        difference: 4,
        high_count: 2,
        high_delta: 6,
        high_limit: 65,
        offset_5g: -3,
        adjustments: [
            Adjustment {
                level: 30,
                slope: 4,
                maximum: 15,
            },
            Adjustment {
                level: 20,
                slope: 1,
                maximum: 8,
            },
        ],
        good: 27,
        early: [15, 22],
        dense: (1, 3, false, 50),
        background: (12, 3, 0),
        data: (3, 16, 250),
    }
}
#[test]
fn associated_scan_policy_and_lifecycle() {
    let mut t = owner();
    t.command(R::Roam(1, Op::Threshold(threshold())));
    t.command(R::Roam(1, Op::Delta(5, 3, 500)));
    t.command(R::Roam(
        1,
        Op::Period(Period {
            interval: 7500,
            age: 22500,
            inactive: 3000,
            packets: 4,
            quiet: 15000,
            full: 45000,
            partial: 10,
        }),
    ));
    t.command(R::Roam(1, Op::Profile(profile())));
    t.command(R::Roam(1, Op::Filter(filter())));
    t.command(R::Roam(1, Op::Channels(Cache::Static, &[primary()])));
    t.command(plan(Mode::Both));
    assert_eq!(t.mlme.port(1).unwrap().roaming, Mode::Both);
    t.s.with_device(|m, _| {
        let r = &m.radio().ports[&1].roaming;
        assert_eq!((r.threshold, r.period, r.mode), (17, 7500, 3));
        assert_eq!(r.ssid, b"test");
        assert_eq!(r.channels, [5180]);
        assert_eq!(r.filter, [1, 2, 1]);
    });
    assert!(t.issue(R::Down(1)).is_err());
    t.command(R::Roam(1, Op::Abort));
    t.command(plan(Mode::Off));
    assert!(t.issue(R::Roam(1, Op::Abort)).is_err());
    t.command(R::Down(1));
}
#[test]
fn unadvertised_and_disconnected_requests_never_publish() {
    let mut t = Owner::station();
    assert_eq!(
        t.issue(plan(Mode::Both)),
        Err(Error::Unsupported(Unsupported::Service(2)))
    );
    assert_eq!(
        t.issue(R::Roam(1, Op::Request(b"x"))),
        Err(Error::Unsupported(Unsupported::Service(148)))
    );
    let mut t = Owner::new();
    t.command(R::Create(STA));
    assert_eq!(
        t.issue(plan(Mode::Both)),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn rejection_and_cancellation_require_matching_confirmations() {
    let mut t = owner();
    t.command(plan(Mode::Both));
    t.fault(Inject::Status(7));
    assert_eq!(
        t.issue(plan(Mode::Off)),
        Err(Error::Device(Fault::Rejected(0xb001, 5)))
    );
    t.fault(Inject::DropEvent(0xb001));
    assert!(matches!(
        t.issue(plan(Mode::Off)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(t.mlme.pending(), Some(Wait::Wmi(0xb001)));
    t.event(0xb001, 48, &[1, 1, 18, 8, 1]);
    t.poll().unwrap();
    assert_eq!(t.mlme.port(1).unwrap().roaming, Mode::Both);
    t.event(0xb001, 48, &[1, 7, 0, 4]);
    t.poll().unwrap();
    assert_eq!(t.mlme.pending(), None);
    assert_eq!(t.mlme.port(1).unwrap().roaming, Mode::Off);
}
#[test]
fn solicited_channel_report_and_split_candidate_columns() {
    let mut t = owner();
    t.command(R::Roam(1, Op::Profile(profile())));
    t.command(R::Roam(1, Op::Channels(Cache::Dynamic, &[primary()])));
    let mut count = 0;
    for operation in [Op::Current, Op::Statistics] {
        t.s.run(t.mlme.issue(
            &mut t.c,
            &t.s,
            R::Roam(1, operation),
            &mut t.memory.workspace(),
            |rx| {
                if let Rx::Wmi(bytes) = rx {
                    match Event::parse(bytes)? {
                        Event::RoamChannels(c) => {
                            assert!(c.response);
                            assert_eq!(c.ssid, b"test");
                            assert!(c.frequencies().eq([5180]));
                            count += 1;
                        }
                        Event::RoamHistory(hist) => {
                            let mut scans = hist.scans();
                            assert_eq!(scans.len(), 2);
                            let a = scans.next().unwrap();
                            assert_eq!(
                                (a.client, a.timestamp, a.old),
                                (Some(3), Some(20), Some(PEER.mac))
                            );
                            assert!(a.frequencies().eq([2412]));
                            assert_eq!(a.candidates().next().unwrap().score, Some(11));
                            let b = scans.next().unwrap();
                            assert_eq!(b.timestamp, Some((1u64 << 32) + 40));
                            assert!(b.frequencies().eq([5180, 5200]));
                            assert_eq!(b.trigger, Some([2, 9]));
                            let c = b.candidates().nth(1).unwrap();
                            assert_eq!(
                                (c.score, c.frequency, c.signal),
                                (Some(33), Some(5200), Some(37))
                            );
                            count += 1;
                        }
                        _ => {}
                    }
                }
                Ok(())
            },
        ))
        .unwrap();
    }
    assert_eq!(count, 2);
    t.command(R::Roam(1, Op::Channels(Cache::Dynamic, &[])));
    t.command(R::Roam(1, Op::Current));
}
#[test]
fn unsolicited_disconnect_does_not_match_channel_request() {
    let mut t = owner();
    t.fault(Inject::DropEvent(0xb00a));
    assert!(matches!(
        t.issue(R::Roam(1, Op::Current)),
        Err(Error::Timeout { .. })
    ));
    for solicited in [false, true] {
        let mut b = [0; 96];
        let mut w = Writer::command(&mut b, 0xb00a).unwrap();
        let mut head = [0; 11];
        head[0] = 1;
        head[10] = u32::from(solicited);
        w.words(871, &head).unwrap();
        w.words(16, &[]).unwrap();
        let n = w.finish();
        t.s.with_device(|m, cx| m.event(cx, &b[..n]));
        t.poll().unwrap();
        assert_eq!(t.mlme.pending().is_none(), solicited);
    }
}
#[test]
fn neighbors_btm_and_threshold_crossings() {
    let mut t = owner();
    t.command(R::Roam(
        1,
        Op::Neighbor(Some(Neighbor {
            ssid: b"test",
            delay: Some(17),
            offset: None,
            misses: Some(1),
            errors: None,
            cache: Some(30),
            cap: Some(2),
        })),
    ));
    t.command(R::Roam(1, Op::Request(b"")));
    t.command(R::Roam(
        1,
        Op::Transition(Btm {
            flags: 1,
            timeout: 1000,
            attempts: 3,
            hold: 30,
            disassociate: 15,
            triggers: 0,
            minimum: 0,
        }),
    ));
    t.s.with_device(|m, _| {
        let r = &m.radio().ports[&1].roaming;
        assert!(r.neighbors);
        assert_eq!((r.btm, r.requests), (1, 1));
    });
    t.command(R::Roam(1, Op::Neighbor(None)));
    t.command(R::Roam(
        1,
        Op::Monitor(Monitor {
            token: 41,
            low: &[22, 17, 12],
            high: &[35, 55],
            hysteresis: [2, 3],
            interval: 1,
            count: 2,
        }),
    ));
    t.poll().unwrap();
    for (level, mask) in [(15, 3), (27, 0), (58, 24)] {
        t.s.with_device(|m, cx| assert_eq!(m.sample_signal(cx, 1, level), mask != 0));
        if mask != 0 {
            let Event::Breach(b) = t.report() else {
                panic!()
            };
            assert_eq!(
                (b.vdev, b.bssid, b.token, b.mask, b.signal),
                (1, PEER.mac, 41, mask, level)
            );
        }
    }
}
#[test]
fn invalid_scan_inputs() {
    let mon = Monitor {
        token: 0,
        low: &[1, 2],
        high: &[],
        hysteresis: [0; 2],
        interval: 0,
        count: 0,
    };
    for op in [
        Op::Monitor(mon),
        Op::Monitor(Monitor {
            low: &[8],
            high: &[8],
            ..mon
        }),
        Op::Threshold(Threshold {
            early: [55, 0],
            ..threshold()
        }),
        Op::Filter(Filter {
            avoid: &[PEER.mac],
            ..filter()
        }),
        Op::Profile(Profile {
            ssid: &[0; 33],
            ..profile()
        }),
        Op::Request(&[0; 33]),
        Op::Channels(Cache::Neighbor, &[]),
    ] {
        assert!(R::Roam(1, op).encode(&mut [0; 512], Format::Raw).is_err());
    }
}
proptest! {
    #[test]
    fn history_column_dimensions(channels in 0u32..160,scans in 0u32..12){
        let mut b=[0;160];
        let mut w=Writer::command(&mut b,0xb005).unwrap();
        w.words(738,&[1,scans]).unwrap();
        w.words(16,&[]).unwrap();
        w.words(19,&[]).unwrap();
        w.words(16,&[channels]).unwrap();
        let n=w.finish();
        let result=Event::parse(&b[..n]);
        prop_assert_eq!(result.is_ok(),channels<=50&&scans==1);
        if let Ok(Event::RoamHistory(r))=result{
            let s=r.scans().next().unwrap();
            prop_assert_eq!(s.channel_count,Some(channels));
            prop_assert_eq!(s.frequencies().len(),0);
        }
    }
}

#[test]
fn legacy_roam_and_bounded_disconnect_frame() {
    let mut b = [0; 96];
    let mut w = Writer::command(&mut b, 0xb001).unwrap();
    w.words(48, &[1, 3, 25]).unwrap();
    let n = w.finish();
    assert_eq!(Event::parse(&b[..n]), Ok(Event::Roam(1, 3, 25)));
    for len in [3, 4, 5, u32::MAX] {
        let mut w = Writer::command(&mut b, 0xb001).unwrap();
        w.words(48, &[1, 9, 32, 9, 7, len]).unwrap();
        w.push(17, &[7, 0, 0x1c, 0x3a]).unwrap();
        let n = w.finish();
        let result = Event::parse(&b[..n]);
        if len > 4 {
            assert!(result.is_err());
        } else {
            let Event::Notification(note) = result.unwrap() else {
                panic!()
            };
            assert_eq!(note.frame.len(), len as usize);
            assert_eq!(note.parameters, [7, len]);
        }
    }
}
