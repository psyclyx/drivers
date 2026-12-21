//! Checked rule tables, country discovery and cellular coexistence.
use super::{Error, Event, Fault, Inject, Invalid, Owner, R, STA};
use ath10k::{
    Rx, Wait,
    htt::Format,
    wmi::regulatory::{
        Band, Code, Discovery, Limit, MAX_LIMITS, Modulation, Operation as Op, Restriction, Sar,
    },
};
use proptest::prelude::*;
use qca_fw::wmi::Writer;

const ROW: Limit = Limit {
    band: Some(Band::High),
    chain: Some(1),
    modulation: Some(Modulation::Ofdm),
    value: 23,
};
const ANY: Limit = Limit {
    band: None,
    chain: None,
    modulation: None,
    value: 20,
};

#[test]
fn per_band_rule_tables_and_country_rejection() {
    let mut t = Owner::new();
    t.command(R::Regulatory(Op::Initial(0, Code::Domain(51))));
    let Event::Country(rules) = t.report() else {
        panic!()
    };
    assert_eq!(
        (rules.domain, rules.low().len(), rules.high().len()),
        (51, 1, 2)
    );
    let upper = rules.high().nth(1).unwrap();
    assert_eq!(
        (
            upper.start,
            upper.end,
            upper.width,
            upper.antenna,
            upper.power
        ),
        (5250, 5330, 80, 3, 15)
    );
    assert!(
        upper
            .restrictions
            .contains(Restriction::PASSIVE | Restriction::RADAR)
    );
    assert_eq!(rules.fcc().next().unwrap().frequency, 2422);
    t.command(R::Regulatory(Op::Current(0, *b"CAI")));
    let Event::Country(rules) = t.report() else {
        panic!()
    };
    assert_eq!((rules.status, rules.alpha), (0, *b"CAI"));
    t.fault(Inject::Status(3));
    t.command(R::Regulatory(Op::Initial(0, Code::Country(12))));
    let Event::Country(rules) = t.report() else {
        panic!()
    };
    assert_eq!(rules.status, 3);
    assert_eq!(
        t.s.with_device(|m, _| m.radio().country),
        Some((0, u32::from_le_bytes(*b"CAI\0")))
    );
}

#[test]
fn advisory_scan_lifetime_and_station_ownership() {
    let mut t = Owner::new();
    t.command(R::Create(STA));
    let begin = R::Regulatory(Op::Discover(
        1,
        Some(Discovery {
            period: 120_000,
            delay: 5000,
        }),
    ));
    t.command(begin);
    assert_eq!(t.mlme.discovery(), Some(1));
    assert_eq!(
        t.s.with_device(|m, _| m.radio().discovery),
        Some([1, 120_000, 5000])
    );
    assert_eq!(t.issue(begin), Err(Error::Invalid(Invalid::State)));
    assert!(t.issue(R::Delete(1)).is_err());
    t.poll().unwrap();
    t.s.with_device(|m, cx| m.discovery(cx, *b"MX "));
    assert_eq!(t.report(), Event::Discovered(*b"MX "));
    assert_eq!(t.s.with_device(|m, _| m.radio().country), None);
    t.command(R::Regulatory(Op::Discover(1, None)));
    t.command(R::Delete(1));
    assert_eq!(t.mlme.discovery(), None);
}

#[test]
fn powered_modem_reports_clear_and_nonempty_exclusions() {
    let mut t = Owner::new();
    t.command(R::Regulatory(Op::Avoidance(true)));
    for power in [true, false] {
        t.command(R::Regulatory(Op::Modem(power)));
        t.command(R::Regulatory(Op::QueryAvoidance));
        let Event::Avoidance(r) = t.report() else {
            panic!()
        };
        assert_eq!(r.ranges().next(), power.then_some([2402, 2410]));
    }
}

#[test]
fn qualifiers_atomic_rows_readback_and_profile() {
    let mut t = Owner::station();
    t.command(R::Regulatory(Op::Set(Sar::Power(&[ANY, ROW]))));
    assert_eq!(
        t.s.with_device(|m, _| m.radio().limits.clone()),
        (7, vec![[0, 0, 0, 20, 0], [1, 1, 1, 23, 7]])
    );
    let mut reports = 0;
    t.s.run(t.mlme.issue(
        &mut t.c,
        &t.s,
        R::Regulatory(Op::Query),
        &mut t.memory.workspace(),
        |rx| {
            if let Rx::Wmi(bytes) = rx
                && let Event::Limits(snapshot) = Event::parse(bytes)?
            {
                reports += 1;
                assert_eq!(snapshot.mode, 7);
                assert_eq!(snapshot.rows().len(), 2);
                let last = snapshot.rows().nth(1).unwrap();
                assert_eq!(
                    (last.band, last.chain, last.modulation, last.power),
                    (Band::High, 1, Modulation::Ofdm, 23)
                );
            }
            Ok(())
        },
    ))
    .unwrap();
    assert_eq!(reports, 1);
    t.command(R::Regulatory(Op::Set(Sar::Profile(4))));
    assert_eq!(
        t.s.with_device(|m, _| m.radio().limits.clone()),
        (5, Vec::new())
    );
    t.command(R::Regulatory(Op::Query));
}

#[test]
fn confirmed_sar2_rejection_and_lost_ack() {
    let mut t = Owner::new();
    let apply = R::Regulatory(Op::Set(Sar::Indices(&[ROW])));
    t.command(apply);
    t.fault(Inject::Status(8));
    assert_eq!(
        t.issue(R::Regulatory(Op::Set(Sar::Indices(&[ANY])))),
        Err(Error::Device(Fault::Rejected(0x1d01c, 8)))
    );
    assert_eq!(
        t.s.with_device(|m, _| m.radio().limits.clone()),
        (8, vec![[1, 1, 1, 23, 7]])
    );
    t.fault(Inject::DropEvent(0x1d01c));
    assert!(matches!(t.issue(apply), Err(Error::Timeout { .. })));
    assert_eq!(t.mlme.pending(), Some(Wait::Wmi(0x1d01c)));
    t.event(0x1d001, 54, &[5]);
    t.poll().unwrap();
    assert!(t.issue(apply).is_err());
    t.fault(Inject::None);
    t.event(0x1d01c, 699, &[0]);
    t.poll().unwrap();
    assert_eq!(t.mlme.pending(), None);
}

#[test]
fn reject_unrepresentable_tables_and_country_codes() {
    let mut t = Owner::new();
    let rows = [ANY; MAX_LIMITS + 1];
    let bad = [Limit {
        chain: Some(2),
        ..ROW
    }];
    for op in [
        Op::Initial(0, Code::Alpha(*b"XYZ")),
        Op::Current(0, *b"a10"),
        Op::Discover(1, None),
        Op::Set(Sar::Profile(5)),
        Op::Set(Sar::Power(&[])),
        Op::Set(Sar::Indices(&bad)),
        Op::Set(Sar::Power(&rows)),
    ] {
        assert!(t.issue(R::Regulatory(op)).is_err());
    }
    let n = R::Regulatory(Op::Set(Sar::Power(&rows[..MAX_LIMITS])))
        .encode(&mut [0; 2048], Format::Raw)
        .unwrap();
    assert_eq!(n, 24 + 24 * MAX_LIMITS);
}

proptest! {
    #[test]
    fn nested_table_counts_always_checked(n in any::<u32>(),mode in 0u8..4) {
        let mut out=[0;192];
        let mut w=Writer::command(&mut out,0x3a001).unwrap();
        let mut h=[0;14];
        h[12]=if mode==0 {1}else{n};
        h[13]=u32::from(mode==1);
        w.words(609,&h).unwrap();
        let mut arr=Writer::array(w.reserve(18,16).unwrap());
        arr.words(if mode==2{700}else{608},&[0x0a00_0999,20,0]).unwrap();
        let nbytes=w.finish();
        let parsed=Event::parse(&out[..nbytes]);
        let ok=mode!=2 && h[12].checked_add(h[13])==Some(1);
        prop_assert_eq!(parsed.is_ok(),ok);
    }
}
