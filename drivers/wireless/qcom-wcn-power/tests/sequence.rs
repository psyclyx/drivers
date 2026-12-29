//! Order, timing and recovery against the board model.
mod common;
use common::*;
use hw::{
    Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_wcn_power::{
    Client, Config, Controller, Error, Fault, Invalid, Line, Message, Need, PmuPin, Rail, Side,
    Sol, State, Unsupported,
    aop::{Margins, Sequence},
    canoe, wcn7850,
};
use qcom_wcn_power_model::{Injection, Model, ModelConfig, Op};
use regulator::demand::Demand;

const W: Side = Side::Wlan;
const B: Side = Side::Bluetooth;
const BT: Client = Client::Bluetooth;
const UWB: Client = Client::Uwb;

#[test]
fn wlan_starts_in_table_order_and_stops_in_reverse() {
    let (s, mut b, mut c) = world();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    let mut want: Vec<Op> = canoe::WLAN
        .iter()
        .enumerate()
        .map(|(i, r)| Op::Rail(W, i, r.demand(true)))
        .collect();
    want.push(Op::Drive(Line::WlanEnable, true));
    want.push(Op::Drive(Line::HostSol, false));
    assert_eq!(b.ops(), want);
    let [.., (enabled, _), (done, _)] = b.log.as_slice() else {
        panic!("short log")
    };
    assert_eq!(done.since(*enabled), us(1000));
    assert_eq!((c.state(W), c.held(W)), (State::On, 0x7f));

    b.log.clear();
    s.run(c.wlan_off(&mut b, &s)).unwrap();
    let mut want: Vec<Op> = canoe::SHUTDOWN
        .iter()
        .map(|t| Op::Message((*t).into()))
        .collect();
    want.push(Op::Drive(Line::WlanEnable, false));
    want.extend((0..7).rev().map(|i| Op::Rail(W, i, Demand::OFF)));
    assert_eq!(b.ops(), want);
    assert!(b.dark());
    assert_eq!((c.state(W), c.held(W)), (State::Off, 0));
    assert_eq!(b.violations, [""; 0]);
}

#[test]
fn ready_firmware_releases_floors_and_loads() {
    let (s, mut b, mut c) = world();
    assert_eq!(s.run(c.wlan_ready(&mut b, &s)), Err(Invalid::State.into()));
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    s.run(c.wlan_ready(&mut b, &s)).unwrap();
    assert_eq!(c.state(W), State::Relaxed);
    assert_eq!(
        b.demand_of(W, 0),
        Demand {
            enabled: true,
            voltage: Some((0, 1_200_000)),
            load_ua: Some(0),
        }
    );
    assert_eq!(b.demand_of(W, 1).load_ua, None);
    // A shutdown needs no restored floors.
    s.run(c.wlan_off(&mut b, &s)).unwrap();
    assert!(b.dark() && b.violations.is_empty());
}

#[test]
fn bluetooth_waits_for_discharge_only_without_wlan() {
    for wlan in [false, true] {
        let (s, mut b, mut c) = world();
        if wlan {
            s.run(c.wlan_on(&mut b, &s)).unwrap();
        }
        b.log.clear();
        let begin = hw::Clock::now(&s);
        s.run(c.bluetooth_on(&mut b, &s)).unwrap();
        let took = hw::Clock::now(&s).since(begin);
        assert_eq!(took, if wlan { ms(100) } else { ms(200) });
        assert_eq!(
            b.ops()[7..],
            [
                Op::Drive(Line::BluetoothEnable, false),
                Op::Drive(Line::BluetoothEnable, true)
            ]
        );
        b.log.clear();
        s.run(c.bluetooth_off(&mut b, &s)).unwrap();
        let ops = b.ops();
        assert_eq!(ops[0], Op::Drive(Line::BluetoothEnable, false));
        assert_eq!(ops[1], Op::Rail(B, 0, Demand::OFF));
        assert!(b.log[1].0.since(b.log[0].0) >= ms(100));
        assert_eq!(b.line(Line::WlanEnable), wlan);
        assert_eq!(b.violations, [""; 0]);
    }
}

#[test]
fn retention_keeps_supplies_on() {
    let (s, mut b, mut c) = world();
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    s.run(c.bluetooth_retain(&mut b, &s, true)).unwrap();
    assert_eq!(c.state(B), State::Relaxed);
    for (i, r) in canoe::BLUETOOTH.iter().enumerate() {
        assert_eq!(b.demand_of(B, i), r.demand(true).relaxed());
    }
    s.run(c.bluetooth_retain(&mut b, &s, false)).unwrap();
    for (i, r) in canoe::BLUETOOTH.iter().enumerate() {
        assert_eq!(b.demand_of(B, i), r.demand(true));
    }
    assert_eq!(c.state(B), State::On);
    b.set(Line::SwControl, true);
    assert_eq!(s.run(c.software_control(&mut b, &s)), Ok(true));
}

#[test]
fn a_link_that_never_trains_ends_with_both_radios_down() {
    let (s, mut b, mut c) = world();
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    for n in 1..=4_u32 {
        assert_eq!(c.state(B), State::On);
        let begin = hw::Clock::now(&s);
        s.run(c.retrain(&mut b, &s)).unwrap();
        assert_eq!(hw::Clock::now(&s).since(begin), ms(500) * n + us(1000));
        assert_eq!(c.state(W), State::On);
    }
    assert_eq!(c.state(B), State::Reset);
    assert!(!b.line(Line::BluetoothEnable));
    assert_eq!(s.run(c.retrain(&mut b, &s)), Err(Fault::Link.into()));
    assert_eq!(c.state(W), State::Off);
    // Bluetooth recovers through a full cycle, and WLAN gets fresh tries.
    assert_eq!(
        s.run(c.bluetooth_retain(&mut b, &s, true)),
        Err(Invalid::State.into())
    );
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert!(b.dark());
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    s.run(c.retrain(&mut b, &s)).unwrap();
    assert_eq!(c.state(B), State::On);
    assert_eq!(b.violations, [""; 0]);
}

#[test]
fn success_renews_the_training_attempts() {
    let (s, mut b, mut c) = world();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    for _ in 0..4 {
        s.run(c.retrain(&mut b, &s)).unwrap();
    }
    s.run(c.wlan_ready(&mut b, &s)).unwrap();
    s.run(c.wlan_off(&mut b, &s)).unwrap();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    s.run(c.retrain(&mut b, &s)).unwrap();
}

#[test]
fn sign_of_life_in_both_directions() {
    let (s, mut b, mut c) = world();
    b.set(Line::DeviceSol, false);
    assert_eq!(s.run(c.device_sol(&mut b, &s)), Ok(false));
    b.set(Line::DeviceSol, true);
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    assert_eq!(s.run(c.device_sol(&mut b, &s)), Ok(false));
    assert_eq!(s.run(c.host_sol(&mut b, &s)), Ok(Sol::Raised));
    assert_eq!(s.run(c.host_sol(&mut b, &s)), Ok(Sol::Pending));
    b.set(Line::HostSol, false);
    b.set(Line::DeviceSol, false);
    assert_eq!(s.run(c.device_sol(&mut b, &s)), Ok(true));
    assert_eq!(s.run(c.host_sol(&mut b, &s)), Ok(Sol::Device));
    assert_eq!(c.signs(), 1);

    let mut bare = Controller::new(Config {
        sol: false,
        ..canoe::CONFIG
    })
    .unwrap();
    assert_eq!(
        s.run(bare.host_sol(&mut b, &s)),
        Err(Unsupported::Sol.into())
    );
}

#[test]
fn firmware_voltages_become_one_request_per_regulator() {
    let (s, mut b, mut c) = world();
    s.run(c.configure(&mut b, &s)).unwrap();
    assert_eq!(
        b.ops(),
        canoe::SETUP.map(|t| Op::Message(t.into())).to_vec()
    );
    let pin = |name, wake, sleep| PmuPin { name, wake, sleep };
    let pins = [
        pin("VDDD_WLCX_0P9", Some(845), Some(601)),
        pin("VDDA_RFA_1P9", Some(1900), None),
        pin("VDDD_WLMX_0P9", Some(870), None),
        pin("VDDD_AON_0P9", Some(862), Some(860)),
        pin("NOT_WIRED", Some(5), None),
        pin("VDDA_PCIE_0P9", None, None),
    ];
    assert_eq!(s.run(c.trim(&mut b, &s, &pins)), Err(Invalid::State.into()));
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    b.log.clear();
    assert_eq!(s.run(c.trim(&mut b, &s, &pins)), Ok(5));
    let texts = [
        "{class: wlan_pdc, ss: bb, res: S1J1.v, upval: 862}",
        "{class: wlan_pdc, ss: bb, res: S1J1.v, dwnval: 598}",
        "{class: wlan_pdc, ss: rf, res: S8F0.v, upval: 1914}",
        "{class: wlan_pdc, ss: rf, res: S2J1.v, upval: 886}",
        "{class: wlan_pdc, ss: rf, res: S2J1.v, dwnval: 854}",
    ];
    assert_eq!(b.ops(), texts.map(|t| Op::Message(t.into())).to_vec());
    assert_eq!(s.run(c.trim(&mut b, &s, &pins)), Ok(0));
    assert_eq!(
        canoe::REGULATORS.plan(&[pin("VDDD_AON_0P9", None, Some(0))]),
        Err(Fault::Voltage.into())
    );
    let long = "R".repeat(40);
    assert_eq!(
        Message::voltage("rf", &long, Sequence::Up, 1).unwrap_err(),
        Invalid::Message.into()
    );
}

#[test]
fn interconnect_votes_end_with_power() {
    let (s, mut b, mut c) = world();
    assert_eq!(
        s.run(c.bandwidth(&mut b, &s, 7)),
        Err(Invalid::State.into())
    );
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.bandwidth(&mut b, &s, 9)),
        Err(Invalid::Level.into())
    );
    s.run(c.bandwidth(&mut b, &s, 7)).unwrap();
    assert_eq!(b.bandwidth[&0], (587_500, 6_450_000));
    assert_eq!(b.bandwidth[&1], (587_500, 12_800_000));
    s.run(c.wlan_off(&mut b, &s)).unwrap();
    assert_eq!(b.bandwidth[&0], (0, 0));
    assert_eq!(b.bandwidth[&1], (0, 0));
}

#[test]
fn settle_and_clock_follow_the_plan() {
    let rail = Rail {
        voltage: Some((800_000, 900_000)),
        load_ua: None,
        settle: us(10),
        relax: false,
    };
    let rails = [rail; 2];
    let (s, _, _) = world();
    let mut b = Model::new(ModelConfig::new(&rails, &[]));
    let mut c = Controller::new(Config {
        wlan: &rails,
        bluetooth: &[],
        clock: true,
        sol: false,
        ..canoe::CONFIG
    })
    .unwrap();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    assert_eq!(
        b.ops(),
        [
            Op::Rail(W, 0, rail.demand(false)),
            Op::Rail(W, 0, rail.demand(true)),
            Op::Rail(W, 1, rail.demand(false)),
            Op::Rail(W, 1, rail.demand(true)),
            Op::Clock(true),
            Op::Drive(Line::WlanEnable, true),
        ]
    );
    assert_eq!(b.log[1].0.since(b.log[0].0), us(10));
    s.run(c.wlan_ready(&mut b, &s)).unwrap();
    assert_eq!(b.demand_of(W, 0), rail.demand(true));
    s.run(c.wlan_off(&mut b, &s)).unwrap();
    assert!(b.dark());
}

#[test]
fn bad_boards_are_refused() {
    let bad = [Rail {
        voltage: Some((2, 1)),
        ..canoe::WLAN[0]
    }];
    let many = [canoe::WLAN[0]; 17];
    let base = canoe::CONFIG;
    for wlan in [&bad[..], &many[..]] {
        let r = Controller::new(Config { wlan, ..base }).err();
        assert_eq!(r, Some(Invalid::Plan.into()));
    }
    let uneven: [&[(u32, u32)]; 2] = [&[(0, 0)], &[]];
    let r = Controller::new(Config {
        bandwidth: &uneven,
        ..base
    });
    assert_eq!(r.err(), Some(Invalid::Plan.into()));
    let long = "x".repeat(64);
    let setup = [long.as_str()];
    let r = Controller::new(Config {
        setup: &setup,
        ..base
    });
    assert_eq!(r.err(), Some(Invalid::Message.into()));
}

#[test]
fn a_refused_step_withdraws_everything_before_it() {
    let refused = |side, n| {
        let (s, mut b, mut c) = world();
        b.inject(n, Injection::Refuse(Kind::Device));
        let r = match side {
            W => s.run(c.wlan_on(&mut b, &s)),
            B => s.run(c.bluetooth_on(&mut b, &s)),
        };
        assert!(b.dark(), "{side:?} {n}");
        assert_eq!(b.violations, [""; 0]);
        assert_eq!(c.state(side), State::Off);
        r.unwrap_err()
    };
    for i in 0..7_u8 {
        let want = Fault::Rail(W, i, Kind::Device);
        assert_eq!(refused(W, usize::from(i)), want.into());
    }
    let line = |l| Error::from(Fault::Line(l, Kind::Device));
    assert_eq!(refused(W, 7), line(Line::WlanEnable));
    assert_eq!(refused(W, 8), line(Line::HostSol));
    assert_eq!(refused(B, 7), line(Line::BluetoothEnable));
    assert_eq!(refused(B, 8), line(Line::WlanEnable));
    assert_eq!(refused(B, 9), line(Line::BluetoothEnable));
}

#[test]
fn a_failed_shutdown_is_retried_for_what_remains() {
    let (s, mut b, mut c) = world();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    let at = b.operations();
    // Two mode requests, the enable, then the supplies from the last.
    b.inject(at, Injection::Refuse(Kind::Device));
    b.inject(at + 2, Injection::Refuse(Kind::Device));
    assert_eq!(
        s.run(c.wlan_off(&mut b, &s)),
        Err(Fault::Rail(W, 6, Kind::Device).into())
    );
    assert_eq!((c.state(W), c.held(W)), (State::Failed, 1 << 6));
    assert_eq!(s.run(c.wlan_on(&mut b, &s)), Err(Invalid::State.into()));
    s.run(c.wlan_off(&mut b, &s)).unwrap();
    assert!(b.dark());
}

#[test]
fn radios_left_on_by_firmware_are_shut_down() {
    let (s, mut b, mut c) = world();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    let mut c = Controller::new(canoe::CONFIG).unwrap();
    for side in [W, B] {
        c.reclaim(&s, side);
    }
    assert_eq!((c.held(W), c.held(B)), (0x7f, 0x7f));
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    s.run(c.wlan_off(&mut b, &s)).unwrap();
    assert!(b.dark() && b.violations.is_empty());
}

#[test]
fn uwb_shares_supplies_and_enable_with_bluetooth() {
    let (s, mut b, mut c) = world();
    s.run(c.client_on(&mut b, &s, UWB)).unwrap();
    assert!(b.line(Line::BluetoothEnable));
    let before = b.log.len();
    // Joining and leaving cause no edge and no vote.
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.bluetooth_on(&mut b, &s)),
        Err(Invalid::State.into())
    );
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert_eq!(b.log.len(), before);
    assert_eq!((c.need(BT), c.need(UWB)), (Need::Off, Need::On));

    // One sleeper keeps full supplies, two do not.
    let floor = |b: &Model<'_>| b.demand_of(B, 0).voltage.unwrap().0;
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    s.run(c.bluetooth_retain(&mut b, &s, true)).unwrap();
    assert_eq!((c.state(B), floor(&b)), (State::On, 1_800_000));
    s.run(c.client_retain(&mut b, &s, UWB, true)).unwrap();
    assert_eq!((c.state(B), floor(&b)), (State::Relaxed, 0));
    s.run(c.bluetooth_retain(&mut b, &s, false)).unwrap();
    assert_eq!((c.state(B), floor(&b)), (State::On, 1_800_000));
    // The one that is awake leaves.
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert_eq!((c.state(B), floor(&b)), (State::Relaxed, 0));
    // A newcomer ends the retention.
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    assert_eq!((c.state(B), floor(&b)), (State::On, 1_800_000));
    s.run(c.client_off(&mut b, &s, UWB)).unwrap();
    assert!(b.line(Line::BluetoothEnable));
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert!(b.dark() && b.violations.is_empty());
}

#[test]
fn chip_access_passes_between_subsystems() {
    let (s, mut b, mut c) = world();
    let stage = Err(Invalid::State.into());
    assert_eq!(c.request(BT), stage);
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    s.run(c.client_on(&mut b, &s, UWB)).unwrap();
    assert_eq!(c.request(BT), Ok(true));
    assert_eq!(c.request(BT), stage);
    assert_eq!(c.request(UWB), Ok(false));
    assert_eq!(c.release(UWB), Err(Invalid::State.into()));
    assert_eq!(c.release(BT), Ok(Some(UWB)));
    assert_eq!(c.release(UWB), Ok(None));
    // Power-off of the holder hands over, of a waiter forgets it.
    assert_eq!((c.request(BT), c.request(UWB)), (Ok(true), Ok(false)));
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert_eq!(c.access(), Some(UWB));
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    assert_eq!(c.request(BT), Ok(false));
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert_eq!(c.release(UWB), Ok(None));
}

#[test]
fn a_crash_ends_with_both_subsystems_off() {
    let (s, mut b, mut c) = world();
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    s.run(c.client_on(&mut b, &s, UWB)).unwrap();
    assert_eq!(c.crashed(UWB), Ok(Some(BT)));
    assert_eq!(c.crashed(BT), Err(Invalid::State.into()));
    assert_eq!(c.request(BT), Err(Invalid::State.into()));
    s.run(c.client_off(&mut b, &s, UWB)).unwrap();
    assert_eq!(
        s.run(c.client_on(&mut b, &s, UWB)),
        Err(Invalid::State.into())
    );
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert!(b.dark());
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    assert_eq!(c.crashed(BT), Ok(None));
}

#[test]
fn a_wlan_recovery_resets_both_subsystems() {
    let (s, mut b, mut c) = world();
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    s.run(c.client_on(&mut b, &s, UWB)).unwrap();
    s.run(c.wlan_on(&mut b, &s)).unwrap();
    for _ in 0..4 {
        s.run(c.retrain(&mut b, &s)).unwrap();
    }
    assert_eq!(c.state(B), State::Reset);
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    // No restart on the lowered line while the other holds the supplies.
    assert_eq!(
        s.run(c.bluetooth_on(&mut b, &s)),
        Err(Invalid::State.into())
    );
    s.run(c.client_off(&mut b, &s, UWB)).unwrap();
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    assert!(b.line(Line::BluetoothEnable) && b.violations.is_empty());
}

#[test]
fn wcn7850_votes_loads_and_pulses_the_enable() {
    let (s, _, _) = world();
    let mut b = Model::new(ModelConfig::new(&[], &wcn7850::BLUETOOTH));
    let mut c = Controller::new(wcn7850::CONFIG).unwrap();
    s.run(c.bluetooth_on(&mut b, &s)).unwrap();
    let mut want: Vec<Op> = [5_000, 26_000, 126_000, 102_000, 257_000, 302_000]
        .iter()
        .enumerate()
        .map(|(i, &load)| {
            Op::Rail(
                B,
                i,
                Demand {
                    enabled: true,
                    voltage: None,
                    load_ua: Some(load),
                },
            )
        })
        .collect();
    want.push(Op::Drive(Line::BluetoothEnable, false));
    want.push(Op::Drive(Line::BluetoothEnable, true));
    assert_eq!(b.ops(), want);
    s.run(c.bluetooth_off(&mut b, &s)).unwrap();
    assert!(b.dark() && b.violations.is_empty());
}

proptest! {
    #[test]
    fn corrections_are_monotonic(a in 1_u32..5000, d in 0_u32..100) {
        let m = Margins::LINUX;
        for drop in [m.wake, m.sleep] {
            if let Some(low) = m.output(a, drop) {
                prop_assert!(m.output(a + d, drop) >= Some(low));
            }
        }
    }
    #[test]
    fn any_order_of_operations_keeps_the_rules(
        ops in proptest::collection::vec(0_u8..12, 1..24),
        fault in proptest::option::of(0_usize..200),
    ) {
        let (s, mut b, mut c) = world();
        if let Some(n) = fault {
            b.inject(n, Injection::Refuse(Kind::Device));
        }
        s.run(async {
            for op in ops {
                // Refusals of a wrong stage are part of the sweep.
                let _ = match op {
                    0 => c.wlan_on(&mut b, &s).await,
                    1 => c.wlan_off(&mut b, &s).await,
                    2 => c.wlan_ready(&mut b, &s).await,
                    3 => c.retrain(&mut b, &s).await,
                    4 => c.bluetooth_on(&mut b, &s).await,
                    5 => c.bluetooth_off(&mut b, &s).await,
                    6 => c.bluetooth_retain(&mut b, &s, true).await,
                    7 => c.bluetooth_retain(&mut b, &s, false).await,
                    8 => c.client_on(&mut b, &s, UWB).await,
                    9 => c.client_off(&mut b, &s, UWB).await,
                    10 => c.client_retain(&mut b, &s, UWB, true).await,
                    _ => c.crashed(UWB).map(|_| ()),
                };
            }
        });
        // An injected refusal can hit the enable during a shutdown. Then
        // the supplies go first, as in the kernel.
        if fault.is_none() {
            prop_assert_eq!(&b.violations, &[""; 0]);
        }
        // Supplies relax only when nobody needs them in full.
        if c.state(B) == State::Relaxed {
            prop_assert!([BT, UWB].iter().all(|&k| c.need(k) != Need::On));
        }
        b.restore();
        s.run(c.client_off(&mut b, &s, UWB)).unwrap();
        s.run(c.wlan_off(&mut b, &s)).unwrap();
        s.run(c.bluetooth_off(&mut b, &s)).unwrap();
        prop_assert!(b.dark());
        prop_assert_eq!((c.held(W), c.held(B)), (0, 0));
    }
}
