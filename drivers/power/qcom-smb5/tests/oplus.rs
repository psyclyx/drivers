//! Software termination, protection and rate changes with synthetic cells.
mod adapter;
mod battery;
mod dcp;
mod profile;
use battery::{CAL, LOAD, sample};
use charger::{Load, secondary::Role};
use hw::{Instant, time::s};
use proptest::prelude::*;
use qcom_smb5::{
    Charger, Error, Invalid,
    feedback::Feedback,
    oplus::{Activity, Decision, Observation, Session, Source, Stop, Target, Zone},
};
const DCP: Source = Source::Bc(Charger::Dcp);
const FEEDBACK: Feedback = Feedback {
    done: false,
    limited: false,
    recharge: None,
    secondary: None,
};
const START: Instant = Instant::ZERO;
fn new() -> Session<'static> {
    Session::new(&CAL, START).unwrap()
}
fn step(worker: &mut Session<'_>, mut input: Observation) -> Decision {
    input.at = worker.deadline();
    worker.update(input, DCP, FEEDBACK).unwrap()
}
fn target(decision: Decision) -> Target {
    let Decision::Charge(v) = decision else {
        panic!("{decision:?}")
    };
    v
}
fn heat(worker: &mut Session<'_>, temp: i32) -> Decision {
    let mut reading = sample(worker.deadline());
    reading.pack.temperature_mc = temp;
    step(worker, reading)
}
#[test]
fn valid_table_before_attach() {
    for index in 0..13 {
        let mut p = CAL;
        match index {
            0 => p.bands[3].start_mc = 5500,
            1 => p.bands[2].full_mv = 4400,
            2 => p.phases.as_mut().unwrap()[3].start_mc = 45_000,
            3 => p.phases.as_mut().unwrap()[0].start_mc += 1,
            4 => p.bc.charge[2].reduced_ma = 1700,
            5 => p.display.as_mut().unwrap().input_ma = [950, 1000, 900],
            6 => p.parallel.as_mut().unwrap().enable_ma = 1000,
            7 => p.battery_max_mv = 4300,
            8 => p.supply_recover_mv = 10200,
            9 => p.bands[4].over_mv = 4100,
            10 => p.max_time = s(0),
            11 => p.full_margin_mv[1] = u16::MAX,
            _ => p.pd.as_mut().unwrap().input_ma = 0,
        }
        assert!(Session::new(&p, START).is_err(), "{index}");
    }
}

#[test]
fn thermal_entry_edges_and_hard_cutoffs() {
    let mut session = new();
    for (temp, zone) in [
        (-4_000, Zone::Cold),
        (0, Zone::LittleCold),
        (-500, Zone::LittleCold),
        (-501, Zone::Cold),
        (499, Zone::Cold),
        (500, Zone::LittleCold),
        (6000, Zone::Cool),
        (4000, Zone::Cool),
        (3999, Zone::LittleCold),
        (7999, Zone::LittleCold),
        (8000, Zone::Cool),
        (11000, Zone::LittleCool),
        (18000, Zone::Normal),
        (17999, Zone::LittleCool),
        (19999, Zone::LittleCool),
        (20000, Zone::Normal),
        (44000, Zone::Warm),
        (42000, Zone::Warm),
        (41999, Zone::Normal),
        (50000, Zone::Warm),
    ] {
        target(heat(&mut session, temp));
        assert_eq!(session.zone(), Some(zone), "{temp}");
    }
    for (temp, why) in [(50001, Stop::Hot), (48001, Stop::Hot)] {
        assert_eq!(heat(&mut session, temp), Decision::Stop(why));
        assert_eq!(session.zone(), None);
    }
    target(heat(&mut session, 48000));
    assert_eq!(heat(&mut session, 50001), Decision::Stop(Stop::Hot));
    target(heat(&mut session, -5000));
    assert_eq!(heat(&mut session, -5001), Decision::Stop(Stop::Cold));
    assert_eq!(heat(&mut session, -3001), Decision::Stop(Stop::Cold));
    target(heat(&mut session, -3000));
    assert_eq!(heat(&mut session, -35000), Decision::Stop(Stop::Removed));
}

#[test]
fn normal_phases_and_voltage_latch() {
    let mut session = new();
    for (t, phase, ma) in [
        (18, 1, 2150),
        (23, 2, 2850),
        (31, 2, 2850),
        (21, 1, 2150),
        (20, 1, 2150),
        (24, 1, 2150),
        (25, 2, 2850),
        (31, 3, 2500),
        (36, 4, 2280),
        (39, 5, 1710),
        (42, 6, 1250),
    ] {
        assert_eq!(
            target(heat(&mut session, t * 1000)).load().charge_ua,
            ma * 1000
        );
        assert_eq!(session.phase(), Some(phase));
    }
    for (mv, reduced) in [
        (4180, false),
        (4181, false),
        (4100, false),
        (4181, false),
        (4200, true),
        (3900, true),
        (4000, true),
        (3900, true),
        (4200, true),
        (3900, true),
        (3900, true),
        (3900, false),
    ] {
        let mut reading = sample(START);
        reading.pack.voltage_uv = mv * 1000;
        let current = target(step(&mut session, reading)).load().charge_ua;
        assert_eq!(session.reduced(), reduced);
        assert_eq!(current, if reduced { 2_650_000 } else { 2_850_000 });
    }
    target(heat(&mut session, 45_000));
    assert_eq!(session.phase(), None);
    assert!(!session.reduced());
}

#[test]
fn repeated_overvoltage_reduces_float_until_band_change() {
    let mut session = new();
    let mut reading = sample(START);
    reading.pack.voltage_uv = 4_355_000;
    for i in 1..=10 {
        let voltage = target(step(&mut session, reading)).load().float_uv;
        assert_eq!(voltage, 4_345_000 - i / 3 * 10_000);
    }
    reading.pack.voltage_uv = 4_300_000;
    assert_eq!(
        target(step(&mut session, reading)).load().float_uv,
        4_315_000
    );
    target(heat(&mut session, 12_000));
    assert_eq!(
        target(step(&mut session, reading)).load().float_uv,
        4_345_000
    );
}

#[test]
fn taper_hardware_full_and_inhibited_recharge() {
    for (uv, ua, observations) in [
        (4_300_001, 220_000, 0),
        (4_301_000, 221_000, 0),
        (4_301_000, 220_999, 6),
        (4_301_000, 0, 11),
        (4_301_000, -480_000, 11),
        (4_370_000, 900_000, 4),
    ] {
        let mut worker = new();
        let mut input = sample(START);
        input.pack.voltage_uv = uv;
        input.pack.current_ua = ua;
        for i in 1..=12 {
            let decision = step(&mut worker, input);
            if observations == 0 || i < observations {
                target(decision);
            } else {
                assert_eq!(decision, Decision::Full);
            }
        }
        if observations != 0 {
            input.pack.voltage_uv = 4_235_000;
            input.activity.inhibit_recharge = true;
            for _ in 0..8 {
                assert_eq!(step(&mut worker, input), Decision::Full);
            }
            input.activity.inhibit_recharge = false;
            for _ in 0..5 {
                assert_eq!(step(&mut worker, input), Decision::Full);
            }
            let resumed = target(step(&mut worker, input));
            assert_eq!(resumed.load().float_uv, 4_345_000);
        }
    }
    for (temp, resume) in [
        (-5000, 3680),
        (2000, 3905),
        (15000, 4170),
        (24000, 4235),
        (45000, 3935),
    ] {
        let mut worker = new();
        let mut input = sample(START);
        input.pack.temperature_mc = temp;
        let done = Feedback {
            done: true,
            ..FEEDBACK
        };
        assert_eq!(worker.update(input, DCP, done).unwrap(), Decision::Full);
        input.pack.voltage_uv = (resume + 1) * 1000;
        for _ in 0..9 {
            assert_eq!(step(&mut worker, input), Decision::Full);
        }
        input.pack.voltage_uv = resume * 1000;
        for _ in 0..5 {
            assert_eq!(step(&mut worker, input), Decision::Full);
        }
        target(step(&mut worker, input));
    }
}
#[test]
fn timing_and_fault_latches() {
    let mut worker = new();
    let mut input = sample(START);
    target(step(&mut worker, input));
    assert_eq!(
        worker.update(input, DCP, FEEDBACK),
        Err(Error::Invalid(Invalid::State))
    );
    input.at = Instant::from_nanos(4_999_999_999);
    assert_eq!(
        worker.update(input, DCP, FEEDBACK),
        Err(Error::Invalid(Invalid::State))
    );
    input.vbus_uv = 10_201_000;
    target(step(&mut worker, input));
    assert_eq!(step(&mut worker, input), Decision::Stop(Stop::Supply));
    input.vbus_uv = 9_601_000;
    assert_eq!(step(&mut worker, input), Decision::Stop(Stop::Supply));
    input.vbus_uv = 9_600_000;
    target(step(&mut worker, input));
    input.pack.voltage_uv = 4_450_000;
    assert_eq!(step(&mut worker, input), Decision::Stop(Stop::Battery));
    assert_eq!(
        step(&mut worker, sample(START)),
        Decision::Stop(Stop::Battery)
    );
    let mut worker = new();
    let late = sample(START.saturating_add(CAL.max_time));
    assert_eq!(
        worker.update(late, DCP, FEEDBACK),
        Ok(Decision::Stop(Stop::Timeout))
    );
    assert_eq!(
        step(&mut worker, sample(START)),
        Decision::Stop(Stop::Timeout)
    );
    let mut worker = new();
    let mut input = sample(START);
    input.authorized = None;
    assert_eq!(step(&mut worker, input), Decision::Stop(Stop::Permission));
    input.authorized = Some(LOAD);
    input.pack.voltage_uv = 4_190_000;
    for _ in 0..2 {
        target(step(&mut worker, input));
    }
    input.at = worker.deadline().saturating_add(s(5));
    target(worker.update(input, DCP, FEEDBACK).unwrap());
    assert!(!worker.reduced());
}
#[test]
fn display_and_source_caps() {
    for (source, ma) in [
        (Source::Bc(Charger::Sdp), 500),
        (Source::Bc(Charger::Cdp), 1500),
        (DCP, 2300),
        (Source::Pd, 2200),
        (Source::Qc, 2150),
    ] {
        let mut worker = new();
        let mut input = sample(START);
        input.activity.display = true;
        assert_eq!(
            target(worker.update(input, source, FEEDBACK).unwrap())
                .load()
                .input_ua,
            ma * 1000
        );
        input.at = worker.deadline();
        input.activity.camera = true;
        input.activity.call = true;
        assert_eq!(
            target(worker.update(input, source, FEEDBACK).unwrap())
                .load()
                .input_ua,
            ma.min(1100) * 1000
        );
    }
    let mut worker = new();
    let mut input = sample(START);
    input.activity = Activity {
        display: true,
        ..Activity::IDLE
    };
    input.vbus_uv = 9_000_000;
    for (temp, ma) in [
        (38, 950),
        (37, 950),
        (36, 1450),
        (38, 1450),
        (39, 950),
        (28, 1850),
        (33, 1850),
        (34, 1450),
    ] {
        input.pack.temperature_mc = temp * 1000;
        for i in 1..=4 {
            input.at = worker.deadline();
            let load = target(worker.update(input, Source::Qc, FEEDBACK).unwrap()).load();
            if i == 4 {
                assert_eq!(load.input_ua, ma * 1000, "{temp}");
            }
        }
    }
    input.pack.temperature_mc = 43_000;
    assert_eq!(target(step(&mut worker, input)).load().charge_ua, 550_000);
}

#[test]
fn request_parallel_only_after_confirmed_current() {
    let mut worker = new();
    let mut input = sample(START);
    input.pack.current_ua = 2_000_000;
    for i in 0..3 {
        input.at = worker.deadline();
        let vote = target(worker.update(input, Source::Pd, FEEDBACK).unwrap());
        assert_eq!(vote.parallel(), i == 2);
    }
    let active = Feedback {
        secondary: Some(Role::Parallel),
        ..FEEDBACK
    };
    input.pack.current_ua = 1_200_000;
    for i in 0..3 {
        input.at = worker.deadline();
        let vote = target(worker.update(input, Source::Pd, active).unwrap());
        assert_eq!(vote.parallel(), i < 2);
    }
    input.at = worker.deadline();
    let limited = Feedback {
        limited: true,
        ..active
    };
    assert!(!target(worker.update(input, Source::Pd, limited).unwrap()).parallel());
    input.pack.current_ua = 2_200_000;
    for _ in 0..4 {
        assert!(!target(step(&mut worker, input)).parallel());
    }
}
proptest! {
    #[test]
    fn arbitrary_authority(
        charge in 0..4_000_000_u32,
        float in 3_000_000..5_000_000_u32,
        input in 0..3_000_000_u32,
        temp in -60_000..90_000_i32,
        ua in any::<i64>()){
        let mut worker=new();
        let mut reading=sample(START);
        reading.pack.temperature_mc=temp;
        reading.pack.current_ua=ua;
        reading.authorized=Some(Load{float_uv:float,charge_ua:charge,input_ua:input});
        if let Decision::Charge(target)=step(&mut worker,reading){
            let load=target.load();
            prop_assert!(load.charge_ua<=charge && load.float_uv<=float && load.input_ua<=input);
            prop_assert!((-5000..=50000).contains(&temp));
            let config=qcom_smb5_model::CONFIG;
            if let Ok(plan)=target.plan(profile::PLAN,config.cap){
                for v in [plan.normal,plan.cool,plan.warm]{
                    prop_assert!(u32::from(v.current_ma)*1000<=charge);
                    prop_assert!(u32::from(v.float_mv)*1000<=float);
                    prop_assert!(v.codes(config.cap).is_ok());
                }
            }
        }
    }
}
