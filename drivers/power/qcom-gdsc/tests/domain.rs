//! Firmware adoption, shared votes and automatic collapse.
use hw::time::us;
use proptest::prelude::*;
use qcom_gdsc::{
    Config, Controller, Error, Fault, Invalid, State, Status, Wait,
    regs::{HW_CONTROL, PWR_ON, SW_COLLAPSE, SW_OVERRIDE, takeover},
};
use qcom_gdsc_model::{Fault as Inject, Model, ModelConfig};
use regulator::Level;
use sim::{DMA_BASE, Sim};
#[test]
fn handoff() {
    let cfg = ModelConfig {
        ctrl: HW_CONTROL | SW_OVERRIDE | PWR_ON | 0x80,
        latency: us(7),
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    assert_eq!(s.with_device(|dev, _| dev.config()), cfg);
    let mut d = Controller::new(
        s.mmio(),
        Config {
            clock_wait: Some(7),
            retain: true,
            ..Config::DIRECT
        },
    )
    .unwrap();
    s.run(d.start(&s)).unwrap();
    assert!(d.inherited());
    assert_eq!(
        d.status().unwrap(),
        Status {
            hardware: false,
            powered: true,
            requested: true,
            retained: true,
            clock_wait: 7
        }
    );
    let writes = s.with_device(|dev, _| dev.writes.len());
    s.run(d.acquire(&s)).unwrap();
    s.run(d.sync(&s)).unwrap();
    assert!(!d.inherited());
    s.run(d.acquire(&s)).unwrap();
    s.run(d.release(&s)).unwrap();
    assert_eq!(s.run(d.stop(&s)), Err(Error::Invalid(Invalid::InUse)));
    assert_eq!(s.with_device(|dev, _| dev.writes.len()), writes);
    s.run(d.release(&s)).unwrap();
    assert_eq!(d.state(), State::Idle);
    s.with_device(|dev, _| assert!(dev.writes.iter().all(|v| v & 0x80 != 0)));
    assert_eq!(s.run(d.release(&s)), Err(Error::Invalid(Invalid::Count)));
    s.run(d.stop(&s)).unwrap();
}
#[test]
fn trigger_and_reclaim() {
    let s = Sim::new(Model::default(), DMA_BASE);
    s.with_device(|dev, _| dev.idle = true);
    let mut d = Controller::new(
        s.mmio(),
        Config {
            trigger: true,
            ..Config::DIRECT
        },
    )
    .unwrap();
    s.run(d.start(&s)).unwrap();
    assert!(s.run(d.hardware(&s, true)).is_err());
    s.run(d.acquire(&s)).unwrap();
    s.run(d.hardware(&s, true)).unwrap();
    s.run(hw::wait::delay(&s, us(10)));
    assert_eq!(d.state(), State::Automatic);
    assert!(!d.status().unwrap().powered);
    s.run(d.hardware(&s, false)).unwrap();
    assert!(d.status().unwrap().powered);
    s.run(d.release(&s)).unwrap();
    assert!(!d.status().unwrap().powered);
}
#[test]
fn shared_vote() {
    let s = Sim::new(
        Model::new(ModelConfig {
            ctrl: PWR_ON | SW_COLLAPSE,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    s.with_device(|dev, _| dev.other_vote = true);
    let mut d = Controller::new(s.mmio(), Config::VOTED).unwrap();
    s.run(d.start(&s)).unwrap();
    assert!(!d.inherited());
    s.run(d.acquire(&s)).unwrap();
    let before = s.now();
    s.run(d.release(&s)).unwrap();
    assert!(s.now().since(before) >= us(100));
    let status = d.status().unwrap();
    assert!(status.powered && !status.requested);
}
#[test]
fn timeout() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut d = Controller::new(s.mmio(), Config::DIRECT).unwrap();
    s.run(d.start(&s)).unwrap();
    s.with_device(|dev, _| dev.inject(Some(Inject::Stuck)));
    assert!(matches!(
        s.run(d.acquire(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::On,
            ..
        })
    ));
    assert_eq!(d.users(), 0);
    assert_eq!(d.state(), State::Failed);
    s.with_device(|dev, _| dev.inject(None));
    s.run(d.restore(&s)).unwrap();
    assert_eq!(d.state(), State::Idle);
    s.run(d.acquire(&s)).unwrap();
    s.with_device(|dev, _| dev.inject(Some(Inject::Stuck)));
    assert!(matches!(
        s.run(d.release(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Off,
            ..
        })
    ));
    assert_eq!(d.users(), 1);
    s.with_device(|dev, _| dev.inject(None));
    s.run(d.restore(&s)).unwrap();
    assert!(d.status().unwrap().powered);
    s.run(d.release(&s)).unwrap();
}
#[test]
fn rejected() {
    let s = Sim::new(Model::default(), DMA_BASE);
    assert!(
        Controller::new(
            s.mmio(),
            Config {
                clock_wait: Some(16),
                ..Config::DIRECT
            }
        )
        .is_err()
    );
    let mut d = Controller::new(s.mmio(), Config::DIRECT).unwrap();
    s.run(d.start(&s)).unwrap();
    s.with_device(|dev, _| dev.inject(Some(Inject::Locked)));
    assert_eq!(s.run(d.acquire(&s)), Err(Error::Device(Fault::Readback(1))));
    s.with_device(|dev, _| dev.vanish());
    assert_eq!(s.run(d.restore(&s)), Err(Error::Gone));
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut d = Controller::new(hw::testing::ZeroMmio, Config::DIRECT).unwrap();
    {
        let mut vote = qcom_gdsc::Vote::new();
        let f = vote.level(&mut d, &h, 1);
        hw::testing::assert_send(&f);
        println!("vote {}", size_of_val(&f));
    }
    {
        let f = d.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = d.acquire(&h);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = d.release(&h);
        hw::testing::assert_send(&f);
        println!("disable {}", size_of_val(&f));
    }
    {
        let f = d.hardware(&h, true);
        hw::testing::assert_send(&f);
        println!("hardware {}", size_of_val(&f));
    }
    {
        let f = d.restore(&h);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn wait_field(raw in any::<u32>(),cycles in any::<u8>()){
let v=takeover(raw,Some(cycles));
prop_assert_eq!(v.is_some(),cycles<=15);
if let Some(v)=v{prop_assert_eq!((v^raw)&!0xf006,0);prop_assert_eq!(Status::decode(v).clock_wait,cycles);}
}
}

#[test]
fn independent_level_consumers_survive_handoff_and_restart() {
    let s = Sim::new(
        Model::new(ModelConfig {
            ctrl: PWR_ON,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut d = Controller::new(s.mmio(), Config::DIRECT).unwrap();
    let [mut a, mut b] = [qcom_gdsc::Vote::new(), qcom_gdsc::Vote::new()];
    let state = Err(Invalid::State.into());
    assert_eq!(s.run(a.level(&mut d, &s, 0)), state);
    s.run(d.start(&s)).unwrap();
    assert!(d.inherited());
    assert_eq!(s.run(a.level(&mut d, &s, 2)), Err(Invalid::Level.into()));
    for v in [&mut a, &mut b] {
        for _ in 0..2 {
            s.run(v.level(&mut d, &s, 1)).unwrap();
        }
        assert!(v.held());
    }
    assert_eq!(d.users(), 2);
    s.run(d.sync(&s)).unwrap();
    for _ in 0..2 {
        s.run(b.level(&mut d, &s, 0)).unwrap();
    }
    assert_eq!(d.users(), 1);
    assert_eq!(s.run(d.stop(&s)), Err(Invalid::InUse.into()));
    assert!(d.status().unwrap().powered);
    s.run(a.level(&mut d, &s, 0)).unwrap();
    s.run(d.stop(&s)).unwrap();
    assert_eq!(s.run(a.level(&mut d, &s, 1)), state);
    s.run(d.start(&s)).unwrap();
    assert!(!d.inherited());
    s.run(a.level(&mut d, &s, 1)).unwrap();
    assert!(d.status().unwrap().powered);
    s.run(a.level(&mut d, &s, 0)).unwrap();
    s.run(d.stop(&s)).unwrap();
}

#[test]
fn interrupted_level_keeps_the_last_reference_until_restore() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut d = Controller::new(s.mmio(), Config::DIRECT).unwrap();
    s.run(d.start(&s)).unwrap();
    let mut v = qcom_gdsc::Vote::new();
    for desired in [1, 0] {
        let old = 1 - desired;
        assert_eq!(s.run_within(us(1), v.level(&mut d, &s, desired)), None);
        assert_eq!(v.held(), old != 0);
        assert_eq!(d.users(), old);
        assert_eq!(s.run(v.level(&mut d, &s, old)), Err(Invalid::State.into()));
        s.run(d.restore(&s)).unwrap();
        assert_eq!(d.status().unwrap().powered, old != 0);
        s.with_device(|m, _| m.inject(Some(Inject::Locked)));
        assert!(s.run(v.level(&mut d, &s, desired)).is_err());
        assert_eq!(v.held(), old != 0);
        s.with_device(|m, _| m.inject(None));
        s.run(d.restore(&s)).unwrap();
        s.run(v.level(&mut d, &s, desired)).unwrap();
        assert_eq!(d.users(), desired);
    }
    s.run(d.stop(&s)).unwrap();
}

#[test]
fn shared_vote_release_outlives_cancellation_and_a_second_interruption() {
    for elapsed in [1, 2, 35, 101] {
        let s = Sim::new(Model::default(), DMA_BASE);
        s.with_device(|dev, _| dev.other_vote = true);
        let mut d = Controller::new(s.mmio(), Config::VOTED).unwrap();
        s.run(d.start(&s)).unwrap();
        let mut v = qcom_gdsc::Vote::new();
        s.run(v.level(&mut d, &s, 1)).unwrap();
        let before = s.now();
        assert_eq!(s.run_within(us(elapsed), v.level(&mut d, &s, 0)), None);
        assert!(v.held());
        assert!(!d.status().unwrap().requested);
        let n = s.with_device(|dev, _| dev.writes.len());
        // The write follows one microsecond of setup, then a post
        // delay of one and a vote-release delay of 100 microseconds.
        assert_eq!(s.run_within(us(101 - elapsed), d.restore(&s)), None);
        assert_eq!(s.with_device(|dev, _| dev.writes.len()), n);
        assert_eq!(d.users(), 1);
        s.run(d.restore(&s)).unwrap();
        let first = s
            .records()
            .into_iter()
            .find_map(|e| match e.record {
                probe::Record::Mmio(io)
                    if io.is_write() && e.at > before && io.value & u64::from(SW_COLLAPSE) == 0 =>
                {
                    Some(e.at)
                }
                _ => None,
            })
            .unwrap();
        assert_eq!(first.since(before), us(102));
        s.run(v.level(&mut d, &s, 0)).unwrap();
        s.run(d.stop(&s)).unwrap();
    }
}

#[test]
fn automatic_handoff_and_reclaim_respect_the_post_interval() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut cfg = Config {
        trigger: true,
        ..Config::DIRECT
    };
    cfg.timeouts.post = us(8);
    let mut d = Controller::new(s.mmio(), cfg).unwrap();
    s.run(d.start(&s)).unwrap();
    s.run(d.acquire(&s)).unwrap();
    for enable in [true, false] {
        // When enabling automatic collapse, the current software
        // request is confirmed and allowed to settle first.
        let setup = if enable { 10 } else { 0 };
        let now = s.now();
        assert_eq!(s.run_within(us(setup + 2), d.hardware(&s, enable)), None);
        assert_eq!(d.status().unwrap().hardware, enable);
        assert_eq!(d.state(), State::Changing);
        let writes = s.with_device(|dev, _| dev.writes.len());
        assert_eq!(s.run_within(us(5), d.restore(&s)), None);
        assert_eq!(s.with_device(|dev, _| dev.writes.len()), writes);
        assert_eq!(s.now().since(now), us(setup + 7));
        s.run(d.restore(&s)).unwrap();
        assert_eq!(d.status().unwrap().hardware, !enable);
        s.run(d.hardware(&s, enable)).unwrap();
    }
    s.run(d.release(&s)).unwrap();
    s.run(d.stop(&s)).unwrap();
}

#[test]
fn interrupted_start_and_failed_release_preserve_their_guard_times() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut d = Controller::new(s.mmio(), Config::VOTED).unwrap();
    assert_eq!(s.run_within(us(4), d.start(&s)), None);
    assert_eq!(d.state(), State::Starting);
    let count = s.records().len();
    assert_eq!(s.run_within(us(97), d.restore(&s)), None);
    assert!(
        !s.records()[count..]
            .iter()
            .any(|e| matches!(e.record, probe::Record::Mmio(_)))
    );
    s.run(d.restore(&s)).unwrap();
    assert_eq!(d.state(), State::Idle);
    s.run(d.acquire(&s)).unwrap();
    s.with_device(|dev, _| dev.inject(Some(Inject::Locked)));
    assert!(matches!(
        s.run(d.release(&s)),
        Err(Error::Device(Fault::Readback(_)))
    ));
    s.with_device(|dev, _| dev.inject(None));
    let count = s.records().len();
    assert_eq!(s.run_within(us(100), d.restore(&s)), None);
    assert!(
        !s.records()[count..]
            .iter()
            .any(|e| matches!(e.record, probe::Record::Mmio(_)))
    );
    s.run(d.restore(&s)).unwrap();
    assert_eq!((d.state(), d.users()), (State::On, 1));
    s.run(d.release(&s)).unwrap();
    s.run(d.stop(&s)).unwrap();
}
