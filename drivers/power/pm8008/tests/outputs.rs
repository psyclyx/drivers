//! PM8008 vote aggregation, stepping, retention and interrupted writes.
mod common;
use common::{bring_up, world, world_with};
use hw::time::us;
use pm8008::{
    Config, Controller, Drive, Error, Fault, Invalid, Limits, Rail, Reading, Retries, State,
    Timeouts, Unsupported, Wait, regs, wire,
};
use pm8008_model::{Fault as Inject, ModelConfig, ROUTING, chip_enabled, output};
use proptest::prelude::*;
use regulator::{
    Faults, Status,
    demand::{Consumer, Demand, Manager},
};
#[test]
fn probe_and_reject() {
    let (s, mut b, mut c) = world();
    let mut cfg = Config::linux(2, 2);
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Config))
    ));
    cfg.ldo_sid = 1;
    cfg.limits[2].max_uv = 1_503_999;
    assert!(Controller::new(cfg).is_err());
    let addr = ROUTING.addresses[0];
    let chip = b
        .bus_mut()
        .bus
        .target_mut::<qcom_i2c_pmic_model::Pmic>(addr)
        .unwrap();
    chip.bus
        .target::<spmi_model::Ram>(spmi::Peripheral::new(0, 1).unwrap())
        .unwrap()
        .0[5] = 0xf0;
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Unsupported::Part(0x51, 0xf0).into())
    );
    assert_eq!(b.bus_mut().transfers, 1);
    assert_eq!(c.state(), State::New);
    b.bus_mut().vanish();
    assert_eq!(s.run(c.start(&mut b, &s)), Err(Error::Gone));
}
#[test]
fn votes_and_parent() {
    let (s, mut b, mut c) = world_with(ModelConfig {
        enabled: 1,
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    assert!(chip_enabled(&mut b.bus_mut().bus));
    assert_eq!(c.inputs().unwrap(), [753_000, 0, 0, 0, 0]);
    let out = s
        .run(c.set_voltage(&mut b, &s, Rail::L2, 1_000_001, 1_008_000))
        .unwrap();
    assert_eq!(out.uv, 1_008_000);
    s.run(c.set_enabled(&mut b, &s, Rail::L2, true)).unwrap();
    assert_eq!(c.inputs().unwrap()[0], 1_233_000);
    s.run(c.set_enabled(&mut b, &s, Rail::L1, false)).unwrap();
    assert!(chip_enabled(&mut b.bus_mut().bus));
    s.run(c.vote_chip(&mut b, &s, true)).unwrap();
    s.run(c.set_enabled(&mut b, &s, Rail::L2, false)).unwrap();
    assert!(chip_enabled(&mut b.bus_mut().bus));
    s.run(c.vote_chip(&mut b, &s, false)).unwrap();
    assert!(!chip_enabled(&mut b.bus_mut().bus));
    c.stop(&s).unwrap();
}
#[test]
fn all_rails_and_suspend() {
    let (s, mut b, mut c) = bring_up();
    for rail in Rail::ALL {
        let cfg = Limits::linux(rail);
        let hi = cfg.max_uv;
        assert_eq!(
            s.run(c.set_voltage(&mut b, &s, rail, hi - 7000, hi - 1)),
            Err(Invalid::Voltage.into())
        );
        s.run(c.set_voltage(&mut b, &s, rail, hi, hi)).unwrap();
        s.run(c.strong_pull_down(&mut b, &s, rail, true)).unwrap();
        assert_eq!(s.run(c.set_load(&mut b, &s, rail, 0)), Ok(Drive::Idle));
        s.run(c.set_enabled(&mut b, &s, rail, true)).unwrap();
        assert_eq!(
            s.run(c.strong_pull_down(&mut b, &s, rail, false)),
            Err(Invalid::Live.into())
        );
        let st = s.run(c.status(&mut b, &s, rail)).unwrap();
        assert_eq!((st.status, st.mode), (Status::On, Some(Drive::Idle)));
        assert_eq!(
            s.run(c.set_load(&mut b, &s, rail, cfg.hpm_min_ua)),
            Ok(Drive::Normal)
        );
        let o = output(&mut b.bus_mut().bus, rail);
        assert_eq!(o.byte(regs::LDO_MODE_CTL1), 0xa7);
        assert_eq!(o.byte(regs::LDO_ENABLE), 0xc0);
        assert_eq!(o.byte(regs::LDO_PD_CTL), 0x80);
    }
    c.suspend(&s).unwrap();
    let was = b.bus_mut().transfers;
    for rail in Rail::ALL {
        let hi = Limits::linux(rail).max_uv;
        assert_eq!(s.run(c.voltage(&mut b, &s, rail)), Ok(hi));
        assert_eq!(
            s.run(c.set_voltage(&mut b, &s, rail, 0, hi)).unwrap().uv,
            hi
        );
        assert_eq!(
            s.run(c.set_enabled(&mut b, &s, rail, false)),
            Err(Invalid::State.into())
        );
        s.run(c.set_enabled(&mut b, &s, rail, true)).unwrap();
    }
    assert_eq!(b.bus_mut().transfers, was);
    c.resume(&s).unwrap();
    for rail in Rail::ALL {
        s.run(c.set_enabled(&mut b, &s, rail, false)).unwrap();
    }
    assert!(!chip_enabled(&mut b.bus_mut().bus));
}
#[test]
fn stepped_startup_and_live_voltage() {
    let (s, mut b, mut c) = world_with(ModelConfig {
        ready_after: 2,
        stepper: [3; 7],
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    let before = s.now();
    let rail = Rail::L2;
    s.run(c.set_enabled(&mut b, &s, rail, true)).unwrap();
    assert_eq!(s.now().since(before), us(3 * (1 + 110)));
    let before = s.now();
    s.run(c.set_voltage(&mut b, &s, rail, 1_008_000, 1_008_000))
        .unwrap();
    assert_eq!(s.now().since(before), us(100));
}
#[test]
fn startup_fault_does_not_drop_peer() {
    let (s, mut b, mut c) = bring_up();
    let rail = Rail::L3;
    s.run(c.set_enabled(&mut b, &s, Rail::L4, true)).unwrap();
    output(&mut b.bus_mut().bus, rail).inject(Inject::Stuck(true));
    let err = s.run(c.set_enabled(&mut b, &s, rail, true)).unwrap_err();
    assert!(matches!(
        err,
        Error::Timeout {
            waiting_for: Wait::Ready(3),
            ..
        }
    ));
    assert!(chip_enabled(&mut b.bus_mut().bus));
    assert!(!c.settings(rail).unwrap().enabled);
    assert_eq!(
        output(&mut b.bus_mut().bus, rail).byte(regs::LDO_ENABLE),
        0x40
    );
    s.run(c.set_enabled(&mut b, &s, Rail::L4, false)).unwrap();
    output(&mut b.bus_mut().bus, rail).inject(Inject::OverCurrent);
    assert_eq!(
        s.run(c.set_enabled(&mut b, &s, rail, true)),
        Err(Fault::Current(3).into())
    );
    assert_eq!(c.take_overcurrent(), rail.bit());
    assert!(!chip_enabled(&mut b.bus_mut().bus));
}
#[test]
fn clear_versus_broadcast() {
    let (s, mut b, mut c) = bring_up();
    s.run(c.ocp_irq_mode(&mut b, &s, true)).unwrap();
    let both = Rail::L1.bit() | Rail::L7.bit();
    for rail in [Rail::L1, Rail::L7] {
        s.run(c.broadcast(&mut b, &s, rail, true)).unwrap();
        output(&mut b.bus_mut().bus, rail).inject(Inject::OverCurrent);
    }
    assert_eq!(s.run(c.on_irq(&mut b, &s)), Ok(both));
    assert_eq!(s.run(c.on_irq(&mut b, &s)), Ok(0));
    assert_eq!(c.take_overcurrent(), both);
    assert_eq!(c.take_overcurrent(), 0);
    assert_eq!(
        output(&mut b.bus_mut().bus, Rail::L1).byte(regs::LDO_OCP_CTL1),
        4
    );
    s.run(c.ocp_irq_mode(&mut b, &s, false)).unwrap();
}
#[test]
fn torn_voltage_and_cancel() {
    let (s, mut b, mut c) = bring_up();
    let rail = Rail::L1;
    for fault in [Inject::LostHigh, Inject::NakHigh] {
        output(&mut b.bus_mut().bus, rail).inject(fault);
        let e = s
            .run(c.set_voltage(&mut b, &s, rail, 1_200_000, 1_200_000))
            .unwrap_err();
        assert!(matches!(
            e,
            Error::Device(Fault::Bus(_) | Fault::Readback(1))
        ));
        assert_eq!(c.state(), State::Updating);
        assert!(c.settings(rail).is_none());
        c.stop(&s).unwrap_err();
        s.run(c.restore(&mut b, &s)).unwrap();
        assert_eq!(s.run(c.voltage(&mut b, &s, rail)), Ok(528_000));
    }
    assert!(
        s.run_within(us(1), c.set_enabled(&mut b, &s, rail, true))
            .is_none()
    );
    assert!(chip_enabled(&mut b.bus_mut().bus));
    assert_eq!(c.state(), State::Updating);
    s.run(c.restore(&mut b, &s)).unwrap();
    assert!(!chip_enabled(&mut b.bus_mut().bus));
    s.run(c.set_enabled(&mut b, &s, rail, true)).unwrap();
    assert!(
        s.run_within(us(1), c.set_voltage(&mut b, &s, rail, 1_200_000, 1_200_000))
            .is_none()
    );
    s.run(c.restore(&mut b, &s)).unwrap();
    assert_eq!(s.run(c.voltage(&mut b, &s, rail)), Ok(528_000));
}
proptest! {
#[test]
fn fields(i in 0..7usize,min in 300_000..3_500_000u32,span in 0..500_000u32,step in any::<u8>(),load in any::<u32>(),flags in any::<u8>(),enabled in any::<bool>()){
let rail=Rail::ALL[i];
let cfg=Limits::linux(rail);
let got=cfg.select(rail,min,min+span);
let expected=(cfg.min_uv..=cfg.max_uv).step_by(8000).find(|v|(min..=min+span).contains(v));
prop_assert_eq!(got.map(|v|v.uv),expected);
prop_assert_eq!(cfg.drive(load)==Drive::Idle,load<cfg.hpm_min_ua);
let rate=[38_400,19_200,9600,4800][usize::from(step%4)];
prop_assert_eq!(wire::slew(step),rate);
prop_assert_eq!(Timeouts::LINUX.ready_bound(Retries::LINUX,min,step).limit,us(10*(20+u64::from(min.div_ceil(rate)))));
let reading=Reading::decode(enabled,flags);
prop_assert_eq!(reading.faults.contains(Faults::OVER_CURRENT),flags&0x20!=0);
prop_assert_eq!(reading.status==Status::Off,!enabled);
prop_assert_eq!(reading.status==Status::Bypass,enabled&&flags&0xa3==0x80);
}
}
#[test]
fn send() {
    let hal = hw::NopHal::new();
    let mut b = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();

    let mut b = qcom_i2c_pmic::Controller::new(&mut b, ROUTING).unwrap();
    let mut c = Controller::new(Config::linux(0, 1)).unwrap();
    {
        let mut manager = Manager::new([Rail::L1]);
        let [mut slot] = manager.consumers([0]).unwrap();
        let mut bank = manager.bind(&mut c, &mut b);
        let f = slot.demand(&mut bank, &hal, VOTE);
        hw::testing::assert_send(&f);
        println!("demand {}", size_of_val(&f));
    }
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.set_enabled(&mut b, &hal, Rail::L1, true);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.set_voltage(&mut b, &hal, Rail::L1, 800_000, 840_000);
        hw::testing::assert_send(&f);
        println!("voltage {}", size_of_val(&f));
    }
    {
        let f = c.on_irq(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("irq {}", size_of_val(&f));
    }
    {
        let f = c.restore(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
}

const VOTE: Demand = Demand {
    voltage: Some((900_001, 928_000)),
    load_ua: Some(21_000),
    enabled: true,
};
const SHARE: Demand = Demand {
    voltage: Some((919_000, 950_000)),
    load_ua: Some(9_000),
    enabled: true,
};

#[test]
fn shared_physical_outputs_and_prospective_parent_headroom() {
    let (s, mut transport, mut c) = bring_up();
    let mut votes = Manager::new([Rail::L1, Rail::L1, Rail::L2]);
    let [mut client, mut b_peer, mut second] = votes.consumers([0, 1, 2]).unwrap();
    let first = votes.preview(&client, VOTE).unwrap();
    assert_eq!(
        c.planned_inputs(client.id(), first).unwrap(),
        [1_129_000, 0, 0, 0, 0]
    );
    s.run(client.demand(&mut votes.bind(&mut c, &mut transport), &s, VOTE))
        .unwrap();
    assert_eq!(c.settings(Rail::L1).unwrap().primary, Drive::Idle.code());
    assert_eq!(c.inputs().unwrap()[0], 1_129_000);
    let both = votes.preview(&b_peer, SHARE).unwrap();
    assert_eq!(c.planned_inputs(b_peer.id(), both).unwrap()[0], 1_145_000);
    s.run(b_peer.demand(&mut votes.bind(&mut c, &mut transport), &s, SHARE))
        .unwrap();
    let settings = c.settings(Rail::L1).unwrap();
    assert_eq!(settings.uv, 920_000);
    assert_eq!(settings.primary, Drive::Normal.code());
    let high = Demand {
        voltage: Some((1_200_000, 1_200_000)),
        ..Demand::ON
    };
    s.run(second.demand(&mut votes.bind(&mut c, &mut transport), &s, high))
        .unwrap();
    assert_eq!(c.inputs().unwrap()[0], 1_425_000);
    let next = votes.preview(&b_peer, Demand::OFF).unwrap();
    assert_eq!(
        c.planned_inputs(b_peer.id(), next).unwrap(),
        c.inputs().unwrap()
    );
    s.run(b_peer.demand(&mut votes.bind(&mut c, &mut transport), &s, Demand::OFF))
        .unwrap();
    let settings = c.settings(Rail::L1).unwrap();
    assert!(settings.enabled);
    assert_eq!(
        (settings.primary, settings.uv),
        (Drive::Idle.code(), 904_000)
    );
    s.run(second.demand(&mut votes.bind(&mut c, &mut transport), &s, Demand::OFF))
        .unwrap();
    assert_eq!(c.inputs().unwrap()[0], 1_129_000);
    assert!(chip_enabled(&mut transport.bus_mut().bus));
    s.run(client.demand(&mut votes.bind(&mut c, &mut transport), &s, Demand::OFF))
        .unwrap();
    assert!(!chip_enabled(&mut transport.bus_mut().bus));
    c.stop(&s).unwrap();
}

#[test]
fn reject_unrepresentable_range_and_restore_torn_replacement() {
    let (s, mut transport, mut c) = bring_up();
    let mut votes = Manager::new([Rail::L1]);
    let [mut client] = votes.consumers([0]).unwrap();
    let impossible = Demand {
        voltage: Some((900_001, 903_999)),
        ..VOTE
    };
    let before = transport.bus_mut().transfers;
    assert!(
        s.run(client.demand(&mut votes.bind(&mut c, &mut transport), &s, impossible))
            .is_err()
    );
    assert_eq!(transport.bus_mut().transfers, before);
    assert_eq!(votes.pending(), None);
    s.run(client.demand(&mut votes.bind(&mut c, &mut transport), &s, VOTE))
        .unwrap();
    let old = c.settings(Rail::L1).unwrap();
    output(&mut transport.bus_mut().bus, Rail::L1).inject(Inject::NakHigh);
    assert!(
        s.run(client.demand(&mut votes.bind(&mut c, &mut transport), &s, SHARE))
            .is_err()
    );
    assert_eq!(votes.pending(), Some(Rail::L1));
    assert_eq!(votes.aggregate(Rail::L1), VOTE);
    assert_eq!(c.state(), State::Updating);
    assert!(
        s.run(votes.bind(&mut c, &mut transport).recover(&s))
            .is_err()
    );
    s.run(c.restore(&mut transport, &s)).unwrap();
    s.run(votes.bind(&mut c, &mut transport).recover(&s))
        .unwrap();
    assert_eq!(votes.pending(), None);
    assert_eq!(c.settings(Rail::L1), Some(old));
    assert_eq!(
        s.run(c.voltage(&mut transport, &s, Rail::L1)).unwrap(),
        old.uv
    );
    s.run(client.demand(&mut votes.bind(&mut c, &mut transport), &s, Demand::OFF))
        .unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn physical_vote_cancellation_at_every_transfer_boundary() {
    let mut count = 0;
    for nth in 1..=32 {
        let (s, transport, mut c) = bring_up();
        let mut votes = Manager::new([Rail::L1]);
        let [mut client] = votes.consumers([0]).unwrap();
        let mut paused = spmi_model::PauseAfter::new(transport, nth);
        let result = s.run_within(
            us(5000),
            client.demand(&mut votes.bind(&mut c, &mut paused), &s, VOTE),
        );
        let mut transport = paused.into_inner();
        if let Some(done) = result {
            done.unwrap();
            s.run(client.demand(&mut votes.bind(&mut c, &mut transport), &s, Demand::OFF))
                .unwrap();
            c.stop(&s).unwrap();
            break;
        }
        count += 1;
        assert_eq!(votes.pending(), Some(Rail::L1));
        if c.state() == State::Updating {
            s.run(c.restore(&mut transport, &s)).unwrap();
        }
        s.run(votes.bind(&mut c, &mut transport).recover(&s))
            .unwrap();
        assert_eq!(votes.pending(), None);
        assert_eq!(c.inputs().unwrap(), [0; 5]);
        assert!(!chip_enabled(&mut transport.bus_mut().bus));
        assert_eq!(
            s.run(c.status(&mut transport, &s, Rail::L1))
                .unwrap()
                .status,
            Status::Off
        );
        c.stop(&s).unwrap();
    }
    assert!((8..32).contains(&count));
    println!("physical cancellation {count}");
}
