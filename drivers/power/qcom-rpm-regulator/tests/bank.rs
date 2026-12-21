//! Shared physical controllers with distinct logical supply clients.
use hw::{Kind, time::us};
use qcom_rpm_regulator::{
    Config, Controller, Error, Generation, Invalid, Key, Scope, State, Type,
    demand::{Bank, Rail},
};
use regulator::{
    LinearRange,
    demand::{Consumer, Demand, Switch},
    sequence::{Sequence, Step},
};
use rpm::{Resource, Set, Value};
use rpm_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};

const VOLTAGES: &[LinearRange] = &[LinearRange::new(600_000, 0, 60, 10_000)];
const LOW: Demand = Demand {
    enabled: true,
    voltage: Some((710_000, 870_000)),
    load_ua: Some(6100),
};
const HIGH: Demand = Demand {
    enabled: true,
    voltage: Some((720_001, 800_000)),
    load_ua: Some(4000),
};
fn config(id: u32) -> Config {
    Config {
        resource: Resource::new(*b"ldoa", id),
        ty: Type::Ldo(Generation::Pmic5),
        enable_time: us(5),
        slew_uv_per_us: 0,
    }
}
fn value(model: &Model, id: u32, key: Key) -> Option<Value> {
    model.get(Set::Active, config(id).resource, key.code())
}
#[test]
fn ordered_repeated_rail_slots_sum_loads_and_keep_the_survivor() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut model = Model::default();
    let [mut a, mut b] = [1, 2].map(|id| Controller::<2>::new(config(id)));
    s.run(a.start(&mut model, &s)).unwrap();
    s.run(b.start(&mut model, &s)).unwrap();
    let mut seq = Sequence::new([Step::new(1); 3]).unwrap();
    let mut providers = {
        let mut rails = [
            Rail::new(&mut a, VOLTAGES, 10_000),
            Rail::new(&mut b, VOLTAGES, 10_000),
        ];
        let mut bank = Bank::new(&mut rails, &mut model).unwrap();
        let slots = bank
            .consumers([
                (0, 0, Scope::Both),
                (1, 1, Scope::Both),
                (0, 1, Scope::Active),
            ])
            .unwrap();
        let mut providers = Switch::array(slots, [LOW, LOW, HIGH]).unwrap();
        s.run(seq.set(3, &mut providers, &mut bank, &s)).unwrap();
        providers
    };
    assert_eq!(value(&model, 1, Key::LdoMode), Some(Value::Word(7)));
    assert_eq!(value(&model, 1, Key::Voltage), Some(Value::Word(730_000)));
    assert_eq!(value(&model, 2, Key::LdoMode), Some(Value::Word(4)));
    assert_eq!(
        model.get(Set::Sleep, config(1).resource, Key::LdoMode.code()),
        Some(Value::Word(4))
    );
    for target in [2, 0] {
        {
            let mut rails = [
                Rail::new(&mut a, VOLTAGES, 10_000),
                Rail::new(&mut b, VOLTAGES, 10_000),
            ];
            let mut bank = Bank::new(&mut rails, &mut model).unwrap();
            s.run(seq.set(target, &mut providers, &mut bank, &s))
                .unwrap();
        }
        assert_eq!(
            value(&model, 1, Key::LdoMode),
            (target != 0).then_some(Value::Word(4))
        );
        assert_eq!(
            value(&model, 2, Key::Enable),
            (target != 0).then_some(Value::Word(1))
        );
    }
}
#[test]
fn reject_aliases_before_traffic() {
    let mut a = Controller::<2>::new(config(1));
    let mut duplicate = Controller::<2>::new(config(1));
    let mut model = Model::default();
    let mut rails = [
        Rail::new(&mut a, VOLTAGES, 10_000),
        Rail::new(&mut duplicate, VOLTAGES, 10_000),
    ];
    assert!(matches!(
        Bank::new(&mut rails, &mut model),
        Err(Error::Invalid(Invalid::Rail))
    ));
    let bank = Bank::new(&mut rails[..1], &mut model).unwrap();
    for binding in [
        (0, 0, Scope::Both),
        (0, 2, Scope::Active),
        (1, 1, Scope::Sleep),
    ] {
        assert!(matches!(
            bank.consumers([(0, 0, Scope::Active), binding]),
            Err(Error::Invalid(Invalid::Client))
        ));
    }
    assert_eq!(model.sent.len(), 0);
}

#[test]
fn rebind_checked_after_service_recovery() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut a = Controller::<1>::new(config(3));
    let mut b = Controller::<1>::new(config(4));
    let mut model = Model::default();
    s.run(a.start(&mut model, &s)).unwrap();
    s.run(b.start(&mut model, &s)).unwrap();
    model.fail = Some((model.sent.len(), Kind::Gone));
    let mut slot = {
        let mut rails = [Rail::new(&mut a, VOLTAGES, 10_000)];
        let mut bank = Bank::new(&mut rails, &mut model).unwrap();
        let [mut slot] = bank.consumers([(0, 0, Scope::Both)]).unwrap();
        {
            let f = slot.demand(&mut bank, &hw::NopHal, HIGH);
            hw::testing::assert_send(&f);
            println!("bank {}", size_of_val(&f));
            assert_eq!(s.run(f), Err(Error::Gone));
        }
        slot
    };
    assert_eq!(a.state(), State::Failed);
    s.run(a.restore(&mut model, &s)).unwrap();
    let n = model.sent.len();
    for (target, threshold) in [(&mut b, 10_000), (&mut a, 9000)] {
        let mut rails = [Rail::new(target, VOLTAGES, threshold)];
        let mut bank = Bank::new(&mut rails, &mut model).unwrap();
        assert_eq!(
            s.run(slot.demand(&mut bank, &s, HIGH)),
            Err(Error::Invalid(Invalid::Rail))
        );
    }
    assert_eq!(n, model.sent.len());
    let mut rails = [Rail::new(&mut a, VOLTAGES, 10_000)];
    let mut bank = Bank::new(&mut rails, &mut model).unwrap();
    s.run(slot.demand(&mut bank, &s, HIGH)).unwrap();
    assert_eq!(value(&model, 3, Key::Voltage), Some(Value::Word(730_000)));
}
