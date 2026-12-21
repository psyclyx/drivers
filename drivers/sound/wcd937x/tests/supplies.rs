//! External static and buck supplies over combined regulator and codec paths.
mod common;
use common::{Plan, capture, clock, empty, links, playback, rx, settings, swr, tx};
use hw::{
    Diag, Kind, NopHal, Sleep,
    testing::ZeroMmio,
    time::{ms, us},
};
use qcom_rpm_regulator::{
    Config, Controller as Ldo, Generation, Key, Scope, State as PowerState, Type,
    demand::{Bank, Rail, Slot},
};
use regulator::{
    LinearRange,
    demand::{Demand, Switch},
    sequence::Step,
};
use rpm::{Resource, Rpm, Set, Value};
use rpm_model::Model;
use soundwire::Direction;
use wcd937x::{Controller, Error, Invalid, State, Variant, supplies::Supplies};
use wcd937x_model::{ModelConfig, Reset};

const STATIC: usize = 3;
const TARGETS: [Demand; 4] = [
    demand(905_000, 6300),
    demand(940_000, 4800),
    demand(1_510_000, 8100),
    demand(1_470_000, 14_300),
];
const SELECTORS: &[LinearRange] = &[LinearRange::new(700_000, 0, 120, 10_000)];
const fn demand(lo: u32, load: u32) -> Demand {
    Demand {
        enabled: true,
        voltage: Some((lo, lo + 100_000)),
        load_ua: Some(load),
    }
}
fn rail(id: u32) -> Config {
    Config {
        resource: Resource::new(*b"ldoa", id),
        ty: Type::Ldo(Generation::Pmic5),
        enable_time: us(50),
        slew_uv_per_us: 0,
    }
}
type Regulators = [Ldo<2>; 3];
async fn ready<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
) -> Result<Regulators, Kind> {
    let mut regulators = [1, 2, 3].map(|i| Ldo::new(rail(i)));
    for r in &mut regulators {
        r.start(b, h).await.map_err(|e| e.kind())?;
    }
    Ok(regulators)
}
fn bind(r: &mut Regulators) -> [Rail<'_, 2>; 3] {
    r.each_mut().map(|c| Rail::new(c, SELECTORS, 10_000))
}
fn slots<B: ?Sized>(bank: &Bank<'_, '_, B, 2>) -> [Switch<Slot>; 4] {
    let slots = bank
        .consumers([
            (0, 0, Scope::Both),
            (0, 1, Scope::Both),
            (1, 0, Scope::Both),
            (2, 0, Scope::Both),
        ])
        .unwrap();
    Switch::array(slots, TARGETS).unwrap()
}
fn supplies() -> Supplies<4> {
    Supplies::new([Step::new(1); 4]).unwrap()
}
fn plan() -> Plan {
    Plan::new(Direction::Playback, playback().signals().unwrap())
}

async fn cycle<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(b: &mut B, h: &H) -> Result<(), Kind> {
    let mut r = ready(b, h).await?;
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, b).unwrap();
    let mut votes = slots(&bank);
    let mut power = supplies();
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    power
        .port(&mut votes, &mut bank)
        .power_up(&codec, h)
        .await
        .map_err(|e| e.kind())?;
    assert_eq!(power.held(), STATIC);
    let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
    codec
        .reset(&mut pin, h, Reset::LINE)
        .await
        .map_err(|e| e.kind())?;
    codec
        .start(&mut tx, h, links())
        .await
        .map_err(|e| e.kind())?;
    power
        .port(&mut votes, &mut bank)
        .play(&mut codec, &mut tx, &mut rx, h, playback(), plan().routes())
        .await
        .map_err(|e| e.kind())?;
    assert!(power.buck());
    codec
        .stop_playback(&mut tx, &mut rx, h, empty())
        .await
        .map_err(|e| e.kind())?;
    assert!(power.buck());
    codec.stop(&mut tx, h).await.map_err(|e| e.kind())?;
    power
        .port(&mut votes, &mut bank)
        .power_down(&codec, h)
        .await
        .map_err(|e| e.kind())?;
    assert_eq!(power.held(), 0);
    for ldo in &mut r {
        ldo.stop(b, h).await.map_err(|e| e.kind())?;
    }
    Ok(())
}

#[test]
fn rpm_ipcc_removal() {
    qcom_rpm_model::link::sweep(&async |port, h| {
        let mut scratch = [0; 320];
        let mut service =
            qcom_rpm::Controller::<1>::new(qcom_rpm_model::CONFIG, &mut scratch, &mut [])
                .map_err(|e| e.kind())?;
        service.start(h).map_err(|e| e.kind())?;
        cycle(&mut service.bus(port), h).await?;
        service.stop(h).map_err(|e| e.kind())
    });
}
#[test]
fn two_codec_loads_share_one_high_power_vote() {
    let h = clock();
    let mut fw = Model::default();
    h.run_within(ms(250), cycle(&mut fw, &h)).unwrap().unwrap();
    let history: Vec<_> = fw
        .sent
        .iter()
        .filter(|m| m.set == Set::Active)
        .map(|m| m.resource.id)
        .collect();
    assert_eq!(history, [1, 1, 2, 3, 3, 2, 1, 1]);
    assert!(
        fw.sent[1]
            .values
            .iter()
            .any(|v| v.key == Key::LdoMode.code() && v.value == Value::Word(7))
    );
    for id in 1..=3 {
        assert_eq!(
            fw.get(Set::Active, rail(id).resource, Key::Enable.code()),
            None
        );
    }
}

#[test]
fn buck_reuse_and_capture_only_suspend() {
    let h = clock();
    let mut fw = Model::default();
    let mut r = h.run(ready(&mut fw, &h)).unwrap();
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    let mut votes = slots(&bank);
    let mut power = supplies();
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    let out = plan();
    let mut control = power.port(&mut votes, &mut bank);
    h.run(control.power_up(&codec, &h)).unwrap();
    h.run(codec.start(&mut tx, &h, links())).unwrap();
    assert_eq!(
        h.run(control.power_down(&codec, &h)),
        Err(Error::Invalid(Invalid::State))
    );
    let start = h.now();
    h.run(control.play(&mut codec, &mut tx, &mut rx, &h, playback(), out.routes()))
        .unwrap();
    let cold = h.now().since(start);
    assert_eq!(
        h.run(control.suspend(&codec, &h)),
        Err(Error::Invalid(Invalid::Busy))
    );
    h.run(codec.stop_playback(&mut tx, &mut rx, &h, empty()))
        .unwrap();
    let start = h.now();
    h.run(control.play(&mut codec, &mut tx, &mut rx, &h, playback(), out.routes()))
        .unwrap();
    let warm = h.now().since(start);
    assert_eq!(cold, warm + settings().timeouts.supply + us(50));
    h.run(codec.stop_playback(&mut tx, &mut rx, &h, empty()))
        .unwrap();
    let input = Plan::new(
        Direction::Capture,
        capture().signals(Variant::Wcd9375).unwrap(),
    );
    h.run(codec.record(&mut tx, &h, capture(), input.routes()))
        .unwrap();
    h.run(control.suspend(&codec, &h)).unwrap();
    assert_eq!(codec.capture(), Some(capture()));
    h.run(codec.stop_recording(&mut tx, &h, empty())).unwrap();
    assert_eq!(power.held(), STATIC);
    assert!(!power.buck());
    assert_eq!(
        fw.sent
            .iter()
            .filter(|m| m.resource == rail(3).resource)
            .count(),
        2
    );
}
#[test]
fn configuration_errors_do_not_raise_the_buck() {
    assert!(Supplies::<0>::new([]).is_err());
    assert!(Supplies::new([Step::new(0)]).is_err());
    let h = clock();
    let mut fw = Model::default();
    let mut r = h.run(ready(&mut fw, &h)).unwrap();
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    let mut votes = slots(&bank);
    let mut power = supplies();
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    h.run(codec.start(&mut tx, &h, links())).unwrap();
    let mut control = power.port(&mut votes, &mut bank);
    assert_eq!(
        h.run(control.play(
            &mut codec,
            &mut tx,
            &mut rx,
            &h,
            playback(),
            plan().routes()
        )),
        Err(Error::Invalid(Invalid::State))
    );
    let mut path = plan();
    path.bindings.clear();
    assert_eq!(
        h.run(control.play(&mut codec, &mut tx, &mut rx, &h, playback(), path.routes())),
        Err(Error::Invalid(Invalid::Route))
    );
    codec.bind_links(&tx, &rx, &h).unwrap();
    rx.generation = Some(2);
    assert_eq!(
        h.run(control.play(
            &mut codec,
            &mut tx,
            &mut rx,
            &h,
            playback(),
            plan().routes()
        )),
        Err(Error::Gone)
    );
    assert_eq!(power.held(), 0);
    assert_eq!(fw.sent.len(), 0);
}
#[test]
fn interrupted_enable_unwinds_after_provider_restore() {
    let h = clock();
    let mut fw = Model::default();
    let mut r = h.run(ready(&mut fw, &h)).unwrap();
    let mut power = supplies();
    let codec = Controller::new(settings()).unwrap();
    let mut votes = {
        let mut rails = bind(&mut r);
        let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
        let mut votes = slots(&bank);
        let mut control = power.port(&mut votes, &mut bank);
        assert!(hw::exec::step(core::pin::pin!(control.power_up(&codec, &h))).is_pending());
        assert_eq!(
            h.run(control.power_up(&codec, &h)),
            Err(Error::Invalid(Invalid::State))
        );
        votes
    };
    assert_eq!(power.held(), 1);
    assert!(power.pending());
    assert_eq!(r[0].state(), PowerState::Changing);
    h.run(r[0].restore(&mut fw, &h)).unwrap();
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    h.run(power.port(&mut votes, &mut bank).power_down(&codec, &h))
        .unwrap();
    assert_eq!(power.held(), 0);
    assert_eq!(
        fw.get(Set::Active, rail(1).resource, Key::Enable.code()),
        None
    );
}
#[test]
fn failed_buck_can_be_released_after_provider_recovery() {
    let h = clock();
    let mut fw = Model::default();
    let mut r = h.run(ready(&mut fw, &h)).unwrap();
    let mut power = supplies();
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    let mut votes = {
        let mut rails = bind(&mut r);
        let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
        let mut votes = slots(&bank);
        h.run(power.port(&mut votes, &mut bank).power_up(&codec, &h))
            .unwrap();
        votes
    };
    h.run(codec.start(&mut tx, &h, links())).unwrap();
    fw.fail = Some((fw.sent.len(), Kind::Gone));
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    assert_eq!(
        h.run(power.port(&mut votes, &mut bank).play(
            &mut codec,
            &mut tx,
            &mut rx,
            &h,
            playback(),
            plan().routes()
        )),
        Err(Error::Gone)
    );
    assert_eq!(codec.state(), State::Running);
    assert_eq!(codec.playback(), None);
    assert_eq!(power.held(), 4);
    assert!(power.pending());
    h.run(r[2].restore(&mut fw, &h)).unwrap();
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    h.run(power.port(&mut votes, &mut bank).suspend(&codec, &h))
        .unwrap();
    assert_eq!(power.held(), STATIC);
    assert!(!power.pending());
}

#[test]
fn send() {
    let mut fw = Model::default();
    let mut r = [1, 2, 3].map(|i| Ldo::new(rail(i)));
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    let mut votes = slots(&bank);
    let mut power = supplies();
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = qcom_swr::Controller::<_, 8>::new(ZeroMmio, None, swr()).unwrap();
    let mut rx = qcom_swr::Controller::<_, 8>::new(ZeroMmio, None, swr()).unwrap();
    let mut control = power.port(&mut votes, &mut bank);
    let h = NopHal;
    {
        let f = control.power_up(&codec, &h);
        hw::testing::assert_send(&f);
        println!("power_up {}", size_of_val(&f));
    }
    {
        let out = plan();
        let f = control.play(&mut codec, &mut tx, &mut rx, &h, playback(), out.routes());
        hw::testing::assert_send(&f);
        println!("powered_play {}", size_of_val(&f));
    }
}

#[test]
fn cancelling_the_analog_transition_keeps_power_until_reset() {
    let h = clock();
    let mut fw = Model::default();
    let mut r = h.run(ready(&mut fw, &h)).unwrap();
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    let mut votes = slots(&bank);
    let mut power = supplies();
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    h.run(power.port(&mut votes, &mut bank).power_up(&codec, &h))
        .unwrap();
    h.run(codec.start(&mut tx, &h, links())).unwrap();
    let mut control = power.port(&mut votes, &mut bank);
    // The provider settles at 50 µs. Drop the future during the codec's
    // additional 200 µs settling interval, before the first DAC write.
    assert_eq!(
        h.run_within(
            us(100),
            control.play(
                &mut codec,
                &mut tx,
                &mut rx,
                &h,
                playback(),
                plan().routes()
            )
        ),
        None
    );
    assert_eq!(codec.state(), State::Changing);
    assert_eq!(
        h.run(control.suspend(&codec, &h)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(
        h.run(control.power_down(&codec, &h)),
        Err(Error::Invalid(Invalid::State))
    );
    assert!(power.buck());
    let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
    assert!(
        h.run_within(ms(1), codec.reset_checked(&mut pin, &h, Reset::LINE))
            .is_none()
    );
    assert_eq!(codec.state(), State::Reset);
    assert_eq!(
        h.run(power.port(&mut votes, &mut bank).power_down(&codec, &h)),
        Err(Error::Invalid(Invalid::State))
    );
    assert!(power.buck());
    h.run(codec.reset_checked(&mut pin, &h, Reset::LINE))
        .unwrap();
    h.run(power.port(&mut votes, &mut bank).power_down(&codec, &h))
        .unwrap();
    assert_eq!(power.held(), 0);
}
#[test]
fn cancelled_suspend_must_finish_before_new_playback() {
    let h = clock();
    let mut fw = Model::default();
    let mut r = h.run(ready(&mut fw, &h)).unwrap();
    let mut rails = bind(&mut r);
    let mut bank = Bank::new(&mut rails, &mut fw).unwrap();
    let mut votes = slots(&bank);
    let mut steps = [Step::new(1); 4];
    steps[3].after_off = us(300);
    let mut power = Supplies::new(steps).unwrap();
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    let mut control = power.port(&mut votes, &mut bank);
    h.run(control.power_up(&codec, &h)).unwrap();
    h.run(codec.start(&mut tx, &h, links())).unwrap();
    h.run(control.play(
        &mut codec,
        &mut tx,
        &mut rx,
        &h,
        playback(),
        plan().routes(),
    ))
    .unwrap();
    h.run(codec.stop_playback(&mut tx, &mut rx, &h, empty()))
        .unwrap();
    assert_eq!(h.run_within(us(150), control.suspend(&codec, &h)), None);
    assert!(power.pending());
    let mut control = power.port(&mut votes, &mut bank);
    assert_eq!(
        h.run(control.play(
            &mut codec,
            &mut tx,
            &mut rx,
            &h,
            playback(),
            plan().routes()
        )),
        Err(Error::Invalid(Invalid::State))
    );
    h.run(control.suspend(&codec, &h)).unwrap();
    assert!(!power.pending());
    assert_eq!(power.held(), STATIC);
}
