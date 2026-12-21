//! Temperature stage transitions, critical trips and handoff failures.
use core::pin::pin;
use hw::{Kind, NopHal, exec::step, irq::Trigger, testing::ZeroMmio};
use proptest::prelude::*;
use qcom_vadc::{
    Controller as Adc,
    Generation::Adc5,
    channel::Thermometer,
    scale::{Divider, Temperature},
};
use qcom_vadc_model::{Page as AdcPage, channel, config};
use qpnp::{
    Error, Fault, Invalid, TempAlarm, Unsupported,
    alarm::{Config, Control, Revision, Sample, Source, State},
};
use qpnp_model::{Fault as Inject, ModelConfig, Page, THERMAL};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, PauseAfter, TargetBus};
use thermal::Zones;
const STAGES: Config = Config {
    page: THERMAL,
    control: Control::Supervised,
    source: Source::Stages,
    critical: Some(114_000),
};
const MEASURE: Config = Config {
    source: Source::Adc,
    ..STAGES
};
fn world(subtype: u8, digital: u16) -> (Sim<FlatRegs>, TargetBus) {
    let m = Page::with_config(ModelConfig {
        addr: THERMAL,
        thermal_type: subtype,
        thermal_rev: digital,
    });
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        qcom_vadc_model::bus().with(THERMAL, m),
    )
}
fn page(b: &mut TargetBus) -> &mut Page {
    b.target(THERMAL).unwrap()
}
fn adc(engine: &mut Adc) -> Thermometer<'_> {
    Thermometer {
        adc: engine,
        channel: channel(Adc5),
        divider: Divider::UNITY,
        scale: Temperature::Die5,
    }
}
fn input(b: &mut TargetBus, raw: u16) {
    b.target::<AdcPage>(config(Adc5, false).page)
        .unwrap()
        .level(channel(Adc5).id, raw);
}
#[test]
fn transitions() {
    let (h, mut b) = world(9, 0x0102);
    let mut c = TempAlarm::new(STAGES);
    page(&mut b).set(0x40, 0xb4);
    page(&mut b).set(0x46, 0x75);
    assert_eq!(b.log.len(), 0);
    assert_eq!(c.cached_temperature(()), None);
    h.run(c.start(&mut b, &h)).unwrap();
    assert_eq!(c.revision().unwrap().trigger(), Trigger::Both);
    assert!(c.needs_rearm());
    assert_eq!(page(&mut b).reg(0x40), 0xfd);
    assert_eq!(page(&mut b).reg(0x46), 0xf5);
    assert_eq!(c.cached_temperature(()), Some(37_000));
    for (raw, stage, temp) in [
        (1, 1, 97_000),
        (2, 1, 97_000),
        (3, 2, 117_000),
        (7, 3, 147_000),
        (6, 3, 147_000),
        (4, 2, 143_000),
        (2, 1, 113_000),
        (0, 0, 93_000),
    ] {
        assert!(page(&mut b).thermal_state(raw));
        assert_eq!(b.pending(THERMAL), u8::from(stage != 0));
        assert_eq!(
            h.run(c.sample(&mut b, &h)),
            Ok(Sample {
                stage,
                temperature: temp
            })
        );
        assert_eq!(c.cached_temperature(()), Some(temp));
    }
    h.run(c.set_critical(&mut b, &h, Some(140_000))).unwrap();
    assert_eq!(page(&mut b).reg(0x40), 0xbf);
    assert!(!c.needs_rearm());
    h.run(c.set_critical(&mut b, &h, Some(125_000))).unwrap();
    assert!(c.needs_rearm());
    h.run(c.stop(&mut b, &h)).unwrap();
    assert_eq!(page(&mut b).reg(0x40), 0xbf);
    assert_eq!(page(&mut b).reg(0x46), 0xf5);
    assert_eq!(c.cached_temperature(()), None);
}
#[test]
fn observe_and_revisions() {
    let (h, mut b) = world(8, 0x0200);
    let mut c = TempAlarm::new(Config {
        control: Control::Observe,
        ..STAGES
    });
    page(&mut b).set(0x40, 3);
    assert!(page(&mut b).thermal_state(1));
    h.run(c.start(&mut b, &h)).unwrap();
    assert_eq!(c.revision().unwrap().trigger(), Trigger::Rising);
    assert_eq!(c.cached_temperature(()), Some(120_000));
    assert_eq!(
        h.run(c.set_critical(&mut b, &h, None)),
        Err(Unsupported::ReadOnly.into())
    );
    assert_eq!(
        h.run(c.sample_adc(&mut b, &h, &mut adc(&mut Adc::new(config(Adc5, false))))),
        Err(Invalid::State.into())
    );
    h.run(c.stop(&mut b, &h)).unwrap();
    assert!(b.log.iter().all(|v| !v.2));
    for digital in [1, 2, 0x100, 0x101] {
        let (h, mut b) = world(9, digital);
        let mut c = TempAlarm::new(Config {
            critical: Some(i32::MAX),
            ..MEASURE
        });
        h.run(c.start(&mut b, &h)).unwrap();
        assert_eq!(page(&mut b).reg(0x40), 0xb);
        assert!(!c.needs_rearm());
    }
    let (h, mut b) = world(7, 0);
    let mut c = TempAlarm::new(STAGES);
    assert_eq!(h.run(c.start(&mut b, &h)), Err(Unsupported::Page(7).into()));
    assert!(b.log.iter().all(|v| !v.2));
}
#[test]
fn fresh_conversion() {
    let (h, mut b) = world(9, 0x102);
    let mut c = TempAlarm::new(MEASURE);
    let mut engine = Adc::new(config(Adc5, false));
    h.run(engine.start(&mut b, &h)).unwrap();
    h.run(c.start(&mut b, &h)).unwrap();
    assert_eq!(c.cached_temperature(()), None);
    assert_eq!(h.run(c.sample(&mut b, &h)), Err(Invalid::State.into()));
    for (raw, state, t) in [
        (0x1c39, 0, -38_775),
        (0x1c39, 1, 95_000),
        (0x1c39, 4, 115_000),
        (0x3872, 5, 195_600),
    ] {
        assert!(page(&mut b).thermal_state(state));
        input(&mut b, raw);
        b.log.clear();
        let result = h
            .run(c.sample_adc(&mut b, &h, &mut adc(&mut engine)))
            .unwrap();
        assert_eq!(result.temperature, t);
        assert_eq!(b.log[0].0, THERMAL);
        assert_eq!(b.log[0].1, 8);
        assert_eq!(c.cached_temperature(()), Some(t));
    }
    input(&mut b, 0x8000);
    assert_eq!(
        h.run(c.sample_adc(&mut b, &h, &mut adc(&mut engine))),
        Err(Error::Device(Fault::Sensor(Kind::Device)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.cached_temperature(()), None);
    engine.stop(&h);
    h.run(c.stop(&mut b, &h)).unwrap();
    assert_eq!(page(&mut b).reg(0x40), 9);
}
#[test]
fn failed_handoff() {
    let (h, mut b) = world(9, 0x0102);
    let mut c = TempAlarm::new(STAGES);
    for reg in [0x46, 0x40] {
        page(&mut b).inject(Inject::Register(Injection::Ignore(reg)));
        assert_eq!(
            h.run(c.start(&mut b, &h)),
            Err(Error::Device(Fault::Control(reg)))
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.cached_temperature(()), None);
        h.run(c.stop(&mut b, &h)).unwrap();
    }
    h.run(c.start(&mut b, &h)).unwrap();
    assert!(c.needs_rearm());
    page(&mut b).inject(Inject::Register(Injection::Ignore(0x40)));
    assert_eq!(
        h.run(c.stop(&mut b, &h)),
        Err(Error::Device(Fault::Control(0x40)))
    );
    assert!(c.needs_rearm());
    assert_eq!(h.run(c.start(&mut b, &h)), Err(Invalid::State.into()));
    h.run(c.stop(&mut b, &h)).unwrap();
    assert!(!c.needs_rearm());
    assert_eq!(page(&mut b).reg(0x40), 9);
    h.run(c.start(&mut b, &h)).unwrap();
    page(&mut b).vanish();
    assert_eq!(h.run(c.sample(&mut b, &h)), Err(Error::Gone));
    assert_eq!(h.run(c.stop(&mut b, &h)), Err(Error::Gone));
    assert!(c.needs_rearm());
}
#[test]
fn cancelled_commands() {
    let mut boundaries = 0;
    for nth in 1..=64 {
        let (h, b) = world(9, 0x0102);
        let mut b = PauseAfter::new(b, nth);
        let mut c = TempAlarm::new(STAGES);
        let result = {
            let mut flow = pin!(async {
                c.start(&mut b, &h).await?;
                c.sample(&mut b, &h).await?;
                c.set_critical(&mut b, &h, Some(125_000)).await?;
                c.stop(&mut b, &h).await
            });
            step(flow.as_mut())
        };
        if let core::task::Poll::Ready(done) = result {
            done.unwrap();
            break;
        }
        boundaries += 1;
        let mut b = b.into_inner();
        assert_eq!(b.log.len(), nth);
        assert_eq!(c.cached_temperature(()), None);
        if page(&mut b).reg(0x40) & 0x40 != 0 {
            assert!(c.needs_rearm());
        }
        h.run(c.stop(&mut b, &h)).unwrap();
        assert_eq!(page(&mut b).reg(0x40) & 0x40, 0);
        h.run(c.start(&mut b, &h)).unwrap();
        assert!(c.needs_rearm());
        h.run(c.stop(&mut b, &h)).unwrap();
    }
    println!("Cancelled thermal controls {boundaries}");
    assert_eq!(boundaries, 18);
}
#[test]
fn send() {
    fn size(name: &str, f: impl Future + Send) {
        hw::testing::assert_send(&f);
        println!("{name} {}", size_of_val(&f));
        drop(f);
    }
    let mut b =
        qcom_spmi::Controller::new(qcom_spmi_model::windows(&ZeroMmio), qcom_spmi::Config::HOLI);
    let mut engine = Adc::new(config(Adc5, false));
    let mut c = TempAlarm::new(MEASURE);
    size("thermal_start", c.start(&mut b, &NopHal));
    size(
        "thermal_trip",
        c.set_critical(&mut b, &NopHal, Some(125_000)),
    );
    size(
        "thermal_adc",
        c.sample_adc(&mut b, &NopHal, &mut adc(&mut engine)),
    );
    size("thermal_stages", c.sample(&mut b, &NopHal));
    size("thermal_stop", c.stop(&mut b, &NopHal));
}

proptest! {
    #[test]
    fn settings(gen2:bool,digital in prop_oneof![0u16..=4,0x100u16..=0x104,any::<u16>()],temp in prop_oneof![100_000..=160_000i32,any::<i32>()],adc:bool){
        let rev=Revision{gen2,digital};
        let mode=if adc{Source::Adc}else{Source::Stages};
        let choices=if gen2&&digital>=256{[110_000,115_000,120_000,125_000]}else{[125_000,130_000,135_000,140_000]};
        let expected=choices.iter().position(|&t|t>=temp).unwrap_or(3);
        let supervised=(!gen2||![1,2,256,257].contains(&digital))&&temp>=choices[0]&&(adc||temp<=choices[3]);
        let field=8+u8::try_from(expected).unwrap();
        prop_assert_eq!(rev.setting(mode,Control::Hardware,Some(temp)),Some(field));
        prop_assert_eq!(rev.setting(mode,Control::Supervised,Some(temp)),Some(field+(u8::from(supervised)*64)));
        prop_assert_eq!(rev.setting(mode,Control::Supervised,None),Some(8));
        prop_assert_eq!(rev.setting(mode,Control::Observe,None),None);
        prop_assert_eq!(rev.trigger(),if gen2{Trigger::Both}else{Trigger::Rising});
    }
    #[test]
    fn stages(newer:bool,ctrl:u8,before in 0u8..=5,next in 0u8..=5,temp:i32){
        let mut limits=if newer{[90_000,110_000,140_000]}else{[105_000,125_000,145_000]};
        for limit in &mut limits{*limit+=i32::from(ctrl%4)*5_000;}
        let stage=usize::from(next);
        let last=Sample{stage:before,temperature:temp};
        let observed=Sample::measured(newer,ctrl,next,temp);
        let estimate=last.transition(newer,ctrl,next);
        prop_assert_eq!(observed.is_some(),next<=3);
        prop_assert_eq!(estimate.is_some(),next<=3&&before<=3);
        if let Some(v)=observed{
            let expected=if next==0{temp}else{limits[stage-1].max(temp)};
            prop_assert_eq!(v.temperature,expected);
        }
        if let Some(v)=estimate{
            let expected=match before.cmp(&next){
                core::cmp::Ordering::Less=>limits[stage-1]+2_000,
                core::cmp::Ordering::Greater=>limits[stage]-2_000,
                core::cmp::Ordering::Equal=>temp,
            };
            prop_assert_eq!(v.temperature,expected);
        }
    }
}
