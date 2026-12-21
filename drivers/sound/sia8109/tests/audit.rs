//! Register ordering and surprise removal on every access boundary.
use adapter::regs::GENI;
use gpio::{Bias, Line};
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::{GeniModel, ModelConfig};
use qcom_tlmm::{
    Controller as Tlmm, Mode as Pad, Pin,
    regs::{GPIO_IN_OUT, TLMM},
};
use qcom_tlmm_model::TlmmModel;
use sia8109::{Boost, Controller, Error, Mode, Pins, Scene};
use sia8109_model::{CONFIG, target};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn model() -> GeniModel {
    let mut dev = GeniModel::new(ModelConfig::new(3));
    dev.i2c = i2c_model::TargetBus::new().with(CONFIG.addr, target());
    dev
}
fn transport<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Error {
    assert_eq!(e.kind(), hw::Kind::Gone);
    Error::Gone
}

const OWI: u8 = 27;
fn run(plan: &Removal) -> (Sim<GeniModel>, Sim<TlmmModel>, Result<(), Error>) {
    let io = Sim::new(TlmmModel::default(), DMA_BASE);
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut bus = adapter::Controller::new(m, CFG).map_err(transport)?;
            bus.start(&s).await.map_err(transport)?;
            let mut gpio = Tlmm::new(Faulty::new(io.mmio(), plan));
            let pin = Pin::new(OWI).unwrap();
            gpio.configure(pin, Pad::Output(false), Bias::None, 6)
                .map_err(transport)?;
            let pins = Pins {
                owi: Line {
                    pin,
                    active_low: false,
                },
                enable: None,
            };
            let mut gpio = gpio::output::Checked(&mut gpio);
            let mut c = Controller::new(CONFIG)?;
            c.start(
                &mut gpio,
                &mut bus,
                &s,
                pins,
                Mode::new(3).unwrap(),
                Scene::Playback.with_boost(Boost::V6_5),
            )
            .await?;
            c.set_boost(&mut bus, &s, Boost::V7).await?;
            assert_eq!(c.boost(&mut bus, &s).await?, Boost::V7);
            c.verify(&mut bus, &s).await?;
            c.stop(&mut gpio, &s, pins).await?;
            bus.stop(&s).await.map_err(transport)?;
            Ok(())
        })
        .expect("hung");
    (s, io, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, io, r) = run(&plan);
    r.unwrap();
    let pins = io.records();
    assert_eq!(audit::fences(&pins, TLMM).count(), 0);
    assert_eq!(audit::sync(&pins, TLMM).count(), 0);
    io.with_device(|m, _| assert_eq!(m.reg(GPIO_IN_OUT.at(usize::from(OWI), 0x1000)) & 2, 0));
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GENI).count(), 0);
    assert_eq!(audit::sync(&trace, GENI).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).2 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
