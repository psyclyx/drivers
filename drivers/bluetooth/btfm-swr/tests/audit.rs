//! The whole stack on the Qualcomm manager: register ordering and
//! removal after every MMIO access.
mod common;
use btfm_swr::{Change, Config, Controller, Dai, Error, Variant};
use common::{MONO, number, planned};
use hw::{Window, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_swr::{Clock, Cpu, regs::SWRM};
use qcom_swr_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
use soundwire_model::{Memory, Peripheral};

fn link(e: qcom_swr::Error) -> Error {
    assert_eq!(e, qcom_swr::Error::Gone);
    Error::Gone
}
fn run(removal: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let id = Variant::Ganges.id();
    let mut dev = Model::new(ModelConfig::default());
    dev.attach(Peripheral::new(number(1), id, Memory::default()));
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), removal);
    let cfg = qcom_swr::Config::new(Clock::Mhz9p6, Cpu::Primary);
    let window = Window::new(&regs, 0);
    let mut bus = qcom_swr::Controller::<_, 2>::new(window, None, cfg).unwrap();
    let mut c = Controller::new(Variant::Ganges, Config::LINUX);
    let result = s
        .run_within(ms(3000), async {
            bus.start(&s).await.map_err(link)?;
            let first = bus.discover(&s, id).await.map_err(link)?;
            c.reset(&mut bus, &s, first.number).await?;
            c.bind(&mut bus, &s, first.number).await?;
            for change in [
                Change::Open(Dai::Playback, MONO),
                Change::Open(Dai::Capture, MONO),
                Change::Close(Dai::Playback),
                Change::Stop,
            ] {
                let paths = planned(&c, change);
                let plan = cfg.clock.schedule(9_600_000, &paths).map_err(link)?;
                match change {
                    Change::Open(dai, p) => c.open(&mut bus, &s, dai, p, plan).await?,
                    Change::Close(dai) => c.close(&mut bus, &s, dai, plan).await?,
                    Change::Stop => c.stop(&mut bus, &s, plan).await?,
                }
            }
            bus.stop(&s).await.map_err(link)
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::sync(&trace, SWRM).count(), 0);
    assert_eq!(audit::fences(&trace, SWRM).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 100);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
