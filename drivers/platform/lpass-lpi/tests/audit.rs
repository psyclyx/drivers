//! Audit the complete simulated restart and pad handoff.
mod common;
use common::{GPIO, PADS};
use gpio::Gpio;
use hw::{Window, time::ms};
use lpass_lpi::{
    Config, Controller, Error, Result,
    regs::{AUX as SLEW, LPI},
};
use lpass_lpi_model::{AUX, Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn run(plan: &Removal) -> (Sim<Model>, Result<()>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            inputs: 0,
            slew: u32::MAX,
        }),
        DMA_BASE,
    );
    let mmio = Faulty::new(s.mmio(), plan);
    let mut ctl = Controller::new(
        Window::new(&mmio, 0),
        Some(Window::new(&mmio, AUX)),
        Config::new(&PADS),
    )
    .unwrap();
    let result = s
        .run_within(ms(200), async {
            ctl.start(&s)?;
            let boot = [ctl.save(0)?, ctl.save(2)?];
            ctl.configure(0, GPIO)?;
            ctl.configure(2, GPIO)?;
            ctl.set(0, false)?;
            ctl.get(0)?;
            ctl.select(2, 3)?;
            ctl.select(2, 0)?;
            let saved = [ctl.save(0)?, ctl.save(2)?];
            ctl.offline(&s);
            s.with_device(|m, _| {
                m.power(false);
                m.power(true);
            });
            ctl.resume(&s, &saved).await?;
            ctl.stop(&s, &boot)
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
    for map in [LPI, SLEW] {
        assert_eq!(audit::sync(&trace, map).count(), 0);
        assert_eq!(audit::fences(&trace, map).count(), 0);
    }
    assert!(plan.accesses() > 24);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
