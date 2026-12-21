//! Prepare and cancel an SPMI-backed system reset.
use qcom_pshold::{Config, Controller, Reason, Request, Storage};
use qcom_pshold_model::{Model, ModelConfig, PRIMARY, Pon, windows};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mmio = s.mmio();
    let (hold, imem) = windows(&mmio);
    let mut bus = ModelConfig::default().bus();
    let mut c = Controller::new(
        hold,
        imem,
        Storage::spare(PRIMARY, false),
        Config::single(PRIMARY),
    )
    .unwrap();
    s.run(c.start(&mut bus, &s)).unwrap();
    s.run(c.prepare(
        &mut bus,
        &s,
        Request::reboot(Some(Reason::Rtc), false, c.persistent()),
    ))
    .unwrap();
    assert_eq!(bus.target::<Pon>(PRIMARY).unwrap().route(), [0x97, 0x99]);
    s.run(c.stop(&mut bus, &s)).unwrap();
    assert_eq!(bus.target::<Pon>(PRIMARY).unwrap().route(), [0x91, 0x99]);
    s.with_device(|d, _| {
        assert_eq!(d.word, d.config().word);
        assert_eq!(d.issued.len(), 0);
    });
    println!("reset prepared and cancelled, prior PMIC route and IMEM restored");
}
