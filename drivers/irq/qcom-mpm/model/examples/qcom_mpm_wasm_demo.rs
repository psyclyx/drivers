//! Wake a suspended system via two shared EUD wires.
use hw::Mmio;
use qcom_mpm::{Config, Controller, Pin, Trigger};
use qcom_mpm_model::{IPC_BASE, Model};
use sim::{DMA_BASE, Sim};
fn main() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    let dp = Pin::new(93).unwrap();
    let dm = Pin::new(94).unwrap();
    h.run(c.configure(&h, dp, Trigger::Rising, true)).unwrap();
    h.run(c.prepare(&h, None)).unwrap();
    c.enter_sleep(&h).unwrap();
    h.with_device(|d, _| {
        d.input(dp, true);
        d.input(dm, true);
    });
    let wake = c.resume(&h).unwrap();
    assert_eq!(wake.pending.pins().count(), 2);
    assert_eq!(wake.replay().count(), 1);
    println!(
        "{} wake pins, replay GIC interrupt {}",
        wake.pending.pins().count(),
        wake.replay().next().unwrap().intid().unwrap()
    );
    h.run(c.stop(&h)).unwrap();
}
