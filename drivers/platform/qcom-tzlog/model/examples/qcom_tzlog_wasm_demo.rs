//! One public diagnostic page. Only accounting fields are printed.
use qcom_tzlog::Controller;
use qcom_tzlog_model::{Model, ModelConfig, SIZE};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut ctl = Controller::new(s.mmio(), ModelConfig::default().host()).unwrap();
    ctl.start(&s).unwrap();
    let mut scratch = [0; SIZE];
    let report = ctl.snapshot(&s, &mut scratch).unwrap();
    let cpu = report.cpu(1).unwrap();
    assert_eq!(cpu.warm.exit, 19);
    println!(
        "{} CPUs, {} warm returns on CPU 1",
        report.header().cpus,
        cpu.warm.exit
    );
    ctl.stop(&s);
}
