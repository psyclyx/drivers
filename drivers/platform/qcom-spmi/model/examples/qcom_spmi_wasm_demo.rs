//! Write and read eight bytes through separate arbiter channels.
use qcom_spmi::{Config, Controller};
use qcom_spmi_model::{ArbModel, ModelConfig, windows};
fn main() {
    let page = spmi::Peripheral::new(6, 0x61).unwrap();
    let mut model = ArbModel::new(ModelConfig::default());
    model.assign(510, page, 0, true);
    model.bus.attach(page, spmi_model::Ram::default());
    let sim = sim::Sim::new(model, sim::DMA_BASE);
    let regs = sim.mmio();
    let mut c = Controller::new(windows(&regs), Config::HOLI);
    c.start(&sim).unwrap();
    sim.run(async {
        let mut out = [0; 8];
        page.write(&mut c, &sim, 0x40, b"PMK8350!").await.unwrap();
        page.read(&mut c, &sim, 0x40, &mut out).await.unwrap();
        assert_eq!(&out, b"PMK8350!");
        println!("SID {} page {:#x}", page.sid(), page.page());
    });
}
