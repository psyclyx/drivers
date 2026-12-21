//! Resolve two fuse cells from a synthetic corrected ROM.
use qcom_qfprom::{Config, Controller, holi};
use qcom_qfprom_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let mut chip = Model::default();
    assert!(chip.load(0x1e6, &[0xc0, 2]));
    assert!(chip.load(0x26b, &[6]));
    let s = Sim::new(chip, DMA_BASE);
    let c = Controller::new(s.mmio(), Config::HOLI).unwrap();
    let variant = c.cell(holi::ADSP_VARIANT).unwrap();
    let trim = c.cell(holi::QUSB_HSTX).unwrap();
    assert_eq!((variant, trim), (11, 3));
    println!("ADSP variant {variant}, USB HSTX trim {trim}");
}
