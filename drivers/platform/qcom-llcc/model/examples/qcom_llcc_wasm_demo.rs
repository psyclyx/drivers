//! Start the cache, lend the GPU its slice, take an ECC error.
use hw::Mmio;
use qcom_llcc::{Config, Controller, Edac, Timeouts, Windows, table};
use qcom_llcc_model::{ALL, ANY, Injection, Model, WINDOW};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let windows = Windows {
        bank0: m.window(0),
        any: m.window(ANY),
        all: m.window(ALL),
    };
    let cfg = Config {
        slices: table::canoe(0),
        timeouts: Timeouts::LINUX,
    };
    let mut c = Controller::new(windows, cfg);
    let found = s.run(c.start(&s)).unwrap();
    let gpu = c.slice(table::usecase::GPU).unwrap();
    s.run(c.activate(&s, gpu.id)).unwrap();
    println!("{} banks, GPU slice {} on", found.banks, gpu.id);
    let e = Edac::new([0, 1, 2, 3].map(|n| m.window(n * WINDOW)), m.window(ANY));
    e.enable().unwrap();
    s.with_device(|d, _| {
        d.inject(Injection::Ecc {
            bank: 2,
            tag: false,
            double: false,
            way: 5,
        });
    });
    let report = e.take_irq().unwrap();
    println!("bank 2: {:?}", report.0[2].data.corrected);
}
