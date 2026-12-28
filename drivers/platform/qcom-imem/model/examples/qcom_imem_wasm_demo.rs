//! The notes of a boot: times, slide and what to do after a crash.
use core::num::NonZeroU32;
use hw::mmio::Window;
use qcom_imem::{
    boot::Stats,
    download::{Dump, Target},
    kernel::Slide,
};
use qcom_imem_model::{DUMP_MODE, Model, Monitor, node};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    s.with_device(|m, _| {
        m.node(node::BOOT)
            .copy_from_slice(&[1000, 65_000, 2000, 5200, 0, 0, 0, 0]);
    });
    let at = |n: (usize, usize)| Window::new(s.mmio(), n.0);
    let stats = Stats::load(&at(node::BOOT), node::BOOT.1).unwrap();
    let hz = NonZeroU32::new(32_000).unwrap();
    assert_eq!(stats.boot.micros(hz), 100_000);
    let slide = Slide::new(at(node::KASLR), node::KASLR.1).unwrap();
    slide.publish(&s, 0x1234_5678_0000).unwrap();
    assert_eq!(slide.load(), Ok(Some(0x1234_5678_0000)));
    Target::Storage
        .store(&at(node::DOWNLOAD), node::DOWNLOAD.1)
        .unwrap();
    let mut fw = Monitor::default();
    s.run(Dump::Mini.store(&s, &mut fw, DUMP_MODE)).unwrap();
    assert_eq!(s.run(Dump::load(&s, &mut fw, DUMP_MODE)), Ok(Dump::Mini));
    println!("Kernel loaded in {} us", stats.boot.micros(hz));
}
