//! Boot into DSS, save one CPU and carry the reason to the next boot.
use exynos_snapshot::{Config, Controller, Exit, Item, Mode, Region, wire};
use exynos_snapshot_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut regions = [Region {
        item: Item::Header,
        virt: 0xf000_0000,
        memory: s.alloc(wire::HEADER, 4096),
    }];
    let cfg = Config {
        cpus: 2,
        mode: Mode::Full,
        events: None,
    };
    let mut c = Controller::new(&mut regions, cfg).unwrap();
    assert!(c.previous(&s).unwrap().is_none());
    c.start(&s).unwrap();
    assert!(c.context(&s, 1, &[1; 16], &[2; 32]).unwrap());
    c.finish(
        &s,
        Exit::Panic {
            online: 2,
            message: "test",
        },
    )
    .unwrap();
    let boot = s.with_device(|d, cx| d.boot(cx)).unwrap();
    assert_eq!(boot.reason, wire::SAVED);
    let next = Controller::new(c.into_buffers().ok().unwrap(), cfg).unwrap();
    let prior = next.previous(&s).unwrap().unwrap();
    assert_eq!(prior.saved, 2);
    println!(
        "DSS reason {:#x}, saved mask {:#x}",
        prior.reason, prior.saved
    );
}
