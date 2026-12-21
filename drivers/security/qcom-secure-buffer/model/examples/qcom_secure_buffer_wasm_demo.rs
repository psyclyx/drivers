//! Assign several ranges and restore them through the simulated hypervisor.
use hw::time::ms;
use qcom_secure_buffer::{Config, Controller, Vm};
use qcom_secure_buffer_model::Model;
use scm::memory::Region;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let cfg = Config {
        sections: 2,
        ..Config::LINUX
    };
    let pages = [0x10000, 0x4000, 0x6000].map(|base| Region { base, size: 4096 });
    let host = [cfg.grant(Vm::Host)];
    let target = [cfg.grant(Vm::Camera)];
    let mut f = Model::new(&s, &pages, &host);
    let mut c = Controller::new(s.alloc(256, 64), &pages, &host, cfg).unwrap();
    s.run_within(ms(50), async {
        c.assign(&mut f, &s, &target).await.unwrap();
        assert!(!c.page_accessible(0x4000));
        c.stop(&mut f, &s).await.unwrap();
        assert!(c.page_accessible(0x4000));
    })
    .unwrap();
    assert_eq!(f.firmware.batches.len(), 4);
    println!("Three physical extents assigned and restored in four calls");
}
