//! Map a parcel for the display and remove it again.
use qcom_smmu_proxy::{Access, Bank, Direction, Proxy, Timeouts};
use qcom_smmu_proxy_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut vm = Model::default();
    let mut p = Proxy::new(Timeouts::LINUX);
    let m = s
        .run(p.map(&mut vm, &s, 7, Bank::DISPLAY, Access::for_camera(0)))
        .unwrap();
    println!("parcel 7 at {:#x}, {:#x} bytes", m.address, m.len);
    s.run(p.unmap(&mut vm, &s, 7)).unwrap();
    s.run(p.switch(&mut vm, &s, Bank::DISPLAY, Direction::Release))
        .unwrap();
    println!("mapped {}, acquired {:?}", vm.mapped.len(), vm.acquired);
}
